/* SPDX-License-Identifier: Apache-2.0 */

#include "location_lib.h"

#include "common/app_common.h"

#include <errno.h>
#include <inttypes.h>
#include <modem/lte_lc.h>
#include <modem/nrf_modem_lib.h>
#include <string.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>

LOG_MODULE_REGISTER(location_lib, LOG_LEVEL_INF);

#define COMMAND_QUEUE_DEPTH 4
#define SIGNAL_PVT BIT(0)
#define SIGNAL_BLOCKED BIT(1)
#define SIGNAL_ASSISTANCE BIT(2)
#define SIGNAL_READ_ERROR BIT(3)

K_MSGQ_DEFINE(command_queue, sizeof(struct location_cmd_msg), COMMAND_QUEUE_DEPTH, 4);
K_SEM_DEFINE(location_wakeup, 0, 1);
K_THREAD_STACK_DEFINE(location_stack, CONFIG_APP_LOCATION_STACK_SIZE);

static struct k_thread location_thread;
static struct location_context context;
static atomic_t initialized;
static atomic_t command_overflows;
static struct k_spinlock signal_lock;

/* Capture each PVT together with its notification timestamp. The first valid
 * fix is immutable until consumed; newer progress notifications may coalesce.
 */
static struct
{
    uint32_t pending;
    uint32_t generation;
    bool accepting;
    bool fix_pending;
    int read_error;
    int64_t progress_at_ms;
    int64_t first_fix_at_ms;
    struct nrf_modem_gnss_pvt_data_frame progress;
    struct nrf_modem_gnss_pvt_data_frame first_fix;
} signals;

static void command_listener(const struct zbus_channel* channel);
ZBUS_LISTENER_DEFINE(location_command_listener, command_listener);

ZBUS_CHAN_DEFINE(LOCATION_CMD_CHAN,
                 struct location_cmd_msg,
                 NULL,
                 NULL,
                 ZBUS_OBSERVERS(location_command_listener),
                 ZBUS_MSG_INIT(0));
ZBUS_CHAN_DEFINE(LOCATION_CHAN,
                 struct location_msg,
                 NULL,
                 NULL,
                 ZBUS_OBSERVERS_EMPTY,
                 ZBUS_MSG_INIT(0));

static const struct smf_state states[] = {
    [LOCATION_STATE_IDLE] =
        SMF_CREATE_STATE(location_idle_entry, location_idle_run, location_idle_exit, NULL, NULL),
    [LOCATION_STATE_SEARCHING] = SMF_CREATE_STATE(location_searching_entry,
                                                  location_searching_run,
                                                  location_searching_exit,
                                                  NULL,
                                                  NULL),
    [LOCATION_STATE_REPORTING] = SMF_CREATE_STATE(location_reporting_entry,
                                                  location_reporting_run,
                                                  location_reporting_exit,
                                                  NULL,
                                                  NULL),
};

static bool
is_searching(void)
{
    return context.smf.current == &states[LOCATION_STATE_SEARCHING];
}

static void
command_listener(const struct zbus_channel* channel)
{
    const struct location_cmd_msg* command = zbus_chan_const_msg(channel);

    /* Listeners run in the publisher context: copy, never perform modem I/O. */
    if (k_msgq_put(&command_queue, command, K_NO_WAIT) != 0)
    {
        atomic_inc(&command_overflows);
    }
    k_sem_give(&location_wakeup);
}

static void
gnss_event_handler(int event)
{
    const int64_t received_at_ms = k_uptime_get();
    struct nrf_modem_gnss_pvt_data_frame pvt;
    k_spinlock_key_t key = k_spin_lock(&signal_lock);

    if (!signals.accepting)
    {
        k_spin_unlock(&signal_lock, key);
        return;
    }

    const uint32_t generation = signals.generation;

    if (event == NRF_MODEM_GNSS_EVT_PVT || event == NRF_MODEM_GNSS_EVT_FIX)
    {
        k_spin_unlock(&signal_lock, key);
        /* nrf_modem_gnss_read is callback-safe (as in the NCS GNSS sample).
         * Never hold our spinlock across the driver call. Configuration, stop,
         * state transitions and Zbus publication remain in the owner thread.
         */
        int err = nrf_modem_gnss_read(&pvt, sizeof(pvt), NRF_MODEM_GNSS_DATA_PVT);

        key = k_spin_lock(&signal_lock);
        if (!signals.accepting || signals.generation != generation)
        {
            /* This completion belongs to a search that already ended. */
            k_spin_unlock(&signal_lock, key);
            return;
        }
        if (err != 0)
        {
            if (!(signals.pending & SIGNAL_READ_ERROR))
            {
                signals.read_error = err;
            }
            signals.pending |= SIGNAL_READ_ERROR;
        }
        else if (pvt.flags & NRF_MODEM_GNSS_PVT_FLAG_FIX_VALID)
        {
            if (!signals.fix_pending)
            {
                signals.first_fix = pvt;
                signals.first_fix_at_ms = received_at_ms;
                signals.fix_pending = true;
            }
            signals.pending |= SIGNAL_PVT;
        }
        else
        {
            signals.progress = pvt;
            signals.progress_at_ms = received_at_ms;
            signals.pending |= SIGNAL_PVT;
        }
        k_spin_unlock(&signal_lock, key);
        k_sem_give(&location_wakeup);
        return;
    }

    switch (event)
    {
    case NRF_MODEM_GNSS_EVT_BLOCKED:
        signals.pending |= SIGNAL_BLOCKED;
        break;
    case NRF_MODEM_GNSS_EVT_AGNSS_REQ:
        signals.pending |= SIGNAL_ASSISTANCE;
        break;
    default:
        break;
    }
    k_spin_unlock(&signal_lock, key);
    k_sem_give(&location_wakeup);
}

static void
log_progress(const struct location_context* ctx)
{
    uint32_t visible = 0;
    uint32_t used = 0;
    uint16_t strongest_cn0 = 0;

    for (size_t i = 0; i < ARRAY_SIZE(ctx->pvt.sv); i++)
    {
        const struct nrf_modem_gnss_sv* sv = &ctx->pvt.sv[i];

        if (sv->sv == 0)
        {
            continue;
        }
        visible++;
        used += !!(sv->flags & NRF_MODEM_GNSS_SV_FLAG_USED_IN_FIX);
        strongest_cn0 = MAX(strongest_cn0, sv->cn0);
    }

    LOG_INF("GNSS request=%u elapsed=%" PRId64 "s SV reported=%u used=%u "
            "strongest C/N0=%u.%u dB-Hz flags=0x%02x",
            ctx->request_id,
            (k_uptime_get() - ctx->started_at_ms) / 1000,
            visible,
            used,
            strongest_cn0 / 10,
            strongest_cn0 % 10,
            ctx->pvt.flags);
}

static void
select_result(struct location_context* ctx, enum location_event_type type, int error)
{
    ctx->result_type = type;
    ctx->error = error;
    smf_set_state(SMF_CTX(ctx), &states[LOCATION_STATE_REPORTING]);
}

static int
publish_event(struct location_context* ctx,
              enum location_event_type type,
              uint32_t request_id,
              int error,
              bool retain)
{
    const struct location_msg message = {
        .type = type,
        .request_id = request_id,
        .error = error,
        .ttff_ms = type == LOCATION_FIX_ACQUIRED ? ctx->ttff_ms : -1,
        .pvt = ctx->pvt,
    };
    int err;
    bool warned = false;

    /* Terminal results must not disappear if the main subscriber is briefly full.
     * GNSS is already stopped. A retry can repeat a notification, so request_id
     * is the consumer's correlation/deduplication key.
     */
    do
    {
        err = zbus_chan_pub(&LOCATION_CHAN, &message, PUB_TIMEOUT);
        if (err == 0 || !retain)
        {
            break;
        }
        if (!warned)
        {
            LOG_WRN("Zbus result pending for request=%u: %d; retrying", request_id, err);
            warned = true;
        }
        k_sleep(K_MSEC(100));
    } while (true);

    return err;
}

void
location_idle_entry(void* object)
{
    struct location_context* ctx = object;

    ctx->input = LOCATION_INPUT_NONE;
    LOG_INF("GNSS idle; waiting for a cold-start command");
}

enum smf_state_result
location_idle_run(void* object)
{
    struct location_context* ctx = object;

    if (ctx->input != LOCATION_INPUT_COMMAND)
    {
        return SMF_EVENT_HANDLED;
    }
    if (ctx->command.type != LOCATION_CMD_COLD_START || ctx->command.timeout_ms == 0)
    {
        (void)publish_event(ctx, LOCATION_ERROR, ctx->command.request_id, -EINVAL, true);
        return SMF_EVENT_HANDLED;
    }
    ctx->request_id = ctx->command.request_id;
    smf_set_state(SMF_CTX(ctx), &states[LOCATION_STATE_SEARCHING]);
    return SMF_EVENT_HANDLED;
}

void
location_idle_exit(void* object)
{
    ARG_UNUSED(object);
}

void
location_searching_entry(void* object)
{
    struct location_context* ctx = object;
    /* Same cold-start mask used by the NCS GNSS sample: retain TCXO calibration. */
    const uint32_t delete_mask =
        NRF_MODEM_GNSS_DELETE_EPHEMERIDES | NRF_MODEM_GNSS_DELETE_ALMANACS |
        NRF_MODEM_GNSS_DELETE_IONO_CORRECTION_DATA | NRF_MODEM_GNSS_DELETE_LAST_GOOD_FIX |
        NRF_MODEM_GNSS_DELETE_GPS_TOW | NRF_MODEM_GNSS_DELETE_GPS_WEEK |
        NRF_MODEM_GNSS_DELETE_UTC_DATA | NRF_MODEM_GNSS_DELETE_GPS_TOW_PRECISION;

    memset(&ctx->pvt, 0, sizeof(ctx->pvt));
    ctx->ttff_ms = -1;
    ctx->error = 0;

    /* Retry a previous stop failure before changing persistent GNSS data. */
    if (ctx->driver_running)
    {
        ctx->error = nrf_modem_gnss_stop();
        if (ctx->error != 0)
        {
            return;
        }
        ctx->driver_running = false;
    }
    /* A manual retry after NTN failure must re-enable standalone GNSS. */
    ctx->error = lte_lc_func_mode_set(LTE_LC_FUNC_MODE_OFFLINE);
    if (ctx->error == 0)
    {
        ctx->error = lte_lc_system_mode_set(LTE_LC_SYSTEM_MODE_GPS,
                                          LTE_LC_SYSTEM_MODE_PREFER_AUTO);
    }
    if (ctx->error == 0)
    {
        ctx->error = lte_lc_func_mode_set(LTE_LC_FUNC_MODE_ACTIVATE_GNSS);
    }
    if (ctx->error != 0)
    {
        return;
    }
    ctx->error = nrf_modem_gnss_nv_data_delete(delete_mask);
    if (ctx->error != 0)
    {
        return;
    }

    k_spinlock_key_t key = k_spin_lock(&signal_lock);

    signals.pending = 0;
    signals.generation++;
    signals.fix_pending = false;
    signals.read_error = 0;
    signals.first_fix_at_ms = -1;
    signals.progress_at_ms = 0;
    signals.accepting = true;
    k_spin_unlock(&signal_lock, key);

    ctx->started_at_ms = k_uptime_get();
    ctx->deadline_ms = ctx->started_at_ms + ctx->command.timeout_ms;
    ctx->last_progress_at_ms =
        ctx->started_at_ms - CONFIG_APP_LOCATION_PROGRESS_INTERVAL_SECONDS * 1000LL;
    ctx->error = nrf_modem_gnss_start();
    if (ctx->error != 0)
    {
        return;
    }
    ctx->driver_running = true;
    LOG_INF("Cold start request=%u timeout=%u ms; no LTE or assistance",
            ctx->request_id,
            ctx->command.timeout_ms);
    int err = publish_event(ctx, LOCATION_SEARCH_STARTED, ctx->request_id, 0, false);

    if (err != 0)
    {
        LOG_WRN("SEARCH_STARTED notification failed: %d", err);
    }
}

enum smf_state_result
location_searching_run(void* object)
{
    struct location_context* ctx = object;

    switch (ctx->input)
    {
    case LOCATION_INPUT_COMMAND:
        (void)publish_event(ctx, LOCATION_ERROR, ctx->command.request_id, -EBUSY, false);
        break;
    case LOCATION_INPUT_ERROR:
        select_result(ctx, LOCATION_ERROR, ctx->error);
        break;
    case LOCATION_INPUT_TIMEOUT:
        select_result(ctx, LOCATION_SEARCH_TIMEOUT, -ETIMEDOUT);
        break;
    case LOCATION_INPUT_PVT:
        if ((ctx->pvt.flags & NRF_MODEM_GNSS_PVT_FLAG_FIX_VALID) &&
            ctx->pvt_received_at_ms <= ctx->deadline_ms)
        {
            ctx->ttff_ms = MAX(0, ctx->pvt_received_at_ms - ctx->started_at_ms);
            select_result(ctx, LOCATION_FIX_ACQUIRED, 0);
        }
        else if (k_uptime_get() - ctx->last_progress_at_ms >=
                 CONFIG_APP_LOCATION_PROGRESS_INTERVAL_SECONDS * 1000LL)
        {
            log_progress(ctx);
            ctx->last_progress_at_ms = k_uptime_get();
        }
        break;
    default:
        break;
    }
    return SMF_EVENT_HANDLED;
}

void
location_searching_exit(void* object)
{
    ARG_UNUSED(object);
    k_spinlock_key_t key = k_spin_lock(&signal_lock);

    signals.accepting = false;
    signals.generation++;
    signals.pending = 0;
    signals.fix_pending = false;
    k_spin_unlock(&signal_lock, key);
}

void
location_reporting_entry(void* object)
{
    struct location_context* ctx = object;

    if (ctx->driver_running)
    {
        int err = nrf_modem_gnss_stop();

        if (err != 0)
        {
            LOG_ERR("Failed to stop GNSS: %d", err);
            ctx->result_type = LOCATION_ERROR;
            ctx->error = err;
        }
        else
        {
            ctx->driver_running = false;
        }
    }
    /* The GNSS stop precedes terminal result publication. */
    if (ctx->result_type == LOCATION_FIX_ACQUIRED)
    {
        LOG_INF("First fix request=%u TTFF=%" PRId64 " ms", ctx->request_id, ctx->ttff_ms);
    }
    else
    {
        LOG_WRN("GNSS request=%u ended with event=%d error=%d",
                ctx->request_id,
                ctx->result_type,
                ctx->error);
    }
}

enum smf_state_result
location_reporting_run(void* object)
{
    struct location_context* ctx = object;

    (void)publish_event(ctx, ctx->result_type, ctx->request_id, ctx->error, true);
    smf_set_state(SMF_CTX(ctx), &states[LOCATION_STATE_IDLE]);
    return SMF_EVENT_HANDLED;
}

void
location_reporting_exit(void* object)
{
    ARG_UNUSED(object);
}

static void
process_signals(void)
{
    uint32_t pending;
    bool has_fix;
    int read_error;
    k_spinlock_key_t key = k_spin_lock(&signal_lock);

    pending = signals.pending;
    has_fix = signals.fix_pending;
    read_error = signals.read_error;
    if (has_fix)
    {
        context.pvt = signals.first_fix;
        context.pvt_received_at_ms = signals.first_fix_at_ms;
        signals.fix_pending = false;
    }
    else if (pending & SIGNAL_PVT)
    {
        context.pvt = signals.progress;
        context.pvt_received_at_ms = signals.progress_at_ms;
    }
    signals.pending = 0;
    k_spin_unlock(&signal_lock, key);

    if (!is_searching())
    {
        return;
    }
    if (pending & SIGNAL_BLOCKED)
    {
        LOG_WRN("GNSS reports LTE blocking; unexpected in GNSS-only mode");
    }
    if (pending & SIGNAL_ASSISTANCE)
    {
        LOG_INF("A-GNSS data requested; standalone POC does not download assistance");
    }
    if (!has_fix && (pending & SIGNAL_READ_ERROR))
    {
        context.input = LOCATION_INPUT_ERROR;
        context.error = read_error;
        (void)smf_run_state(SMF_CTX(&context));
        return;
    }
    if (!(pending & SIGNAL_PVT))
    {
        return;
    }

    context.input = LOCATION_INPUT_PVT;
    context.error = 0;
    (void)smf_run_state(SMF_CTX(&context));
}

static void
location_thread_fn(void* arg1, void* arg2, void* arg3)
{
    ARG_UNUSED(arg1);
    ARG_UNUSED(arg2);
    ARG_UNUSED(arg3);
    smf_set_initial(SMF_CTX(&context), &states[LOCATION_STATE_IDLE]);

    while (true)
    {
        /* Only this thread consumes snapshots and runs the state machine. */
        process_signals();
        if (is_searching() && context.error != 0)
        {
            context.input = LOCATION_INPUT_ERROR;
            (void)smf_run_state(SMF_CTX(&context));
        }
        if (is_searching() && k_uptime_get() >= context.deadline_ms)
        {
            /* Give an already-signalled, timely valid fix precedence over timeout. */
            process_signals();
            if (is_searching())
            {
                context.input = LOCATION_INPUT_TIMEOUT;
                (void)smf_run_state(SMF_CTX(&context));
            }
        }
        if (context.smf.current == &states[LOCATION_STATE_REPORTING])
        {
            (void)smf_run_state(SMF_CTX(&context));
        }

        atomic_val_t dropped = atomic_set(&command_overflows, 0);

        if (dropped != 0)
        {
            LOG_ERR("Location command queue overflow: %ld command(s) rejected", (long)dropped);
        }
        if (k_msgq_get(&command_queue, &context.command, K_NO_WAIT) == 0)
        {
            context.input = LOCATION_INPUT_COMMAND;
            (void)smf_run_state(SMF_CTX(&context));
            continue;
        }

        k_timeout_t wait = K_FOREVER;

        if (is_searching())
        {
            int64_t remaining = MAX(0, context.deadline_ms - k_uptime_get());

            wait = K_MSEC(remaining);
        }
        (void)k_sem_take(&location_wakeup, wait);
    }
}

int
location_lib_init(void)
{
    int err;

    if (!atomic_cas(&initialized, 0, 1))
    {
        return -EALREADY;
    }
    /* In NCS 3.2.4 modem initialization is an explicit application step. */
    err = nrf_modem_lib_init();
    if (err != 0)
    {
        goto fail;
    }
    err = lte_lc_func_mode_set(LTE_LC_FUNC_MODE_OFFLINE);
    if (err != 0)
    {
        goto fail;
    }
    err = lte_lc_system_mode_set(LTE_LC_SYSTEM_MODE_GPS, LTE_LC_SYSTEM_MODE_PREFER_AUTO);
    if (err != 0)
    {
        goto fail;
    }
    err = lte_lc_func_mode_set(LTE_LC_FUNC_MODE_ACTIVATE_GNSS);
    if (err != 0)
    {
        goto fail;
    }
    err = nrf_modem_gnss_event_handler_set(gnss_event_handler);
    if (err != 0)
    {
        goto fail;
    }
    err = nrf_modem_gnss_nmea_mask_set(0);
    if (err != 0)
    {
        goto fail;
    }
    err = nrf_modem_gnss_fix_interval_set(1);
    if (err != 0)
    {
        goto fail;
    }
    err = nrf_modem_gnss_fix_retry_set(0);
    if (err != 0)
    {
        goto fail;
    }
    err = nrf_modem_gnss_power_mode_set(NRF_MODEM_GNSS_PSM_DISABLED);
    if (err != 0)
    {
        goto fail;
    }
    err = nrf_modem_gnss_use_case_set(NRF_MODEM_GNSS_USE_CASE_MULTIPLE_HOT_START);
    if (err != 0)
    {
        goto fail;
    }

    k_thread_create(&location_thread,
                    location_stack,
                    K_THREAD_STACK_SIZEOF(location_stack),
                    location_thread_fn,
                    NULL,
                    NULL,
                    NULL,
                    CONFIG_APP_LOCATION_THREAD_PRIORITY,
                    0,
                    K_NO_WAIT);
    k_thread_name_set(&location_thread, "location");
    LOG_INF("Modem ready in GNSS-only mode; positioning not started");
    return 0;

fail:
    LOG_ERR("GNSS initialization failed: %d", err);
    atomic_clear(&initialized);
    return err;
}
