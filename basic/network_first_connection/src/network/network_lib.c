/* SPDX-License-Identifier: Apache-2.0 */

#include "network_lib.h"

#include "common/app_common.h"

#include <errno.h>
#include <inttypes.h>
#include <nrf_modem_at.h>
#include <string.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>

#ifdef CONFIG_APP_NETWORK_SET_GNSS_LOCATION
#include <limits.h>
#include <math.h>
#include <stdio.h>

#endif

LOG_MODULE_REGISTER(network_lib, LOG_LEVEL_INF);

struct network_lte_event
{
    enum lte_lc_evt_type type;
    int64_t received_at_ms;

    union {
        enum lte_lc_nw_reg_status registration;
        enum lte_lc_lte_mode mode;
        enum lte_lc_rrc_mode rrc;
        struct lte_lc_cell cell;
    };
};

K_MSGQ_DEFINE(network_command_queue, sizeof(struct network_cmd_msg), 4, 4);
K_MSGQ_DEFINE(network_event_queue, sizeof(struct network_lte_event), 16, 8);
K_SEM_DEFINE(network_wakeup, 0, 1);
K_THREAD_STACK_DEFINE(network_stack, CONFIG_APP_NETWORK_STACK_SIZE);

static struct k_thread network_thread;
static struct network_context context;
static atomic_t initialized;
static atomic_t accepting_events;
static atomic_t command_overflows;
static atomic_t event_overflows;
/* Used only by the owner thread; kept off its stack. */
static char at_response[1024];
static bool iccid_needs_retry;

static void command_listener(const struct zbus_channel* channel);
ZBUS_LISTENER_DEFINE(network_command_listener, command_listener);
ZBUS_CHAN_DEFINE(NETWORK_CMD_CHAN,
                 struct network_cmd_msg,
                 NULL,
                 NULL,
                 ZBUS_OBSERVERS(network_command_listener),
                 ZBUS_MSG_INIT(0));
ZBUS_CHAN_DEFINE(NETWORK_CHAN,
                 struct network_msg,
                 NULL,
                 NULL,
                 ZBUS_OBSERVERS_EMPTY,
                 ZBUS_MSG_INIT(0));

static const struct smf_state states[] = {
    [NETWORK_STATE_IDLE] =
        SMF_CREATE_STATE(network_idle_entry, network_idle_run, network_idle_exit, NULL, NULL),
    [NETWORK_STATE_ATTACHING] = SMF_CREATE_STATE(network_attaching_entry,
                                                 network_attaching_run,
                                                 network_attaching_exit,
                                                 NULL,
                                                 NULL),
    [NETWORK_STATE_CONNECTED] = SMF_CREATE_STATE(network_connected_entry,
                                                 network_connected_run,
                                                 network_connected_exit,
                                                 NULL,
                                                 NULL),
    [NETWORK_STATE_REPORTING] = SMF_CREATE_STATE(network_reporting_entry,
                                                 network_reporting_run,
                                                 network_reporting_exit,
                                                 NULL,
                                                 NULL),
};

static bool
is_state(enum network_state state)
{
    return context.smf.current == &states[state];
}

static bool
is_registered(enum lte_lc_nw_reg_status status)
{
    return status == LTE_LC_NW_REG_REGISTERED_HOME || status == LTE_LC_NW_REG_REGISTERED_ROAMING;
}

static void
command_listener(const struct zbus_channel* channel)
{
    const struct network_cmd_msg* command = zbus_chan_const_msg(channel);

    if (k_msgq_put(&network_command_queue, command, K_NO_WAIT) != 0)
    {
        atomic_inc(&command_overflows);
    }
    k_sem_give(&network_wakeup);
}

static void
lte_event_handler(const struct lte_lc_evt* const event)
{
    if (!atomic_get(&accepting_events))
    {
        return;
    }
    struct network_lte_event copy = {
        .type = event->type,
        .received_at_ms = k_uptime_get(),
    };

    switch (event->type)
    {
    case LTE_LC_EVT_NW_REG_STATUS:
        copy.registration = event->nw_reg_status;
        break;
    case LTE_LC_EVT_LTE_MODE_UPDATE:
        copy.mode = event->lte_mode;
        break;
    case LTE_LC_EVT_CELL_UPDATE:
        /* LTE-LC fills only these members in CELL_UPDATE. The zeroed snapshot
         * must not expose the unpopulated remainder of its union payload.
         */
        copy.cell.id = event->cell.id;
        copy.cell.tac = event->cell.tac;
        break;
    case LTE_LC_EVT_RRC_UPDATE:
        copy.rrc = event->rrc_mode;
        break;
    default:
        return;
    }
    /* The callback may run on the LTE-LC workqueue: no AT calls or SMF here. */
    if (k_msgq_put(&network_event_queue, &copy, K_NO_WAIT) != 0)
    {
        atomic_inc(&event_overflows);
    }
    k_sem_give(&network_wakeup);
}

static int
log_at(const char* command)
{
    memset(at_response, 0, sizeof(at_response));
    /* The API is printf-like. "%s" preserves literal '%' in Nordic commands. */
    int err = nrf_modem_at_cmd(at_response, sizeof(at_response), "%s", command);

    at_response[sizeof(at_response) - 1] = '\0';
    if (err != 0)
    {
        LOG_WRN("%s failed: %d; response: %s", command, err, at_response);
        return err;
    }
    LOG_INF("%s -> %s", command, at_response);
    return 0;
}

#ifdef CONFIG_APP_NETWORK_SET_GNSS_LOCATION
static int
set_gnss_location(const struct nrf_modem_gnss_pvt_data_frame* pvt)
{
    if (!(pvt->flags & NRF_MODEM_GNSS_PVT_FLAG_FIX_VALID) || !isfinite(pvt->latitude) ||
        !isfinite(pvt->longitude) || !isfinite(pvt->altitude) || !isfinite(pvt->accuracy) ||
        pvt->latitude < -90.0 || pvt->latitude > 90.0 || pvt->longitude < -180.0 ||
        pvt->longitude > 180.0 || pvt->accuracy < 0.0f || pvt->accuracy >= (float)INT_MAX)
    {
        LOG_ERR("Cannot provide invalid GNSS coordinates or accuracy to modem");
        return -EINVAL;
    }

    /* The command requires integer meters; never round the estimate down. */
    uint32_t accuracy_m = (uint32_t)pvt->accuracy;

    if ((float)accuracy_m < pvt->accuracy)
    {
        accuracy_m++;
    }
    accuracy_m = MAX(accuracy_m, 1U);

    char command[160];
    int length = snprintf(command,
                          sizeof(command),
                          "AT%%LOCATION=2,\"%.6f\",\"%.6f\",\"%.1f\",%u,%u",
                          pvt->latitude,
                          pvt->longitude,
                          (double)pvt->altitude,
                          accuracy_m,
                          0); // infinite validity of GNSS position

    if (length < 0 || length >= (int)sizeof(command))
    {
        LOG_ERR("GNSS location command formatting failed");
        return -EMSGSIZE;
    }
    return log_at(command);
}
#endif

static struct network_msg
make_notification(const struct network_context* ctx,
                  enum network_event_type type,
                  uint32_t request_id,
                  int error)
{
    int64_t observed_at_ms = type == NETWORK_CONNECTED ? ctx->registered_at_ms : k_uptime_get();

    return (struct network_msg){
        .type = type,
        .request_id = request_id,
        .error = error,
        .elapsed_ms = MAX(0, observed_at_ms - ctx->started_at_ms),
        .registration = ctx->registration,
        .lte_mode = ctx->lte_mode,
        .cell = ctx->cell,
    };
}

static void
notify(struct network_context* ctx, enum network_event_type type, int error)
{
    ctx->notification = make_notification(ctx, type, ctx->request_id, error);
    ctx->notification_pending = true;
}

static void
reject_command(struct network_context* ctx, int error)
{
    struct network_msg rejected =
        make_notification(ctx, NETWORK_ERROR, ctx->command.request_id, error);
    int err = zbus_chan_pub(&NETWORK_CHAN, &rejected, PUB_TIMEOUT);

    if (err != 0)
    {
        LOG_WRN("Rejected request notification failed: %d", err);
    }
}

static void
finish(struct network_context* ctx, enum network_event_type result, int error)
{
    ctx->result_type = result;
    ctx->error = error;
    smf_set_state(SMF_CTX(ctx), &states[NETWORK_STATE_REPORTING]);
}

void
network_idle_entry(void* object)
{
    struct network_context* ctx = object;

    atomic_clear(&accepting_events);
    ctx->reconnecting = false;
    LOG_INF("Network IDLE; waiting for a connection command after GNSS fix");
}

enum smf_state_result
network_idle_run(void* object)
{
    struct network_context* ctx = object;

    if (ctx->input != NETWORK_INPUT_COMMAND)
    {
        return SMF_EVENT_HANDLED;
    }
    if (ctx->command.type != NETWORK_CMD_CONNECT || ctx->command.timeout_ms == 0 ||
        !(ctx->command.pvt.flags & NRF_MODEM_GNSS_PVT_FLAG_FIX_VALID))
    {
        reject_command(ctx, -EINVAL);
        return SMF_EVENT_HANDLED;
    }
    ctx->request_id = ctx->command.request_id;
    ctx->timeout_ms = ctx->command.timeout_ms;
    ctx->error = 0;
    ctx->registration = LTE_LC_NW_REG_NOT_REGISTERED;
    ctx->lte_mode = LTE_LC_LTE_MODE_NONE;
    memset(&ctx->cell, 0, sizeof(ctx->cell));
    ctx->cell.id = LTE_LC_CELL_EUTRAN_ID_INVALID;
    ctx->started_at_ms = k_uptime_get();
    ctx->registered_at_ms = 0;
    ctx->deadline_ms = ctx->started_at_ms + ctx->timeout_ms;
    smf_set_state(SMF_CTX(ctx), &states[NETWORK_STATE_ATTACHING]);
    return SMF_EVENT_HANDLED;
}

void
network_idle_exit(void* object)
{
    ARG_UNUSED(object);
}

void
network_attaching_entry(void* object)
{
    struct network_context* ctx = object;

    if (ctx->reconnecting)
    {
        /* LTE-LC/modem resumes registration automatically; do not restart GNSS. */
        ctx->deadline_ms = k_uptime_get() + ctx->timeout_ms;
        LOG_INF("Automatic LTE-M re-registration; request=%u", ctx->request_id);
        return;
    }
    LOG_INF("Preparing LTE-M only; request=%u timeout=%u ms", ctx->request_id, ctx->timeout_ms);
    /* GNSS stop alone leaves CFUN=31; offline is required before XSYSTEMMODE. */
    ctx->error = lte_lc_offline();
    if (ctx->error == 0)
    {
        ctx->error =
            lte_lc_system_mode_set(LTE_LC_SYSTEM_MODE_LTEM, LTE_LC_SYSTEM_MODE_PREFER_AUTO);
    }
    (void)log_at("AT+CGMR");
    if (ctx->error != 0)
    {
        LOG_ERR("Cannot configure LTE-M: %d; check modem firmware, RF and SIM support", ctx->error);
        return;
    }
    /* UICC may be off after standalone GNSS. Identification is diagnostic and
     * does not replace SIM readiness or registration checks performed by modem.
     */
    int err = lte_lc_func_mode_set(LTE_LC_FUNC_MODE_ACTIVATE_UICC);

    if (err != 0)
    {
        LOG_WRN("UICC activation before attach failed: %d; identification may be unavailable", err);
    }
    else
    {
        /* Allow UICC startup before reading the ICCID. */
        k_sleep(K_MSEC(CONFIG_APP_SIM_READY_DELAY_MS));
    }
    iccid_needs_retry = log_at("AT%XICCID") != 0;
#ifdef CONFIG_APP_NETWORK_SET_GNSS_LOCATION
    ctx->error = set_gnss_location(&ctx->command.pvt);
    if (ctx->error != 0)
    {
        LOG_ERR("AT%%LOCATION=2 failed: %d; attach not started", ctx->error);
        return;
    }
#endif
    k_msgq_purge(&network_event_queue);
    atomic_clear(&event_overflows);
    atomic_set(&accepting_events, 1);
    ctx->error = lte_lc_connect_async(NULL);
    if (ctx->error != 0)
    {
        LOG_ERR("LTE-M asynchronous connection request failed: %d", ctx->error);
        return;
    }
    LOG_INF("Attach requested; waiting for CEREG HOME(1) or ROAMING(5), not just AT OK");
    notify(ctx, NETWORK_CONNECTING, 0);
}

enum smf_state_result
network_attaching_run(void* object)
{
    struct network_context* ctx = object;

    if (ctx->input == NETWORK_INPUT_COMMAND)
    {
        reject_command(ctx, -EBUSY);
    }
    else if (ctx->error != 0)
    {
        finish(ctx, NETWORK_ERROR, ctx->error);
    }
    else if (ctx->input == NETWORK_INPUT_TIMEOUT)
    {
        finish(ctx, NETWORK_TIMEOUT, -ETIMEDOUT);
    }
    else if (ctx->input == NETWORK_INPUT_REGISTRATION)
    {
        if (is_registered(ctx->registration))
        {
            if (ctx->event_received_at_ms > ctx->deadline_ms)
            {
                finish(ctx, NETWORK_TIMEOUT, -ETIMEDOUT);
            }
            else
            {
                enum lte_lc_lte_mode mode;
                int err = lte_lc_lte_mode_get(&mode);

                if (err == 0)
                {
                    ctx->lte_mode = mode;
                }
                else
                {
                    LOG_WRN("LTE mode query failed: %d", err);
                }
                if (ctx->lte_mode != LTE_LC_LTE_MODE_NONE && ctx->lte_mode != LTE_LC_LTE_MODE_LTEM)
                {
                    LOG_ERR("Unexpected access technology %d; this experiment requires LTE-M",
                            ctx->lte_mode);
                    finish(ctx, NETWORK_ERROR, -EPROTONOSUPPORT);
                }
                else
                {
                    ctx->registered_at_ms = ctx->event_received_at_ms;
                    smf_set_state(SMF_CTX(ctx), &states[NETWORK_STATE_CONNECTED]);
                }
            }
        }
        else if (ctx->registration == LTE_LC_NW_REG_REGISTRATION_DENIED)
        {
            finish(ctx, NETWORK_ERROR, -EACCES);
        }
        else if (ctx->registration == LTE_LC_NW_REG_UICC_FAIL)
        {
            finish(ctx, NETWORK_ERROR, -EIO);
        }
    }
    return SMF_EVENT_HANDLED;
}

void
network_attaching_exit(void* object)
{
    ARG_UNUSED(object);
}

void
network_connected_entry(void* object)
{
    struct network_context* ctx = object;
    LOG_INF("Registered %s; request=%u time=%" PRId64 " ms AcT=%d (LTE-M=7)",
            ctx->registration == LTE_LC_NW_REG_REGISTERED_HOME ? "HOME" : "ROAMING",
            ctx->request_id,
            ctx->registered_at_ms - ctx->started_at_ms,
            ctx->lte_mode);
    if (iccid_needs_retry)
    {
        iccid_needs_retry = log_at("AT%XICCID") != 0;
    }
    (void)log_at("AT+CEREG?");
    (void)log_at("AT+COPS?");
    (void)log_at("AT+CGDCONT?");
    (void)log_at("AT+CGPADDR");
    (void)log_at("AT%XMONITOR");
    LOG_INF("Registration does not by itself prove IP reachability; no packets sent in this POC");
    notify(ctx, NETWORK_CONNECTED, 0);
}

enum smf_state_result
network_connected_run(void* object)
{
    struct network_context* ctx = object;

    if (ctx->input == NETWORK_INPUT_COMMAND)
    {
        reject_command(ctx, -EBUSY);
    }
    else if (ctx->input == NETWORK_INPUT_REGISTRATION && !is_registered(ctx->registration))
    {
        LOG_WRN("LTE registration lost: CEREG=%d", ctx->registration);
        if (ctx->registration == LTE_LC_NW_REG_REGISTRATION_DENIED ||
            ctx->registration == LTE_LC_NW_REG_UICC_FAIL)
        {
            finish(ctx,
                   NETWORK_ERROR,
                   ctx->registration == LTE_LC_NW_REG_UICC_FAIL ? -EIO : -EACCES);
            return SMF_EVENT_HANDLED;
        }
        notify(ctx, NETWORK_DISCONNECTED, 0);
        ctx->reconnecting = true;
        smf_set_state(SMF_CTX(ctx), &states[NETWORK_STATE_ATTACHING]);
    }
    return SMF_EVENT_HANDLED;
}

void
network_connected_exit(void* object)
{
    ARG_UNUSED(object);
}

void
network_reporting_entry(void* object)
{
    struct network_context* ctx = object;

    atomic_clear(&accepting_events);
    int err = lte_lc_offline();

    if (err != 0)
    {
        LOG_ERR("Failed to put modem offline after unsuccessful attach: %d", err);
    }
    LOG_ERR("Network request=%u ended: event=%d error=%d CEREG=%d",
            ctx->request_id,
            ctx->result_type,
            ctx->error,
            ctx->registration);
    notify(ctx, ctx->result_type, ctx->error);
}

enum smf_state_result
network_reporting_run(void* object)
{
    struct network_context* ctx = object;

    if (!ctx->notification_pending)
    {
        smf_set_state(SMF_CTX(ctx), &states[NETWORK_STATE_IDLE]);
    }
    return SMF_EVENT_HANDLED;
}

void
network_reporting_exit(void* object)
{
    ARG_UNUSED(object);
}

static void
process_event(const struct network_lte_event* event)
{
    if (!(is_state(NETWORK_STATE_ATTACHING) || is_state(NETWORK_STATE_CONNECTED)))
    {
        return;
    }
    context.input = NETWORK_INPUT_NONE;
    context.event_received_at_ms = event->received_at_ms;
    switch (event->type)
    {
    case LTE_LC_EVT_NW_REG_STATUS:
        context.registration = event->registration;
        context.input = NETWORK_INPUT_REGISTRATION;
        LOG_INF("CEREG status=%d (0=not registered,1=home,2=searching,3=denied,5=roaming)",
                context.registration);
        break;
    case LTE_LC_EVT_LTE_MODE_UPDATE:
        context.lte_mode = event->mode;
        LOG_INF("Radio access technology=%d (LTE-M=7, NB-IoT=9, NTN NB-IoT=14)", event->mode);
        break;
    case LTE_LC_EVT_CELL_UPDATE:
        context.cell = event->cell;
        LOG_INF("Serving cell id=0x%08x TAC=0x%08x", event->cell.id, event->cell.tac);
        break;
    case LTE_LC_EVT_RRC_UPDATE:
        LOG_INF("RRC=%s; RRC IDLE does not mean loss of network registration",
                event->rrc == LTE_LC_RRC_MODE_CONNECTED ? "CONNECTED" : "IDLE");
        break;
    default:
        break;
    }
    (void)smf_run_state(SMF_CTX(&context));
}

static void
network_thread_fn(void* arg1, void* arg2, void* arg3)
{
    ARG_UNUSED(arg1);
    ARG_UNUSED(arg2);
    ARG_UNUSED(arg3);
    smf_set_initial(SMF_CTX(&context), &states[NETWORK_STATE_IDLE]);

    while (true)
    {
        /* Keep a result until the main subscriber can accept it. Do not
         * overwrite it with a later registration transition while retrying.
         */
        if (context.notification_pending)
        {
            int err = zbus_chan_pub(&NETWORK_CHAN, &context.notification, PUB_TIMEOUT);

            if (err != 0)
            {
                LOG_WRN("Network event publication deferred: %d", err);
                (void)k_sem_take(&network_wakeup, K_MSEC(100));
                continue;
            }
            context.notification_pending = false;
        }
        if (is_state(NETWORK_STATE_REPORTING))
        {
            context.input = NETWORK_INPUT_NONE;
            (void)smf_run_state(SMF_CTX(&context));
            continue;
        }
        atomic_val_t dropped = atomic_set(&command_overflows, 0);

        if (dropped != 0)
        {
            LOG_ERR("Network command queue overflow: %ld rejected", (long)dropped);
        }
        dropped = atomic_set(&event_overflows, 0);
        if (dropped != 0 && atomic_get(&accepting_events))
        {
            LOG_WRN("LTE event queue overflow (%ld); resynchronizing CEREG", (long)dropped);
            enum lte_lc_nw_reg_status status;

            k_msgq_purge(&network_event_queue);
            int err = lte_lc_nw_reg_status_get(&status);
            if (err != 0)
            {
                finish(&context, NETWORK_ERROR, err);
            }
            else
            {
                struct network_lte_event recovered = {
                    .type = LTE_LC_EVT_NW_REG_STATUS,
                    .received_at_ms = k_uptime_get(),
                    .registration = status,
                };

                process_event(&recovered);
            }
            continue;
        }
        struct network_lte_event event;

        if (k_msgq_get(&network_event_queue, &event, K_NO_WAIT) == 0)
        {
            process_event(&event);
            continue;
        }
        if (is_state(NETWORK_STATE_ATTACHING) && context.error != 0)
        {
            context.input = NETWORK_INPUT_NONE;
            (void)smf_run_state(SMF_CTX(&context));
            continue;
        }
        if (is_state(NETWORK_STATE_ATTACHING) && k_uptime_get() >= context.deadline_ms)
        {
            context.input = NETWORK_INPUT_TIMEOUT;
            (void)smf_run_state(SMF_CTX(&context));
            continue;
        }
        if (k_msgq_get(&network_command_queue, &context.command, K_NO_WAIT) == 0)
        {
            context.input = NETWORK_INPUT_COMMAND;
            (void)smf_run_state(SMF_CTX(&context));
            continue;
        }
        k_timeout_t wait = K_FOREVER;

        if (is_state(NETWORK_STATE_ATTACHING))
        {
            wait = K_MSEC(MAX(0, context.deadline_ms - k_uptime_get()));
        }
        (void)k_sem_take(&network_wakeup, wait);
    }
}

int
network_lib_init(void)
{
    if (!atomic_cas(&initialized, 0, 1))
    {
        return -EALREADY;
    }
    lte_lc_register_handler(lte_event_handler);
    k_tid_t thread = k_thread_create(&network_thread,
                                     network_stack,
                                     K_THREAD_STACK_SIZEOF(network_stack),
                                     network_thread_fn,
                                     NULL,
                                     NULL,
                                     NULL,
                                     CONFIG_APP_NETWORK_THREAD_PRIORITY,
                                     0,
                                     K_NO_WAIT);

    (void)k_thread_name_set(thread, "network");
    return 0;
}
