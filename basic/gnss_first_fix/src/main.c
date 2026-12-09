/* SPDX-License-Identifier: Apache-2.0 */

#include "main.h"

#include "common/app_common.h"
#include "led/led_lib.h"

#include <errno.h>
#include <string.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(gnss_first_fix, LOG_LEVEL_INF);

#define APP_CHANNEL_TYPES(_entry)                                                                  \
    _entry(BUTTON_CHAN, struct button_msg) _entry(LOCATION_CHAN, struct location_msg)

BUILD_ASSERT(CONFIG_ZBUS_MSG_SUBSCRIBER_NET_BUF_STATIC_DATA_SIZE >=
                 MAX_MSG_SIZE_FROM_LIST(APP_CHANNEL_TYPES),
             "Zbus message pool is too small");

ZBUS_MSG_SUBSCRIBER_DEFINE(app_subscriber);
ZBUS_CHAN_ADD_OBS(BUTTON_CHAN, app_subscriber, 0);
ZBUS_CHAN_ADD_OBS(LOCATION_CHAN, app_subscriber, 0);

const struct smf_state app_states[APP_STATE_COUNT] = {
    [APP_STATE_IDLE] = SMF_CREATE_STATE(app_idle_entry, app_idle_run, app_idle_exit, NULL, NULL),
    [APP_STATE_SEARCHING] =
        SMF_CREATE_STATE(app_searching_entry, app_searching_run, app_searching_exit, NULL, NULL),
    [APP_STATE_LOCATION_KNOWN] =
        SMF_CREATE_STATE(app_known_entry, app_known_run, app_known_exit, NULL, NULL),
};

static int
set_led(enum led_cmd_type type, uint32_t duration_ms)
{
    const struct led_msg message = {
        .type = type,
        .duration_ms = duration_ms,
        .blink_interval_ms = CONFIG_APP_LED_BLINK_INTERVAL_MS,
    };
    int err = zbus_chan_pub(&LED_CHAN, &message, PUB_TIMEOUT);

    if (err != 0)
    {
        LOG_ERR("LED command publication failed: %d", err);
    }
    return err;
}

static bool
is_fix_button(const struct app_context* ctx)
{
    return ctx->event == APP_EVENT_BUTTON && ctx->message.button.type == BUTTON_EVENT_PRESSED &&
           ctx->message.button.button_number == 1;
}

static void
request_cold_start(struct app_context* ctx)
{
    uint32_t request_id = ctx->active_request_id + 1U;

    /* Zero identifies the initial/unassigned request. */
    if (request_id == 0U)
    {
        request_id = 1U;
    }
    const struct location_cmd_msg command = {
        .type = LOCATION_CMD_COLD_START,
        .request_id = request_id,
        .timeout_ms = CONFIG_APP_GNSS_TIMEOUT_SECONDS * 1000U,
    };

    if (set_led(LED_CMD_BLINK, 0) != 0)
    {
        return;
    }
    int err = zbus_chan_pub(&LOCATION_CMD_CHAN, &command, PUB_TIMEOUT);

    if (err != 0)
    {
        LOG_ERR("Cold-start request publication failed: %d", err);
        (void)set_led(LED_CMD_OFF, 0);
        return;
    }
    ctx->active_request_id = request_id;
    if (ctx->has_fix)
    {
        LOG_INF("Discarding stored fix #%u; starting a new cold start", ctx->last_fix.request_id);
    }
    ctx->has_fix = false;
    memset(&ctx->last_fix, 0, sizeof(ctx->last_fix));
    ctx->fix_received_ms = 0;
    ctx->next_report_ms = 0;
    smf_set_state(SMF_CTX(ctx), &app_states[APP_STATE_SEARCHING]);
}

static void
report_fix(struct app_context* ctx)
{
    const struct nrf_modem_gnss_pvt_data_frame* fix = &ctx->last_fix.pvt;
    const struct nrf_modem_gnss_datetime* utc = &fix->datetime;
    int64_t age_ms = k_uptime_get() - ctx->fix_received_ms;

    LOG_INF("Known fix #%u: lat=%.6f lon=%.6f alt=%.1f m accuracy=%.1f m; "
            "TTFF=%lld ms (%lld.%03lld s)",
            ctx->last_fix.request_id,
            fix->latitude,
            fix->longitude,
            (double)fix->altitude,
            (double)fix->accuracy,
            (long long)ctx->last_fix.ttff_ms,
            (long long)(ctx->last_fix.ttff_ms / 1000),
            (long long)(ctx->last_fix.ttff_ms % 1000));
    LOG_INF("GNSS UTC %04u-%02u-%02u %02u:%02u:%02u.%03u; cached age=%lld ms",
            utc->year,
            utc->month,
            utc->day,
            utc->hour,
            utc->minute,
            utc->seconds,
            utc->ms,
            (long long)age_ms);
    ctx->next_report_ms = k_uptime_get() + CONFIG_APP_FIX_REPORT_INTERVAL_SECONDS * 1000LL;
}

void
app_idle_entry(void* obj)
{
    struct app_context* ctx = obj;

    ctx->state = APP_STATE_IDLE;
    ctx->has_fix = false;
    ctx->next_report_ms = 0;
    (void)set_led(LED_CMD_OFF, 0);
    LOG_INF("IDLE: press button 1 for a GNSS cold start");
}

enum smf_state_result
app_idle_run(void* obj)
{
    struct app_context* ctx = obj;

    if (is_fix_button(ctx))
    {
        request_cold_start(ctx);
    }
    return SMF_EVENT_HANDLED;
}

void
app_idle_exit(void* obj)
{
    ARG_UNUSED(obj);
}

void
app_searching_entry(void* obj)
{
    struct app_context* ctx = obj;

    ctx->state = APP_STATE_SEARCHING;
    LOG_INF("SEARCHING: request #%u, timeout=%d s",
            ctx->active_request_id,
            CONFIG_APP_GNSS_TIMEOUT_SECONDS);
}

enum smf_state_result
app_searching_run(void* obj)
{
    struct app_context* ctx = obj;
    const struct location_msg* message = &ctx->message.location;

    if (is_fix_button(ctx))
    {
        LOG_INF("Search already running; button ignored");
        return SMF_EVENT_HANDLED;
    }
    if (ctx->event != APP_EVENT_LOCATION || message->request_id != ctx->active_request_id)
    {
        return SMF_EVENT_HANDLED;
    }
    switch (message->type)
    {
    case LOCATION_SEARCH_STARTED:
        LOG_INF("GNSS accepted cold-start request #%u", message->request_id);
        break;
    case LOCATION_FIX_ACQUIRED:
        if ((message->pvt.flags & NRF_MODEM_GNSS_PVT_FLAG_FIX_VALID) == 0U)
        {
            LOG_ERR("Rejected invalid PVT for request #%u", message->request_id);
            smf_set_state(SMF_CTX(ctx), &app_states[APP_STATE_IDLE]);
            break;
        }
        ctx->last_fix = *message;
        ctx->has_fix = true;
        ctx->fix_received_ms = k_uptime_get();
        smf_set_state(SMF_CTX(ctx), &app_states[APP_STATE_LOCATION_KNOWN]);
        break;
    case LOCATION_SEARCH_TIMEOUT:
        LOG_WRN("GNSS timeout for request #%u (configured limit=%d s)",
                message->request_id,
                CONFIG_APP_GNSS_TIMEOUT_SECONDS);
        smf_set_state(SMF_CTX(ctx), &app_states[APP_STATE_IDLE]);
        break;
    case LOCATION_ERROR:
        LOG_ERR("GNSS request #%u failed: %d", message->request_id, message->error);
        smf_set_state(SMF_CTX(ctx), &app_states[APP_STATE_IDLE]);
        break;
    }
    return SMF_EVENT_HANDLED;
}

void
app_searching_exit(void* obj)
{
    ARG_UNUSED(obj);
}

void
app_known_entry(void* obj)
{
    struct app_context* ctx = obj;

    ctx->state = APP_STATE_LOCATION_KNOWN;
    (void)set_led(LED_CMD_SOLID, CONFIG_APP_FIX_LED_DURATION_MS);
    LOG_INF("LOCATION_KNOWN: GNSS stopped; reporting the stored fix every %d s",
            CONFIG_APP_FIX_REPORT_INTERVAL_SECONDS);
    report_fix(ctx);
}

enum smf_state_result
app_known_run(void* obj)
{
    struct app_context* ctx = obj;

    if (is_fix_button(ctx))
    {
        request_cold_start(ctx);
    }
    else if (k_uptime_get() >= ctx->next_report_ms)
    {
        report_fix(ctx);
    }
    return SMF_EVENT_HANDLED;
}

void
app_known_exit(void* obj)
{
    ARG_UNUSED(obj);
}

void
app_sm_init(struct app_context* ctx)
{
    memset(ctx, 0, sizeof(*ctx));
    smf_set_initial(SMF_CTX(ctx), &app_states[APP_STATE_IDLE]);
}

int
app_sm_dispatch(struct app_context* ctx, const struct zbus_channel* chan, const void* message)
{
    if (message == NULL)
    {
        return -EINVAL;
    }
    if (chan == &BUTTON_CHAN)
    {
        ctx->event = APP_EVENT_BUTTON;
        memcpy(&ctx->message.button, message, sizeof(ctx->message.button));
    }
    else if (chan == &LOCATION_CHAN)
    {
        ctx->event = APP_EVENT_LOCATION;
        memcpy(&ctx->message.location, message, sizeof(ctx->message.location));
    }
    else
    {
        return -EINVAL;
    }
    return smf_run_state(SMF_CTX(ctx));
}

int
app_sm_tick(struct app_context* ctx)
{
    ctx->event = APP_EVENT_TICK;
    return smf_run_state(SMF_CTX(ctx));
}

k_timeout_t
app_sm_next_timeout(const struct app_context* ctx)
{
    if (ctx->state != APP_STATE_LOCATION_KNOWN)
    {
        return K_FOREVER;
    }
    int64_t remaining_ms = MAX(ctx->next_report_ms - k_uptime_get(), 0);

    return K_MSEC(remaining_ms);
}

int
main(void)
{
    struct app_context context;
    uint8_t message[MAX_MSG_SIZE_FROM_LIST(APP_CHANNEL_TYPES)];
    const struct zbus_channel* chan;
    int err;

    LOG_INF("GNSS first-fix PoC: button 1 / LED 1 / Zbus / SMF");
    err = led_lib_init();
    if (err != 0)
    {
        LOG_ERR("LED initialization failed: %d", err);
        return err;
    }
    err = location_lib_init();
    if (err != 0)
    {
        LOG_ERR("Location initialization failed: %d", err);
        return err;
    }
    app_sm_init(&context);
    err = button_lib_init();
    if (err != 0)
    {
        LOG_ERR("Button initialization failed: %d", err);
        return err;
    }

    while (true)
    {
        err = zbus_sub_wait_msg(&app_subscriber, &chan, message, app_sm_next_timeout(&context));
        if (err == -ENOMSG || err == -EAGAIN)
        {
            err = app_sm_tick(&context);
        }
        else if (err == 0)
        {
            err = app_sm_dispatch(&context, chan, message);
        }
        else
        {
            LOG_ERR("Zbus wait failed: %d", err);
            k_sleep(K_MSEC(50));
            continue;
        }
        if (err != 0)
        {
            LOG_ERR("Application state machine terminated: %d", err);
            return err;
        }
    }
    return 0;
}
