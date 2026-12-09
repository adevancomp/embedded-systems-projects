/* SPDX-License-Identifier: Apache-2.0 */
#include "main.h"
#include "common/app_common.h"
#include "led/led_lib.h"
#include <errno.h>
#include <string.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(network_ntn_first_connection, LOG_LEVEL_INF);

#define APP_CHANNEL_TYPES(_entry) \
	_entry(BUTTON_CHAN, struct button_msg) \
	_entry(LOCATION_CHAN, struct location_msg) \
	_entry(NTN_CHAN, struct ntn_msg)

BUILD_ASSERT(CONFIG_ZBUS_MSG_SUBSCRIBER_NET_BUF_STATIC_DATA_SIZE >=
	     MAX_MSG_SIZE_FROM_LIST(APP_CHANNEL_TYPES), "Zbus buffer is too small");

ZBUS_MSG_SUBSCRIBER_DEFINE(app_subscriber);
ZBUS_CHAN_ADD_OBS(BUTTON_CHAN, app_subscriber, 0);
ZBUS_CHAN_ADD_OBS(LOCATION_CHAN, app_subscriber, 0);
ZBUS_CHAN_ADD_OBS(NTN_CHAN, app_subscriber, 0);

const struct smf_state app_states[APP_STATE_COUNT] = {
	[APP_IDLE] = SMF_CREATE_STATE(app_idle_entry, app_idle_run, NULL, NULL, NULL),
	[APP_GNSS_SEARCHING] = SMF_CREATE_STATE(app_gnss_entry, app_gnss_run, NULL, NULL, NULL),
	[APP_LOCATION_KNOWN] = SMF_CREATE_STATE(app_known_entry, app_known_run, NULL, NULL, NULL),
	[APP_NTN_SEARCHING] = SMF_CREATE_STATE(app_ntn_entry, app_ntn_run, NULL, NULL, NULL),
	[APP_CONNECTED] = SMF_CREATE_STATE(app_connected_entry, app_connected_run, NULL, NULL, NULL),
	[APP_FAILED] = SMF_CREATE_STATE(app_failed_entry, app_failed_run, NULL, NULL, NULL),
};

static void set_led(enum led_cmd_type type, uint8_t mask, uint32_t duration_ms)
{
	const struct led_msg command = {
		.type = type, .led_mask = mask, .duration_ms = duration_ms,
		.blink_interval_ms = CONFIG_APP_LED_BLINK_INTERVAL_MS,
	};
	int err = zbus_chan_pub(&LED_CHAN, &command, PUB_TIMEOUT);

	if (err != 0) {
		LOG_WRN("LED command failed: %d", err);
	}
}

static void fail(struct app_context *ctx, int error)
{
	ctx->error = error;
	smf_set_state(SMF_CTX(ctx), &app_states[APP_FAILED]);
}

static bool start_pressed(const struct app_context *ctx)
{
	return ctx->event == APP_EVENT_BUTTON &&
	       ctx->message.button.type == BUTTON_EVENT_PRESSED &&
	       ctx->message.button.button_number == 1;
}

static void start_gnss(struct app_context *ctx)
{
	ctx->request_id++;
	ctx->error = 0;
	memset(&ctx->fix, 0, sizeof(ctx->fix));
	memset(&ctx->ntn, 0, sizeof(ctx->ntn));
	const struct location_cmd_msg command = {
		.type = LOCATION_CMD_COLD_START, .request_id = ctx->request_id,
		.timeout_ms = CONFIG_APP_GNSS_TIMEOUT_SECONDS * 1000U,
	};
	int err = zbus_chan_pub(&LOCATION_CMD_CHAN, &command, PUB_TIMEOUT);

	if (err != 0) {
		fail(ctx, err);
	} else {
		smf_set_state(SMF_CTX(ctx), &app_states[APP_GNSS_SEARCHING]);
	}
}

void app_idle_entry(void *object)
{
	struct app_context *ctx = object;
	ctx->state = APP_IDLE;
	set_led(LED_CMD_OFF, LED_MASK_ALL, 0);
	LOG_INF("IDLE: press button 1 for GNSS -> GEO NTN; no terrestrial fallback");
}

enum smf_state_result app_idle_run(void *object)
{
	struct app_context *ctx = object;
	if (start_pressed(ctx)) {
		start_gnss(ctx);
	}
	return SMF_EVENT_HANDLED;
}

void app_gnss_entry(void *object)
{
	struct app_context *ctx = object;
	ctx->state = APP_GNSS_SEARCHING;
	set_led(LED_CMD_BLINK, LED_MASK_LED1, 0);
	LOG_INF("GNSS_SEARCHING: cold start #%u", ctx->request_id);
}

enum smf_state_result app_gnss_run(void *object)
{
	struct app_context *ctx = object;
	const struct location_msg *msg = &ctx->message.location;

	if (ctx->event != APP_EVENT_LOCATION || msg->request_id != ctx->request_id) {
		return SMF_EVENT_HANDLED;
	}
	switch (msg->type) {
	case LOCATION_SEARCH_STARTED:
		LOG_INF("GNSS accepted request #%u", ctx->request_id);
		break;
	case LOCATION_FIX_ACQUIRED:
		if (!(msg->pvt.flags & NRF_MODEM_GNSS_PVT_FLAG_FIX_VALID)) {
			fail(ctx, -EBADMSG);
			break;
		}
		ctx->fix = *msg;
		smf_set_state(SMF_CTX(ctx), &app_states[APP_LOCATION_KNOWN]);
		break;
	case LOCATION_SEARCH_TIMEOUT:
		fail(ctx, -ETIMEDOUT);
		break;
	case LOCATION_ERROR:
		fail(ctx, msg->error);
		break;
	}
	return SMF_EVENT_HANDLED;
}

void app_known_entry(void *object)
{
	struct app_context *ctx = object;
	const struct nrf_modem_gnss_pvt_data_frame *pvt = &ctx->fix.pvt;
	ctx->state = APP_LOCATION_KNOWN;
	ctx->fix_led_until_ms = k_uptime_get() + CONFIG_APP_FIX_LED_DURATION_MS;
	set_led(LED_CMD_SOLID, LED_MASK_LED1, CONFIG_APP_FIX_LED_DURATION_MS);
	LOG_INF("LOCATION_KNOWN: lat=%.6f lon=%.6f alt=%.1f m accuracy=%.1f m TTFF=%lld ms",
		pvt->latitude, pvt->longitude, (double)pvt->altitude,
		(double)pvt->accuracy, (long long)ctx->fix.ttff_ms);
	LOG_INF("GNSS UTC %04u-%02u-%02u %02u:%02u:%02u.%03u",
		pvt->datetime.year, pvt->datetime.month, pvt->datetime.day,
		pvt->datetime.hour, pvt->datetime.minute, pvt->datetime.seconds, pvt->datetime.ms);
	LOG_INF("GNSS stopped; position will have infinite NTN validity (stationary setup)");
}

enum smf_state_result app_known_run(void *object)
{
	struct app_context *ctx = object;
	if (ctx->event != APP_EVENT_TIMER || k_uptime_get() < ctx->fix_led_until_ms) {
		return SMF_EVENT_HANDLED;
	}
	const struct ntn_cmd_msg command = {
		.type = NTN_CMD_CONNECT, .request_id = ctx->request_id, .pvt = ctx->fix.pvt,
	};
	int err = zbus_chan_pub(&NTN_CMD_CHAN, &command, PUB_TIMEOUT);
	if (err != 0) {
		fail(ctx, err);
	} else {
		smf_set_state(SMF_CTX(ctx), &app_states[APP_NTN_SEARCHING]);
	}
	return SMF_EVENT_HANDLED;
}

void app_ntn_entry(void *object)
{
	struct app_context *ctx = object;
	ctx->state = APP_NTN_SEARCHING;
	set_led(LED_CMD_BLINK, LED_MASK_ALL, 0);
	LOG_INF("NTN_SEARCHING: all LEDs blinking; automatic retries using the same fix");
}

static void process_ntn(struct app_context *ctx)
{
	if (ctx->event != APP_EVENT_NTN || ctx->message.ntn.request_id != ctx->request_id) {
		return;
	}
	ctx->ntn = ctx->message.ntn;
	switch (ctx->ntn.type) {
	case NTN_SEARCHING:
	case NTN_RETRY_WAIT:
		if (ctx->state != APP_NTN_SEARCHING) {
			smf_set_state(SMF_CTX(ctx), &app_states[APP_NTN_SEARCHING]);
		}
		LOG_INF("NTN attempt=%u event=%d elapsed=%lld ms error=%d",
			ctx->ntn.attempt, ctx->ntn.type,
			(long long)ctx->ntn.elapsed_ms, ctx->ntn.error);
		break;
	case NTN_CONNECTED:
		if (ctx->ntn.act != LTE_LC_LTE_MODE_NTN_NBIOT) {
			fail(ctx, -EPROTONOSUPPORT);
			break;
		}
		smf_set_state(SMF_CTX(ctx), &app_states[APP_CONNECTED]);
		break;
	case NTN_STATUS:
		LOG_INF("NTN status: attempt=%u CEREG=%d AcT=%d RRC=%d attach=%lld ms "
			"connected=%lld ms total=%lld ms",
			ctx->ntn.attempt, ctx->ntn.registration, ctx->ntn.act, ctx->ntn.rrc,
			(long long)ctx->ntn.attach_ms, (long long)ctx->ntn.connected_ms,
			(long long)ctx->ntn.elapsed_ms);
		break;
	case NTN_ERROR:
		fail(ctx, ctx->ntn.error);
		break;
	}
}

enum smf_state_result app_ntn_run(void *object)
{
	process_ntn(object);
	return SMF_EVENT_HANDLED;
}

void app_connected_entry(void *object)
{
	struct app_context *ctx = object;
	ctx->state = APP_CONNECTED;
	set_led(LED_CMD_SOLID, LED_MASK_ALL, 0);
	LOG_INF("CONNECTED: NTN NB-IoT AcT=14 CEREG=%d attempt=%u attach=%lld ms total=%lld ms",
		ctx->ntn.registration, ctx->ntn.attempt, (long long)ctx->ntn.attach_ms,
		(long long)ctx->ntn.elapsed_ms);
}

enum smf_state_result app_connected_run(void *object)
{
	process_ntn(object);
	return SMF_EVENT_HANDLED;
}

void app_failed_entry(void *object)
{
	struct app_context *ctx = object;
	ctx->state = APP_FAILED;
	set_led(LED_CMD_OFF, LED_MASK_ALL, 0);
	LOG_ERR("FAILED: error=%d; correct antenna/SIM/configuration, press button 1 for new GNSS",
		ctx->error);
}

enum smf_state_result app_failed_run(void *object)
{
	struct app_context *ctx = object;
	if (start_pressed(ctx)) {
		start_gnss(ctx);
	}
	return SMF_EVENT_HANDLED;
}

void app_sm_init(struct app_context *ctx)
{
	memset(ctx, 0, sizeof(*ctx));
	smf_set_initial(SMF_CTX(ctx), &app_states[APP_IDLE]);
}

int app_sm_tick(struct app_context *ctx)
{
	ctx->event = APP_EVENT_TIMER;
	return smf_run_state(SMF_CTX(ctx));
}

k_timeout_t app_sm_next_timeout(const struct app_context *ctx)
{
	return ctx->state == APP_LOCATION_KNOWN ?
		K_MSEC(MAX(0, ctx->fix_led_until_ms - k_uptime_get())) : K_FOREVER;
}

int app_sm_dispatch(struct app_context *ctx, const struct zbus_channel *channel,
		    const void *message)
{
	if (message == NULL) {
		return -EINVAL;
	}
	if (channel == &BUTTON_CHAN) {
		ctx->event = APP_EVENT_BUTTON;
		memcpy(&ctx->message.button, message, sizeof(ctx->message.button));
	} else if (channel == &LOCATION_CHAN) {
		ctx->event = APP_EVENT_LOCATION;
		memcpy(&ctx->message.location, message, sizeof(ctx->message.location));
	} else if (channel == &NTN_CHAN) {
		ctx->event = APP_EVENT_NTN;
		memcpy(&ctx->message.ntn, message, sizeof(ctx->message.ntn));
	} else {
		return -EINVAL;
	}
	return smf_run_state(SMF_CTX(ctx));
}

int main(void)
{
	struct app_context ctx;
	uint8_t message[MAX_MSG_SIZE_FROM_LIST(APP_CHANNEL_TYPES)];
	const struct zbus_channel *channel;
	int err;

	LOG_INF("GEO NTN first connection / nRF9151 SMA DK / Zbus / SMF");
	err = led_lib_init();
	if (err != 0) {
		LOG_ERR("LED initialization failed: %d", err);
		return err;
	}
	err = location_lib_init(); /* Single modem-library initialization. */
	if (err != 0) {
		LOG_ERR("GNSS/modem initialization failed: %d", err);
		return err;
	}
	err = ntn_lib_init();
	if (err != 0) {
		LOG_ERR("NTN initialization failed: %d", err);
		return err;
	}
	app_sm_init(&ctx);
	err = button_lib_init();
	if (err != 0) {
		LOG_ERR("Button initialization failed: %d", err);
		return err;
	}
	while (true) {
		err = zbus_sub_wait_msg(&app_subscriber, &channel, message, app_sm_next_timeout(&ctx));
		if (err == -ENOMSG || err == -EAGAIN) {
			err = app_sm_tick(&ctx);
		} else if (err == 0) {
			err = app_sm_dispatch(&ctx, channel, message);
		} else {
			LOG_ERR("Zbus wait failed: %d", err);
			k_sleep(K_MSEC(50));
			continue;
		}
		if (err != 0) {
			return err;
		}
	}
}
