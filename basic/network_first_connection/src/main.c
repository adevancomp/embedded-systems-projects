/* SPDX-License-Identifier: Apache-2.0 */

#include "main.h"
#include "common/app_common.h"
#include "led/led_lib.h"

#include <errno.h>
#include <string.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(network_first_connection, LOG_LEVEL_INF);

#define APP_CHANNEL_TYPES(_entry) \
	_entry(BUTTON_CHAN, struct button_msg) \
	_entry(LOCATION_CHAN, struct location_msg) \
	_entry(NETWORK_CHAN, struct network_msg)

BUILD_ASSERT(CONFIG_ZBUS_MSG_SUBSCRIBER_NET_BUF_STATIC_DATA_SIZE >=
	     MAX_MSG_SIZE_FROM_LIST(APP_CHANNEL_TYPES), "Zbus message pool is too small");

ZBUS_MSG_SUBSCRIBER_DEFINE(app_subscriber);
ZBUS_CHAN_ADD_OBS(BUTTON_CHAN, app_subscriber, 0);
ZBUS_CHAN_ADD_OBS(LOCATION_CHAN, app_subscriber, 0);
ZBUS_CHAN_ADD_OBS(NETWORK_CHAN, app_subscriber, 0);

const struct smf_state app_states[APP_STATE_COUNT] = {
	[APP_STATE_IDLE] = SMF_CREATE_STATE(app_idle_entry, app_idle_run,
					  app_state_exit, NULL, NULL),
	[APP_STATE_GNSS_SEARCHING] = SMF_CREATE_STATE(app_gnss_entry, app_gnss_run,
						    app_state_exit, NULL, NULL),
	[APP_STATE_LOCATION_KNOWN] = SMF_CREATE_STATE(app_known_entry, app_known_run,
						    app_state_exit, NULL, NULL),
	[APP_STATE_NETWORK_CONNECTING] = SMF_CREATE_STATE(app_connecting_entry,
				app_connecting_run, app_state_exit, NULL, NULL),
	[APP_STATE_CONNECTED] = SMF_CREATE_STATE(app_connected_entry, app_connected_run,
					       app_state_exit, NULL, NULL),
	[APP_STATE_FAILED] = SMF_CREATE_STATE(app_failed_entry, app_failed_run,
					    app_state_exit, NULL, NULL),
};

static void set_led(enum led_cmd_type type, uint32_t duration_ms, uint32_t interval_ms,
		    uint8_t led_mask)
{
	const struct led_msg command = {
		.type = type,
		.duration_ms = duration_ms,
		.blink_interval_ms = interval_ms,
		.led_mask = led_mask,
	};
	int err = zbus_chan_pub(&LED_CHAN, &command, PUB_TIMEOUT);

	if (err != 0) {
		LOG_WRN("LED command failed: %d", err);
	}
}

static void fail(struct app_context *ctx, int error)
{
	ctx->error = error;
	smf_set_state(SMF_CTX(ctx), &app_states[APP_STATE_FAILED]);
}

static int start_gnss(struct app_context *ctx)
{
	const struct location_cmd_msg command = {
		.type = LOCATION_CMD_COLD_START,
		.request_id = ctx->request_id,
		.timeout_ms = CONFIG_APP_GNSS_TIMEOUT_SECONDS * 1000U,
	};
	int err = zbus_chan_pub(&LOCATION_CMD_CHAN, &command, PUB_TIMEOUT);

	if (err == 0) {
		smf_set_state(SMF_CTX(ctx), &app_states[APP_STATE_GNSS_SEARCHING]);
	}
	return err;
}

void app_idle_entry(void *object)
{
	struct app_context *ctx = object;

	ctx->state = APP_STATE_IDLE;
	set_led(LED_CMD_OFF, 0, 0, LED_MASK_ALL);
	LOG_INF("IDLE: press button 1 to start GNSS -> LTE-M");
}

enum smf_state_result app_idle_run(void *object)
{
	struct app_context *ctx = object;

	if (ctx->event != APP_EVENT_BUTTON ||
	    ctx->message.button.type != BUTTON_EVENT_PRESSED ||
	    ctx->message.button.button_number != 1) {
		return SMF_EVENT_HANDLED;
	}
	int err = start_gnss(ctx);

	if (err != 0) {
		fail(ctx, err);
	}
	return SMF_EVENT_HANDLED;
}

void app_gnss_entry(void *object)
{
	struct app_context *ctx = object;

	ctx->state = APP_STATE_GNSS_SEARCHING;
	set_led(LED_CMD_BLINK, 0, CONFIG_APP_LED_BLINK_INTERVAL_MS, LED_MASK_LED1);
	LOG_INF("GNSS_SEARCHING: cold start #%u, timeout=%d s", ctx->request_id,
		CONFIG_APP_GNSS_TIMEOUT_SECONDS);
}

enum smf_state_result app_gnss_run(void *object)
{
	struct app_context *ctx = object;
	const struct location_msg *message = &ctx->message.location;

	if (ctx->event != APP_EVENT_LOCATION || message->request_id != ctx->request_id) {
		return SMF_EVENT_HANDLED;
	}
	switch (message->type) {
	case LOCATION_SEARCH_STARTED:
		LOG_INF("GNSS accepted request #%u", message->request_id);
		break;
	case LOCATION_FIX_ACQUIRED:
		if (!(message->pvt.flags & NRF_MODEM_GNSS_PVT_FLAG_FIX_VALID)) {
			fail(ctx, -EBADMSG);
			break;
		}
		ctx->fix = *message;
		ctx->has_fix = true;
		smf_set_state(SMF_CTX(ctx), &app_states[APP_STATE_LOCATION_KNOWN]);
		break;
	case LOCATION_SEARCH_TIMEOUT:
		LOG_ERR("GNSS acquisition timed out; LTE-M attach will not start");
		fail(ctx, -ETIMEDOUT);
		break;
	case LOCATION_ERROR:
		LOG_ERR("GNSS failed: %d", message->error);
		fail(ctx, message->error);
		break;
	}
	return SMF_EVENT_HANDLED;
}

void app_known_entry(void *object)
{
	struct app_context *ctx = object;
	const struct nrf_modem_gnss_pvt_data_frame *fix = &ctx->fix.pvt;
	const struct nrf_modem_gnss_datetime *utc = &fix->datetime;

	ctx->state = APP_STATE_LOCATION_KNOWN;
	set_led(LED_CMD_SOLID, CONFIG_APP_FIX_LED_DURATION_MS, 0, LED_MASK_LED1);
	ctx->fix_led_until_ms = k_uptime_get() + CONFIG_APP_FIX_LED_DURATION_MS;
	LOG_INF("LOCATION_KNOWN: lat=%.6f lon=%.6f alt=%.1f m accuracy=%.1f m; "
		"TTFF=%lld ms (%lld.%03lld s)", fix->latitude, fix->longitude,
		(double)fix->altitude, (double)fix->accuracy, (long long)ctx->fix.ttff_ms,
		(long long)(ctx->fix.ttff_ms / 1000), (long long)(ctx->fix.ttff_ms % 1000));
	LOG_INF("GNSS UTC %04u-%02u-%02u %02u:%02u:%02u.%03u; GNSS stopped",
		utc->year, utc->month, utc->day, utc->hour, utc->minute, utc->seconds, utc->ms);
}

enum smf_state_result app_known_run(void *object)
{
	struct app_context *ctx = object;

	if (ctx->event != APP_EVENT_ADVANCE || k_uptime_get() < ctx->fix_led_until_ms) {
		return SMF_EVENT_HANDLED;
	}
	const struct network_cmd_msg command = {
		.type = NETWORK_CMD_CONNECT,
		.request_id = ctx->request_id,
		.timeout_ms = CONFIG_APP_NETWORK_TIMEOUT_SECONDS * 1000U,
		.pvt = ctx->fix.pvt,
	};
	int err = zbus_chan_pub(&NETWORK_CMD_CHAN, &command, PUB_TIMEOUT);

	if (err != 0) {
		fail(ctx, err);
	} else {
		smf_set_state(SMF_CTX(ctx), &app_states[APP_STATE_NETWORK_CONNECTING]);
	}
	return SMF_EVENT_HANDLED;
}

void app_connecting_entry(void *object)
{
	struct app_context *ctx = object;

	ctx->state = APP_STATE_NETWORK_CONNECTING;
	set_led(LED_CMD_BLINK, 0, CONFIG_APP_NETWORK_LED_BLINK_INTERVAL_MS, LED_MASK_ALL);
	LOG_INF("NETWORK_CONNECTING: waiting for LTE-M home/roaming registration #%u",
		ctx->request_id);
}

static bool current_network_event(const struct app_context *ctx)
{
	return ctx->event == APP_EVENT_NETWORK &&
	       ctx->message.network.request_id == ctx->request_id;
}

static void process_network_event(struct app_context *ctx)
{
	if (!current_network_event(ctx)) {
		return;
	}
	const struct network_msg *message = &ctx->message.network;

	ctx->network = *message;
	switch (message->type) {
	case NETWORK_CONNECTING:
		LOG_INF("Network module accepted request #%u", message->request_id);
		break;
	case NETWORK_CONNECTED:
		if (ctx->state != APP_STATE_CONNECTED) {
			smf_set_state(SMF_CTX(ctx), &app_states[APP_STATE_CONNECTED]);
		}
		break;
	case NETWORK_DISCONNECTED:
		if (ctx->state == APP_STATE_CONNECTED) {
			LOG_WRN("LTE-M registration lost; modem continues its network search");
			smf_set_state(SMF_CTX(ctx), &app_states[APP_STATE_NETWORK_CONNECTING]);
		}
		break;
	case NETWORK_ERROR:
	case NETWORK_TIMEOUT:
		fail(ctx, message->error);
		break;
	}
}

enum smf_state_result app_connecting_run(void *object)
{
	process_network_event(object);
	return SMF_EVENT_HANDLED;
}

void app_connected_entry(void *object)
{
	struct app_context *ctx = object;

	ctx->state = APP_STATE_CONNECTED;
	set_led(LED_CMD_SOLID, CONFIG_APP_CONNECTED_LED_DURATION_MS, 0, LED_MASK_ALL);
	LOG_INF("CONNECTED: registration=%d LTE mode=%d elapsed since request=%lld ms; "
		"network diagnostics are printed by network_lib",
		ctx->network.registration, ctx->network.lte_mode,
		(long long)ctx->network.elapsed_ms);
}

enum smf_state_result app_connected_run(void *object)
{
	process_network_event(object);
	return SMF_EVENT_HANDLED;
}

void app_failed_entry(void *object)
{
	struct app_context *ctx = object;

	ctx->state = APP_STATE_FAILED;
	set_led(LED_CMD_OFF, 0, 0, LED_MASK_ALL);
	LOG_ERR("FAILED: error=%d; press button 1 to retry GNSS", ctx->error);
}

enum smf_state_result app_failed_run(void *object)
{
	struct app_context *ctx = object;

	if (ctx->event != APP_EVENT_BUTTON ||
	    ctx->message.button.type != BUTTON_EVENT_PRESSED ||
	    ctx->message.button.button_number != 1) {
		return SMF_EVENT_HANDLED;
	}

	/* A new request id makes late events from the failed attempt harmless. */
	ctx->request_id++;
	ctx->error = 0;
	ctx->has_fix = false;
	memset(&ctx->fix, 0, sizeof(ctx->fix));
	if (start_gnss(ctx) != 0) {
		fail(ctx, -EIO);
	}
	return SMF_EVENT_HANDLED;
}

void app_state_exit(void *object)
{
	ARG_UNUSED(object);
}

void app_sm_init(struct app_context *ctx)
{
	memset(ctx, 0, sizeof(*ctx));
	ctx->request_id = 1;
	smf_set_initial(SMF_CTX(ctx), &app_states[APP_STATE_IDLE]);
}

int app_sm_tick(struct app_context *ctx)
{
	ctx->event = APP_EVENT_ADVANCE;
	return smf_run_state(SMF_CTX(ctx));
}

k_timeout_t app_sm_next_timeout(const struct app_context *ctx)
{
	if (ctx->state != APP_STATE_LOCATION_KNOWN) {
		return K_FOREVER;
	}
	return K_MSEC(MAX(ctx->fix_led_until_ms - k_uptime_get(), 0));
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
	} else if (channel == &NETWORK_CHAN) {
		ctx->event = APP_EVENT_NETWORK;
		memcpy(&ctx->message.network, message, sizeof(ctx->message.network));
	} else {
		return -EINVAL;
	}
	return smf_run_state(SMF_CTX(ctx));
}

int main(void)
{
	struct app_context context;
	uint8_t message[MAX_MSG_SIZE_FROM_LIST(APP_CHANNEL_TYPES)];
	const struct zbus_channel *channel;
	int err;

	LOG_INF("First connection PoC: button 1 -> GNSS -> LTE-M / Zbus / SMF");
	err = led_lib_init();
	if (err != 0) {
		LOG_ERR("LED initialization failed: %d", err);
		return err;
	}
	/* Location owns the single modem-library initialization, initially GNSS-only. */
	err = location_lib_init();
	if (err != 0) {
		LOG_ERR("Location initialization failed: %d", err);
		return err;
	}
	err = network_lib_init();
	if (err != 0) {
		LOG_ERR("Network module initialization failed: %d", err);
		return err;
	}
	app_sm_init(&context);
	/* Enter IDLE once; button 1 starts the GNSS acquisition. */
	err = app_sm_tick(&context);
	if (err != 0) {
		LOG_ERR("Initial application state failed: %d", err);
		return err;
	}
	err = button_lib_init();
	if (err != 0) {
		LOG_ERR("Button initialization failed: %d", err);
		return err;
	}

	while (true) {
		err = zbus_sub_wait_msg(&app_subscriber, &channel, message,
					app_sm_next_timeout(&context));
		if (err == -ENOMSG || err == -EAGAIN) {
			/* Advance from the fix indication to LTE-M when its duration ends. */
			err = app_sm_tick(&context);
		} else if (err == 0) {
			err = app_sm_dispatch(&context, channel, message);
		} else {
			LOG_ERR("Zbus wait failed: %d", err);
			k_sleep(K_MSEC(50));
			continue;
		}
		if (err != 0) {
			LOG_ERR("Application state machine terminated: %d", err);
			return err;
		}
	}
	return 0;
}
