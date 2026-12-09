/* SPDX-License-Identifier: Apache-2.0 */
#include "main.h"
#include "led/led_lib.h"
#include <errno.h>
#include <string.h>
#include <zephyr/ztest.h>

static struct app_context context;
static struct location_cmd_msg location_command;
static struct ntn_cmd_msg ntn_command;
static struct led_msg led;
static int location_commands;
static int ntn_commands;

static void capture_location(const struct zbus_channel *channel)
{
	location_command = *(const struct location_cmd_msg *)zbus_chan_const_msg(channel);
	location_commands++;
}
static void capture_ntn(const struct zbus_channel *channel)
{
	ntn_command = *(const struct ntn_cmd_msg *)zbus_chan_const_msg(channel);
	ntn_commands++;
}
static void capture_led(const struct zbus_channel *channel)
{
	led = *(const struct led_msg *)zbus_chan_const_msg(channel);
}
ZBUS_LISTENER_DEFINE(location_listener, capture_location);
ZBUS_LISTENER_DEFINE(ntn_listener, capture_ntn);
ZBUS_LISTENER_DEFINE(led_listener, capture_led);
ZBUS_CHAN_DEFINE(LOCATION_CMD_CHAN, struct location_cmd_msg, NULL, NULL,
		 ZBUS_OBSERVERS(location_listener), ZBUS_MSG_INIT(0));
ZBUS_CHAN_DEFINE(NTN_CMD_CHAN, struct ntn_cmd_msg, NULL, NULL,
		 ZBUS_OBSERVERS(ntn_listener), ZBUS_MSG_INIT(0));
ZBUS_CHAN_DEFINE(LED_CHAN, struct led_msg, NULL, NULL,
		 ZBUS_OBSERVERS(led_listener), ZBUS_MSG_INIT(0));
ZBUS_CHAN_DEFINE(BUTTON_CHAN, struct button_msg, NULL, NULL,
		 ZBUS_OBSERVERS_EMPTY, ZBUS_MSG_INIT(0));
ZBUS_CHAN_DEFINE(LOCATION_CHAN, struct location_msg, NULL, NULL,
		 ZBUS_OBSERVERS_EMPTY, ZBUS_MSG_INIT(0));
ZBUS_CHAN_DEFINE(NTN_CHAN, struct ntn_msg, NULL, NULL,
		 ZBUS_OBSERVERS_EMPTY, ZBUS_MSG_INIT(0));
int led_lib_init(void) { return 0; }
int button_lib_init(void) { return 0; }
int location_lib_init(void) { return 0; }
int ntn_lib_init(void) { return 0; }

static void before(void *fixture)
{
	ARG_UNUSED(fixture);
	location_commands = ntn_commands = 0;
	memset(&led, 0, sizeof(led));
	app_sm_init(&context);
}

static void button(uint8_t number)
{
	const struct button_msg msg = { .type = BUTTON_EVENT_PRESSED, .button_number = number };
	zassert_ok(app_sm_dispatch(&context, &BUTTON_CHAN, &msg));
}

static void fix(void)
{
	const struct location_msg msg = {
		.type = LOCATION_FIX_ACQUIRED, .request_id = context.request_id, .ttff_ms = 93084,
		.pvt = { .flags = NRF_MODEM_GNSS_PVT_FLAG_FIX_VALID, .latitude = -3.021937,
			.longitude = -59.971803, .altitude = 72.1f, .accuracy = 5.9f },
	};
	zassert_ok(app_sm_dispatch(&context, &LOCATION_CHAN, &msg));
}

static void search(void)
{
	button(1);
	fix();
	context.fix_led_until_ms = k_uptime_get();
	zassert_ok(app_sm_tick(&context));
	zassert_equal(context.state, APP_NTN_SEARCHING);
}

static void ntn_event(enum ntn_event_type type, int act)
{
	const struct ntn_msg msg = {
		.type = type, .request_id = context.request_id, .act = act,
		.registration = 5, .attempt = 1, .attach_ms = 5000, .error = -EIO,
	};
	zassert_ok(app_sm_dispatch(&context, &NTN_CHAN, &msg));
}

ZTEST(controller, test_button_starts_gnss_once)
{
	zassert_equal(context.state, APP_IDLE);
	zassert_equal(location_commands, 0);
	button(2);
	zassert_equal(location_commands, 0);
	button(1);
	zassert_equal(context.state, APP_GNSS_SEARCHING);
	zassert_equal(led.led_mask, LED_MASK_LED1);
	zassert_equal(led.type, LED_CMD_BLINK);
	zassert_equal(location_command.type, LOCATION_CMD_COLD_START);
	button(1);
	zassert_equal(location_commands, 1);
}

ZTEST(controller, test_fix_is_forwarded_automatically_after_indication)
{
	button(1);
	fix();
	zassert_equal(context.state, APP_LOCATION_KNOWN);
	zassert_equal(led.duration_ms, CONFIG_APP_FIX_LED_DURATION_MS);
	zassert_equal(ntn_commands, 0);
	zassert_ok(app_sm_tick(&context));
	zassert_equal(ntn_commands, 0);
	context.fix_led_until_ms = k_uptime_get();
	zassert_ok(app_sm_tick(&context));
	zassert_equal(ntn_commands, 1);
	zassert_equal(context.state, APP_NTN_SEARCHING);
	zassert_mem_equal(&ntn_command.pvt, &context.fix.pvt, sizeof(ntn_command.pvt));
	zassert_equal(led.type, LED_CMD_BLINK);
	zassert_equal(led.led_mask, LED_MASK_ALL);
	zassert_equal(LED_MASK_ALL, 15);
}

ZTEST(controller, test_retry_keeps_blinking_and_registration_holds_all_leds)
{
	search();
	ntn_event(NTN_RETRY_WAIT, 0);
	zassert_equal(context.state, APP_NTN_SEARCHING);
	zassert_equal(led.type, LED_CMD_BLINK);
	ntn_event(NTN_CONNECTED, 14);
	zassert_equal(context.state, APP_CONNECTED);
	zassert_equal(led.type, LED_CMD_SOLID);
	zassert_equal(led.led_mask, 15);
	zassert_equal(led.duration_ms, 0);
	ntn_event(NTN_STATUS, 14);
	zassert_equal(context.state, APP_CONNECTED);
	button(1);
	zassert_equal(location_commands, 1);
	ntn_event(NTN_SEARCHING, 0);
	zassert_equal(context.state, APP_NTN_SEARCHING);
	zassert_equal(led.type, LED_CMD_BLINK);
	zassert_equal(ntn_commands, 1);
}

ZTEST(controller, test_gnss_timeout_allows_button_retry_and_discards_old_fix)
{
	button(1);
	const struct location_msg timeout = {
		.type = LOCATION_SEARCH_TIMEOUT, .request_id = context.request_id,
	};
	zassert_ok(app_sm_dispatch(&context, &LOCATION_CHAN, &timeout));
	zassert_equal(context.state, APP_FAILED);
	zassert_equal(ntn_commands, 0);
	button(1);
	zassert_equal(context.request_id, 2);
	zassert_equal(context.state, APP_GNSS_SEARCHING);
	zassert_ok(app_sm_dispatch(&context, &LOCATION_CHAN, &timeout));
	zassert_equal(context.state, APP_GNSS_SEARCHING);
	zassert_equal(location_commands, 2);
}

ZTEST(controller, test_network_error_allows_new_fix_and_request)
{
	search();
	ntn_event(NTN_ERROR, 0);
	zassert_equal(context.state, APP_FAILED);
	zassert_equal(led.type, LED_CMD_OFF);
	button(1);
	zassert_equal(context.state, APP_GNSS_SEARCHING);
	zassert_equal(context.request_id, 2);
	zassert_equal(context.fix.ttff_ms, 0);
}

ZTEST(controller, test_terrestrial_success_and_stale_ntn_events_are_not_accepted)
{
	search();
	const struct ntn_msg old = { .type = NTN_CONNECTED, .request_id = 99, .act = 14 };
	zassert_ok(app_sm_dispatch(&context, &NTN_CHAN, &old));
	zassert_equal(context.state, APP_NTN_SEARCHING);
	ntn_event(NTN_CONNECTED, 7);
	zassert_equal(context.state, APP_FAILED);
	zassert_equal(context.error, -EPROTONOSUPPORT);
}

ZTEST_SUITE(controller, NULL, NULL, before, NULL, NULL);
