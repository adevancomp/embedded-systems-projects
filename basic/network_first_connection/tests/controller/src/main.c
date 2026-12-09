/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <string.h>
#include <zephyr/ztest.h>
#include "main.h"
#include "led/led_lib.h"

static struct app_context context;
static struct location_cmd_msg location_command;
static struct network_cmd_msg network_command;
static struct led_msg led_command;
static unsigned int location_commands;
static unsigned int network_commands;

static void capture_location(const struct zbus_channel *channel)
{
	memcpy(&location_command, zbus_chan_const_msg(channel), sizeof(location_command));
	location_commands++;
}

static void capture_network(const struct zbus_channel *channel)
{
	memcpy(&network_command, zbus_chan_const_msg(channel), sizeof(network_command));
	network_commands++;
}

static void capture_led(const struct zbus_channel *channel)
{
	memcpy(&led_command, zbus_chan_const_msg(channel), sizeof(led_command));
}

ZBUS_LISTENER_DEFINE(location_capture, capture_location);
ZBUS_LISTENER_DEFINE(network_capture, capture_network);
ZBUS_LISTENER_DEFINE(led_capture, capture_led);
ZBUS_CHAN_DEFINE(LOCATION_CMD_CHAN, struct location_cmd_msg, NULL, NULL,
		 ZBUS_OBSERVERS(location_capture), ZBUS_MSG_INIT(0));
ZBUS_CHAN_DEFINE(NETWORK_CMD_CHAN, struct network_cmd_msg, NULL, NULL,
		 ZBUS_OBSERVERS(network_capture), ZBUS_MSG_INIT(0));
ZBUS_CHAN_DEFINE(LED_CHAN, struct led_msg, NULL, NULL,
		 ZBUS_OBSERVERS(led_capture), ZBUS_MSG_INIT(0));
ZBUS_CHAN_DEFINE(LOCATION_CHAN, struct location_msg, NULL, NULL,
		 ZBUS_OBSERVERS_EMPTY, ZBUS_MSG_INIT(0));
ZBUS_CHAN_DEFINE(NETWORK_CHAN, struct network_msg, NULL, NULL,
		 ZBUS_OBSERVERS_EMPTY, ZBUS_MSG_INIT(0));
ZBUS_CHAN_DEFINE(BUTTON_CHAN, struct button_msg, NULL, NULL,
		 ZBUS_OBSERVERS_EMPTY, ZBUS_MSG_INIT(0));

int button_lib_init(void) { return 0; }
int led_lib_init(void) { return 0; }
int location_lib_init(void) { return 0; }
int network_lib_init(void) { return 0; }

static void before_each(void *fixture)
{
	ARG_UNUSED(fixture);
	location_commands = 0;
	network_commands = 0;
	memset(&location_command, 0, sizeof(location_command));
	memset(&network_command, 0, sizeof(network_command));
	memset(&led_command, 0, sizeof(led_command));
	app_sm_init(&context);
}

static void press_button(uint8_t number)
{
	const struct button_msg message = {
		.type = BUTTON_EVENT_PRESSED,
		.button_number = number,
		.timestamp_ms = k_uptime_get(),
	};

	zassert_ok(app_sm_dispatch(&context, &BUTTON_CHAN, &message));
}

static struct location_msg valid_fix(void)
{
	return (struct location_msg) {
		.type = LOCATION_FIX_ACQUIRED,
		.request_id = context.request_id,
		.ttff_ms = 162805,
		.pvt = {
			.flags = NRF_MODEM_GNSS_PVT_FLAG_FIX_VALID,
			.latitude = -3.021944,
			.longitude = -59.971805,
			.altitude = 57.2f,
			.accuracy = 6.6f,
		},
	};
}

static void reach_connecting(void)
{
	press_button(1);
	const struct location_msg fix = valid_fix();

	zassert_ok(app_sm_dispatch(&context, &LOCATION_CHAN, &fix));
	zassert_equal(context.state, APP_STATE_LOCATION_KNOWN);
	context.fix_led_until_ms = k_uptime_get();
	zassert_ok(app_sm_tick(&context));
	zassert_equal(context.state, APP_STATE_NETWORK_CONNECTING);
}

static struct network_msg registered(void)
{
	return (struct network_msg) {
		.type = NETWORK_CONNECTED,
		.request_id = context.request_id,
		.registration = LTE_LC_NW_REG_REGISTERED_HOME,
		.lte_mode = LTE_LC_LTE_MODE_LTEM,
		.elapsed_ms = 1234,
	};
}

ZTEST(controller, test_boot_waits_for_button_one)
{
	zassert_equal(context.state, APP_STATE_IDLE);
	zassert_equal(location_commands, 0);
	zassert_ok(app_sm_tick(&context));
	press_button(2);
	zassert_equal(context.state, APP_STATE_IDLE);
	zassert_equal(location_commands, 0);
	zassert_equal(network_commands, 0);
	zassert_true(K_TIMEOUT_EQ(app_sm_next_timeout(&context), K_FOREVER));
}

ZTEST(controller, test_button_starts_one_gnss_search_and_busy_presses_are_ignored)
{
	press_button(1);
	zassert_equal(context.state, APP_STATE_GNSS_SEARCHING);
	zassert_equal(location_commands, 1);
	zassert_equal(location_command.type, LOCATION_CMD_COLD_START);
	zassert_equal(network_commands, 0);
	zassert_equal(led_command.type, LED_CMD_BLINK);
	zassert_equal(led_command.led_mask, LED_MASK_LED1);
	const uint32_t request_id = context.request_id;

	press_button(1);
	zassert_ok(app_sm_tick(&context));
	zassert_equal(context.request_id, request_id);
	zassert_equal(location_commands, 1);
	zassert_equal(network_commands, 0);
}

ZTEST(controller, test_fix_is_retained_and_forwarded_once_before_attach)
{
	press_button(1);
	struct location_msg fix = valid_fix();
	const struct location_msg original = fix;

	zassert_ok(app_sm_dispatch(&context, &LOCATION_CHAN, &fix));
	memset(&fix, 0, sizeof(fix));
	zassert_equal(context.state, APP_STATE_LOCATION_KNOWN);
	zassert_true(context.has_fix);
	zassert_mem_equal(&context.fix, &original, sizeof(original));
	zassert_equal(network_commands, 0);
	zassert_equal(led_command.type, LED_CMD_SOLID);
	zassert_equal(led_command.led_mask, LED_MASK_LED1);
	zassert_equal(led_command.duration_ms, 5000);
	zassert_equal(CONFIG_APP_FIX_LED_DURATION_MS, 5000);
	zassert_true(context.fix_led_until_ms > k_uptime_get());
	zassert_false(K_TIMEOUT_EQ(app_sm_next_timeout(&context), K_FOREVER));
	press_button(1);
	zassert_ok(app_sm_tick(&context));
	zassert_equal(context.state, APP_STATE_LOCATION_KNOWN);
	zassert_equal(network_commands, 0);
	context.fix_led_until_ms = k_uptime_get();
	zassert_true(K_TIMEOUT_EQ(app_sm_next_timeout(&context), K_NO_WAIT));
	zassert_ok(app_sm_tick(&context));
	zassert_equal(context.state, APP_STATE_NETWORK_CONNECTING);
	zassert_equal(led_command.type, LED_CMD_BLINK);
	zassert_equal(led_command.led_mask, LED_MASK_ALL);
	zassert_equal(network_command.request_id, original.request_id);
	zassert_mem_equal(&network_command.pvt, &original.pvt, sizeof(original.pvt));
	press_button(1);
	zassert_ok(app_sm_tick(&context));
	zassert_ok(app_sm_tick(&context));
	zassert_equal(location_commands, 1);
	zassert_equal(network_commands, 1);
}

ZTEST(controller, test_gnss_failure_blocks_attach)
{
	press_button(1);
	const struct location_msg timeout = {
		.type = LOCATION_SEARCH_TIMEOUT,
		.request_id = context.request_id,
		.error = -ETIMEDOUT,
	};

	zassert_ok(app_sm_dispatch(&context, &LOCATION_CHAN, &timeout));
	zassert_equal(context.state, APP_STATE_FAILED);
	zassert_false(context.has_fix);
	zassert_equal(context.error, -ETIMEDOUT);
	zassert_ok(app_sm_tick(&context));
	zassert_equal(network_commands, 0);
	zassert_equal(led_command.type, LED_CMD_OFF);
	press_button(1);
	zassert_equal(context.state, APP_STATE_GNSS_SEARCHING);
	zassert_equal(context.request_id, 2);
	zassert_equal(location_commands, 2);
	zassert_equal(location_command.request_id, 2);
}

ZTEST(controller, test_invalid_pvt_and_stale_fix_cannot_start_attach)
{
	press_button(1);
	struct location_msg fix = valid_fix();

	fix.request_id++;
	zassert_ok(app_sm_dispatch(&context, &LOCATION_CHAN, &fix));
	zassert_equal(context.state, APP_STATE_GNSS_SEARCHING);
	fix.request_id = context.request_id;
	fix.pvt.flags = 0;
	zassert_ok(app_sm_dispatch(&context, &LOCATION_CHAN, &fix));
	zassert_equal(context.state, APP_STATE_FAILED);
	zassert_equal(network_commands, 0);
}

ZTEST(controller, test_registration_event_finishes_attach_and_stale_event_is_ignored)
{
	reach_connecting();
	struct network_msg event = registered();

	event.request_id++;
	zassert_ok(app_sm_dispatch(&context, &NETWORK_CHAN, &event));
	zassert_equal(context.state, APP_STATE_NETWORK_CONNECTING);
	event.request_id = context.request_id;
	zassert_ok(app_sm_dispatch(&context, &NETWORK_CHAN, &event));
	zassert_equal(context.state, APP_STATE_CONNECTED);
	zassert_equal(context.network.elapsed_ms, 1234);
	zassert_equal(led_command.type, LED_CMD_SOLID);
	zassert_equal(led_command.led_mask, LED_MASK_ALL);
	zassert_equal(led_command.duration_ms, CONFIG_APP_CONNECTED_LED_DURATION_MS);
}

ZTEST(controller, test_registration_recovery_reuses_fix_and_existing_modem_search)
{
	reach_connecting();
	struct network_msg event = registered();

	zassert_ok(app_sm_dispatch(&context, &NETWORK_CHAN, &event));
	event.type = NETWORK_DISCONNECTED;
	event.registration = LTE_LC_NW_REG_SEARCHING;
	zassert_ok(app_sm_dispatch(&context, &NETWORK_CHAN, &event));
	zassert_equal(context.state, APP_STATE_NETWORK_CONNECTING);
	zassert_true(context.has_fix);
	zassert_equal(led_command.type, LED_CMD_BLINK);
	zassert_equal(led_command.led_mask, LED_MASK_ALL);
	event = registered();
	event.registration = LTE_LC_NW_REG_REGISTERED_ROAMING;
	zassert_ok(app_sm_dispatch(&context, &NETWORK_CHAN, &event));
	zassert_equal(context.state, APP_STATE_CONNECTED);
	zassert_equal(location_commands, 1);
	zassert_equal(network_commands, 1);
}

ZTEST(controller, test_network_timeout_allows_manual_retry)
{
	reach_connecting();
	const struct network_msg timeout = {
		.type = NETWORK_TIMEOUT,
		.request_id = context.request_id,
		.error = -ETIMEDOUT,
	};

	zassert_ok(app_sm_dispatch(&context, &NETWORK_CHAN, &timeout));
	zassert_equal(context.state, APP_STATE_FAILED);
	zassert_ok(app_sm_tick(&context));
	zassert_equal(location_commands, 1);
	zassert_equal(network_commands, 1);
	press_button(1);
	zassert_equal(context.state, APP_STATE_GNSS_SEARCHING);
	zassert_equal(context.request_id, 2);
	zassert_equal(location_commands, 2);
}

ZTEST(controller, test_button_does_not_restart_connected_but_retries_failed)
{
	reach_connecting();
	struct network_msg event = registered();

	zassert_ok(app_sm_dispatch(&context, &NETWORK_CHAN, &event));
	press_button(1);
	zassert_equal(context.state, APP_STATE_CONNECTED);
	zassert_equal(location_commands, 1);
	zassert_equal(network_commands, 1);
	event.type = NETWORK_ERROR;
	event.error = -EIO;
	zassert_ok(app_sm_dispatch(&context, &NETWORK_CHAN, &event));
	zassert_equal(context.state, APP_STATE_FAILED);
	press_button(1);
	zassert_equal(context.state, APP_STATE_GNSS_SEARCHING);
	zassert_equal(context.request_id, 2);
	zassert_equal(location_commands, 2);
	zassert_equal(network_commands, 1);
}

ZTEST_SUITE(controller, NULL, NULL, before_each, NULL, NULL);
