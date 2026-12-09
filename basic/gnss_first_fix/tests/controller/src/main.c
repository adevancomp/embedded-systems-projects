/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/zbus/zbus.h>
#include <zephyr/ztest.h>

#include "main.h"
#include "led/led_lib.h"

static struct app_context context;
static struct led_msg captured_led;
static struct location_cmd_msg captured_location;
static unsigned int led_commands;
static unsigned int location_commands;

static void capture_led(const struct zbus_channel *chan)
{
	memcpy(&captured_led, zbus_chan_const_msg(chan), sizeof(captured_led));
	led_commands++;
}

static void capture_location(const struct zbus_channel *chan)
{
	memcpy(&captured_location, zbus_chan_const_msg(chan), sizeof(captured_location));
	location_commands++;
}

ZBUS_LISTENER_DEFINE(test_led_listener, capture_led);
ZBUS_LISTENER_DEFINE(test_location_listener, capture_location);

ZBUS_CHAN_DEFINE(BUTTON_CHAN, struct button_msg, NULL, NULL,
		 ZBUS_OBSERVERS_EMPTY, ZBUS_MSG_INIT(0));
ZBUS_CHAN_DEFINE(LOCATION_CHAN, struct location_msg, NULL, NULL,
		 ZBUS_OBSERVERS_EMPTY, ZBUS_MSG_INIT(0));
ZBUS_CHAN_DEFINE(LED_CHAN, struct led_msg, NULL, NULL,
		 ZBUS_OBSERVERS(test_led_listener), ZBUS_MSG_INIT(0));
ZBUS_CHAN_DEFINE(LOCATION_CMD_CHAN, struct location_cmd_msg, NULL, NULL,
		 ZBUS_OBSERVERS(test_location_listener), ZBUS_MSG_INIT(0));

/* Resolve the production main entry point's hardware initialization references. */
int button_lib_init(void)
{
	return 0;
}

int led_lib_init(void)
{
	return 0;
}

int location_lib_init(void)
{
	return 0;
}

ZBUS_OBS_DECLARE(app_subscriber);

static void before_each(void *fixture)
{
	const struct zbus_channel *chan;
	union app_message queued;

	ARG_UNUSED(fixture);
	while (zbus_sub_wait_msg(&app_subscriber, &chan, &queued, K_NO_WAIT) == 0) {
		/* Drain snapshots left by the channel integration test. */
	}
	memset(&captured_led, 0, sizeof(captured_led));
	memset(&captured_location, 0, sizeof(captured_location));
	led_commands = 0;
	location_commands = 0;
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

static struct location_msg valid_fix(uint32_t request_id)
{
	return (struct location_msg) {
		.type = LOCATION_FIX_ACQUIRED,
		.request_id = request_id,
		.ttff_ms = 12345,
		.pvt = {
			.flags = NRF_MODEM_GNSS_PVT_FLAG_FIX_VALID,
			.latitude = -3.119027,
			.longitude = -60.021731,
			.altitude = 42.5f,
			.accuracy = 8.5f,
			.datetime = {
				.year = 2026, .month = 12, .day = 8,
				.hour = 14, .minute = 30, .seconds = 15, .ms = 250,
			},
		},
	};
}

static void acquire_fix(void)
{
	press_button(1);
	struct location_msg message = valid_fix(context.active_request_id);

	zassert_ok(app_sm_dispatch(&context, &LOCATION_CHAN, &message));
	zassert_equal(context.state, APP_STATE_LOCATION_KNOWN);
}

ZTEST(controller, test_boot_is_idle_and_led_off)
{
	zassert_equal(context.state, APP_STATE_IDLE);
	zassert_false(context.has_fix);
	zassert_equal(context.active_request_id, 0);
	zassert_equal(context.next_report_ms, 0);
	zassert_equal(led_commands, 1);
	zassert_equal(captured_led.type, LED_CMD_OFF);
	zassert_equal(location_commands, 0);
	zassert_true(K_TIMEOUT_EQ(app_sm_next_timeout(&context), K_FOREVER));
}

ZTEST(controller, test_button_starts_one_cold_start_and_blink)
{
	press_button(1);

	zassert_equal(context.state, APP_STATE_SEARCHING);
	zassert_equal(context.active_request_id, 1);
	zassert_false(context.has_fix);
	zassert_equal(location_commands, 1);
	zassert_equal(captured_location.type, LOCATION_CMD_COLD_START);
	zassert_equal(captured_location.request_id, context.active_request_id);
	zassert_equal(captured_location.timeout_ms,
		      CONFIG_APP_GNSS_TIMEOUT_SECONDS * 1000U);
	zassert_equal(captured_led.type, LED_CMD_BLINK);
	zassert_equal(captured_led.duration_ms, 0);
	zassert_equal(captured_led.blink_interval_ms, CONFIG_APP_LED_BLINK_INTERVAL_MS);
	zassert_true(K_TIMEOUT_EQ(app_sm_next_timeout(&context), K_FOREVER));
}

ZTEST(controller, test_other_button_does_not_start_search)
{
	press_button(2);

	zassert_equal(context.state, APP_STATE_IDLE);
	zassert_equal(location_commands, 0);
}

ZTEST(controller, test_repeated_button_while_searching_is_ignored)
{
	press_button(1);
	const uint32_t first_id = context.active_request_id;
	const unsigned int first_led_commands = led_commands;

	press_button(1);
	press_button(1);

	zassert_equal(context.state, APP_STATE_SEARCHING);
	zassert_equal(context.active_request_id, first_id);
	zassert_equal(location_commands, 1);
	zassert_equal(led_commands, first_led_commands);
}

ZTEST(controller, test_fix_is_stored_by_value_and_signalled_for_five_seconds)
{
	press_button(1);
	struct location_msg message = valid_fix(context.active_request_id);
	const struct location_msg original = message;

	zassert_ok(app_sm_dispatch(&context, &LOCATION_CHAN, &message));
	memset(&message, 0, sizeof(message));

	zassert_equal(context.state, APP_STATE_LOCATION_KNOWN);
	zassert_true(context.has_fix);
	zassert_mem_equal(&context.last_fix, &original, sizeof(original));
	zassert_equal(captured_led.type, LED_CMD_SOLID);
	zassert_equal(captured_led.duration_ms, 5000);
	zassert_true(context.next_report_ms > k_uptime_get());
	zassert_false(K_TIMEOUT_EQ(app_sm_next_timeout(&context), K_FOREVER));
}

ZTEST(controller, test_stale_fix_and_error_do_not_finish_current_request)
{
	press_button(1);
	struct location_msg message = valid_fix(context.active_request_id - 1U);
	const unsigned int first_led_commands = led_commands;

	zassert_ok(app_sm_dispatch(&context, &LOCATION_CHAN, &message));
	message.type = LOCATION_ERROR;
	message.error = -EIO;
	zassert_ok(app_sm_dispatch(&context, &LOCATION_CHAN, &message));

	zassert_equal(context.state, APP_STATE_SEARCHING);
	zassert_false(context.has_fix);
	zassert_equal(led_commands, first_led_commands);
	zassert_equal(location_commands, 1);
}

static void assert_failure_returns_idle(enum location_event_type type)
{
	press_button(1);
	const struct location_msg message = {
		.type = type,
		.request_id = context.active_request_id,
		.error = type == LOCATION_ERROR ? -EIO : 0,
		.ttff_ms = CONFIG_APP_GNSS_TIMEOUT_SECONDS * 1000LL,
	};

	zassert_ok(app_sm_dispatch(&context, &LOCATION_CHAN, &message));
	zassert_equal(context.state, APP_STATE_IDLE);
	zassert_false(context.has_fix);
	zassert_equal(captured_led.type, LED_CMD_OFF);
	zassert_equal(context.next_report_ms, 0);
	zassert_equal(location_commands, 1);
	zassert_true(K_TIMEOUT_EQ(app_sm_next_timeout(&context), K_FOREVER));
}

ZTEST(controller, test_timeout_returns_idle_and_turns_led_off)
{
	assert_failure_returns_idle(LOCATION_SEARCH_TIMEOUT);
}

ZTEST(controller, test_error_returns_idle_and_turns_led_off)
{
	assert_failure_returns_idle(LOCATION_ERROR);
}

ZTEST(controller, test_invalid_pvt_is_rejected)
{
	press_button(1);
	struct location_msg message = valid_fix(context.active_request_id);

	message.pvt.flags = 0;
	zassert_ok(app_sm_dispatch(&context, &LOCATION_CHAN, &message));
	zassert_equal(context.state, APP_STATE_IDLE);
	zassert_false(context.has_fix);
	zassert_equal(captured_led.type, LED_CMD_OFF);
}

ZTEST(controller, test_button_with_known_location_starts_new_request)
{
	acquire_fix();
	const uint32_t previous_id = context.active_request_id;
	const struct location_msg cleared_fix = {0};

	press_button(1);

	zassert_equal(context.state, APP_STATE_SEARCHING);
	zassert_false(context.has_fix);
	zassert_mem_equal(&context.last_fix, &cleared_fix, sizeof(cleared_fix));
	zassert_equal(context.fix_received_ms, 0);
	zassert_equal(context.next_report_ms, 0);
	zassert_equal(context.active_request_id, previous_id + 1U);
	zassert_equal(captured_location.request_id, previous_id + 1U);
	zassert_equal(location_commands, 2);
	zassert_equal(captured_led.type, LED_CMD_BLINK);

	/* A delayed result from the previous search must not restore that fix. */
	struct location_msg message = valid_fix(previous_id);

	zassert_ok(app_sm_dispatch(&context, &LOCATION_CHAN, &message));
	zassert_equal(context.state, APP_STATE_SEARCHING);
	zassert_false(context.has_fix);
	message.request_id = context.active_request_id;
	message.ttff_ms = 23456;
	message.pvt.latitude = -3.12;
	zassert_ok(app_sm_dispatch(&context, &LOCATION_CHAN, &message));
	zassert_equal(context.state, APP_STATE_LOCATION_KNOWN);
	zassert_true(context.has_fix);
	zassert_equal(context.last_fix.ttff_ms, 23456);
	zassert_equal(context.last_fix.pvt.latitude, message.pvt.latitude);
}

ZTEST(controller, test_tick_advances_report_deadline_without_new_gnss_request)
{
	acquire_fix();
	const struct location_msg original = context.last_fix;
	const unsigned int previous_led_commands = led_commands;
	const int64_t interval_ms = CONFIG_APP_FIX_REPORT_INTERVAL_SECONDS * 1000LL;
	const int64_t distant_deadline = k_uptime_get() + interval_ms * 2;

	context.next_report_ms = distant_deadline;
	zassert_ok(app_sm_tick(&context));
	zassert_equal(context.next_report_ms, distant_deadline);

	context.next_report_ms = k_uptime_get() - 1;
	zassert_true(K_TIMEOUT_EQ(app_sm_next_timeout(&context), K_NO_WAIT));
	const int64_t before = k_uptime_get();

	zassert_ok(app_sm_tick(&context));
	zassert_true(context.next_report_ms >= before + interval_ms);
	zassert_true(context.next_report_ms <= k_uptime_get() + interval_ms);
	zassert_mem_equal(&context.last_fix, &original, sizeof(original));
	zassert_equal(context.state, APP_STATE_LOCATION_KNOWN);
	zassert_equal(location_commands, 1);
	zassert_equal(led_commands, previous_led_commands);
}

ZTEST(controller, test_request_id_wrap_skips_unassigned_zero)
{
	context.active_request_id = UINT32_MAX;
	press_button(1);

	zassert_equal(context.active_request_id, 1);
	zassert_equal(captured_location.request_id, 1);
}

ZTEST(controller, test_unrecognized_channel_or_null_message_is_rejected)
{
	const struct button_msg message = {.type = BUTTON_EVENT_PRESSED, .button_number = 1};

	zassert_equal(app_sm_dispatch(&context, &LED_CHAN, &message), -EINVAL);
	zassert_equal(app_sm_dispatch(&context, &BUTTON_CHAN, NULL), -EINVAL);
	zassert_equal(context.state, APP_STATE_IDLE);
	zassert_equal(location_commands, 0);
}

ZTEST(controller, test_zbus_snapshot_reaches_controller_without_aliasing)
{
	struct button_msg message = {
		.type = BUTTON_EVENT_PRESSED,
		.button_number = 1,
		.timestamp_ms = k_uptime_get(),
	};
	union app_message received;
	const struct zbus_channel *chan = NULL;

	zassert_ok(zbus_chan_pub(&BUTTON_CHAN, &message, K_MSEC(100)));
	message.button_number = 2;
	zassert_ok(zbus_sub_wait_msg(&app_subscriber, &chan, &received, K_NO_WAIT));
	zassert_equal_ptr(chan, &BUTTON_CHAN);
	zassert_equal(received.button.button_number, 1);
	zassert_ok(app_sm_dispatch(&context, chan, &received));
	zassert_equal(context.state, APP_STATE_SEARCHING);
	zassert_equal(location_commands, 1);
}

ZTEST_SUITE(controller, NULL, NULL, before_each, NULL, NULL);
