/* SPDX-License-Identifier: Apache-2.0 */

#include "led_lib.h"

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/gpio/gpio_emul.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#define POLL_INTERVAL_MS 2
#define COMMAND_TIMEOUT_MS 100

static const struct gpio_dt_spec test_led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

/* Observe the real driver's output, including the DK's active-low polarity. */
static bool led_is_on(void)
{
	int raw = gpio_emul_output_get(test_led.port, test_led.pin);

	zassert_true(raw >= 0, "Cannot read emulated output: %d", raw);
	return (test_led.dt_flags & GPIO_ACTIVE_LOW) != 0 ? raw == 0 : raw != 0;
}

static void publish(enum led_cmd_type type, uint32_t duration_ms, uint32_t interval_ms)
{
	const struct led_msg command = {
		.type = type,
		.duration_ms = duration_ms,
		.blink_interval_ms = interval_ms,
	};

	zassert_ok(zbus_chan_pub(&LED_CHAN, &command, K_MSEC(COMMAND_TIMEOUT_MS)),
		   "Publishing the LED command failed");
}

static void await_output(bool expected, uint32_t timeout_ms)
{
	int64_t deadline = k_uptime_get() + timeout_ms;

	do {
		if (led_is_on() == expected) {
			return;
		}
		k_sleep(K_MSEC(POLL_INTERVAL_MS));
	} while (k_uptime_get() < deadline);

	zassert_equal(led_is_on(), expected, "LED did not become %s within %u ms",
		      expected ? "ON" : "OFF", timeout_ms);
}

static void assert_output_stays(bool expected, uint32_t duration_ms)
{
	int64_t deadline = k_uptime_get() + duration_ms;

	do {
		zassert_equal(led_is_on(), expected, "LED unexpectedly became %s",
			      expected ? "OFF" : "ON");
		k_sleep(K_MSEC(POLL_INTERVAL_MS));
	} while (k_uptime_get() < deadline);
}

static void *suite_setup(void)
{
	zassert_true(gpio_is_ready_dt(&test_led), "Emulated GPIO is unavailable");
	zassert_ok(led_lib_init(), "LED initialization failed");
	return NULL;
}

static void before_each(void *fixture)
{
	ARG_UNUSED(fixture);
	publish(LED_CMD_OFF, 0, 0);
	await_output(false, COMMAND_TIMEOUT_MS);
}

static void after_each(void *fixture)
{
	ARG_UNUSED(fixture);
	publish(LED_CMD_OFF, 0, 0);
	await_output(false, COMMAND_TIMEOUT_MS);
}

ZTEST(led_behavior, test_solid_obeys_requested_duration)
{
	const uint32_t duration_ms = 120;
	int64_t sent_at = k_uptime_get();

	publish(LED_CMD_SOLID, duration_ms, 0);
	await_output(true, COMMAND_TIMEOUT_MS);
	assert_output_stays(true, 70);
	await_output(false, duration_ms + COMMAND_TIMEOUT_MS);
	zassert_true(k_uptime_get() - sent_at >= duration_ms,
		     "SOLID ended before the requested duration");
}

ZTEST(led_behavior, test_solid_replaces_blink_without_old_timer_expiry)
{
	/* The old pattern has both toggle and expiry callbacks before SOLID should end. */
	publish(LED_CMD_BLINK, 60, 20);
	await_output(true, COMMAND_TIMEOUT_MS);
	await_output(false, COMMAND_TIMEOUT_MS);

	publish(LED_CMD_SOLID, 180, 0);
	await_output(true, COMMAND_TIMEOUT_MS);
	assert_output_stays(true, 120);
	await_output(false, 180 + COMMAND_TIMEOUT_MS);
}

ZTEST(led_behavior, test_off_cancels_blink_without_resurrection)
{
	publish(LED_CMD_BLINK, 0, 20);
	await_output(true, COMMAND_TIMEOUT_MS);
	await_output(false, COMMAND_TIMEOUT_MS);
	await_output(true, COMMAND_TIMEOUT_MS);

	publish(LED_CMD_OFF, 0, 0);
	await_output(false, COMMAND_TIMEOUT_MS);
	/* Span several former half-periods; no delayed toggle may turn it on again. */
	assert_output_stays(false, 100);
}

ZTEST_SUITE(led_behavior, NULL, suite_setup, before_each, after_each, NULL);
