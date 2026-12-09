/* SPDX-License-Identifier: Apache-2.0 */

#include "led_lib.h"

#include <errno.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/gpio/gpio_emul.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#define POLL_INTERVAL_MS 2
#define COMMAND_TIMEOUT_MS 100

static const struct gpio_dt_spec test_leds[] = {
	GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios),
	GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios),
	GPIO_DT_SPEC_GET(DT_ALIAS(led2), gpios),
	GPIO_DT_SPEC_GET(DT_ALIAS(led3), gpios),
};

/* Read actual driver outputs, covering both active-low and active-high LEDs. */
static uint8_t output_mask(void)
{
	uint8_t mask = 0;
	int raw[ARRAY_SIZE(test_leds)];
	unsigned int key = irq_lock();

	/* Prevent a workqueue toggle between the two observations. */
	for (size_t i = 0; i < ARRAY_SIZE(test_leds); ++i) {
		raw[i] = gpio_emul_output_get(test_leds[i].port, test_leds[i].pin);
	}
	irq_unlock(key);

	for (size_t i = 0; i < ARRAY_SIZE(test_leds); ++i) {
		zassert_true(raw[i] >= 0, "Cannot read LED%u output: %d",
			     (unsigned int)i + 1U, raw[i]);
		bool on = (test_leds[i].dt_flags & GPIO_ACTIVE_LOW) != 0 ? raw[i] == 0
								      : raw[i] != 0;
		if (on) {
			mask |= BIT(i);
		}
	}
	return mask;
}

static void publish(enum led_cmd_type type, uint8_t mask, uint32_t duration_ms,
		    uint32_t interval_ms)
{
	const struct led_msg command = {
		.type = type,
		.led_mask = mask,
		.duration_ms = duration_ms,
		.blink_interval_ms = interval_ms,
	};

	zassert_ok(zbus_chan_pub(&LED_CHAN, &command, K_MSEC(COMMAND_TIMEOUT_MS)),
		   "Publishing the LED command failed");
}

static void await_output(uint8_t expected, uint32_t timeout_ms)
{
	int64_t deadline = k_uptime_get() + timeout_ms;

	do {
		if (output_mask() == expected) {
			return;
		}
		k_sleep(K_MSEC(POLL_INTERVAL_MS));
	} while (k_uptime_get() < deadline);

	zassert_equal(output_mask(), expected, "Output did not become mask 0x%x within %u ms",
		      expected, timeout_ms);
}

static void assert_output_stays(uint8_t expected, uint32_t duration_ms)
{
	int64_t deadline = k_uptime_get() + duration_ms;

	do {
		zassert_equal(output_mask(), expected, "Unexpected LED output mask");
		k_sleep(K_MSEC(POLL_INTERVAL_MS));
	} while (k_uptime_get() < deadline);
}

static void *suite_setup(void)
{
	for (size_t i = 0; i < ARRAY_SIZE(test_leds); ++i) {
		zassert_true(gpio_is_ready_dt(&test_leds[i]), "Emulated GPIO is unavailable");
	}
	zassert_ok(led_lib_init(), "LED initialization failed");
	return NULL;
}

static void reset_outputs(void *fixture)
{
	ARG_UNUSED(fixture);
	publish(LED_CMD_OFF, LED_MASK_ALL, 0, 0);
	await_output(0, COMMAND_TIMEOUT_MS);
}

ZTEST(led_behavior, test_default_and_explicit_led1_leave_led2_off)
{
	publish(LED_CMD_SOLID, 0, 120, 0);
	await_output(LED_MASK_LED1, COMMAND_TIMEOUT_MS);
	assert_output_stays(LED_MASK_LED1, 70);
	await_output(0, 120 + COMMAND_TIMEOUT_MS);

	publish(LED_CMD_BLINK, LED_MASK_LED1, 0, 20);
	await_output(LED_MASK_LED1, COMMAND_TIMEOUT_MS);
	await_output(0, COMMAND_TIMEOUT_MS);
	await_output(LED_MASK_LED1, COMMAND_TIMEOUT_MS);
}

ZTEST(led_behavior, test_all_four_blink_together_then_solid_obeys_duration)
{
	publish(LED_CMD_BLINK, LED_MASK_ALL, 0, 20);
	await_output(LED_MASK_ALL, COMMAND_TIMEOUT_MS);
	/* Leave enough wall time for the native system workqueue to run. */
	int64_t deadline = k_uptime_get() + 200;
	unsigned int toggles = 0;
	uint8_t previous = LED_MASK_ALL;

	do {
		uint8_t mask = output_mask();

		zassert_true(mask == 0 || mask == LED_MASK_ALL, "LEDs blinked out of phase");
		if (mask != previous) {
			++toggles;
			previous = mask;
		}
		k_sleep(K_MSEC(POLL_INTERVAL_MS));
	} while (k_uptime_get() < deadline);
	zassert_true(toggles >= 3, "All four LEDs did not blink repeatedly");

	int64_t sent_at = k_uptime_get();

	publish(LED_CMD_SOLID, LED_MASK_ALL, 140, 0);
	await_output(LED_MASK_ALL, COMMAND_TIMEOUT_MS);
	assert_output_stays(LED_MASK_ALL, 90);
	await_output(0, 140 + COMMAND_TIMEOUT_MS);
	zassert_true(k_uptime_get() - sent_at >= 140, "SOLID ended too early");
}

ZTEST(led_behavior, test_changing_mask_clears_previous_led_and_cancels_old_timer)
{
	/* Old toggle and expiry callbacks must not affect the replacement SOLID. */
	publish(LED_CMD_BLINK, LED_MASK_ALL, 60, 20);
	await_output(LED_MASK_ALL, COMMAND_TIMEOUT_MS);
	await_output(0, COMMAND_TIMEOUT_MS);

	publish(LED_CMD_SOLID, LED_MASK_LED1, 180, 0);
	await_output(LED_MASK_LED1, COMMAND_TIMEOUT_MS);
	assert_output_stays(LED_MASK_LED1, 120);
	await_output(0, 180 + COMMAND_TIMEOUT_MS);

	publish(LED_CMD_SOLID, LED_MASK_LED2, 0, 0);
	await_output(LED_MASK_LED2, COMMAND_TIMEOUT_MS);
	publish(LED_CMD_SOLID, LED_MASK_LED1, 0, 0);
	await_output(LED_MASK_LED1, COMMAND_TIMEOUT_MS);
	assert_output_stays(LED_MASK_LED1, 40);
}

ZTEST(led_behavior, test_off_all_cancels_blink_without_resurrection)
{
	publish(LED_CMD_BLINK, LED_MASK_ALL, 0, 20);
	await_output(LED_MASK_ALL, COMMAND_TIMEOUT_MS);
	await_output(0, COMMAND_TIMEOUT_MS);
	await_output(LED_MASK_ALL, COMMAND_TIMEOUT_MS);

	publish(LED_CMD_OFF, LED_MASK_ALL, 0, 0);
	await_output(0, COMMAND_TIMEOUT_MS);
	assert_output_stays(0, 100);
}

ZTEST(led_behavior, test_unknown_led_mask_is_rejected)
{
	const struct led_msg command = {
		.type = LED_CMD_SOLID,
		.led_mask = LED_MASK_ALL | BIT(4),
	};

	zassert_equal(zbus_chan_pub(&LED_CHAN, &command, K_MSEC(COMMAND_TIMEOUT_MS)),
		      -ENOMSG, "An unsupported LED mask must be rejected");
	assert_output_stays(0, 40);
}

ZTEST_SUITE(led_behavior, NULL, suite_setup, reset_outputs, reset_outputs, NULL);
