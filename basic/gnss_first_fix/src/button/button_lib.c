/* SPDX-License-Identifier: Apache-2.0 */

#include "button_lib.h"

#include "common/app_common.h"

#include <errno.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(button_lib, LOG_LEVEL_INF);

BUILD_ASSERT(DT_NODE_HAS_STATUS(DT_ALIAS(sw0), okay), "The board must expose sw0");

static const struct gpio_dt_spec button = GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);
static struct gpio_callback callback;
static bool was_pressed;

ZBUS_CHAN_DEFINE(BUTTON_CHAN,
                 struct button_msg,
                 NULL,
                 NULL,
                 ZBUS_OBSERVERS_EMPTY,
                 ZBUS_MSG_INIT(0));

static void debounce_handler(struct k_work* work);
static K_WORK_DELAYABLE_DEFINE(debounce_work, debounce_handler);

static void
debounce_handler(struct k_work* work)
{
    int value;
    int err;

    ARG_UNUSED(work);
    value = gpio_pin_get_dt(&button);
    if (value < 0)
    {
        LOG_ERR("Button 1 read failed: %d", value);
        return;
    }
    if ((value != 0) == was_pressed)
    {
        return;
    }
    was_pressed = value != 0;
    if (!was_pressed)
    {
        return;
    }

    const struct button_msg message = {
        .type = BUTTON_EVENT_PRESSED,
        .button_number = 1,
        .timestamp_ms = k_uptime_get(),
    };

    err = zbus_chan_pub(&BUTTON_CHAN, &message, PUB_TIMEOUT);
    if (err != 0)
    {
        LOG_ERR("Button event publication failed: %d", err);
    }
}

static void
button_irq(const struct device* port, struct gpio_callback* cb, uint32_t pins)
{
    ARG_UNUSED(port);
    ARG_UNUSED(cb);
    ARG_UNUSED(pins);
    /* GPIO reads and Zbus publications happen in thread context, not the ISR. */
    (void)k_work_reschedule(&debounce_work, K_MSEC(CONFIG_APP_BUTTON_DEBOUNCE_MS));
}

int
button_lib_init(void)
{
    int err;
    int value;

    if (!gpio_is_ready_dt(&button))
    {
        return -ENODEV;
    }
    err = gpio_pin_configure_dt(&button, GPIO_INPUT);
    if (err != 0)
    {
        return err;
    }
    value = gpio_pin_get_dt(&button);
    if (value < 0)
    {
        return value;
    }
    was_pressed = value != 0;
    gpio_init_callback(&callback, button_irq, BIT(button.pin));
    err = gpio_add_callback(button.port, &callback);
    if (err != 0)
    {
        return err;
    }
    err = gpio_pin_interrupt_configure_dt(&button, GPIO_INT_EDGE_BOTH);
    if (err != 0)
    {
        (void)gpio_remove_callback(button.port, &callback);
        return err;
    }
    LOG_INF("Button 1 initialized (sw0), debounce=%d ms", CONFIG_APP_BUTTON_DEBOUNCE_MS);
    return 0;
}
