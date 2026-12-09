/* SPDX-License-Identifier: Apache-2.0 */

#include "led_lib.h"

#include <errno.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(led_lib, LOG_LEVEL_INF);

#define DEFAULT_BLINK_INTERVAL_MS 500U

BUILD_ASSERT(DT_NODE_HAS_STATUS(DT_ALIAS(led0), okay), "The board must expose led0");
BUILD_ASSERT(DT_NODE_HAS_STATUS(DT_ALIAS(led1), okay), "The board must expose led1");
BUILD_ASSERT(DT_NODE_HAS_STATUS(DT_ALIAS(led2), okay), "The board must expose led2");
BUILD_ASSERT(DT_NODE_HAS_STATUS(DT_ALIAS(led3), okay), "The board must expose led3");

static const struct gpio_dt_spec leds[] = {
    GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios),
    GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios),
    GPIO_DT_SPEC_GET(DT_ALIAS(led2), gpios),
    GPIO_DT_SPEC_GET(DT_ALIAS(led3), gpios),
};
static struct led_context context;
static struct k_spinlock mailbox_lock;
static struct led_msg pending_command;
static bool pending;
static bool ready;
static bool smf_started;

static void command_work_handler(struct k_work* work);
static void timer_work_handler(struct k_work* work);
static void led_command_listener(const struct zbus_channel* chan);

static K_WORK_DEFINE(command_work, command_work_handler);
static K_WORK_DELAYABLE_DEFINE(timer_work, timer_work_handler);

ZBUS_LISTENER_DEFINE(led_listener, led_command_listener);

static bool
command_validator(const void* msg, size_t size)
{
    const struct led_msg* command = msg;

    return size == sizeof(*command) && command->type >= LED_CMD_OFF &&
           command->type <= LED_CMD_SOLID && (command->led_mask & ~LED_MASK_ALL) == 0U;
}

ZBUS_CHAN_DEFINE(LED_CHAN,
                 struct led_msg,
                 command_validator,
                 NULL,
                 ZBUS_OBSERVERS(led_listener),
                 ZBUS_MSG_INIT(.type = LED_CMD_OFF));

static const struct smf_state states[] = {
    [LED_STATE_OFF] = SMF_CREATE_STATE(led_off_entry, led_off_run, led_state_exit, NULL, NULL),
    [LED_STATE_BLINK] =
        SMF_CREATE_STATE(led_blink_entry, led_blink_run, led_state_exit, NULL, NULL),
    [LED_STATE_SOLID] =
        SMF_CREATE_STATE(led_solid_entry, led_solid_run, led_state_exit, NULL, NULL),
};

static void
write_led(struct led_context* ctx, bool on)
{
    bool written = true;

    /* All outputs share one serialized SMF action and blink deadline. */
    for (size_t i = 0; i < ARRAY_SIZE(leds); ++i)
    {
        if ((ctx->active_led_mask & BIT(i)) == 0U)
        {
            continue;
        }
        int err = gpio_pin_set_dt(&leds[i], on);

        if (err != 0)
        {
            LOG_ERR("LED%u GPIO write failed: %d", (unsigned int)i + 1U, err);
            written = false;
        }
    }
    if (written)
    {
        ctx->on = on;
    }
}

static void
select_leds(struct led_context* ctx)
{
    uint8_t mask = ctx->command.led_mask != 0U ? ctx->command.led_mask : LED_MASK_LED1;

    if (ctx->active_led_mask != mask)
    {
        /* Remove the previous pattern before selecting a different set of LEDs. */
        write_led(ctx, false);
        ctx->active_led_mask = mask;
    }
}

static void
schedule_at(int64_t target_ms)
{
    int64_t delay_ms = MAX(target_ms - k_uptime_get(), 1);

    int err = k_work_reschedule(&timer_work, K_MSEC(delay_ms));

    if (err < 0)
    {
        LOG_ERR("LED timer scheduling failed: %d", err);
    }
}

static uint32_t
blink_interval(const struct led_context* ctx)
{
    return ctx->command.blink_interval_ms != 0U ? ctx->command.blink_interval_ms
                                                : DEFAULT_BLINK_INTERVAL_MS;
}

static bool
apply_command(struct led_context* ctx)
{
    if (!ctx->command_event)
    {
        return false;
    }
    ctx->command_event = false;

    switch (ctx->command.type)
    {
    case LED_CMD_OFF:
        smf_set_state(SMF_CTX(ctx), &states[LED_STATE_OFF]);
        break;
    case LED_CMD_BLINK:
        smf_set_state(SMF_CTX(ctx), &states[LED_STATE_BLINK]);
        break;
    case LED_CMD_SOLID:
        smf_set_state(SMF_CTX(ctx), &states[LED_STATE_SOLID]);
        break;
    }
    return true;
}

void
led_off_entry(void* obj)
{
    struct led_context* ctx = obj;

    select_leds(ctx);
    ctx->state = LED_STATE_OFF;
    ctx->deadline_ms = 0;
    write_led(ctx, false);
}

enum smf_state_result
led_off_run(void* obj)
{
    (void)apply_command(obj);
    return SMF_EVENT_HANDLED;
}

void
led_blink_entry(void* obj)
{
    struct led_context* ctx = obj;
    int64_t now = k_uptime_get();

    select_leds(ctx);
    ctx->state = LED_STATE_BLINK;
    ctx->deadline_ms = ctx->command.duration_ms != 0U ? now + ctx->command.duration_ms : 0;
    ctx->next_toggle_ms = now + blink_interval(ctx);
    write_led(ctx, true);
    schedule_at(ctx->deadline_ms != 0 ? MIN(ctx->deadline_ms, ctx->next_toggle_ms)
                                      : ctx->next_toggle_ms);
}

enum smf_state_result
led_blink_run(void* obj)
{
    struct led_context* ctx = obj;
    int64_t now = k_uptime_get();

    if (apply_command(ctx))
    {
        return SMF_EVENT_HANDLED;
    }
    if (ctx->deadline_ms != 0 && now >= ctx->deadline_ms)
    {
        smf_set_state(SMF_CTX(ctx), &states[LED_STATE_OFF]);
        return SMF_EVENT_HANDLED;
    }
    if (now >= ctx->next_toggle_ms)
    {
        write_led(ctx, !ctx->on);
        ctx->next_toggle_ms = now + blink_interval(ctx);
    }
    schedule_at(ctx->deadline_ms != 0 ? MIN(ctx->deadline_ms, ctx->next_toggle_ms)
                                      : ctx->next_toggle_ms);
    return SMF_EVENT_HANDLED;
}

void
led_solid_entry(void* obj)
{
    struct led_context* ctx = obj;

    select_leds(ctx);
    ctx->state = LED_STATE_SOLID;
    ctx->deadline_ms =
        ctx->command.duration_ms != 0U ? k_uptime_get() + ctx->command.duration_ms : 0;
    write_led(ctx, true);
    if (ctx->deadline_ms != 0)
    {
        schedule_at(ctx->deadline_ms);
    }
}

enum smf_state_result
led_solid_run(void* obj)
{
    struct led_context* ctx = obj;

    if (apply_command(ctx))
    {
        return SMF_EVENT_HANDLED;
    }
    if (ctx->deadline_ms != 0)
    {
        if (k_uptime_get() >= ctx->deadline_ms)
        {
            smf_set_state(SMF_CTX(ctx), &states[LED_STATE_OFF]);
        }
        else
        {
            /* A queued callback from a previous pattern must not shorten this one. */
            schedule_at(ctx->deadline_ms);
        }
    }
    return SMF_EVENT_HANDLED;
}

void
led_state_exit(void* obj)
{
    ARG_UNUSED(obj);
    (void)k_work_cancel_delayable(&timer_work);
}

static void
led_command_listener(const struct zbus_channel* chan)
{
    const struct led_msg* message = zbus_chan_const_msg(chan);
    k_spinlock_key_t key = k_spin_lock(&mailbox_lock);
    bool initialized = ready;

    if (initialized)
    {
        pending_command = *message;
        pending = true;
    }
    k_spin_unlock(&mailbox_lock, key);

    if (!initialized)
    {
        LOG_WRN("LED command ignored before led_lib_init");
        return;
    }
    /* Resubmission while running queues another pass, closing the mailbox race. */
    int err = k_work_submit(&command_work);

    if (err < 0)
    {
        LOG_ERR("LED command scheduling failed: %d", err);
    }
}

static void
command_work_handler(struct k_work* work)
{
    ARG_UNUSED(work);

    if (!smf_started)
    {
        smf_set_initial(SMF_CTX(&context), &states[LED_STATE_OFF]);
        smf_started = true;
    }

    for (;;)
    {
        k_spinlock_key_t key = k_spin_lock(&mailbox_lock);

        if (!pending)
        {
            k_spin_unlock(&mailbox_lock, key);
            return;
        }
        context.command = pending_command;
        pending = false;
        k_spin_unlock(&mailbox_lock, key);

        context.command_event = true;
        (void)smf_run_state(SMF_CTX(&context));
    }
}

static void
timer_work_handler(struct k_work* work)
{
    ARG_UNUSED(work);

    k_spinlock_key_t key = k_spin_lock(&mailbox_lock);
    bool command_waiting = pending;

    k_spin_unlock(&mailbox_lock, key);
    if (smf_started && !command_waiting)
    {
        (void)smf_run_state(SMF_CTX(&context));
    }
}

int
led_lib_init(void)
{
    int err;

    for (size_t i = 0; i < ARRAY_SIZE(leds); ++i)
    {
        if (!gpio_is_ready_dt(&leds[i]))
        {
            LOG_ERR("LED%u GPIO controller is not ready", (unsigned int)i + 1U);
            return -ENODEV;
        }
        err = gpio_pin_configure_dt(&leds[i], GPIO_OUTPUT_INACTIVE);
        if (err != 0)
        {
            LOG_ERR("LED%u GPIO configuration failed: %d", (unsigned int)i + 1U, err);
            return err;
        }
    }

    k_spinlock_key_t key = k_spin_lock(&mailbox_lock);

    ready = true;
    k_spin_unlock(&mailbox_lock, key);
    err = k_work_submit(&command_work);
    if (err < 0)
    {
        LOG_ERR("LED initialization scheduling failed: %d", err);
        return err;
    }
    LOG_INF("LED1..LED4 initialized (led0..led3)");
    return 0;
}
