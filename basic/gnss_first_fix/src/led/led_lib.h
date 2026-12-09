/* SPDX-License-Identifier: Apache-2.0 */

#ifndef GNSS_FIRST_FIX_LED_LIB_H_
#define GNSS_FIRST_FIX_LED_LIB_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/smf.h>
#include <zephyr/zbus/zbus.h>

enum led_cmd_type
{
    LED_CMD_OFF,
    LED_CMD_BLINK,
    LED_CMD_SOLID,
};

/** Commands describe the desired state; a newer pending command replaces the older one. */
struct led_msg
{
    enum led_cmd_type type;
    /** Zero keeps BLINK/SOLID active until another command. */
    uint32_t duration_ms;
    /** BLINK half-period; zero selects 500 ms. Ignored by other commands. */
    uint32_t blink_interval_ms;
};

ZBUS_CHAN_DECLARE(LED_CHAN);

enum led_state
{
    LED_STATE_OFF,
    LED_STATE_BLINK,
    LED_STATE_SOLID,
};

/** Owned by the LED module; only the system workqueue runs this state machine. */
struct led_context
{
    struct smf_ctx smf;
    enum led_state state;
    struct led_msg command;
    bool command_event;
    bool on;
    int64_t deadline_ms;
    int64_t next_toggle_ms;
};

/** Configure LED1 and enqueue the initial OFF state. Call before publishing commands. */
int led_lib_init(void);

/* SMF actions: invoke only through the LED module's serialized work handlers. */
void led_off_entry(void* obj);
enum smf_state_result led_off_run(void* obj);
void led_blink_entry(void* obj);
enum smf_state_result led_blink_run(void* obj);
void led_solid_entry(void* obj);
enum smf_state_result led_solid_run(void* obj);
void led_state_exit(void* obj);

#endif /* GNSS_FIRST_FIX_LED_LIB_H_ */
