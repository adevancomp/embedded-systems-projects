/* SPDX-License-Identifier: Apache-2.0 */

#ifndef NETWORK_NTN_FIRST_CONNECTION_LED_LIB_H_
#define NETWORK_NTN_FIRST_CONNECTION_LED_LIB_H_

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

#define LED_MASK_LED1 (1U << 0)
#define LED_MASK_LED2 (1U << 1)
#define LED_MASK_LED3 (1U << 2)
#define LED_MASK_LED4 (1U << 3)
#define LED_MASK_ALL (LED_MASK_LED1 | LED_MASK_LED2 | LED_MASK_LED3 | LED_MASK_LED4)

/** Commands describe the desired state; a newer pending command replaces the older one. */
struct led_msg
{
    enum led_cmd_type type;
    /** Selected LEDs; zero preserves the original LED1-only behavior. */
    uint8_t led_mask;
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
    uint8_t active_led_mask;
    int64_t deadline_ms;
    int64_t next_toggle_ms;
};

/** Configure all four LEDs and enqueue OFF. Call before publishing commands. */
int led_lib_init(void);

/* SMF actions: invoke only through the LED module's serialized work handlers. */
void led_off_entry(void* obj);
enum smf_state_result led_off_run(void* obj);
void led_blink_entry(void* obj);
enum smf_state_result led_blink_run(void* obj);
void led_solid_entry(void* obj);
enum smf_state_result led_solid_run(void* obj);
void led_state_exit(void* obj);

#endif /* NETWORK_NTN_FIRST_CONNECTION_LED_LIB_H_ */
