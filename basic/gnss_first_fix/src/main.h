/* SPDX-License-Identifier: Apache-2.0 */

#ifndef GNSS_FIRST_FIX_MAIN_H_
#define GNSS_FIRST_FIX_MAIN_H_

#include "button/button_lib.h"
#include "location/location_lib.h"

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/kernel.h>
#include <zephyr/smf.h>
#include <zephyr/zbus/zbus.h>

enum app_state
{
    APP_STATE_IDLE,
    APP_STATE_SEARCHING,
    APP_STATE_LOCATION_KNOWN,
    APP_STATE_COUNT,
};

enum app_event
{
    APP_EVENT_NONE,
    APP_EVENT_BUTTON,
    APP_EVENT_LOCATION,
    APP_EVENT_TICK,
};

union app_message {
    struct button_msg button;
    struct location_msg location;
};

/** Owned exclusively by the main thread. Other modules communicate via Zbus. */
struct app_context
{
    struct smf_ctx smf;
    enum app_state state;
    enum app_event event;
    union app_message message;
    uint32_t active_request_id;
    bool has_fix;
    struct location_msg last_fix;
    int64_t fix_received_ms;
    int64_t next_report_ms;
};

extern const struct smf_state app_states[APP_STATE_COUNT];

void app_sm_init(struct app_context* ctx);
int app_sm_dispatch(struct app_context* ctx, const struct zbus_channel* chan, const void* message);
int app_sm_tick(struct app_context* ctx);
k_timeout_t app_sm_next_timeout(const struct app_context* ctx);

/* Entry/run/exit actions are executed only by the main thread's SMF. */
void app_idle_entry(void* obj);
enum smf_state_result app_idle_run(void* obj);
void app_idle_exit(void* obj);
void app_searching_entry(void* obj);
enum smf_state_result app_searching_run(void* obj);
void app_searching_exit(void* obj);
void app_known_entry(void* obj);
enum smf_state_result app_known_run(void* obj);
void app_known_exit(void* obj);

#endif /* GNSS_FIRST_FIX_MAIN_H_ */
