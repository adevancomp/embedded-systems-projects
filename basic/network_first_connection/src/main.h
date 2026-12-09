/* SPDX-License-Identifier: Apache-2.0 */

#ifndef NETWORK_FIRST_CONNECTION_MAIN_H_
#define NETWORK_FIRST_CONNECTION_MAIN_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/kernel.h>
#include <zephyr/smf.h>
#include <zephyr/zbus/zbus.h>

#include "button/button_lib.h"
#include "location/location_lib.h"
#include "network/network_lib.h"

enum app_state {
	APP_STATE_IDLE,
	APP_STATE_GNSS_SEARCHING,
	APP_STATE_LOCATION_KNOWN,
	APP_STATE_NETWORK_CONNECTING,
	APP_STATE_CONNECTED,
	APP_STATE_FAILED,
	APP_STATE_COUNT,
};

enum app_event {
	APP_EVENT_NONE,
	APP_EVENT_BUTTON,
	APP_EVENT_ADVANCE,
	APP_EVENT_LOCATION,
	APP_EVENT_NETWORK,
};

union app_message {
	struct button_msg button;
	struct location_msg location;
	struct network_msg network;
};

/** Only main owns this context; hardware modules communicate via Zbus. */
struct app_context {
	struct smf_ctx smf; /* Must remain first. */
	enum app_state state;
	enum app_event event;
	union app_message message;
	uint32_t request_id;
	bool has_fix;
	struct location_msg fix;
	int64_t fix_led_until_ms;
	struct network_msg network;
	int error;
};

extern const struct smf_state app_states[APP_STATE_COUNT];

void app_sm_init(struct app_context *ctx);
int app_sm_tick(struct app_context *ctx);
k_timeout_t app_sm_next_timeout(const struct app_context *ctx);
int app_sm_dispatch(struct app_context *ctx, const struct zbus_channel *channel,
		    const void *message);

void app_idle_entry(void *object);
enum smf_state_result app_idle_run(void *object);
void app_gnss_entry(void *object);
enum smf_state_result app_gnss_run(void *object);
void app_known_entry(void *object);
enum smf_state_result app_known_run(void *object);
void app_connecting_entry(void *object);
enum smf_state_result app_connecting_run(void *object);
void app_connected_entry(void *object);
enum smf_state_result app_connected_run(void *object);
void app_failed_entry(void *object);
enum smf_state_result app_failed_run(void *object);
void app_state_exit(void *object);

#endif /* NETWORK_FIRST_CONNECTION_MAIN_H_ */
