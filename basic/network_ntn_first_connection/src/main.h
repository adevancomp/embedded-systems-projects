/* SPDX-License-Identifier: Apache-2.0 */
#ifndef NETWORK_NTN_FIRST_CONNECTION_MAIN_H_
#define NETWORK_NTN_FIRST_CONNECTION_MAIN_H_

#include "button/button_lib.h"
#include "location/location_lib.h"
#include "ntn/ntn_lib.h"

enum app_state {
	APP_IDLE, APP_GNSS_SEARCHING, APP_LOCATION_KNOWN,
	APP_NTN_SEARCHING, APP_CONNECTED, APP_FAILED, APP_STATE_COUNT,
};
enum app_event { APP_EVENT_NONE, APP_EVENT_BUTTON, APP_EVENT_LOCATION,
		 APP_EVENT_NTN, APP_EVENT_TIMER };
union app_message {
	struct button_msg button;
	struct location_msg location;
	struct ntn_msg ntn;
};
struct app_context {
	struct smf_ctx smf;
	enum app_state state;
	enum app_event event;
	union app_message message;
	uint32_t request_id;
	struct location_msg fix;
	struct ntn_msg ntn;
	int error;
	int64_t fix_led_until_ms;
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
void app_ntn_entry(void *object);
enum smf_state_result app_ntn_run(void *object);
void app_connected_entry(void *object);
enum smf_state_result app_connected_run(void *object);
void app_failed_entry(void *object);
enum smf_state_result app_failed_run(void *object);

#endif
