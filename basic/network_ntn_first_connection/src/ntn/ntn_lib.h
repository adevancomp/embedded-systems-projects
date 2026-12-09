/* SPDX-License-Identifier: Apache-2.0 */
#ifndef NETWORK_NTN_FIRST_CONNECTION_NTN_LIB_H_
#define NETWORK_NTN_FIRST_CONNECTION_NTN_LIB_H_

#include <modem/lte_lc.h>
#include <nrf_modem_gnss.h>
#include <zephyr/kernel.h>
#include <zephyr/smf.h>
#include <zephyr/zbus/zbus.h>

enum ntn_cmd_type { NTN_CMD_CONNECT };

struct ntn_cmd_msg {
	enum ntn_cmd_type type;
	uint32_t request_id;
	struct nrf_modem_gnss_pvt_data_frame pvt;
};

enum ntn_event_type {
	NTN_SEARCHING,
	NTN_RETRY_WAIT,
	NTN_CONNECTED,
	NTN_STATUS,
	NTN_ERROR,
};

struct ntn_msg {
	enum ntn_event_type type;
	uint32_t request_id;
	uint32_t attempt;
	int error;
	/** Request-to-observation time, including previous attempts and pauses. */
	int64_t elapsed_ms;
	/** CFUN=1 issuance to confirmed NTN registration on the current attempt. */
	int64_t attach_ms;
	/** Time since this registration was confirmed; zero while searching. */
	int64_t connected_ms;
	int registration;
	int act;
	enum lte_lc_rrc_mode rrc;
};

ZBUS_CHAN_DECLARE(NTN_CMD_CHAN, NTN_CHAN);

enum ntn_state {
	NTN_STATE_IDLE,
	NTN_STATE_ATTACHING,
	NTN_STATE_RETRY_WAIT,
	NTN_STATE_CONNECTED,
	NTN_STATE_FAILED,
};

enum ntn_input { NTN_INPUT_NONE, NTN_INPUT_COMMAND, NTN_INPUT_POLL, NTN_INPUT_TIMEOUT };

/** Only the NTN thread owns this context and performs modem I/O. */
struct ntn_context {
	struct smf_ctx smf;
	enum ntn_state state;
	enum ntn_input input;
	struct ntn_cmd_msg command;
	uint32_t request_id;
	uint32_t attempt;
	int error;
	int registration;
	int act;
	enum lte_lc_rrc_mode rrc;
	int64_t started_ms;
	int64_t attempt_started_ms;
	int64_t registered_ms;
	int64_t attach_ms;
	int64_t deadline_ms;
	int64_t next_status_ms;
	bool resume_search;
};

/** Called after location_lib_init(); does not initialize or activate the modem. */
int ntn_lib_init(void);

void ntn_idle_entry(void *object);
enum smf_state_result ntn_idle_run(void *object);
void ntn_attaching_entry(void *object);
enum smf_state_result ntn_attaching_run(void *object);
void ntn_retry_entry(void *object);
enum smf_state_result ntn_retry_run(void *object);
void ntn_connected_entry(void *object);
enum smf_state_result ntn_connected_run(void *object);
void ntn_failed_entry(void *object);
enum smf_state_result ntn_failed_run(void *object);

#endif
