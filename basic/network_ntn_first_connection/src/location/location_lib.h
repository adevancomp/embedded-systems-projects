/* SPDX-License-Identifier: Apache-2.0 */

#ifndef NETWORK_NTN_FIRST_CONNECTION_LOCATION_LIB_H_
#define NETWORK_NTN_FIRST_CONNECTION_LOCATION_LIB_H_

#include <nrf_modem_gnss.h>
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/smf.h>
#include <zephyr/zbus/zbus.h>

enum location_cmd_type
{
    LOCATION_CMD_COLD_START,
};

struct location_cmd_msg
{
    enum location_cmd_type type;
    uint32_t request_id;
    uint32_t timeout_ms;
};

enum location_event_type
{
    LOCATION_SEARCH_STARTED,
    LOCATION_FIX_ACQUIRED,
    LOCATION_SEARCH_TIMEOUT,
    LOCATION_ERROR,
};

/** A complete snapshot; pvt is a valid position only for FIX_ACQUIRED. */
struct location_msg
{
    enum location_event_type type;
    uint32_t request_id;
    int error;
    /** Monotonic time from just before gnss_start to the first valid PVT callback;
     * -1 without a fix. Reset for every cold-start request.
     */
    int64_t ttff_ms;
    struct nrf_modem_gnss_pvt_data_frame pvt;
};

ZBUS_CHAN_DECLARE(LOCATION_CMD_CHAN, LOCATION_CHAN);

enum location_state
{
    LOCATION_STATE_IDLE,
    LOCATION_STATE_SEARCHING,
    LOCATION_STATE_REPORTING,
};

enum location_input_type
{
    LOCATION_INPUT_NONE,
    LOCATION_INPUT_COMMAND,
    LOCATION_INPUT_PVT,
    LOCATION_INPUT_TIMEOUT,
    LOCATION_INPUT_ERROR,
};

/**
 * SMF context owned exclusively by the location thread.
 * Exposed for architecture/documentation; modules interact through Zbus.
 */
struct location_context
{
    struct smf_ctx smf; /* Must remain the first member. */
    enum location_input_type input;
    struct location_cmd_msg command;
    struct nrf_modem_gnss_pvt_data_frame pvt;
    enum location_event_type result_type;
    uint32_t request_id;
    int error;
    int64_t started_at_ms;
    int64_t deadline_ms;
    int64_t pvt_received_at_ms;
    int64_t last_progress_at_ms;
    int64_t ttff_ms;
    bool driver_running;
};

void location_idle_entry(void* object);
enum smf_state_result location_idle_run(void* object);
void location_idle_exit(void* object);
void location_searching_entry(void* object);
enum smf_state_result location_searching_run(void* object);
void location_searching_exit(void* object);
void location_reporting_entry(void* object);
enum smf_state_result location_reporting_run(void* object);
void location_reporting_exit(void* object);

/** Initialize the modem and GNSS-only mode; does not start positioning. */
int location_lib_init(void);

#endif /* NETWORK_NTN_FIRST_CONNECTION_LOCATION_LIB_H_ */
