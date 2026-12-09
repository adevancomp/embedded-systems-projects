/* SPDX-License-Identifier: Apache-2.0 */

#ifndef NETWORK_FIRST_CONNECTION_NETWORK_LIB_H_
#define NETWORK_FIRST_CONNECTION_NETWORK_LIB_H_

#include <modem/lte_lc.h>
#include <nrf_modem_gnss.h>
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/smf.h>
#include <zephyr/zbus/zbus.h>

enum network_cmd_type
{
    NETWORK_CMD_CONNECT,
};

struct network_cmd_msg
{
    enum network_cmd_type type;
    uint32_t request_id;
    uint32_t timeout_ms;
    /** Fix supplied to AT%LOCATION=2 when APP_NETWORK_SET_GNSS_LOCATION is enabled. */
    struct nrf_modem_gnss_pvt_data_frame pvt;
};

enum network_event_type
{
    NETWORK_CONNECTING,
    NETWORK_CONNECTED,
    NETWORK_DISCONNECTED,
    NETWORK_ERROR,
    NETWORK_TIMEOUT,
};

struct network_msg
{
    enum network_event_type type;
    uint32_t request_id;
    int error;
    /** Monotonic elapsed time since this connection request. */
    int64_t elapsed_ms;
    enum lte_lc_nw_reg_status registration;
    enum lte_lc_lte_mode lte_mode;
    /** CELL_UPDATE provides only id and tac; other fields remain zero. */
    struct lte_lc_cell cell;
};

ZBUS_CHAN_DECLARE(NETWORK_CMD_CHAN, NETWORK_CHAN);

enum network_state
{
    NETWORK_STATE_IDLE,
    NETWORK_STATE_ATTACHING,
    NETWORK_STATE_CONNECTED,
    NETWORK_STATE_REPORTING,
};

enum network_input_type
{
    NETWORK_INPUT_NONE,
    NETWORK_INPUT_COMMAND,
    NETWORK_INPUT_REGISTRATION,
    NETWORK_INPUT_TIMEOUT,
};

/** Owned by the network thread; other modules use the Zbus channels. */
struct network_context
{
    struct smf_ctx smf; /* Must remain first. */
    enum network_input_type input;
    struct network_cmd_msg command;
    uint32_t request_id;
    uint32_t timeout_ms;
    int error;
    int64_t started_at_ms;
    int64_t deadline_ms;
    int64_t event_received_at_ms;
    int64_t registered_at_ms;
    enum lte_lc_nw_reg_status registration;
    enum lte_lc_lte_mode lte_mode;
    struct lte_lc_cell cell;
    enum network_event_type result_type;
    bool reconnecting;
    bool notification_pending;
    struct network_msg notification;
};

void network_idle_entry(void* object);
enum smf_state_result network_idle_run(void* object);
void network_idle_exit(void* object);
void network_attaching_entry(void* object);
enum smf_state_result network_attaching_run(void* object);
void network_attaching_exit(void* object);
void network_connected_entry(void* object);
enum smf_state_result network_connected_run(void* object);
void network_connected_exit(void* object);
void network_reporting_entry(void* object);
enum smf_state_result network_reporting_run(void* object);
void network_reporting_exit(void* object);

/** Start the owner thread. location_lib must already have initialized the modem. */
int network_lib_init(void);

#endif /* NETWORK_FIRST_CONNECTION_NETWORK_LIB_H_ */
