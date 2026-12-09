/* SPDX-License-Identifier: Apache-2.0 */
#include "ntn/ntn_lib.h"
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <nrf_modem_at.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/ztest.h>

static lte_lc_evt_handler_t callback;
static atomic_t registration;
static atomic_t act;
static atomic_t activations;
static atomic_t location_writes;
static atomic_t bad_firmware;
static atomic_t configuration_error;
static atomic_t request_sequence;
static atomic_t monitor_queries;
static int64_t activated_at;
static int64_t uicc_at;
static int64_t iccid_at;
static bool firmware_ok;
static bool ntn_only;
static bool band_ok;
static bool profile_ok;
static bool apn_ok;
static bool position_ok;
static char last_position[256];

ZBUS_MSG_SUBSCRIBER_DEFINE(test_subscriber);
ZBUS_CHAN_ADD_OBS(NTN_CHAN, test_subscriber, 0);

void lte_lc_register_handler(lte_lc_evt_handler_t handler)
{
	callback = handler;
}

/* Real Zephyr SMF, queues, parser and Zbus; only the modem transport is replaced. */
int nrf_modem_at_cmd(void *buffer, size_t size, const char *format, ...)
{
	char command[256];
	char response[256] = "OK\r\n";
	va_list args;
	va_start(args, format);
	vsnprintf(command, sizeof(command), format, args);
	va_end(args);
	if (strcmp(command, "AT+CFUN=4") == 0) {
		firmware_ok = false;
		ntn_only = false;
		band_ok = false;
		profile_ok = false;
		apn_ok = false;
		position_ok = false;
	} else if (strcmp(command, "AT+CGMR") == 0) {
		firmware_ok = !atomic_get(&bad_firmware);
		snprintf(response, sizeof(response), "%s\r\nOK\r\n",
			 firmware_ok ? "mfw_nrf9151-ntn_1.0.1" : "mfw_nrf9151_2.0.3");
	} else if (strcmp(command, "AT%XSYSTEMMODE=0,0,0,0,1") == 0) {
		zassert_true(firmware_ok);
		ntn_only = true;
	} else if (strncmp(command, "AT%XBANDLOCK=", 13) == 0) {
		zassert_true(ntn_only);
		char expected[64];
		snprintf(expected, sizeof(expected), "AT%%XBANDLOCK=2,,\"%d\"", CONFIG_APP_NTN_BAND);
		zassert_equal(strcmp(command, expected), 0);
		band_ok = true;
	} else if (strcmp(command, "AT%CELLULARPRFL=2,0,4,0") == 0) {
		profile_ok = true;
	} else if (strcmp(command, "AT+CFUN=41") == 0) {
		uicc_at = k_uptime_get();
	} else if (strcmp(command, "AT%XICCID") == 0) {
		iccid_at = k_uptime_get();
	} else if (strncmp(command, "AT+CGDCONT=", 11) == 0) {
		char expected[160];
		snprintf(expected, sizeof(expected), "AT+CGDCONT=0,\"IP\",\"%s\"", CONFIG_APP_NTN_APN);
		zassert_equal(strcmp(command, expected), 0);
		apn_ok = true;
		if (atomic_get(&configuration_error)) {
			return 123;
		}
	} else if (strncmp(command, "AT%LOCATION=2,", 14) == 0) {
		snprintf(last_position, sizeof(last_position), "%s", command);
		position_ok = true;
		atomic_inc(&location_writes);
	} else if (strncmp(command, "AT+COPS=", 8) == 0) {
		char expected[80];
		if (CONFIG_APP_NTN_PLMN[0] != '\0') {
			snprintf(expected, sizeof(expected), "AT+COPS=1,2,\"%s\",14", CONFIG_APP_NTN_PLMN);
		} else {
			snprintf(expected, sizeof(expected), "AT+COPS=0");
		}
		zassert_equal(strcmp(command, expected), 0);
	} else if (strcmp(command, "AT+CFUN=1") == 0) {
		zassert_true(firmware_ok && ntn_only && band_ok && profile_ok && apn_ok && position_ok,
			     "RF enabled before the complete NTN-only configuration");
		activated_at = k_uptime_get();
		atomic_inc(&activations);
	} else if (strcmp(command, "AT+CEREG?") == 0) {
		snprintf(response, sizeof(response), "+CEREG: 5,%ld,\"ABCD\",\"12345678\",%ld\r\nOK\r\n",
			 (long)atomic_get(&registration), (long)atomic_get(&act));
	} else if (strcmp(command, "AT%XMONITOR") == 0) {
		atomic_inc(&monitor_queries);
	}
	snprintf(buffer, size, "%s", response);
	return 0;
}

static struct ntn_msg receive(enum ntn_event_type type, uint32_t id)
{
	const struct zbus_channel *channel;
	struct ntn_msg msg;
	zassert_ok(zbus_sub_wait_msg(&test_subscriber, &channel, &msg, K_SECONDS(15)));
	zassert_equal_ptr(channel, &NTN_CHAN);
	zassert_equal(msg.type, type, "Expected event %d, got %d", type, msg.type);
	zassert_equal(msg.request_id, id);
	return msg;
}

static void signal_reg(int status)
{
	atomic_set(&registration, status);
	const struct lte_lc_evt event = {
		.type = LTE_LC_EVT_NW_REG_STATUS, .nw_reg_status = status,
	};
	callback(&event);
}

static struct ntn_cmd_msg new_command(void)
{
	return (struct ntn_cmd_msg) {
		.type = NTN_CMD_CONNECT, .request_id = atomic_inc(&request_sequence) + 1,
		.pvt = { .flags = NRF_MODEM_GNSS_PVT_FLAG_FIX_VALID,
			.latitude = -3.021937, .longitude = -59.971803,
			.altitude = 72.1f, .accuracy = 5.9f },
	};
}

static void publish(const struct ntn_cmd_msg *command)
{
	zassert_ok(zbus_chan_pub(&NTN_CMD_CHAN, command, K_MSEC(100)));
}

static uint32_t start(void)
{
	const struct ntn_cmd_msg command = new_command();
	publish(&command);
	struct ntn_msg msg = receive(NTN_SEARCHING, command.request_id);
	zassert_equal(msg.attempt, 1);
	return command.request_id;
}

static void stop(uint32_t id)
{
	signal_reg(LTE_LC_NW_REG_UICC_FAIL);
	struct ntn_msg msg = receive(NTN_ERROR, id);
	zassert_equal(msg.error, -ENODEV);
}

static void *setup(void)
{
	zassert_ok(ntn_lib_init());
	return NULL;
}

static void before(void *fixture)
{
	ARG_UNUSED(fixture);
	const struct zbus_channel *channel;
	struct ntn_msg msg;
	while (zbus_sub_wait_msg(&test_subscriber, &channel, &msg, K_NO_WAIT) == 0) {}
	atomic_set(&registration, LTE_LC_NW_REG_SEARCHING);
	atomic_set(&act, 14);
	atomic_clear(&bad_firmware);
	atomic_clear(&configuration_error);
}

ZTEST(ntn_lifecycle, test_configuration_precedes_rf_and_stationary_fix_has_no_expiry)
{
	uint32_t id = start();
	zassert_equal(strcmp(last_position,
		"AT%LOCATION=2,\"-3.021937\",\"-59.971803\",\"72.1\",6,0"), 0);
	zassert_true(iccid_at - uicc_at >= CONFIG_APP_SIM_READY_DELAY_MS);
	signal_reg(LTE_LC_NW_REG_REGISTERED_ROAMING);
	struct ntn_msg msg = receive(NTN_CONNECTED, id);
	zassert_equal(msg.act, 14);
	zassert_equal(msg.registration, 5);
	zassert_equal(msg.attempt, 1);
	zassert_true(msg.attach_ms >= 0);
	zassert_true(msg.elapsed_ms >= msg.attach_ms);
	stop(id);
}

ZTEST(ntn_lifecycle, test_terrestrial_registration_is_rejected)
{
	uint32_t id = start();
	atomic_set(&act, 7);
	signal_reg(LTE_LC_NW_REG_REGISTERED_HOME);
	struct ntn_msg msg = receive(NTN_ERROR, id);
	zassert_equal(msg.error, -EPROTONOSUPPORT);
}

ZTEST(ntn_lifecycle, test_timeout_waits_then_retries_without_new_gnss_command)
{
	uint32_t id = start();
	const atomic_val_t first_activations = atomic_get(&activations);
	const int64_t first_start = activated_at;
	signal_reg(LTE_LC_NW_REG_NO_SUITABLE_CELL);
	k_sleep(K_MSEC(100));
	zassert_equal(atomic_get(&activations), first_activations, "CEREG 91 reset the modem early");
	struct ntn_msg msg = receive(NTN_RETRY_WAIT, id);
	zassert_true(k_uptime_get() - first_start >= CONFIG_APP_NTN_ATTACH_TIMEOUT_SECONDS * 1000LL);
	msg = receive(NTN_SEARCHING, id);
	zassert_equal(msg.attempt, 2);
	zassert_equal(atomic_get(&activations), first_activations + 1);
	signal_reg(LTE_LC_NW_REG_REGISTERED_HOME);
	msg = receive(NTN_CONNECTED, id);
	zassert_equal(msg.attempt, 2);
	zassert_true(msg.elapsed_ms >= 11000);
	stop(id);
}

ZTEST(ntn_lifecycle, test_rrc_idle_keeps_registration_and_link_loss_recovers)
{
	uint32_t id = start();
	signal_reg(LTE_LC_NW_REG_REGISTERED_HOME);
	(void)receive(NTN_CONNECTED, id);
	const atomic_val_t count = atomic_get(&activations);
	const struct lte_lc_evt rrc = { .type = LTE_LC_EVT_RRC_UPDATE,
		.rrc_mode = LTE_LC_RRC_MODE_IDLE };
	callback(&rrc);
	struct ntn_msg msg = receive(NTN_STATUS, id);
	zassert_equal(msg.rrc, LTE_LC_RRC_MODE_IDLE);
	zassert_equal(msg.act, 14);
	zassert_true(msg.connected_ms >= 1000);
	signal_reg(LTE_LC_NW_REG_SEARCHING);
	msg = receive(NTN_SEARCHING, id);
	zassert_equal(msg.attempt, 2);
	zassert_equal(atomic_get(&activations), count, "Recovery restarted RF unnecessarily");
	signal_reg(LTE_LC_NW_REG_REGISTERED_ROAMING);
	(void)receive(NTN_CONNECTED, id);
	stop(id);
}

ZTEST(ntn_lifecycle, test_configuration_error_does_not_activate_rf)
{
	atomic_set(&configuration_error, 1);
	const atomic_val_t count = atomic_get(&activations);
	struct ntn_cmd_msg command = new_command();
	publish(&command);
	struct ntn_msg msg = receive(NTN_ERROR, command.request_id);
	zassert_equal(msg.error, -EIO);
	zassert_equal(atomic_get(&activations), count);
}

ZTEST(ntn_lifecycle, test_invalid_fix_and_wrong_modem_firmware_do_not_activate_rf)
{
	const atomic_val_t count = atomic_get(&activations);
	struct ntn_cmd_msg command = new_command();
	command.pvt.flags = 0;
	publish(&command);
	struct ntn_msg msg = receive(NTN_ERROR, command.request_id);
	zassert_equal(msg.error, -EINVAL);
	atomic_set(&bad_firmware, 1);
	command = new_command();
	publish(&command);
	msg = receive(NTN_ERROR, command.request_id);
	zassert_equal(msg.error, -ENOTSUP);
	zassert_equal(atomic_get(&activations), count);
}

ZTEST(ntn_lifecycle, test_rejection_stays_failed_until_new_request)
{
	uint32_t id = start();
	signal_reg(LTE_LC_NW_REG_REGISTRATION_DENIED);
	struct ntn_msg msg = receive(NTN_ERROR, id);
	zassert_equal(msg.error, -EACCES);
	const atomic_val_t count = atomic_get(&activations);
	k_sleep(K_SECONDS(2));
	zassert_equal(atomic_get(&activations), count, "Repeated an explicitly denied registration");
	atomic_set(&registration, LTE_LC_NW_REG_SEARCHING);
	id = start();
	stop(id);
}

ZTEST(ntn_lifecycle, test_busy_command_cannot_replace_active_fix)
{
	uint32_t id = start();
	const atomic_val_t writes = atomic_get(&location_writes);
	struct ntn_cmd_msg other = new_command();
	other.pvt.latitude = 10.0;
	publish(&other);
	k_sleep(K_MSEC(50));
	zassert_equal(atomic_get(&location_writes), writes);
	signal_reg(LTE_LC_NW_REG_REGISTERED_HOME);
	(void)receive(NTN_CONNECTED, id);
	stop(id);
}

ZTEST_SUITE(ntn_lifecycle, NULL, setup, before, NULL, NULL);
