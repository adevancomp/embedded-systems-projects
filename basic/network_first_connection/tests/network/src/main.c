/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <nrf_modem_at.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/ztest.h>

#include "network/network_lib.h"

#define EVENT_WAIT K_SECONDS(2)
#define ATTACH_TIMEOUT_MS 1500U

static lte_lc_evt_handler_t modem_callback;
static enum lte_lc_system_mode configured_mode;
static enum lte_lc_system_mode_preference configured_preference;
static enum lte_lc_nw_reg_status driver_registration;
static atomic_t attach_calls;
static atomic_t offline_calls;
static atomic_t mode_calls;
static atomic_t mode_error;
static atomic_t iccid_queries;
static atomic_t firmware_queries;
static atomic_t registered_queries;
static atomic_t location_commands;
static atomic_t location_error;
static atomic_val_t location_commands_at_attach;
static char last_location_command[256];
static int64_t uicc_activated_at_ms;
static int64_t first_iccid_at_ms;
static atomic_val_t attaches_at_init;
static atomic_val_t mode_changes_at_init;
static uint32_t next_request_id = 1;

ZBUS_MSG_SUBSCRIBER_DEFINE(network_test_subscriber);
ZBUS_CHAN_ADD_OBS(NETWORK_CHAN, network_test_subscriber, 0);

/* Compile against the SDK's real signatures and types; fake radio transport only. */
void lte_lc_register_handler(lte_lc_evt_handler_t handler)
{
	modem_callback = handler;
}

int lte_lc_offline(void)
{
	atomic_inc(&offline_calls);
	return 0;
}

int lte_lc_system_mode_set(enum lte_lc_system_mode mode,
			 enum lte_lc_system_mode_preference preference)
{
	configured_mode = mode;
	configured_preference = preference;
	atomic_inc(&mode_calls);
	return atomic_get(&mode_error);
}

int lte_lc_connect_async(lte_lc_evt_handler_t handler)
{
	if (handler != NULL) {
		modem_callback = handler;
	}
	location_commands_at_attach = atomic_get(&location_commands);
	atomic_inc(&attach_calls);
	return 0;
}

int lte_lc_func_mode_set(enum lte_lc_func_mode mode)
{
	zassert_equal(mode, LTE_LC_FUNC_MODE_ACTIVATE_UICC);
	uicc_activated_at_ms = k_uptime_get();
	first_iccid_at_ms = -1;
	return 0;
}

int lte_lc_lte_mode_get(enum lte_lc_lte_mode *mode)
{
	*mode = LTE_LC_LTE_MODE_LTEM;
	return 0;
}

int lte_lc_nw_reg_status_get(enum lte_lc_nw_reg_status *status)
{
	*status = driver_registration;
	return 0;
}

int nrf_modem_at_cmd(void *buffer, size_t length, const char *format, ...)
{
	char command[256];
	const char *reply = "OK\r\n";
	va_list args;

	va_start(args, format);
	vsnprintf(command, sizeof(command), format, args);
	va_end(args);
	if (strcmp(command, "AT%XICCID") == 0) {
		if (first_iccid_at_ms < 0) {
			first_iccid_at_ms = k_uptime_get();
		}
		atomic_inc(&iccid_queries);
		reply = "%XICCID: 00000000000000000000\r\nOK\r\n";
	} else if (strcmp(command, "AT+CGMR") == 0) {
		atomic_inc(&firmware_queries);
		reply = "mfw_nrf9151_2.0.3\r\nOK\r\n";
	} else if (strcmp(command, "AT+CEREG?") == 0) {
		atomic_inc(&registered_queries);
		reply = "+CEREG: 5,1,\"1234\",\"00001234\",7\r\nOK\r\n";
	} else if (strcmp(command, "AT+COPS?") == 0) {
		reply = "+COPS: 0,2,\"72499\",7\r\nOK\r\n";
	} else if (strcmp(command, "AT+CGPADDR") == 0) {
		reply = "+CGPADDR: 0,\"192.0.2.1\"\r\nOK\r\n";
	} else if (strcmp(command, "AT%XMONITOR") == 0) {
		reply = "%XMONITOR: 1,\"Test\",\"Test\",\"72499\",\"1234\",7,28,\"00001234\"\r\nOK\r\n";
	} else if (strncmp(command, "AT%LOCATION", 11) == 0) {
		atomic_inc(&location_commands);
		snprintf(last_location_command, sizeof(last_location_command), "%s", command);
		if (atomic_get(&location_error) != 0) {
			return atomic_get(&location_error);
		}
	}
	if (buffer != NULL && length != 0) {
		snprintf(buffer, length, "%s", reply);
	}
	return 0;
}

static void inject_registration(enum lte_lc_nw_reg_status registration)
{
	const struct lte_lc_evt event = {
		.type = LTE_LC_EVT_NW_REG_STATUS,
		.nw_reg_status = registration,
	};

	driver_registration = registration;
	zassert_not_null(modem_callback);
	modem_callback(&event);
}

static struct network_msg receive_event(enum network_event_type type, uint32_t request_id)
{
	const struct zbus_channel *channel;
	struct network_msg message = {0};
	const int err = zbus_sub_wait_msg(&network_test_subscriber, &channel, &message, EVENT_WAIT);

	zassert_ok(err, "Missing event=%d for request=%u: %d", type, request_id, err);
	zassert_equal_ptr(channel, &NETWORK_CHAN);
	zassert_equal(message.type, type, "Unexpected event for request %u", request_id);
	zassert_equal(message.request_id, request_id);
	return message;
}

static void assert_no_event(void)
{
	const struct zbus_channel *channel;
	struct network_msg message = {0};

	zassert_not_equal(zbus_sub_wait_msg(&network_test_subscriber, &channel, &message,
					 K_MSEC(30)), 0,
			 "Unexpected network event: type=%d request=%u", message.type,
			 message.request_id);
}

static uint32_t publish_connect(uint32_t timeout_ms)
{
	const struct network_cmd_msg command = {
		.type = NETWORK_CMD_CONNECT,
		.request_id = next_request_id++,
		.timeout_ms = timeout_ms,
		.pvt = {
			.flags = NRF_MODEM_GNSS_PVT_FLAG_FIX_VALID,
			.latitude = -3.119027,
			.longitude = -60.021731,
			.altitude = 42.56f,
			.accuracy = 8.5f,
		},
	};

	zassert_ok(zbus_chan_pub(&NETWORK_CMD_CHAN, &command, K_MSEC(100)));
	return command.request_id;
}

static uint32_t start_attach(uint32_t timeout_ms)
{
	const uint32_t request_id = publish_connect(timeout_ms);
	const struct network_msg started = receive_event(NETWORK_CONNECTING, request_id);

	zassert_equal(started.error, 0);
	return request_id;
}

static void *suite_setup(void)
{
	zassert_ok(network_lib_init());
	attaches_at_init = atomic_get(&attach_calls);
	mode_changes_at_init = atomic_get(&mode_calls);
	return NULL;
}

static void before_each(void *fixture)
{
	const struct zbus_channel *channel;
	struct network_msg message;

	ARG_UNUSED(fixture);
	atomic_clear(&mode_error);
	atomic_clear(&location_error);
	driver_registration = LTE_LC_NW_REG_NOT_REGISTERED;
	while (zbus_sub_wait_msg(&network_test_subscriber, &channel, &message, K_NO_WAIT) == 0) {
	}
}

static void after_each(void *fixture)
{
	const struct zbus_channel *channel;
	struct network_msg message;

	ARG_UNUSED(fixture);
	atomic_clear(&mode_error);
	atomic_clear(&location_error);
	/* End a live session and drain terminal notifications before the next case. */
	if (modem_callback != NULL) {
		inject_registration(LTE_LC_NW_REG_REGISTRATION_DENIED);
	}
	k_sleep(K_MSEC(30));
	while (zbus_sub_wait_msg(&network_test_subscriber, &channel, &message, K_NO_WAIT) == 0) {
	}
}

ZTEST(network_lifecycle, test_init_waits_for_explicit_request)
{
	zassert_equal(attaches_at_init, 0);
	zassert_equal(mode_changes_at_init, 0);
	assert_no_event();
}

ZTEST(network_lifecycle, test_home_registration_carries_snapshot_and_identification)
{
	const atomic_val_t iccid_before = atomic_get(&iccid_queries);
	const atomic_val_t firmware_before = atomic_get(&firmware_queries);
	const atomic_val_t attach_before = atomic_get(&attach_calls);
	const atomic_val_t location_before = atomic_get(&location_commands);
	const uint32_t request_id = start_attach(ATTACH_TIMEOUT_MS);
	const struct lte_lc_evt mode = {
		.type = LTE_LC_EVT_LTE_MODE_UPDATE,
		.lte_mode = LTE_LC_LTE_MODE_LTEM,
	};
	const struct lte_lc_evt cell = {
		.type = LTE_LC_EVT_CELL_UPDATE,
		/* LTE-LC guarantees only id/tac in this event, never infer other fields. */
		.cell = {.id = 0x1234, .tac = 0x5678, .mcc = 724, .mnc = 99, .earfcn = 1234},
	};

	zassert_equal(atomic_get(&attach_calls), attach_before + 1);
	zassert_equal(atomic_get(&iccid_queries), iccid_before + 1);
	zassert_equal(atomic_get(&firmware_queries), firmware_before + 1);
	zassert_true(first_iccid_at_ms >= uicc_activated_at_ms +
		     CONFIG_APP_SIM_READY_DELAY_MS,
		     "ICCID queried before the configured UICC readiness delay elapsed");
	zassert_equal(configured_mode, LTE_LC_SYSTEM_MODE_LTEM);
	zassert_equal(configured_preference, LTE_LC_SYSTEM_MODE_PREFER_AUTO);
#if defined(CONFIG_APP_NETWORK_SET_GNSS_LOCATION)
	zassert_equal(atomic_get(&location_commands), location_before + 1);
	zassert_equal(location_commands_at_attach, location_before + 1,
		      "GNSS position must be saved before attempting attach");
	zassert_str_equal(last_location_command,
			  "AT%LOCATION=2,\"-3.119027\",\"-60.021731\",\"42.6\",9,300");
#else
	zassert_equal(atomic_get(&location_commands), location_before);
	zassert_equal(location_commands_at_attach, location_before);
#endif
	inject_registration(LTE_LC_NW_REG_SEARCHING);
	assert_no_event();
	modem_callback(&mode);
	modem_callback(&cell);
	k_sleep(K_MSEC(20));
	inject_registration(LTE_LC_NW_REG_REGISTERED_HOME);
	const struct network_msg connected = receive_event(NETWORK_CONNECTED, request_id);

	zassert_equal(connected.error, 0);
	zassert_equal(connected.registration, LTE_LC_NW_REG_REGISTERED_HOME);
	zassert_equal(connected.lte_mode, LTE_LC_LTE_MODE_LTEM);
	zassert_equal(connected.cell.id, cell.cell.id);
	zassert_equal(connected.cell.tac, cell.cell.tac);
	zassert_equal(connected.cell.mcc, 0);
	zassert_equal(connected.cell.mnc, 0);
	zassert_equal(connected.cell.earfcn, 0);
	zassert_true(connected.elapsed_ms >= 20);
	zassert_true(connected.elapsed_ms < ATTACH_TIMEOUT_MS);
	zassert_true(atomic_get(&registered_queries) > 0);
}

ZTEST(network_lifecycle, test_roaming_idle_and_recovery_keep_session)
{
	const uint32_t request_id = start_attach(ATTACH_TIMEOUT_MS);
	const atomic_val_t attach_count = atomic_get(&attach_calls);

	inject_registration(LTE_LC_NW_REG_REGISTERED_ROAMING);
	const struct network_msg connected = receive_event(NETWORK_CONNECTED, request_id);

	zassert_equal(connected.registration, LTE_LC_NW_REG_REGISTERED_ROAMING);
	const struct lte_lc_evt rrc_idle = {
		.type = LTE_LC_EVT_RRC_UPDATE,
		.rrc_mode = LTE_LC_RRC_MODE_IDLE,
	};
	const struct lte_lc_evt cell = {
		.type = LTE_LC_EVT_CELL_UPDATE,
		.cell = {.id = 0xABCD, .tac = 0x1234},
	};

	modem_callback(&rrc_idle);
	modem_callback(&cell);
	assert_no_event();
	inject_registration(LTE_LC_NW_REG_SEARCHING);
	const struct network_msg lost = receive_event(NETWORK_DISCONNECTED, request_id);

	zassert_equal(lost.registration, LTE_LC_NW_REG_SEARCHING);
	inject_registration(LTE_LC_NW_REG_REGISTERED_HOME);
	const struct network_msg recovered = receive_event(NETWORK_CONNECTED, request_id);

	zassert_equal(recovered.registration, LTE_LC_NW_REG_REGISTERED_HOME);
	zassert_equal(atomic_get(&attach_calls), attach_count);
	zassert_equal(recovered.cell.id, cell.cell.id);
}

ZTEST(network_lifecycle, test_timeout_stops_radio_and_ignores_old_registration)
{
	const atomic_val_t offline_before = atomic_get(&offline_calls);
	const uint32_t first_id = start_attach(CONFIG_APP_SIM_READY_DELAY_MS + 40U);
	const struct network_msg timed_out = receive_event(NETWORK_TIMEOUT, first_id);

	zassert_equal(timed_out.error, -ETIMEDOUT);
	zassert_true(atomic_get(&offline_calls) > offline_before);
	inject_registration(LTE_LC_NW_REG_REGISTERED_HOME);
	assert_no_event();
	const uint32_t next_id = start_attach(ATTACH_TIMEOUT_MS);

	zassert_not_equal(next_id, first_id);
	assert_no_event();
	inject_registration(LTE_LC_NW_REG_REGISTERED_HOME);
	(void)receive_event(NETWORK_CONNECTED, next_id);
}

ZTEST(network_lifecycle, test_second_request_does_not_abort_active_attach)
{
	const uint32_t active_id = start_attach(ATTACH_TIMEOUT_MS);
	const atomic_val_t attach_before = atomic_get(&attach_calls);
	const uint32_t rejected_id = publish_connect(1);
	const struct network_msg rejected = receive_event(NETWORK_ERROR, rejected_id);

	zassert_equal(rejected.error, -EBUSY);
	zassert_equal(atomic_get(&attach_calls), attach_before);
	inject_registration(LTE_LC_NW_REG_REGISTERED_HOME);
	(void)receive_event(NETWORK_CONNECTED, active_id);
	/* The rejected request must not replace the active session's timeout. */
	inject_registration(LTE_LC_NW_REG_SEARCHING);
	(void)receive_event(NETWORK_DISCONNECTED, active_id);
	assert_no_event();
	inject_registration(LTE_LC_NW_REG_REGISTERED_HOME);
	(void)receive_event(NETWORK_CONNECTED, active_id);
}

ZTEST(network_lifecycle, test_uicc_failure_is_terminal)
{
	const uint32_t request_id = start_attach(ATTACH_TIMEOUT_MS);

	inject_registration(LTE_LC_NW_REG_UICC_FAIL);
	const struct network_msg failure = receive_event(NETWORK_ERROR, request_id);

	zassert_not_equal(failure.error, 0);
	zassert_equal(failure.registration, LTE_LC_NW_REG_UICC_FAIL);
	inject_registration(LTE_LC_NW_REG_REGISTERED_HOME);
	assert_no_event();
}

ZTEST(network_lifecycle, test_unsupported_ltem_mode_does_not_start_attach)
{
	const atomic_val_t attach_before = atomic_get(&attach_calls);

	atomic_set(&mode_error, -ENOTSUP);
	const uint32_t request_id = publish_connect(ATTACH_TIMEOUT_MS);
	const struct network_msg failure = receive_event(NETWORK_ERROR, request_id);

	zassert_equal(failure.error, -ENOTSUP);
	zassert_equal(atomic_get(&attach_calls), attach_before);
}

#if defined(CONFIG_APP_NETWORK_SET_GNSS_LOCATION)
ZTEST(network_lifecycle, test_location_at_error_prevents_attach)
{
	/* The modem AT API returns both negative transport errors and positive
	 * encoded AT errors; neither is successful storage of the GNSS position.
	 */
	const int errors[] = {-EFAULT, 65536};

	for (size_t i = 0; i < ARRAY_SIZE(errors); i++) {
		const atomic_val_t attach_before = atomic_get(&attach_calls);
		const atomic_val_t location_before = atomic_get(&location_commands);

		atomic_set(&location_error, errors[i]);
		const uint32_t request_id = publish_connect(ATTACH_TIMEOUT_MS);
		const struct network_msg failure = receive_event(NETWORK_ERROR, request_id);

		zassert_equal(failure.error, errors[i]);
		zassert_equal(atomic_get(&location_commands), location_before + 1);
		zassert_equal(atomic_get(&attach_calls), attach_before);
		inject_registration(LTE_LC_NW_REG_REGISTERED_HOME);
		assert_no_event();
	}
}
#endif

ZTEST_SUITE(network_lifecycle, NULL, suite_setup, before_each, after_each, NULL);
