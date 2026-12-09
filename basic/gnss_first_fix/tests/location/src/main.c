/* SPDX-License-Identifier: Apache-2.0 */

#include <errno.h>
#include <string.h>
#include <modem/lte_lc.h>
#include <modem/nrf_modem_lib.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/ztest.h>

#include "location/location_lib.h"

#define EVENT_WAIT K_SECONDS(2)
#define SEARCH_TIMEOUT_MS 1500U

static nrf_modem_gnss_event_handler_type_t modem_callback;
static struct nrf_modem_gnss_pvt_data_frame driver_pvt;
K_MUTEX_DEFINE(driver_pvt_lock);

static atomic_t driver_running;
static atomic_t starts;
static atomic_t stops;
static atomic_t deletes;
static atomic_t last_delete_mask;
static atomic_t final_while_running;
static unsigned int modem_initializations;
static enum lte_lc_system_mode configured_mode;
static enum lte_lc_system_mode_preference configured_preference;
static enum lte_lc_func_mode last_functional_mode;
static uint16_t configured_interval;
static uint16_t configured_retry;
static uint16_t configured_nmea;
static uint8_t configured_power_mode;
static uint8_t configured_use_case;
static atomic_val_t starts_immediately_after_init;
static uint32_t next_request_id = 1;

ZBUS_MSG_SUBSCRIBER_DEFINE(location_test_subscriber);

static void observe_result(const struct zbus_channel *channel)
{
	const struct location_msg *message = zbus_chan_const_msg(channel);

	if ((message->type == LOCATION_FIX_ACQUIRED ||
	     message->type == LOCATION_SEARCH_TIMEOUT) && atomic_get(&driver_running)) {
		atomic_inc(&final_while_running);
	}
}

ZBUS_LISTENER_DEFINE(result_order_listener, observe_result);
ZBUS_CHAN_ADD_OBS(LOCATION_CHAN, result_order_listener, 0);
ZBUS_CHAN_ADD_OBS(LOCATION_CHAN, location_test_subscriber, 1);

/* The GNSS header/PVT type are real. Only the transport below is replaced. */
int nrf_modem_lib_init(void)
{
	modem_initializations++;
	return 0;
}

int lte_lc_system_mode_set(enum lte_lc_system_mode mode,
			 enum lte_lc_system_mode_preference preference)
{
	configured_mode = mode;
	configured_preference = preference;
	return 0;
}

int lte_lc_func_mode_set(enum lte_lc_func_mode mode)
{
	last_functional_mode = mode;
	return 0;
}

int32_t nrf_modem_gnss_event_handler_set(nrf_modem_gnss_event_handler_type_t handler)
{
	modem_callback = handler;
	return 0;
}

int32_t nrf_modem_gnss_nmea_mask_set(uint16_t mask)
{
	configured_nmea = mask;
	return 0;
}

int32_t nrf_modem_gnss_fix_interval_set(uint16_t interval)
{
	configured_interval = interval;
	return 0;
}

int32_t nrf_modem_gnss_fix_retry_set(uint16_t retry)
{
	configured_retry = retry;
	return 0;
}

int32_t nrf_modem_gnss_power_mode_set(uint8_t mode)
{
	configured_power_mode = mode;
	return 0;
}

int32_t nrf_modem_gnss_use_case_set(uint8_t use_case)
{
	configured_use_case = use_case;
	return 0;
}

int32_t nrf_modem_gnss_nv_data_delete(uint32_t delete_mask)
{
	if (atomic_get(&driver_running)) {
		return -EBUSY;
	}
	atomic_set(&last_delete_mask, delete_mask);
	atomic_inc(&deletes);
	return 0;
}

int32_t nrf_modem_gnss_start(void)
{
	if (!atomic_cas(&driver_running, 0, 1)) {
		return -EBUSY;
	}
	atomic_inc(&starts);
	return 0;
}

int32_t nrf_modem_gnss_stop(void)
{
	if (!atomic_cas(&driver_running, 1, 0)) {
		return -EALREADY;
	}
	atomic_inc(&stops);
	return 0;
}

int32_t nrf_modem_gnss_read(void *buffer, int32_t size, int type)
{
	if (type != NRF_MODEM_GNSS_DATA_PVT || size != (int32_t)sizeof(driver_pvt)) {
		return -EINVAL;
	}
	if (!atomic_get(&driver_running)) {
		return -EACCES;
	}
	int err = k_mutex_lock(&driver_pvt_lock, K_MSEC(100));

	if (err != 0) {
		return err;
	}
	memcpy(buffer, &driver_pvt, sizeof(driver_pvt));
	k_mutex_unlock(&driver_pvt_lock);
	return 0;
}

static struct nrf_modem_gnss_pvt_data_frame sample_fix(void)
{
	return (struct nrf_modem_gnss_pvt_data_frame) {
		.flags = NRF_MODEM_GNSS_PVT_FLAG_FIX_VALID,
		.latitude = -3.119027,
		.longitude = -60.021731,
		.altitude = 42.5f,
		.accuracy = 8.5f,
		.datetime = {
			.year = 2026, .month = 12, .day = 8,
			.hour = 14, .minute = 30, .seconds = 15, .ms = 250,
		},
		.sv = {
			{.sv = 1, .cn0 = 380, .flags = NRF_MODEM_GNSS_SV_FLAG_USED_IN_FIX},
		},
	};
}

static void inject_fix(void)
{
	const struct nrf_modem_gnss_pvt_data_frame fix = sample_fix();

	zassert_ok(k_mutex_lock(&driver_pvt_lock, K_MSEC(100)));
	driver_pvt = fix;
	k_mutex_unlock(&driver_pvt_lock);
	zassert_not_null(modem_callback);
	modem_callback(NRF_MODEM_GNSS_EVT_FIX);
}

static struct location_msg receive_event(enum location_event_type type, uint32_t request_id)
{
	const struct zbus_channel *channel;
	struct location_msg message;
	int err = zbus_sub_wait_msg(&location_test_subscriber, &channel, &message, EVENT_WAIT);

	zassert_ok(err, "Missing event=%d for request=%u: %d", type, request_id, err);
	zassert_equal_ptr(channel, &LOCATION_CHAN);
	zassert_equal(message.type, type);
	zassert_equal(message.request_id, request_id);
	return message;
}

static uint32_t start_search(uint32_t timeout_ms)
{
	const uint32_t request_id = next_request_id++;
	const struct location_cmd_msg command = {
		.type = LOCATION_CMD_COLD_START,
		.request_id = request_id,
		.timeout_ms = timeout_ms,
	};

	zassert_ok(zbus_chan_pub(&LOCATION_CMD_CHAN, &command, K_MSEC(100)));
	const struct location_msg started = receive_event(LOCATION_SEARCH_STARTED, request_id);

	zassert_equal(started.error, 0);
	zassert_equal(started.ttff_ms, -1);
	return request_id;
}

static void *suite_setup(void)
{
	zassert_ok(location_lib_init());
	starts_immediately_after_init = atomic_get(&starts);
	return NULL;
}

static void before_each(void *fixture)
{
	const struct zbus_channel *channel;
	struct location_msg message;

	ARG_UNUSED(fixture);
	zassert_false(atomic_get(&driver_running), "Previous search still active");
	while (zbus_sub_wait_msg(&location_test_subscriber, &channel, &message, K_NO_WAIT) == 0) {
	}
	atomic_clear(&final_while_running);
}

static void after_each(void *fixture)
{
	ARG_UNUSED(fixture);
	/* Bounded cleanup also lets subsequent cases run after an assertion failure. */
	if (atomic_get(&driver_running)) {
		inject_fix();
		const struct zbus_channel *channel;
		struct location_msg message;

		(void)zbus_sub_wait_msg(&location_test_subscriber, &channel, &message, EVENT_WAIT);
	}
}

ZTEST(location_lifecycle, test_init_configures_standalone_without_starting)
{
	zassert_equal(modem_initializations, 1);
	zassert_equal(starts_immediately_after_init, 0);
	zassert_not_null(modem_callback);
	zassert_equal(configured_mode, LTE_LC_SYSTEM_MODE_GPS);
	zassert_equal(configured_preference, LTE_LC_SYSTEM_MODE_PREFER_AUTO);
	zassert_equal(last_functional_mode, LTE_LC_FUNC_MODE_ACTIVATE_GNSS);
	zassert_equal(configured_interval, 1);
	zassert_equal(configured_retry, 0);
	zassert_equal(configured_nmea, 0);
	zassert_equal(configured_power_mode, NRF_MODEM_GNSS_PSM_DISABLED);
	zassert_equal(configured_use_case, NRF_MODEM_GNSS_USE_CASE_MULTIPLE_HOT_START);
}

ZTEST(location_lifecycle, test_cold_start_reports_snapshot_after_stopping)
{
	const atomic_val_t stops_before = atomic_get(&stops);
	const atomic_val_t deletes_before = atomic_get(&deletes);
	const uint32_t request_id = start_search(SEARCH_TIMEOUT_MS);
	const uint32_t deleted = atomic_get(&last_delete_mask);
	const uint32_t cold_data = NRF_MODEM_GNSS_DELETE_EPHEMERIDES |
		NRF_MODEM_GNSS_DELETE_ALMANACS | NRF_MODEM_GNSS_DELETE_IONO_CORRECTION_DATA |
		NRF_MODEM_GNSS_DELETE_LAST_GOOD_FIX | NRF_MODEM_GNSS_DELETE_GPS_TOW |
		NRF_MODEM_GNSS_DELETE_GPS_WEEK | NRF_MODEM_GNSS_DELETE_UTC_DATA |
		NRF_MODEM_GNSS_DELETE_GPS_TOW_PRECISION;

	zassert_equal(atomic_get(&deletes), deletes_before + 1);
	zassert_equal(deleted & cold_data, cold_data);
	zassert_equal(deleted & NRF_MODEM_GNSS_DELETE_TCXO_OFFSET, 0);
	inject_fix();
	const struct location_msg result = receive_event(LOCATION_FIX_ACQUIRED, request_id);
	const struct nrf_modem_gnss_pvt_data_frame expected = sample_fix();

	/* Changing the driver's storage cannot change the received Zbus snapshot. */
	zassert_ok(k_mutex_lock(&driver_pvt_lock, K_MSEC(100)));
	memset(&driver_pvt, 0, sizeof(driver_pvt));
	k_mutex_unlock(&driver_pvt_lock);
	zassert_equal(result.error, 0);
	zassert_true(result.ttff_ms >= 0 && result.ttff_ms <= SEARCH_TIMEOUT_MS);
	zassert_equal(result.pvt.flags, expected.flags);
	zassert_equal(result.pvt.latitude, expected.latitude);
	zassert_equal(result.pvt.longitude, expected.longitude);
	zassert_equal(result.pvt.accuracy, expected.accuracy);
	zassert_equal(result.pvt.datetime.year, expected.datetime.year);
	zassert_equal(result.pvt.sv[0].cn0, expected.sv[0].cn0);
	zassert_false(atomic_get(&driver_running));
	zassert_equal(atomic_get(&stops), stops_before + 1);
	zassert_equal(atomic_get(&final_while_running), 0);
}

ZTEST(location_lifecycle, test_timeout_stops_and_allows_another_request)
{
	const atomic_val_t stops_before = atomic_get(&stops);
	const uint32_t timed_out_id = start_search(30);
	const struct location_msg timed_out =
		receive_event(LOCATION_SEARCH_TIMEOUT, timed_out_id);

	zassert_equal(timed_out.error, -ETIMEDOUT);
	zassert_equal(timed_out.ttff_ms, -1);
	zassert_false(atomic_get(&driver_running));
	zassert_equal(atomic_get(&stops), stops_before + 1);
	zassert_equal(atomic_get(&final_while_running), 0);

	const uint32_t retry_id = start_search(SEARCH_TIMEOUT_MS);

	zassert_not_equal(retry_id, timed_out_id);
	inject_fix();
	(void)receive_event(LOCATION_FIX_ACQUIRED, retry_id);
	zassert_false(atomic_get(&driver_running));
}

ZTEST(location_lifecycle, test_ttff_measures_each_search_independently)
{
	const uint32_t delays_ms[] = {60, 20};

	for (size_t i = 0; i < ARRAY_SIZE(delays_ms); i++) {
		const int64_t before_start = k_uptime_get();
		const uint32_t request_id = start_search(SEARCH_TIMEOUT_MS);
		const int64_t after_start = k_uptime_get();

		k_sleep(K_MSEC(delays_ms[i]));
		const int64_t before_fix = k_uptime_get();

		inject_fix();
		const int64_t after_fix = k_uptime_get();
		const struct location_msg result =
			receive_event(LOCATION_FIX_ACQUIRED, request_id);

		zassert_true(result.ttff_ms > 0);
		zassert_true(result.ttff_ms >= before_fix - after_start);
		zassert_true(result.ttff_ms <= after_fix - before_start);
		zassert_false(atomic_get(&driver_running));
		if (i == 0) {
			/* Time spent with a known fix must not enter the next TTFF. */
			k_sleep(K_MSEC(120));
		}
	}
}

ZTEST(location_lifecycle, test_first_valid_snapshot_survives_newer_pvt)
{
	const uint32_t request_id = start_search(SEARCH_TIMEOUT_MS);
	const struct nrf_modem_gnss_pvt_data_frame first = sample_fix();
	struct nrf_modem_gnss_pvt_data_frame newer = first;

	newer.latitude = 41.902782;
	newer.longitude = 12.496366;
	newer.datetime.seconds++;
	/* Deterministically prevent the location thread from running between the
	 * first valid callback and a newer driver PVT/callback. No other fake source
	 * runs in interrupts; therefore these storage writes cannot race a reader.
	 */
	k_sched_lock();
	driver_pvt = first;
	modem_callback(NRF_MODEM_GNSS_EVT_FIX);
	driver_pvt = newer;
	modem_callback(NRF_MODEM_GNSS_EVT_PVT);
	k_sched_unlock();

	const struct location_msg result = receive_event(LOCATION_FIX_ACQUIRED, request_id);

	zassert_equal(result.pvt.latitude, first.latitude);
	zassert_equal(result.pvt.longitude, first.longitude);
	zassert_equal(result.pvt.datetime.seconds, first.datetime.seconds);
	zassert_true(result.ttff_ms >= 0 && result.ttff_ms <= SEARCH_TIMEOUT_MS);
	zassert_false(atomic_get(&driver_running));
	zassert_equal(atomic_get(&final_while_running), 0);
}

ZTEST(location_lifecycle, test_busy_command_does_not_cancel_active_request)
{
	const uint32_t active_id = start_search(SEARCH_TIMEOUT_MS);
	const atomic_val_t starts_before_busy = atomic_get(&starts);
	const atomic_val_t stops_before_busy = atomic_get(&stops);
	const struct location_cmd_msg second = {
		.type = LOCATION_CMD_COLD_START,
		.request_id = next_request_id++,
		.timeout_ms = SEARCH_TIMEOUT_MS,
	};

	zassert_ok(zbus_chan_pub(&LOCATION_CMD_CHAN, &second, K_MSEC(100)));
	const struct location_msg busy = receive_event(LOCATION_ERROR, second.request_id);

	zassert_equal(busy.error, -EBUSY);
	zassert_equal(atomic_get(&starts), starts_before_busy);
	zassert_equal(atomic_get(&stops), stops_before_busy);
	zassert_true(atomic_get(&driver_running));
	inject_fix();
	(void)receive_event(LOCATION_FIX_ACQUIRED, active_id);
	zassert_false(atomic_get(&driver_running));
	zassert_equal(atomic_get(&final_while_running), 0);
}

ZTEST_SUITE(location_lifecycle, NULL, suite_setup, before_each, after_each, NULL);
