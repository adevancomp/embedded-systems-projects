/* SPDX-License-Identifier: Apache-2.0 */

#ifndef LOCATION_TEST_LTE_LC_H_
#define LOCATION_TEST_LTE_LC_H_

/* Narrow test seam; values match the NCS 3.2.4 API used by production code. */
enum lte_lc_system_mode {
	LTE_LC_SYSTEM_MODE_GPS = 3,
};

enum lte_lc_system_mode_preference {
	LTE_LC_SYSTEM_MODE_PREFER_AUTO = 0,
};

enum lte_lc_func_mode {
	LTE_LC_FUNC_MODE_OFFLINE = 4,
	LTE_LC_FUNC_MODE_ACTIVATE_GNSS = 31,
};

int lte_lc_system_mode_set(enum lte_lc_system_mode mode,
			 enum lte_lc_system_mode_preference preference);
int lte_lc_func_mode_set(enum lte_lc_func_mode mode);

#endif /* LOCATION_TEST_LTE_LC_H_ */
