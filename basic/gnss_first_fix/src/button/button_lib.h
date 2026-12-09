/* SPDX-License-Identifier: Apache-2.0 */

#ifndef GNSS_FIRST_FIX_BUTTON_LIB_H_
#define GNSS_FIRST_FIX_BUTTON_LIB_H_

#include <stdint.h>
#include <zephyr/zbus/zbus.h>

enum button_event_type
{
    BUTTON_EVENT_PRESSED,
};

struct button_msg
{
    enum button_event_type type;
    uint8_t button_number;
    int64_t timestamp_ms;
};

ZBUS_CHAN_DECLARE(BUTTON_CHAN);

/** Configure button 1 (sw0), edge IRQs and delayed-work debounce. */
int button_lib_init(void);

#endif /* GNSS_FIRST_FIX_BUTTON_LIB_H_ */
