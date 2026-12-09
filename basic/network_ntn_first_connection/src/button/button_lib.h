/* SPDX-License-Identifier: Apache-2.0 */

#ifndef NETWORK_NTN_FIRST_CONNECTION_BUTTON_LIB_H_
#define NETWORK_NTN_FIRST_CONNECTION_BUTTON_LIB_H_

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

#endif /* NETWORK_NTN_FIRST_CONNECTION_BUTTON_LIB_H_ */
