// SPDX-License-Identifier: GPL-3.0-or-later
// printf waits for the USB host (up to PICO_STDIO_USB_STDOUT_TIMEOUT_US) when the send buffer
// (CFG_TUD_CDC_TX_BUFSIZE, both set in CMakeLists.txt) is full. Periodic output in a control
// loop asks first and skips the line instead.

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "tusb.h"

static inline bool console_has_room(uint32_t bytes) {
    return tud_cdc_write_available() >= bytes;
}
