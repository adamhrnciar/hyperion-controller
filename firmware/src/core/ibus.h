// SPDX-License-Identifier: GPL-3.0-or-later
// FlySky iBUS servo frame parser. Portable, no SDK dependency.
//
// Frame: 32 bytes at 115200 baud 8N1, not inverted, about every 7 ms.
//   [0] 0x20 length, [1] 0x40 command, [2..29] 14 x 16-bit little-endian channels,
//   [30..31] 0xFFFF minus the sum of bytes 0..29, little-endian
//   Channel bits 0..11 are the pulse width in us. Bits 12..15 are 0, or carry channels
//   15..18 on newer receivers (4 bits in each of three slots per channel).
// Frames are re-synchronised on the inter-frame gap, like SBUS.
//
// iBUS has no failsafe flag. A FlySky receiver that loses the transmitter keeps sending
// frames, with the failsafe values set on the transmitter or, without them, the last stick
// positions. The second case cannot be detected here. What can be detected is reported as
// failsafe: a channel in use outside the servo range, and upper bits that are neither 0
// nor a channel (some receivers signal failsafe that way; ArduPilot checks the same bits).

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "rc.h"

#define IBUS_FRAME_LEN  32
#define IBUS_LENGTH     0x20
#define IBUS_COMMAND    0x40
#define IBUS_CHANNELS   14
#define IBUS_GAP_US     1500u   // bytes arrive up to 350 us apart (UART FIFO), frames >= 4 ms apart
#define IBUS_MIN_US     800
#define IBUS_MAX_US     2200

typedef struct {
    uint8_t buf[IBUS_FRAME_LEN];
    uint8_t pos;            // IBUS_SYNC_LOST while waiting for the next gap
    bool started;
    uint32_t last_byte_us;
    uint16_t used_mask;     // bit n: channel n+1 is used and must be in the servo range
    uint32_t frames;        // good frames
    uint32_t errors;        // header, checksum and truncated-frame errors
} ibus_parser_t;

void ibus_parser_init(ibus_parser_t *p, uint16_t used_mask);

// Feed one byte with its receive timestamp. Returns true and fills *out when a complete
// frame with a correct checksum has been decoded.
bool ibus_parser_feed(ibus_parser_t *p, uint8_t byte, uint32_t now_us, rc_frame_t *out);
