// SPDX-License-Identifier: GPL-3.0-or-later
// CRSF on UART0 (RC_TX = GPIO0, RC_RX = GPIO1), 420000 baud 8N1, decoded in the UART IRQ.
// TX sends battery telemetry to the receiver, which passes it on to the transmitter.

#include "rc_input.h"

#include "core/crsf.h"
#include "pins.h"

#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/uart.h"
#include "pico/time.h"

#define CRSF_UART uart0
#define CRSF_BAUD 420000

static crsf_parser_t parser;

static void crsf_uart_irq(void) {
    while (uart_is_readable(CRSF_UART)) {
        uint8_t b = (uint8_t)uart_getc(CRSF_UART);
        rc_frame_t f;
        switch (crsf_parser_feed(&parser, b, time_us_32(), &f)) {
        case CRSF_GOT_RC:
            rc_input_publish(&f, time_us_64());
            break;
        case CRSF_GOT_LINK:
            if (parser.uplink_lq == 0) {
                rc_input_link_lost();   // channel frames may have stopped: do not wait for the timeout
            }
            break;
        case CRSF_NONE:
            break;
        }
    }
    rc_input_count_errors(parser.errors);
}

// One 12-byte frame takes 0.3 ms on the wire. At a few frames per second the 32-byte FIFO is
// always empty here, so this only fills the FIFO and returns.
void crsf_send_battery(uint32_t vbat_mv, uint32_t motor_ma) {
    uint8_t frame[CRSF_BATTERY_FRAME_LEN];
    crsf_battery_frame(frame, vbat_mv, motor_ma);
    for (int i = 0; i < CRSF_BATTERY_FRAME_LEN && uart_is_writable(CRSF_UART); i++) {
        uart_putc_raw(CRSF_UART, (char)frame[i]);
    }
}

void crsf_rx_init(void) {
    crsf_parser_init(&parser);
    uart_init(CRSF_UART, CRSF_BAUD);
    uart_set_format(CRSF_UART, 8, 1, UART_PARITY_NONE);
    uart_set_hw_flow(CRSF_UART, false, false);
    uart_set_fifo_enabled(CRSF_UART, true);
    gpio_set_function(PIN_RC_TX, GPIO_FUNC_UART);
    gpio_set_function(PIN_RC_RX, GPIO_FUNC_UART);
    gpio_pull_up(PIN_RC_RX);    // idle high; no receiver = no start bits

    irq_set_exclusive_handler(UART0_IRQ, crsf_uart_irq);
    irq_set_enabled(UART0_IRQ, true);
    uart_set_irq_enables(CRSF_UART, true, false);
}
