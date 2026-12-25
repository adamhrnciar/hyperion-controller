// SPDX-License-Identifier: GPL-3.0-or-later
// FlySky iBUS (the receiver's "servo" output) on UART0 RX (RC_RX = GPIO1), 115200 baud 8N1,
// decoded in the UART IRQ. One-way: the RC_TX pad is not used.

#include "rc_input.h"

#include "config.h"
#include "core/ibus.h"
#include "pins.h"

#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/uart.h"
#include "pico/time.h"

#define IBUS_UART uart0
#define IBUS_BAUD 115200

#if RC_CH_ARM < 0
#define ARM_CH_MASK 0u
#else
#define ARM_CH_MASK (1u << RC_CH_ARM)
#endif
#define USED_CH_MASK ((1u << RC_CH_STEER) | (1u << RC_CH_THROTTLE) | (1u << RC_CH_WEAPON) | ARM_CH_MASK)

static ibus_parser_t parser;

static void ibus_uart_irq(void) {
    while (uart_is_readable(IBUS_UART)) {
        uint8_t b = (uint8_t)uart_getc(IBUS_UART);
        rc_frame_t f;
        if (ibus_parser_feed(&parser, b, time_us_32(), &f)) {
            rc_input_publish(&f, time_us_64());
        }
    }
    rc_input_count_errors(parser.errors);
}

void ibus_rx_init(void) {
    ibus_parser_init(&parser, USED_CH_MASK);
    uart_init(IBUS_UART, IBUS_BAUD);
    uart_set_format(IBUS_UART, 8, 1, UART_PARITY_NONE);
    uart_set_hw_flow(IBUS_UART, false, false);
    uart_set_fifo_enabled(IBUS_UART, true);
    gpio_set_function(PIN_RC_RX, GPIO_FUNC_UART);
    gpio_pull_up(PIN_RC_RX);    // idle high; no receiver = no start bits

    irq_set_exclusive_handler(UART0_IRQ, ibus_uart_irq);
    irq_set_enabled(UART0_IRQ, true);
    uart_set_irq_enables(IBUS_UART, true, false);
}
