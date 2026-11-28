/**
  * @file    uart_comm.h
  * @brief   Nonblocking text link to the PC.
  *
  * STM32 version: USART1 over the ST-LINK virtual COM port. ESP32-S3 version: the
  * USB Serial/JTAG port on the USB-C connector (the same port as idf.py monitor and
  * the ESP_LOG output), at any baud rate (it is USB, the setting is ignored).
  *
  * Same API as the STM32 version. Everything here is called from the main loop.
  * Received text is collected into newline-terminated lines (CR is ignored); each
  * finished line goes to the line handler if one is set, or is echoed.
  */
#ifndef UART_COMM_H
#define UART_COMM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define UART_TX_BUF_SIZE   1100U  /* largest message uart_send() accepts (fits one spectrum line) */
#define UART_RX_LINE_MAX   64U    /* longest command line, including the terminator */

typedef struct
{
  uint32_t tx_started;     /* messages queued for sending */
  uint32_t tx_busy;        /* uart_send() refused because there was no room */
  uint32_t tx_errors;      /* uart_send() given a bad length */
  uint32_t rx_lines;       /* complete lines received */
  uint32_t rx_overflows;   /* lines longer than UART_RX_LINE_MAX, discarded */
  uint32_t rx_dropped;     /* not used on the ESP32 (lines are handled as they arrive) */
  uint32_t uart_errors;    /* driver errors */
  uint32_t last_error;     /* last esp_err_t from the driver */
} UART_Stats;

extern volatile UART_Stats uart_stats;

/* Test features:
 * uart_test_periodic sends "STM32 UART test: N" every 100 ms (the text is kept so
 * Tests/uart_test.py still recognises it), uart_test_echo answers each received line
 * with "echo: <line>". */
extern volatile uint8_t uart_test_periodic;
extern volatile uint8_t uart_test_echo;

/* Called from uart_comm_poll() with each received line (no line terminator). */
typedef void (*uart_line_handler_t)(const char *line);

/* Install the USB Serial/JTAG driver and route stdout (ESP_LOG, printf) through it,
 * so log lines and uart_send() messages never interleave mid-line.
 * Returns false if the driver could not be installed. */
bool uart_comm_init(void);

/* Handle received lines with handler instead of the echo (NULL = echo again). */
void uart_set_line_handler(uart_line_handler_t handler);

/* Queue data for sending. Never waits and never sends part of a message.
 * Returns false if length is 0 or larger than UART_TX_BUF_SIZE, or there is no room
 * (the host is not reading fast enough, or nothing is connected). */
bool uart_send(const uint8_t *data, size_t length);

/* True when the last uart_send() found no room. On the STM32 this meant "a DMA transfer
 * is in progress"; here the driver buffers several messages, so callers that wait for
 * !uart_tx_busy() before sending simply retry until there is room. */
bool uart_tx_busy(void);

/* Write value as decimal digits (no terminator) and return the number written (1..10). */
size_t uart_format_uint(uint8_t *buf, uint32_t value);

/* Call often from the main loop: handles received lines and the test messages. */
void uart_comm_poll(void);

#endif /* UART_COMM_H */
