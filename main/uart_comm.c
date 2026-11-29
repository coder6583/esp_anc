/**
  * @file    uart_comm.c
  * @brief   Nonblocking text link to the PC over the ESP32-S3 USB Serial/JTAG port.
  *
  * Port of the STM32 USART1 + DMA version. The USB Serial/JTAG driver keeps a TX ring
  * buffer that its interrupt drains into the USB FIFO, which plays the part of the
  * STM32's TX DMA: uart_send() copies a whole message in or refuses it, and never
  * waits. stdout is routed through the same driver, so ESP_LOG lines and messages
  * sent here each arrive whole.
  */
#include "uart_comm.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_timer.h"

/* The ring buffer holds a few spectrum lines (1 KB each), so a burst of messages
 * from one main-loop pass fits while the host drains it at USB speed. */
#define UART_TX_RING_SIZE   4096U
#define UART_RX_RING_SIZE   256U
#define UART_RX_CHUNK       32U
#define UART_TEST_PERIOD_MS 100U

volatile UART_Stats uart_stats;
volatile uint8_t uart_test_periodic = 0;   /* 1 on the STM32; off so the monitor stays readable */
volatile uint8_t uart_test_echo = 1;

static uint8_t tx_full;           /* the last uart_send() found no room */
static uart_line_handler_t line_handler;

/* RX: bytes are assembled into lines in rx_line. */
static char rx_line[UART_RX_LINE_MAX];
static uint32_t rx_len;
static uint8_t rx_discarding;     /* current line overflowed; skip to the next newline */

/* Main-loop state. */
static uint8_t echo_buf[UART_TX_BUF_SIZE];
static size_t echo_len;           /* nonzero while an echo is waiting for room */
static uint32_t test_count;
static uint32_t test_last_ms;

static uint32_t now_ms(void)
{
  return (uint32_t)(esp_timer_get_time() / 1000);
}

bool uart_comm_init(void)
{
  usb_serial_jtag_driver_config_t cfg = {
    .tx_buffer_size = UART_TX_RING_SIZE,
    .rx_buffer_size = UART_RX_RING_SIZE,
  };
  esp_err_t err = usb_serial_jtag_driver_install(&cfg);
  if (err != ESP_OK)
  {
    uart_stats.uart_errors++;
    uart_stats.last_error = (uint32_t)err;
    return false;
  }
  /* stdout (ESP_LOG, printf) through the driver too, instead of the ROM routine that
   * writes the FIFO directly and would interleave with the ring buffer. */
  usb_serial_jtag_vfs_use_driver();
  test_last_ms = now_ms();
  return true;
}

void uart_set_line_handler(uart_line_handler_t handler)
{
  line_handler = handler;
}

bool uart_send(const uint8_t *data, size_t length)
{
  if (length == 0U || length > UART_TX_BUF_SIZE)
  {
    uart_stats.tx_errors++;
    return false;
  }
  /* The ring buffer takes the whole message or none of it; 0 ticks = never wait. */
  if (usb_serial_jtag_write_bytes(data, length, 0) != (int)length)
  {
    tx_full = 1;
    uart_stats.tx_busy++;
    return false;
  }
  tx_full = 0;
  uart_stats.tx_started++;
  return true;
}

bool uart_tx_busy(void)
{
  return tx_full != 0U;
}

size_t uart_format_uint(uint8_t *buf, uint32_t value)
{
  char digits[10];
  size_t d = 0;
  size_t n = 0;

  do
  {
    digits[d++] = (char)('0' + value % 10U);
    value /= 10U;
  } while (value != 0U);
  while (d > 0U)
  {
    buf[n++] = (uint8_t)digits[--d];
  }
  return n;
}

/* Write "<prefix><number>\r\n" to buf; returns the length. */
static size_t format_number_line(uint8_t *buf, const char *prefix, uint32_t value)
{
  size_t n = strlen(prefix);

  memcpy(buf, prefix, n);
  n += uart_format_uint(&buf[n], value);
  buf[n++] = '\r';
  buf[n++] = '\n';
  return n;
}

/* A finished line: to the handler, or queued as an echo. */
static void handle_line(const char *line)
{
  uart_stats.rx_lines++;
  if (line_handler != NULL)
  {
    line_handler(line);
  }
  else if (uart_test_echo && echo_len == 0U)
  {
    size_t len = strlen(line);
    memcpy(echo_buf, "echo: ", 6);
    memcpy(&echo_buf[6], line, len);
    echo_buf[6 + len] = '\r';
    echo_buf[7 + len] = '\n';
    echo_len = len + 8U;
  }
}

void uart_comm_poll(void)
{
  /* Received bytes (0 ticks: only what has already arrived). */
  uint8_t chunk[UART_RX_CHUNK];
  int got;
  while ((got = usb_serial_jtag_read_bytes(chunk, sizeof(chunk), 0)) > 0)
  {
    for (int i = 0; i < got; i++)
    {
      char c = (char)chunk[i];
      /* Either CR or LF ends a line: some terminals (the VS Code monitor) send only CR
       * for Enter. A CR LF pair gives an empty second line, which is ignored below
       * (rx_len == 0). */
      if (c == '\r' || c == '\n')
      {
        if (rx_discarding)
        {
          rx_discarding = 0;
        }
        else if (rx_len > 0U)
        {
          rx_line[rx_len] = '\0';
          handle_line(rx_line);
        }
        rx_len = 0;
      }
      else if (!rx_discarding)
      {
        if (rx_len < UART_RX_LINE_MAX - 1U)
        {
          rx_line[rx_len++] = c;
        }
        else
        {
          rx_discarding = 1;
          rx_len = 0;
          uart_stats.rx_overflows++;
        }
      }
    }
  }

  /* Echoes are kept until there is room; they are retried on later polls. */
  if (echo_len != 0U && uart_send(echo_buf, echo_len))
  {
    echo_len = 0;
  }

  /* Periodic test message. If there is no room this period is skipped, not delayed. */
  uint32_t now = now_ms();
  if (uart_test_periodic && (now - test_last_ms) >= UART_TEST_PERIOD_MS)
  {
    test_last_ms = now;
    uint8_t msg[40];
    size_t len = format_number_line(msg, "STM32 UART test: ", test_count + 1U);
    if (uart_send(msg, len))
    {
      test_count++;
    }
  }
}
