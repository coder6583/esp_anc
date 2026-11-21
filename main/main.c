/*
 * esp_anc: Seeed Studio XIAO ESP32S3 + ADAU1372 codec
 *
 * Port of the STM32U575 ADAU1372 project (cube_test).
 *
 * I2S TDM with the ESP32 as clock master (MCLK out to the codec), then
 * ADAU1372_Init. The loop records 5 s from the mic on AIN0 (LED on), plays it
 * back on both outputs (LED off), and repeats. Mic levels are logged once a
 * second.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/i2s_tdm.h"
#include "esp_heap_caps.h"
#include "esp_log.h"

#include "adau1372.h"
#include "audio.h"

static const char *TAG = "esp_anc";

/* ---- Pins (XIAO label in brackets) ---- */
/* I2C to the codec control port. */
#define PIN_I2C_SDA     GPIO_NUM_5    /* D4 */
#define PIN_I2C_SCL     GPIO_NUM_6    /* D5 */
/* I2S TDM, ESP32 is clock master. */
#define PIN_I2S_MCLK    GPIO_NUM_1    /* D0 -> codec MCLKIN */
#define PIN_I2S_BCLK    GPIO_NUM_2    /* D1 -> codec BCLK */
#define PIN_I2S_WS      GPIO_NUM_4    /* D3 -> codec LRCLK (frame sync) */
#define PIN_I2S_DOUT    GPIO_NUM_7    /* D8 -> codec DAC_SDATA (serial in) */
#define PIN_I2S_DIN     GPIO_NUM_8    /* D9 <- codec ADC_SDATA0 (serial out 0) */
/* GPIO3 (D2) is a strapping pin, so it is left unused. */
/* Buttons, both active-low. */
#define PIN_PLAY_BTN    GPIO_NUM_9    /* D10, to GND, internal pull-up */
#define PIN_REC_BTN     GPIO_NUM_0    /* onboard BOOT button */
/* Onboard user LED (orange), active-low. */
#define PIN_LED         GPIO_NUM_21
#define LED_ON          0
#define LED_OFF         1

/* 100 kHz: the internal pull-ups (about 45 kohm) are too weak for 400 kHz. */
#define I2C_SCL_HZ      100000U
#define I2C_TIMEOUT_MS  50

/* ---- Audio format ----
 * TDM, 2 slots x 32 bits = 64 BCLK per frame, 24-bit data, MSB first, frame
 * sync a one-BCLK positive pulse one bit before slot 0. The STM32 used 4 slots;
 * only slots 0+1 are used in each direction, so 2 slots carry everything.
 *
 * MCLK is 256 x fs = 12.288 MHz, as on the STM32 (the codec divides by 1).
 * In full duplex IDF runs RX as an internal slave of TX, which needs
 * MCLK/BCLK >= 4: 2 slots x 32 bits gives BCLK = 3.072 MHz and exactly 4.
 * 4 slots would need MCLK/BCLK = 2, which IDF refuses (it raises MCLK
 * instead). At 24.576 MHz the GPIO edges were too slow to reach full swing
 * through the wire (scope: 0.6-2.6 V at the codec). */
#define AUDIO_RATE        48000U
#define AUDIO_MCLK_MULT   I2S_MCLK_MULTIPLE_256
#define AUDIO_MCLK_HZ     (AUDIO_RATE * 256U)
#define AUDIO_TDM_SLOTS   2U
/* 240 MHz PLL: 240 / 12.288 = 19 + 17/32, so the average MCLK is exact, and
 * the fractional-divider jitter (one source period, ~4.2 ns) is lower than
 * with the default 160 MHz source (~6.25 ns). */
#define AUDIO_CLK_SRC     I2S_CLK_SRC_PLL_240M

/* One block = 240 frames = 5 ms. The DMA buffers are the same size, and there
 * are 4 of them, so the loop can stall for up to ~15 ms (an I2C write, a log
 * line) before TX underruns. */
#define AUDIO_BLOCK_FRAMES 240U
#define AUDIO_DMA_DESC_NUM 4U
/* Only active slots go through DMA: 2 words per frame each way.
 * RX: AIN0, AIN1. TX: left, right. */
#define RX_CHANNELS        2U
#define TX_CHANNELS        2U

/* ---- Mics ----
 * MAX4466 boards (electret + op-amp, powered from their own VCC), each
 * through a series capacitor to block its mid-supply DC level. They do not
 * need the codec's MICBIAS. */
#define MIC_BIAS_ON     0   /* 1 = MICBIAS0/1 on, for bare electret capsules */
/* PGA gain for AIN0/AIN1, 0.75 dB steps: 0x00 = -12 dB (reset value, as on
 * the STM32), 0x10 = 0 dB, 0x3F = +35.25 dB. The MAX4466 already has 25x-125x
 * gain and a line-level output. */
#define MIC_PGA_GAIN    0x00

/* ---- Record/playback cycle ----
 * The recording is kept at half the frame rate (24 kHz, 16-bit), as on the
 * STM32: 5 s = 120000 samples = 240 KB in PSRAM. */
#define REC_SECONDS     5U
#define REC_RATE        24000U
#define REC_LEN         (REC_SECONDS * REC_RATE)

static i2c_master_bus_handle_t i2c_bus;
static ADAU1372_HandleTypeDef codec;
static i2s_chan_handle_t i2s_tx;
static i2s_chan_handle_t i2s_rx;

static uint32_t rx_buf[AUDIO_BLOCK_FRAMES * RX_CHANNELS];
static uint32_t tx_buf[AUDIO_BLOCK_FRAMES * TX_CHANNELS];

static void i2c_init(void)
{
  i2c_master_bus_config_t bus_cfg = {
    .i2c_port = -1,                     /* any free controller */
    .sda_io_num = PIN_I2C_SDA,
    .scl_io_num = PIN_I2C_SCL,
    .clk_source = I2C_CLK_SRC_DEFAULT,
    .glitch_ignore_cnt = 7,
    .flags.enable_internal_pullup = 1,
  };
  ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &i2c_bus));
}

/* Probe every 7-bit address and log the ones that ACK. */
static void i2c_scan(void)
{
  int found = 0;
  ESP_LOGI(TAG, "I2C scan (SDA=GPIO%d, SCL=GPIO%d):", PIN_I2C_SDA, PIN_I2C_SCL);
  for (uint16_t addr = 0x08; addr < 0x78; addr++)
  {
    if (i2c_master_probe(i2c_bus, addr, I2C_TIMEOUT_MS) == ESP_OK)
    {
      ESP_LOGI(TAG, "  device at 0x%02X%s", addr,
               (addr >= ADAU1372_I2C_ADDR_BASE && addr <= ADAU1372_I2C_ADDR_BASE + 3)
                 ? " (ADAU1372 range)" : "");
      found++;
    }
  }
  ESP_LOGI(TAG, "I2C scan done: %d device(s)", found);
}

/* Look for the codec at 0x3C-0x3F (ADDR0/ADDR1 strapping). Returns the
 * address, or 0 if nothing answered. */
static uint8_t codec_find(void)
{
  for (uint8_t addr = ADAU1372_I2C_ADDR_BASE; addr <= ADAU1372_I2C_ADDR_BASE + 3; addr++)
  {
    if (i2c_master_probe(i2c_bus, addr, I2C_TIMEOUT_MS) == ESP_OK)
    {
      return addr;
    }
  }
  return 0;
}

/* Preload every TX DMA buffer with zeros (so output starts silent), then
 * start TX and RX, which starts MCLK, BCLK and the frame sync. */
static void i2s_start(void)
{
  memset(tx_buf, 0, sizeof(tx_buf));
  size_t loaded;
  do
  {
    ESP_ERROR_CHECK(i2s_channel_preload_data(i2s_tx, tx_buf, sizeof(tx_buf), &loaded));
  } while (loaded == sizeof(tx_buf));
  ESP_ERROR_CHECK(i2s_channel_enable(i2s_tx));
  ESP_ERROR_CHECK(i2s_channel_enable(i2s_rx));
}

/* Replaces the STM32 SAI1 setup: one I2S port in TDM mode with TX and RX
 * sharing its clocks (full duplex). Starts MCLK, BCLK and the frame sync. */
static void i2s_init(void)
{
  i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
  chan_cfg.dma_desc_num = AUDIO_DMA_DESC_NUM;
  chan_cfg.dma_frame_num = AUDIO_BLOCK_FRAMES;
  /* If the loop ever falls behind, send silence rather than repeat old audio. */
  chan_cfg.auto_clear_after_cb = true;
  ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &i2s_tx, &i2s_rx));

  /* PCM short frame: ws_width = 1, positive pulse, bit_shift = one-BCLK data
   * delay, which matches the codec's DELAY1 and LR_MODE (pulse) settings.
   * total_slot must be set explicitly, or the frame shrinks to the highest
   * active slot. */
  i2s_tdm_config_t tdm_cfg = {
    .clk_cfg = I2S_TDM_CLK_DEFAULT_CONFIG(AUDIO_RATE),
    .slot_cfg = I2S_TDM_PCM_SHORT_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT,
                                                      I2S_SLOT_MODE_STEREO,
                                                      I2S_TDM_SLOT0 | I2S_TDM_SLOT1),
    .gpio_cfg = {
      .mclk = PIN_I2S_MCLK,
      .bclk = PIN_I2S_BCLK,
      .ws = PIN_I2S_WS,
      .dout = PIN_I2S_DOUT,
      .din = PIN_I2S_DIN,
      /* Not inverted: TX drives on the falling BCLK edge and RX samples on the
       * rising edge, as on the STM32 (Block B falling, Block A rising) and the
       * codec's default BCLKEDGE. */
      .invert_flags = { .mclk_inv = false, .bclk_inv = false, .ws_inv = false },
    },
  };
  tdm_cfg.clk_cfg.clk_src = AUDIO_CLK_SRC;
  tdm_cfg.clk_cfg.mclk_multiple = AUDIO_MCLK_MULT;
  tdm_cfg.slot_cfg.slot_bit_width = I2S_SLOT_BIT_WIDTH_32BIT;
  tdm_cfg.slot_cfg.total_slot = AUDIO_TDM_SLOTS;

  /* TX: slots 0+1 (left, right). RX: slots 0+1 (AIN0, AIN1). Same frame
   * timing, so they pair into full duplex. */
  ESP_ERROR_CHECK(i2s_channel_init_tdm_mode(i2s_tx, &tdm_cfg));
  ESP_ERROR_CHECK(i2s_channel_init_tdm_mode(i2s_rx, &tdm_cfg));

  /* MCLK gets the strongest drive (~40 mA) so its edges reach full swing
   * through the jumper wire and the codec input. The other I2S outputs stay
   * at the IDF default (~20 mA). */
  gpio_set_drive_capability(PIN_I2S_MCLK, GPIO_DRIVE_CAP_3);
  i2s_start();
  ESP_LOGI(TAG, "I2S TDM running: %u Hz, %u slots x 32 bit, MCLK %u Hz",
           AUDIO_RATE, AUDIO_TDM_SLOTS, AUDIO_MCLK_HZ);
}

/* Peak level of a meter window in dBFS (0 dBFS = 24-bit full scale). */
static float meter_db(const Audio_Meter *m)
{
  return (m->peak > 0) ? 20.0f * log10f((float)m->peak / 8388608.0f) : -999.0f;
}

void app_main(void)
{
  gpio_reset_pin(PIN_LED);
  gpio_set_direction(PIN_LED, GPIO_MODE_OUTPUT);
  gpio_set_level(PIN_LED, LED_OFF);

  i2c_init();

  /* Retry until the codec shows up, so wiring can be fixed without a reset. */
  uint8_t addr = 0;
  while (addr == 0)
  {
    i2c_scan();
    addr = codec_find();
    if (addr == 0)
    {
      ESP_LOGE(TAG, "ADAU1372 not found at 0x3C-0x3F: check SDA/SCL, power, GND "
                    "and pull-ups. Retrying in 3 s.");
      vTaskDelay(pdMS_TO_TICKS(3000));
    }
  }
  ESP_LOGI(TAG, "ADAU1372 detected at 0x%02X", addr);
  ESP_ERROR_CHECK(ADAU1372_Attach(&codec, i2c_bus, addr, I2C_SCL_HZ));

  /* The I2S must run before ADAU1372_Init: the codec ignores register writes
   * until MCLK is running. */
  i2s_init();

  const ADAU1372_ConfigTypeDef codec_cfg = {
    .mclk_hz = AUDIO_MCLK_HZ,     /* 12.288 MHz, as on the STM32 */
    .sample_rate = AUDIO_RATE,
    .tdm_slots = AUDIO_TDM_SLOTS,
    .slot_bits = 32,
    .clock_master = 0,            /* the ESP32 drives BCLK and LRCLK */
    .lrclk_pulse = 1,
    .lrclk_invert = 0,
    .headphone_out = 1,
  };
  if (ADAU1372_Init(&codec, &codec_cfg) != ESP_OK)
  {
    /* Halt with the LED fast-blinking: nothing below works without the codec. */
    ESP_LOGE(TAG, "ADAU1372_Init failed, halting");
    while (1)
    {
      gpio_set_level(PIN_LED, LED_ON);
      vTaskDelay(pdMS_TO_TICKS(100));
      gpio_set_level(PIN_LED, LED_OFF);
      vTaskDelay(pdMS_TO_TICKS(100));
    }
  }

#if MIC_BIAS_ON
  ADAU1372_SetMicBias(&codec, 0, 1);
  ADAU1372_SetMicBias(&codec, 1, 1);
#endif
  ADAU1372_SetPgaGain(&codec, 0, MIC_PGA_GAIN);
  ADAU1372_SetPgaGain(&codec, 1, MIC_PGA_GAIN);

  /* As in the STM32 version (Audio_StopSai, then Audio_Start): the clocks
   * only ran to supply MCLK during codec setup, so stop them and start audio
   * fresh, with the codec fully configured when the first frame arrives. */
  ESP_ERROR_CHECK(i2s_channel_disable(i2s_rx));
  ESP_ERROR_CHECK(i2s_channel_disable(i2s_tx));
  vTaskDelay(pdMS_TO_TICKS(2));
  i2s_start();

  /* The STM32 kept this in a static array; here it goes in PSRAM. */
  int16_t *rec_buf = heap_caps_malloc(REC_LEN * sizeof(int16_t), MALLOC_CAP_SPIRAM);
  if (rec_buf == NULL)
  {
    ESP_LOGE(TAG, "Could not allocate %u bytes of PSRAM for the recording", REC_LEN * 2U);
    abort();
  }
  Audio_Recorder recorder = { rec_buf, REC_LEN, 0, 0, 0 };
  Audio_Clip rec_clip;
  uint32_t play_left = 0;
  uint8_t recording = 1;

  Audio_RecStart(&recorder);
  gpio_set_level(PIN_LED, LED_ON);
  ESP_LOGI(TAG, ">>> RECORDING %u s from AIN0 (LED on)", REC_SECONDS);

  /* Mic levels, logged once a second (the meter window is 100 ms, so the
   * value logged is the latest window). */
  Audio_Meter mic_meter[RX_CHANNELS] = {0};
  uint32_t audio_frames = 0;
  while (1)
  {
    size_t n;
    /* The blocking read paces the loop: one block every 5 ms. */
    ESP_ERROR_CHECK(i2s_channel_read(i2s_rx, rx_buf, sizeof(rx_buf), &n, 1000));

    for (uint32_t i = 0; i < AUDIO_BLOCK_FRAMES; i++)
    {
      int32_t mic[RX_CHANNELS];
      for (uint32_t ch = 0; ch < RX_CHANNELS; ch++)
      {
        mic[ch] = Audio_FromSai24(rx_buf[i * RX_CHANNELS + ch]);
        Audio_MeterAdd(&mic_meter[ch], mic[ch]);
      }

      int32_t out = 0;
      if (recording)
      {
        /* Output stays silent while recording, so nothing feeds back. */
        if (Audio_RecAdd(&recorder, mic[0]))
        {
          recording = 0;
          rec_clip = (Audio_Clip){ rec_buf, recorder.len, 0, 0 };
          play_left = recorder.len * 2U;   /* 24 kHz samples -> 48 kHz frames */
          gpio_set_level(PIN_LED, LED_OFF);
          ESP_LOGI(TAG, ">>> PLAYING back %lu samples (LED off)", (unsigned long)recorder.len);
        }
      }
      else
      {
        out = Audio_ClipNext(&rec_clip);
        if (--play_left == 0U)
        {
          recording = 1;
          Audio_RecStart(&recorder);
          gpio_set_level(PIN_LED, LED_ON);
          ESP_LOGI(TAG, ">>> RECORDING %u s from AIN0 (LED on)", REC_SECONDS);
        }
      }

      /* Two words per frame (left, right), both the same sample. */
      uint32_t word = Audio_ToSai24(out);
      tx_buf[2 * i] = word;
      tx_buf[2 * i + 1] = word;
    }
    ESP_ERROR_CHECK(i2s_channel_write(i2s_tx, tx_buf, sizeof(tx_buf), &n, 1000));

    audio_frames += AUDIO_BLOCK_FRAMES;
    if (audio_frames % AUDIO_RATE == 0)
    {
      ESP_LOGI(TAG, "%s AIN0 %6.1f dB (%3lu%%) | AIN1 %6.1f dB (%3lu%%)",
               recording ? "[REC ]" : "[PLAY]",
               meter_db(&mic_meter[0]), (unsigned long)mic_meter[0].peak_pct,
               meter_db(&mic_meter[1]), (unsigned long)mic_meter[1].peak_pct);
    }
  }
}
