Port my STM32 ADAU1372 audio project to an ESP32-S3, in the ESP-IDF project at `/home/snarita/CMU/18500/esp_anc`.

## Context

- **Board:** Seeed Studio XIAO ESP32S3 (8 MB flash, 8 MB octal PSRAM). It is wired to an Analog Devices ADAU1372 codec breakout.
- **Toolchain:** ESP-IDF v6.1.1. Activate it with `. ~/.espressif/tools/activate_idf_v6.1.1.sh` before running `idf.py`. I'm on WSL2 and flash the board myself, so you only build (`idf.py build`). Tell me when something is ready to flash and what I should see in `idf.py -p /dev/ttyACM0 flash monitor`.
- **Current state of `esp_anc`:** a working blink program in `main/main.c` (onboard LED on GPIO21, active-low). `sdkconfig.defaults` sets target esp32s3, 8 MB flash, and the USB Serial/JTAG console as the primary console, so stdin works over the USB-C port.
- **Source to port:** commit `85decda63b4469c52f075b7343653f02e433e3c3` in `/home/snarita/CMU/18500/cube_test` (STM32U575, STM32 HAL). Read the files with `git show <commit>:<path>`:
  - `Core/Inc/adau1372.h`, `Core/Src/adau1372.c`: codec driver over I2C with 16-bit register addresses. `ADAU1372_Init` sets up the clock, runs a PLL-lock diagnostic, then configures the serial port, the capture path (AIN0-3 → ADC → serial out slots 0-3) and the playback path (slots 0+1 → DAC0/1 → headphone output).
  - `Core/Inc/audio.h`, `Core/Src/audio.c`: hardware-independent helpers (level meter, clip playback, recorder, button debounce).
  - `Core/Inc/audio_clip.h`, `Core/Src/audio_clip.c`: a 480000-sample `const int16_t` song clip (24 kHz mono, about 960 KB of C source).
  - `Core/Src/main.c`: the application, plus SAI1 and I2C2 setup.
  - `Core/Src/stm32u5xx_hal_msp.c`: pin setup, for reference only.
  - Do not port the CubeMX, HAL, CMSIS or clock-tree files, the unused `I2C_ConnectionTest()`, or the MP3.

## What the STM32 app does

SAI1 is clock master in TDM mode: 48 kHz, 4 slots × 32 bits (128 BCLK per frame), 24-bit data, MSB first, and a frame sync that is a one-BCLK pulse (active high) one bit before slot 0. SAI1 also outputs a 12.288 MHz MCLK to the codec. Block A receives slot 0 (the mic) and Block B transmits slots 0+1 (left and right).

The SAI must start before `ADAU1372_Init`, because the codec ignores register writes until MCLK is running. The codec config is: `mclk_hz=12288000`, `sample_rate=48000`, `tdm_slots=4`, `slot_bits=32`, `clock_master=0`, `lrclk_pulse=1`, `lrclk_invert=0`, `headphone_out=1`.

The main loop handles one 48 kHz frame at a time:
- Meters the mic level.
- The record button records 10 s at 24 kHz into an `int16_t` buffer (480 KB). The play button plays the recording back.
- When neither is happening, it outputs `audio_mode`: 0 = song clip, 1 = mic passthrough, 2 = silence (the default).
- DAC volume is 0x20 (-12 dB) during idle passthrough and 0x00 otherwise. The I2C write happens only when the value changes.
- LEDs: one flashes every 125 ms while recording, another stays on during playback.

## How to port it

1. **Project layout:** `main/adau1372.{c,h}`, `main/audio.{c,h}`, `main/audio_clip.{c,h}`, `main/main.c`. Copy `audio_clip.c` and `audio_clip.h` unchanged (from git, so the 960 KB never goes through your context: `git show <commit>:Core/Src/audio_clip.c > main/audio_clip.c`).

2. **Codec driver:**
   - Replace the STM32 I2C calls with the IDF v6 `driver/i2c_master.h` API. A register write is `i2c_master_transmit` of `{reg_hi, reg_lo, val}`. A register read is `i2c_master_transmit_receive` with a 2-byte register address.
   - Use `i2c_master_probe` for the device-ready check and for the bus scan.
   - Turn on the internal pull-ups and run at 100 kHz.
   - `HAL_StatusTypeDef` becomes `esp_err_t`, and `HAL_Delay` becomes `vTaskDelay(pdMS_TO_TICKS())`. The handle holds an `i2c_master_dev_handle_t` instead of `I2C_HandleTypeDef*`.
   - Keep the register sequence, the config struct, the PLL diagnostic and every helper exactly as they are.
   - Replace the debugger-only `volatile` variables (`adau1372_init_step`, the readback, CLK_CTRL, the PLL lock and the register dump) with `ESP_LOGI`/`ESP_LOGE` output. On failure, log which step failed.

3. **audio.c:** copy it as-is with one exception. The STM32 SAI puts 24-bit data in the low 24 bits of the word. ESP32-S3 I2S with 32-bit samples puts it in the top 24 bits. So `Audio_FromSai24(w)` becomes `(int32_t)w >> 8`, and `Audio_ToSai24(s)` clips to 24 bits as before, then returns `(uint32_t)s << 8`.

4. **SAI becomes I2S in TDM mode** (`driver/i2s_tdm.h`):
   - One port, `i2s_new_channel(&chan_cfg, &tx, &rx)`, so TX and RX share clocks. The ESP is master.
   - 48 kHz, `I2S_MCLK_MULTIPLE_256` (12.288 MHz), 32-bit data and slot width.
   - Use the PCM short frame format: `ws_width = 1`, positive pulse, `bit_shift = true` (one-BCLK data delay, which matches the codec's DELAY1 and LR_MODE pulse settings).
   - Set `total_slot = 4` explicitly. RX `slot_mask = I2S_TDM_SLOT0`. TX `slot_mask = I2S_TDM_SLOT0 | I2S_TDM_SLOT1`.
   - Check the data edge against the STM32: RX samples on the rising edge and TX drives on the falling edge, which is standard I2S.
   - Enable both channels before calling `ADAU1372_Init`. Preload TX with zeros (`i2s_channel_preload_data`) so it starts silent.

5. **Main loop:**
   - Run a FreeRTOS task that works in blocks of about 240 frames (5 ms). Each block: `i2s_channel_read` the slot-0 samples, run the same per-sample logic, then `i2s_channel_write` 2 words per frame (left and right identical). The blocking DMA calls pace the loop.
   - Read the buttons once per block and debounce by counting frames, so the existing `Audio_Button` logic still applies.
   - Log `mic_meter` (peak_pct, dc), the frame count and the app state about once a second.
   - Typing `0`, `1` or `2` in the serial monitor sets `audio_mode`. Read stdin without blocking, either in a separate low-priority task or with `fcntl O_NONBLOCK`. The USB Serial/JTAG console may need its driver installed and VFS set up for stdin reads to work; check the IDF v6 docs.
   - Keep the I2C bus scan at startup and log the addresses it finds.

6. **Memory and flash:**
   - Enable PSRAM in `sdkconfig.defaults` (`CONFIG_SPIRAM=y`, octal mode) and allocate the 480 KB record buffer with `heap_caps_malloc(..., MALLOC_CAP_SPIRAM)`.
   - The clip stays a `const` array in flash. Add a custom `partitions.csv` with an app partition of about 3 MB (`CONFIG_PARTITION_TABLE_CUSTOM=y`).
   - Remember that `sdkconfig` is generated: after changing `sdkconfig.defaults`, delete `sdkconfig` or run `idf.py reconfigure` with care.

7. **Pins** (XIAO label / GPIO):

   | Signal | XIAO label | GPIO |
   |---|---|---|
   | I2C SDA | D4 | 5 |
   | I2C SCL | D5 | 6 |
   | MCLK → codec MCLKIN | D0 | 1 |
   | BCLK | D1 | 2 |
   | FS/LRCLK | D3 | 4 |
   | I2S DOUT → codec DAC_SDATA (serial in) | D8 | 7 |
   | I2S DIN ← codec ADC_SDATA0 (serial out 0) | D9 | 8 |
   | Play button (to GND, internal pull-up) | D10 | 9 |
   | Record button | BOOT button, active-low | 0 |
   | LED (active-low) | onboard | 21 |

   - GPIO3 is a strapping pin, so leave it unused.
   - Put every pin in `#define`s at the top of `main.c`.
   - There is only one LED: flash it every 125 ms while recording and keep it on during playback.

## How to work

Build after each stage, and stop at the end of each one so I can flash and test before you continue:
1. I2C bus scan plus ADAU1372 detection, logged. No I2S yet.
2. I2S TDM running (MCLK out), then `ADAU1372_Init`, logging init progress, the PLL-lock result, the CLK_CTRL readback and the ASRC_MODE readback (expect 0x03).
3. Full-duplex audio with `audio_mode` 0/1/2 switchable over serial, plus the mic meter log.
4. Record and playback with the buttons and the LED.

Keep the code style of the original (comments explaining *why*, same names where they still make sense). If anything in this plan conflicts with how ESP-IDF v6.1.1 actually behaves, follow the IDF and tell me what you changed.
