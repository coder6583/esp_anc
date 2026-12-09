/*
 * esp_anc: Seeed Studio XIAO ESP32S3 + ADAU1372 codec
 *
 * Port of the STM32U575 ADAU1372 project (cube_test, commit 980e786 "noise cancelling
 * works!!"): two mics (codec AIN0/AIN1), two speakers (codec left/right), song clip,
 * mic passthrough, test tone, feedforward FxLMS noise cancellation (anc.c), speaker and
 * crosstalk tests, record/playback, and the PC data streams (Tests/ scripts, now in
 * tools/).
 *
 * Structure (STM32 -> ESP32-S3):
 *   SAI1 + GPDMA, Audio_ProcessBlock() in the DMA interrupt
 *     -> I2S0 in TDM mode, Audio_ProcessBlock() in audio_task (core 1, high priority),
 *        paced by blocking i2s_channel_read / i2s_channel_write of 8-frame blocks
 *   main loop (UART, DAC volume, reports) -> the loop at the end of app_main (core 0)
 *   variables changed from the debugger -> serial commands (type "help")
 *   B1 / PC8 / PC9 buttons -> BOOT button (B1's job) and a button on D10 (play),
 *     plus ANC on/off (D6) and recalibrate (D7) buttons
 *   three LEDs -> the one onboard LED (see led_update())
 *   DWT cycle counter -> esp_cpu_get_cycle_count() (240 cycles = 1 us)
 * The STM32 ADC mic input (MIC_SOURCE_ADC) is not ported: the mics are the codec's.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/i2s_tdm.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"

#include "adau1372.h"
#include "anc.h"
#include "audio.h"
#include "audio_clip.h"
#include "uart_comm.h"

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
#define PIN_B1_BTN      GPIO_NUM_0    /* onboard BOOT button: the STM32's B1 */
#define PIN_PLAY_BTN    GPIO_NUM_9    /* D10, to GND, internal pull-up */
/* ANC buttons (not on the STM32), to GND, internal pull-ups. D6/D7 are UART0 TX/RX,
 * free because the console is on USB; the ROM bootloader still prints on D6 during a
 * reset, so do not hold that button while the board starts. */
#define PIN_ANC_BTN     GPIO_NUM_43   /* D6: ANC on / off */
#define PIN_CAL_BTN     GPIO_NUM_44   /* D7: recalibrate ANC */
/* Onboard user LED (orange), active-low. */
#define PIN_LED         GPIO_NUM_21
#define LED_ON          0
#define LED_OFF         1

/* 100 kHz: the internal pull-ups (about 45 kohm) are too weak for 400 kHz. */
#define I2C_SCL_HZ      100000U
#define I2C_TIMEOUT_MS  50

/* ---- Audio format ----
 * TDM, 4 slots x 32 bits = 128 BCLK per frame, 24-bit data, MSB first, frame
 * sync a one-BCLK positive pulse one bit before slot 0, as on the STM32. The mics
 * come in on slots 0-3 (AIN0-AIN3), the speakers go out on slots 0+1 (left, right).
 *
 * MCLK is 512 x fs = 24.576 MHz, and the codec divides it by 2 for its 12.288 MHz
 * core clock (the STM32 sent 12.288 MHz). BCLK is 6.144 MHz, and IDF will not run
 * MCLK/BCLK = 2 (it raises MCLK, and in full duplex RX runs as an internal slave of
 * TX, which needs MCLK/BCLK >= 4), so 4 slots need the faster MCLK: 24.576 / 6.144
 * = 4. (An earlier 0.6-2.6 V MCLK swing at the codec turned out to be wiring.) */
#define AUDIO_RATE        48000U
#define AUDIO_MCLK_MULT   I2S_MCLK_MULTIPLE_512
#define AUDIO_MCLK_HZ     (AUDIO_RATE * 512U)
#define AUDIO_TDM_SLOTS   4U
/* 240 MHz PLL: 240 / 24.576 = 9 + 49/64, so the average MCLK is exact, and
 * the fractional-divider jitter (one source period, ~4.2 ns) is lower than
 * with the default 160 MHz source (~6.25 ns). */
#define AUDIO_CLK_SRC     I2S_CLK_SRC_PLL_240M

/* A mic sample reaches the speaker about (AUDIO_DMA_DESC_NUM + 1) blocks later: one to
 * fill the receive buffer, then the transmit buffers queued ahead of it. 8-frame blocks
 * and 2 buffers make that 24 frames = 0.5 ms (the STM32 had 16 frames = 0.33 ms), which
 * keeps the speaker -> error mic delay well inside the ANC's 2.7 ms path model
 * (ANC_S_TAPS). Larger blocks would be easier on the CPU but would push that delay out
 * of the model. Each block is 167 us, so audio_task must never be held up that long:
 * it runs alone on core 1 at high priority. */
#define AUDIO_BLOCK_FRAMES 8U
#define AUDIO_DMA_DESC_NUM 2U
#define AUDIO_CPU_HZ       ((uint32_t)CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ * 1000000U)
#define AUDIO_FRAME_CYCLES (AUDIO_CPU_HZ / AUDIO_RATE)   /* 5000 at 240 MHz */
/* Only active slots go through DMA. RX: 4 words per frame, AIN0-AIN3 (mic 1 = AIN0
 * and mic 2 = AIN1 are the ones the ANC and the other modes use). TX: 2 words per
 * frame, left and right. */
#define AUDIO_MICS         4U
#define AUDIO_RX_WORDS     (AUDIO_BLOCK_FRAMES * AUDIO_MICS)
#define AUDIO_TX_WORDS     (AUDIO_BLOCK_FRAMES * 2U)
#define AUDIO_TASK_CORE    1
#define AUDIO_TASK_PRIO    (configMAX_PRIORITIES - 2)

/* ---- Mics ----
 * MAX4466 boards (electret + op-amp, powered from their own VCC), each
 * through a series capacitor to block its mid-supply DC level. They do not
 * need the codec's MICBIAS. */
#define MIC_BIAS_ON     0   /* 1 = MICBIAS0/1 on, for bare electret capsules */
/* PGA gain for AIN0-AIN3, 0.75 dB steps: 0x00 = -12 dB (reset value, as on
 * the STM32), 0x10 = 0 dB, 0x3F = +35.25 dB. The MAX4466 already has 25x-125x
 * gain and a line-level output. */
#define MIC_PGA_GAIN    0x00

static i2c_master_bus_handle_t i2c_bus;
static ADAU1372_HandleTypeDef codec;
static i2s_chan_handle_t i2s_tx;
static i2s_chan_handle_t i2s_rx;

/* What plays when not recording or playing back, changeable with the serial
 * commands 0..6:
 * 0 = song clip, 1 = mic passthrough (mic 1 left, mic 2 right), 2 = silence,
 * 3 = test tone on both speakers (TONE_HZ at TONE_LEVEL),
 * 4 = ANC demo (see below), 5 = speaker identification test (see below),
 * 6 = speaker 1 crosstalk test (see below),
 * 7 = four-mic level monitor, AIN0-AIN3 (see below; not on the STM32),
 * 8 = dual ANC: two ANC loops with two mics and one speaker each (see below; not on the
 *     STM32). The start-up mode. */
/* 1 = one ANC system only: start in the single ANC demo (mode 4: reference AIN0, error
 * AIN1, anti-noise on ANC_SPEAKER) with the other system completely inactive. AIN2 /
 * AIN3 are not used, the other speaker stays silent (the noise tone, command "n", is
 * disabled), and dual ANC (mode 8) cannot be started. 0 = dual ANC as the start-up
 * mode, as before. */
#define SINGLE_ANC_ONLY 0
volatile uint8_t audio_mode = SINGLE_ANC_ONLY ? 4 : 8;
#define TONE_HZ    200.0f
#define TONE_LEVEL 0.25f     /* peak, fraction of full scale: -12 dBFS */
static Audio_Tone tone;

/* ANC demo (audio_mode 4), feedforward FxLMS (anc.c):
 *   mic 1 (AIN0)       = reference mic: put it near the noise source
 *   mic 2 (AIN1)       = error / feedback mic: put it where you want quiet
 *   anti-noise speaker = codec output ANC_SPEAKER: aim it at mic 2
 *   noise speaker      = the other output (optional): a tone at ANC_HZ
 * The STM32 had the anti-noise on the left output (speaker 1) and the noise on the
 * right; here the one speaker is on the right output (R+ / R-). Below, "speaker 1"
 * means the anti-noise speaker, as in the STM32 comments.
 * Start-up (3.5 s, speaker 2 silent): 0.5 s of silence to measure mic 2's background,
 * then 3 s of quiet white noise on speaker 1 to learn the speaker 1 -> mic 2 path. The
 * result is sent as "ANC,cal,<snr>,<ok>": if mic 2 hears speaker 1 too poorly over its
 * own background (anc.cal_snr_db below -10 dB), the path model is not trusted and ANC
 * stays off (ok = 0) rather than making things worse. Then ANC stays on (LED on) and
 * mic 2's level is sent every 3 s as "ANC,on,<level>" in tenths of a dB.
 * Set anc_continuous to 0 (command "c") to alternate 3 s off / 3 s on instead, which
 * also reports "ANC,off,<level>" and "ANC,on,<level>,<reduction>" (anc.reduction_db).
 * Both settings take effect the next time the demo starts (command "4"). */
#define ANC_CONTINUOUS  1
/* Codec output for the anti-noise: 0 = left (L+ / L-, as on the STM32), 1 = right
 * (R+ / R-). The noise tone (command "n") and the crosstalk test follow it: the noise
 * goes to the other output, the crosstalk tone to this one. */
#define ANC_SPEAKER     1U
#define NOISE_SPEAKER   (1U - ANC_SPEAKER)
/* 1 = the noise speaker (NOISE_SPEAKER) plays the ANC_HZ noise tone; 0 = no built-in
 * noise (use an outside source, e.g. a phone, near mic 1). Command "n" toggles it. */
#define ANC_PLAY_NOISE  0
#define ANC_HZ          500.0f
#define ANC_NOISE_LEVEL 0.25f    /* -12 dBFS */
#define ANC_PROBE_LEVEL 0.1f     /* calibration white noise peak, -20 dBFS */
/* ANC frequency limit (both ANC modes): the reference is low-passed at this frequency,
 * so the anti-noise only works below it (-3 dB at the cutoff, -12 dB per octave above).
 * ANC cancels low frequencies well; higher up the reference rarely leads the error mic
 * by enough, the speaker -> mic model is weakest and the quiet zone is only a few cm,
 * so there the anti-noise mostly adds sound. 0 = no limit. Command "lp <Hz>". */
#define ANC_LP_HZ 400U
static volatile uint32_t anc_lp_hz = ANC_LP_HZ;
/* Widest tap spacing of the dilated ANC filter (1..ANC_W_STRIDE_MAX, command "dil N");
 * the spacing in use also depends on lp (see anc.h). 1 = the original 64 adjacent taps. */
static volatile uint32_t anc_dil = ANC_W_STRIDE_MAX;
static uint32_t anc_lp_applied_single = UINT32_MAX;   /* audio task only */
static uint32_t anc_lp_applied_dual = UINT32_MAX;
static volatile uint8_t anc_continuous = ANC_CONTINUOUS;
static volatile uint8_t anc_play_noise = ANC_PLAY_NOISE;
Anc anc;
/* Anc_Process() execution time, from the CPU cycle counter (240 cycles = 1 us; one
 * frame is AUDIO_FRAME_CYCLES = 5000 cycles, a block of AUDIO_BLOCK_FRAMES 40000).
 * All-time maxima per ANC phase (command "?"), plus a 1 s window sent as
 * "TIME,<avg>,<max>,<block max>" (cycles; the window's average and maximum per call,
 * and the longest block processing time). Note the STM32 counted at 160 MHz. */
volatile uint32_t anc_cycles_last;
volatile uint32_t anc_cycles_max_cal;   /* calibration (quiet + white noise) */
volatile uint32_t anc_cycles_max_off;   /* OFF periods (alternating mode only) */
volatile uint32_t anc_cycles_max_on;    /* ANC running */
/* The audio task adds a block's numbers here under anc_win_lock; the main loop takes
 * and resets them once a second. */
static uint32_t anc_win_sum;
static uint32_t anc_win_count;
static uint32_t anc_win_max;
static portMUX_TYPE anc_win_lock = portMUX_INITIALIZER_UNLOCKED;
static Audio_Tone anc_noise;
static uint8_t anc_last_mode = 0xFF;

/* "Is it cancelling?" (ANC demo, after calibration; command "?" shows them). Both mics'
 * levels are measured every 0.5 s (dBFS, sine-equivalent; the whole signal, so play a
 * noise louder than the room). Each measurement is filed under ANC on or paused (B1),
 * and a window in which B1 was pressed is thrown away.
 *   anc_mic1_db, anc_mic2_db       latest levels (reference mic, error mic)
 *   anc_mic2_on_db / _off_db       latest error mic level with ANC on / paused
 *   anc_reduction_db               _off - _on: how much quieter mic 2 is with ANC (> 0 =
 *                                  cancelling, < 0 = making it louder)
 *   anc_reduction_vs_ref_db        the same, measured relative to mic 1, so it is not
 *                                  fooled by the noise source getting louder or quieter
 * Toggle B1 a few times, waiting ~3 s each, and watch the reduction.
 * Why it might not cancel (same 0.5 s windows):
 *   anc_out_db       anti-noise level on speaker 1 (the limit, anc.max_out = 0.25, is
 *                    -12 dBFS): near -12 = speaker 1 is as loud as allowed
 *   anc_clip_pct     % of samples at the limit: above a few % = limited by the cap
 *   anc_xf_db        reference mic filtered through the speaker -> mic 2 model, vs
 *   anc_xf_floor_db  the floor on it in the step size: xf below the floor means the
 *                    filter adapts slower than mu says (the leak then holds W small) */
#define ANC_MEAS_FRAMES 24000U   /* 0.5 s */
volatile float anc_mic1_db, anc_mic2_db;
volatile float anc_mic2_on_db, anc_mic2_off_db, anc_reduction_db;
volatile float anc_rel_on_db, anc_rel_off_db, anc_reduction_vs_ref_db;
volatile float anc_out_db, anc_clip_pct, anc_xf_db;
volatile float anc_xf_floor_db;   /* anc.xf_floor in the same units (set by calibration) */
static float anc_meas_out_acc;
static uint32_t anc_meas_clip0;
static float anc_meas_acc[2];
static uint32_t anc_meas_n;
static uint8_t anc_meas_enabled;
static uint8_t anc_meas_have_on, anc_meas_have_off;

/* Dual ANC (audio_mode 8, not on the STM32): two independent copies of the ANC demo,
 * one per speaker, using all four mics:
 *   ANC A (right side): reference AIN0, error AIN1, anti-noise on the right output (R+ / R-)
 *   ANC B (left side):  reference AIN2, error AIN3, anti-noise on the left output (L+ / L-)
 * A is the single ANC demo's system (mode 4: AIN0 / AIN1 -> ANC_SPEAKER = right), so a
 * setup that works in mode 4 works for A here. (Until 2026-12 A drove the left output,
 * which put each loop's anti-noise on the other side of the board: calibration found
 * no path or a long weak one, and the loops howled.)
 * Calibration runs one loop at a time, so each learns its own speaker -> error mic path
 * without the other speaker's probe noise or anti-noise in it: A calibrates (B silent),
 * then B calibrates (A's anti-noise held silent), then both run, continuously. Keep the
 * noise source quiet for the whole 7 s. D6 / "a" / B1 pause and resume both loops,
 * D7 / "cal" recalibrates both. There is no built-in noise tone in this mode (both
 * outputs are anti-noise speakers): use an outside source near the reference mics. */
typedef struct
{
  const char *name;
  uint8_t ref, err;     /* mic inputs (AIN number) */
  uint8_t spk;          /* codec output: 0 = left, 1 = right */
} Dual_Cfg;
/* In RAM: read every sample, and constant data otherwise sits in flash (cache misses). */
static const DRAM_ATTR Dual_Cfg dual_cfg[2] = {
  { "A", 0, 1, ANC_SPEAKER },          /* right side: same as mode 4 */
  { "B", 2, 3, 1U - ANC_SPEAKER },     /* left side */
};
Anc anc_dual[2];
typedef enum { DUAL_CAL_A, DUAL_CAL_B, DUAL_RUN } Dual_Stage;
static volatile Dual_Stage dual_stage;
static volatile uint8_t dual_enabled = 1;   /* both loops on (1) or paused (0) */
/* Each loop on its own (commands "a A" / "a B"), for testing one with the other present
 * but silent. A loop runs when dual_enabled, its dual_loop_on and its cal_ok are all set.
 * Kept across recalibration. dual_loop_req: toggles asked for by the main loop (bit 0 =
 * A, bit 1 = B), applied by the audio task. */
static volatile uint8_t dual_loop_on[2] = { 1, 1 };
static volatile uint8_t dual_loop_req;

/* Loop B on its own core (command "split", on by default): audio_task on core 1 keeps
 * the I2S stream and loop A; anc_b_task on core 0 runs loop B. Both loops come in on
 * the same TDM frames (one codec, one I2S link), so each block audio_task copies B's
 * 8 reference / error samples into b_job, wakes anc_b_task, runs A (and everything
 * else) while B computes, then waits for B's 8 outputs and puts them in the speaker
 * block. Same latency as before. If B is not done by ANC_B_DEADLINE, its speaker
 * stays silent for that block (b_late); if B is still busy when the next block comes,
 * it misses that block (b_skipped). B's state is only touched by core 1 while B is
 * idle (b_wait_idle). */
#define ANC_B_CORE      0
#define ANC_B_DEADLINE  36000U   /* cycles into the block (of 40000) to wait for B */
static volatile uint8_t dual_split = 1;
typedef struct
{
  float ref[AUDIO_BLOCK_FRAMES], err[AUDIO_BLOCK_FRAMES], out[AUDIO_BLOCK_FRAMES];
} Anc_BJob;
static Anc_BJob b_job;
static TaskHandle_t anc_b_handle;
static volatile uint32_t b_req_seq, b_done_seq;   /* job handed out / job finished */
static volatile uint32_t b_cycles_max;            /* B's work per block, core 0 */
static volatile uint32_t b_wait_max;              /* core 1 waiting for B per block */
static volatile uint32_t b_late, b_skipped;
static uint8_t b_discard;   /* audio task: B was reset mid-block, drop its result */

/* Core 0: loop B, one block per wake-up. */
static void anc_b_task(void *arg)
{
  (void)arg;
  while (1)
  {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    uint32_t seq = __atomic_load_n(&b_req_seq, __ATOMIC_ACQUIRE);
    uint32_t t0 = esp_cpu_get_cycle_count();
    for (uint32_t f = 0; f < AUDIO_BLOCK_FRAMES; f++)
    {
      b_job.out[f] = Anc_Process(&anc_dual[1], b_job.ref[f], b_job.err[f]);
    }
    uint32_t dt = esp_cpu_get_cycle_count() - t0;
    if (dt > b_cycles_max)
    {
      b_cycles_max = dt;
    }
    __atomic_store_n(&b_done_seq, seq, __ATOMIC_RELEASE);
  }
}

static inline uint8_t b_idle(void)
{
  return __atomic_load_n(&b_done_seq, __ATOMIC_ACQUIRE) == b_req_seq;
}

/* Core 1: wait until loop B is not running, before changing its state (bounded: if
 * core 0 never gets to it, carry on rather than stop the audio). */
static void b_wait_idle(void)
{
  uint32_t t0 = esp_cpu_get_cycle_count();
  while (!b_idle() && esp_cpu_get_cycle_count() - t0 < 100000U)
  {
  }
}

/* Audio task: apply dual_enabled and dual_loop_on to the two loops. */
static void dual_apply_enabled(void)
{
  b_wait_idle();
  for (uint32_t i = 0; i < 2U; i++)
  {
    anc_dual[i].enabled = dual_enabled && dual_loop_on[i];
  }
}
/* Level measurement per loop, as for the single demo (0.5 s windows filed under on or
 * paused; a window in which the loop was paused or resumed is thrown away). dBFS,
 * sine-equivalent. */
typedef struct
{
  float acc_ref, acc_err, acc_out;
  uint32_t n;
  uint8_t enabled;
  uint8_t have_on, have_off;
  volatile float ref_db, err_db, out_db;       /* latest window */
  volatile float err_on_db, err_off_db;        /* latest error mic level on / paused */
  volatile float reduction_db;                 /* err_off_db - err_on_db */
} Dual_Meas;
static Dual_Meas dual_meas[2];
/* The last ANC mode used (4 = single, 8 = dual): where D6 / D7 go from other modes. */
static volatile uint8_t anc_home_mode = SINGLE_ANC_ONLY ? 4 : 8;

/* Speaker identification test (audio_mode 5): 1 s of a low tone (440 Hz) on speaker 1
 * (left) with the LED on, then 1 s of a high tone (880 Hz) on speaker 2 (right) with the
 * LED off, repeating. Each switch is also sent as "SPK,1,left,low" / "SPK,2,right,high". */
#define SPK_ID_FRAMES 48000U
static Audio_Tone spk_tone[2];
static uint32_t spk_frames;
static volatile uint8_t spk_report;   /* 1 or 2: speaker that just started, for the UART */

/* Crosstalk test (audio_mode 6): how strongly the anti-noise speaker (ANC_SPEAKER)
 * reaches each mic. It plays a XTALK_HZ tone for 2 s, then is silent for 2 s, repeating;
 * the other output stays silent. During each period (after XTALK_SETTLE) the level of XTALK_HZ
 * at each mic is measured, so other sounds in the room are ignored. Results, in dBFS:
 * xtalk_on_db[mic] / xtalk_off_db[mic], and their difference xtalk_gain_db[mic] (how far
 * speaker 1 lifts that mic above its background at XTALK_HZ). Sent after each period as
 * "XTALK,<on|off>,<mic1>,<mic2>" in tenths of a dB. */
#define XTALK_HZ       200.0f
#define XTALK_LEVEL    0.25f      /* -12 dBFS */
#define XTALK_FRAMES   96000U     /* 2 s per period */
#define XTALK_SETTLE   9600U      /* 0.2 s ignored at the start of each period */
static Audio_Tone xtalk_tone;
static Audio_ToneLevel xtalk_level[2];
static uint32_t xtalk_frames;
static uint8_t xtalk_on;
volatile float xtalk_on_db[2];
volatile float xtalk_off_db[2];
volatile float xtalk_gain_db[2];
static volatile uint8_t xtalk_report;    /* set when a period's levels are ready */
static uint8_t xtalk_report_on;

/* Mic levels, updated every 100 ms: [0] = mic 1 (AIN0), [1] = mic 2 (AIN1), [2] = AIN2,
 * [3] = AIN3. Command "?" shows mic_meter[n].peak_pct. */
volatile Audio_Meter mic_meter[AUDIO_MICS];
/* Four-mic level monitor (audio_mode 7, not on the STM32): the speakers stay silent and
 * the levels of all four inputs are logged once a second or, with stream_mode 1, sent
 * every 50 ms as "MIC4,<p0>,<p1>,<p2>,<p3>\r\n" (each the largest |sample - dc| of that
 * input in the period, 0..8388608 as in the MIC line; tools/mic4_plot.py). */
static uint32_t mic4_peak[AUDIO_MICS];
static uint32_t mic4_report[AUDIO_MICS];
volatile uint32_t audio_frames;
/* Audio diagnostics (command "?"):
 * audio_blocks: blocks processed. audio_isr_max_cycles: longest block processing time
 * (CPU cycles; a block is 167 us = AUDIO_BLOCK_FRAMES * AUDIO_FRAME_CYCLES).
 * audio_overruns: blocks whose processing took longer than a block (the speaker then
 * plays stale data and the timing ANC relies on is broken). Should stay 0.
 * audio_tx_underruns: the I2S driver had no new speaker block in time (each one is a
 * click). audio_rx_overruns: a mic block was dropped because audio_task was late.
 * audio_sai_errors: I2S read/write errors (the name is kept from the STM32). */
volatile uint32_t audio_blocks;
volatile uint32_t audio_isr_max_cycles;
volatile uint32_t audio_overruns;
volatile uint32_t audio_tx_underruns;
volatile uint32_t audio_rx_overruns;
volatile uint32_t audio_sai_errors;
/* Longest block since the main loop last logged a stall (it resets this). */
static volatile uint32_t audio_win_max_cycles;
static uint32_t audio_rx_buf[AUDIO_RX_WORDS];
static uint32_t audio_tx_buf[AUDIO_TX_WORDS];

/* Data streamed to the PC (the scripts in tools/), changeable with the commands s0..s3. Either
 * stream turns off the UART test counter.
 * 1 = mic levels (tools/mic_plot.py): every 50 ms "MIC,<peak1>,<peak2>[,<anc>]\r\n", each
 *     peak the largest |sample - dc| of that mic in the period, 0..8388608 (full scale);
 *     <anc> is added while the ANC demo runs: 0 = calibrating, 1 = off, 2 = on.
 * 2 = spectrum (tools/fft_plot.py): "FFT,<mic 0|1>,<v0>,...,<v255>\r\n", bin k at
 *     k * 93.75 Hz, each value the bin level in -dBFS (0..140). Alternates mics.
 * 3 = the STM32 compared its own ADC with the ADAU1372 inputs (tools/compare_plot.py).
 *     Kept for the script: sources 0 and 1 (the STM32 ADC) copy 2 and 3 (codec AIN0 /
 *     AIN1), as on the STM32 with MIC_SOURCE_ADC = 0.
 *     "LVL,<s0>,<s1>,<s2>,<s3>\r\n" = peaks as in mode 1, and between them
 *     "FFT,<source 0..3>,<v0>,...,<v255>\r\n" as in mode 2, cycling through the sources. */
volatile uint8_t stream_mode = 0;   /* the STM32 started with 1; off for now */
#define MIC_STREAM_FRAMES 2400U   /* 50 ms at 48 kHz */
/* Written by the audio task, sent by the main loop. [0..1] = the mics in use,
 * [2..3] = the codec inputs (mode 3 only). */
static uint32_t stream_peak[4];
static uint32_t stream_frames;
static uint32_t mic_report[4];
static volatile uint8_t mic_report_ready;
/* DC of the codec inputs, for their peaks in mode 3. */
static Audio_Meter codec_meter[2];
/* ANC phase at report time (0 = calibrating, 1 = off, 2 = on), or 0xFF when ANC is not running. */
static uint8_t mic_report_anc;

/* Spectrum stream: the audio task collects SPEC_N samples of mic spec_ch while
 * spec_collecting is set; the main loop then runs the FFT, formats and sends it. */
static Audio_Spectrum spectrum;
static volatile uint8_t spec_collecting;
static volatile uint8_t spec_ch;
/* 1 = collect spectrum samples only while the UART is idle (and send nothing during
 * the 10.7 ms collection). On the STM32 this kept UART TX activity out of the
 * measurement; kept for the same behaviour. */
volatile uint8_t spec_quiet_uart = 1;
static uint8_t spec_line[UART_TX_BUF_SIZE];
static size_t spec_len;
static Audio_Clip clip = { audio_clip, AUDIO_CLIP_LEN, 0, 0, 2 };

/* Record / play back both mics. Record: the BOOT button (B1's job: in modes 3 and 4 it
 * toggles the tone / ANC instead) or the command "r". Playback starts automatically when
 * the 10 s recording ends; it can also be replayed with a button from D10 to GND or the
 * command "p". The LED flashes while recording and is on during playback. Stored at
 * 16 kHz (1/3 of 48 kHz) as on the STM32; the 640 KB for both mics is in PSRAM. */
#define REC_SECONDS     10U
#define REC_RATIO       3U
#define REC_LEN         (REC_SECONDS * 48000U / REC_RATIO)
#define LED_FLASH_FRAMES 6000U   /* 125 ms at 48 kHz */
typedef enum { APP_IDLE, APP_RECORDING, APP_PLAYING } App_State;
volatile App_State app_state = APP_IDLE;
static int16_t *rec_buf[2];
static Audio_Recorder recorder[2];
static Audio_Clip rec_clip[2];
/* Normal recording (0): mic 1 -> speaker 1 (left), mic 2 -> speaker 2 (right), 10 s
 * each. Test mode (1, command "split"): one track, mic 1 for the first half and mic 2
 * for the second, played on both speakers. */
volatile uint8_t rec_split_test = 0;
#define REC_SPLIT_FRAMES (REC_SECONDS * 48000U / 2U)
static Audio_Button rec_button, play_button;
/* Tone mode (audio_mode = 3): B1 turns the tone on and off instead of starting a
 * recording. The LED is on while the tone plays. */
static Audio_Button tone_button;
/* ANC buttons, in any mode (while idle):
 *   D6 = ANC on / off: in an ANC mode (4 single, 8 dual), pauses or resumes the
 *        anti-noise (the same as B1 there; W is kept, so ANC resumes where it left off).
 *        In any other mode it starts the last ANC mode used, which calibrates first.
 *   D7 = recalibrate: starts the ANC mode again from calibration (0.5 s silence, then
 *        3 s of white noise per speaker), e.g. after moving a mic or speaker. Keep the
 *        noise source quiet until calibration ends (LED on). */
static Audio_Button anc_button, cal_button;
/* Set to make the ANC demo start again from calibration on the next frame. */
static uint8_t anc_restart;
/* Presses of each button (or its command), counted by the audio task so the main loop
 * can log them: shows whether a press arrived at all. */
static volatile uint32_t anc_btn_presses, cal_btn_presses;
volatile uint8_t tone_enabled = 1;
/* Record / playback state, used only by the audio task. */
static uint32_t play_left;
static uint32_t led_count;
static uint8_t led_flash;
static uint32_t rec_frames;

/* ANC capture (modes 4 and 8, commands "cap N", "capm N", "dump"; tools/sweep_capture.py):
 * records the mics while ANC runs, at 24 kHz (pairs of samples averaged; -0.5 dB at
 * 5 kHz), 16 bit, into PSRAM. Mode 4: reference + error mic (2 channels). Mode 8: A's
 * reference + error, then B's (4 channels: AIN0-AIN3), and on/off switches both loops,
 * so the same buffer holds half as many seconds. "cap" also pauses and resumes ANC
 * every 2 s by itself, so a test sound gets both; "capm" leaves that to the D6 button /
 * "a". Every change of ANC on/off is logged with its sample index. "dump" then sends it
 * all as text lines (base64) to the PC. */
#define CAP_RATE_DIV      2U
#define CAP_RATE          (48000U / CAP_RATE_DIV)
#define CAP_MAX_S         64U
#define CAP_MAX_CH        4U
#define CAP_TOGGLE_FRAMES (2U * 48000U)
#define CAP_EVENTS_MAX    128U
static int16_t *cap_buf;                  /* interleaved, cap_ch channels per frame */
static uint32_t cap_buf_samples;          /* capacity, 16-bit samples */
static volatile uint32_t cap_len;         /* frames to capture */
static volatile uint32_t cap_n;           /* frames captured */
static volatile uint8_t cap_ch = 2;       /* 2 (mode 4) or 4 (mode 8) */
static volatile uint8_t cap_mode = 4;     /* the ANC mode the capture belongs to */
static volatile uint8_t cap_start_req, cap_active, cap_done, cap_auto, cap_dump_req;
static uint8_t cap_prev_enabled, cap_last_enabled;   /* audio task only */
static int32_t cap_acc[CAP_MAX_CH];
static uint32_t cap_sub, cap_toggle_ctr;
static uint32_t cap_ev_idx[CAP_EVENTS_MAX];
static uint8_t cap_ev_on[CAP_EVENTS_MAX];
static volatile uint32_t cap_ev_n;

static void cap_event(uint8_t on)
{
  if (cap_ev_n < CAP_EVENTS_MAX)
  {
    cap_ev_idx[cap_ev_n] = cap_n;
    cap_ev_on[cap_ev_n] = on;
    cap_ev_n++;
  }
}

/* ANC on / off as the capture sees it: the single loop (mode 4) or both loops (mode 8). */
static uint8_t cap_anc_on(void)
{
  return (cap_mode == 8) ? dual_enabled : anc.enabled;
}

static void cap_set_anc(uint8_t on)
{
  if (cap_mode == 8)
  {
    dual_enabled = on;
    dual_apply_enabled();
  }
  else
  {
    anc.enabled = on;
  }
}

/* Audio task, modes 4 and 8, once per frame after Anc_Process: mic = AIN0..AIN3
 * (cap_ch of them are recorded). */
static void cap_frame(const int32_t *mic)
{
  uint32_t nch = cap_ch;
  if (cap_start_req)
  {
    cap_start_req = 0;
    cap_n = 0;
    cap_ev_n = 0;
    cap_sub = 0;
    cap_toggle_ctr = 0;
    memset(cap_acc, 0, sizeof(cap_acc));
    cap_prev_enabled = cap_anc_on();
    if (cap_auto)
    {
      cap_set_anc(0);   /* start with ANC paused: the first stretch is the reference */
    }
    cap_last_enabled = cap_anc_on();
    cap_event(cap_last_enabled);
    cap_active = 1;
  }
  if (!cap_active)
  {
    return;
  }
  if (cap_anc_on() != cap_last_enabled)
  {
    cap_last_enabled = cap_anc_on();
    cap_event(cap_last_enabled);
  }
  for (uint32_t ch = 0; ch < nch; ch++)
  {
    cap_acc[ch] += mic[ch];
  }
  if (++cap_sub == CAP_RATE_DIV)
  {
    cap_sub = 0;
    for (uint32_t ch = 0; ch < nch; ch++)
    {
      int32_t v = cap_acc[ch] / (int32_t)(CAP_RATE_DIV * 256U);   /* 24 -> 16 bit */
      cap_buf[nch * cap_n + ch] = (int16_t)(v > 32767 ? 32767 : (v < -32768 ? -32768 : v));
      cap_acc[ch] = 0;
    }
    if (++cap_n >= cap_len)
    {
      cap_active = 0;
      cap_set_anc(cap_prev_enabled);
      cap_done = 1;
      return;
    }
  }
  if (cap_auto && ++cap_toggle_ctr >= CAP_TOGGLE_FRAMES)
  {
    cap_toggle_ctr = 0;
    cap_set_anc(!cap_anc_on());
  }
}

/* Main loop: send one message, waiting for room (gives up after 3 s: nobody reading). */
static bool cap_send(const uint8_t *msg, size_t len)
{
  int64_t t0 = esp_timer_get_time();
  while (!uart_send(msg, len))
  {
    if (esp_timer_get_time() - t0 > 3000000)
    {
      return false;
    }
    vTaskDelay(1);
  }
  return true;
}

static size_t base64(uint8_t *dst, const uint8_t *src, size_t n)
{
  static const char tab[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  size_t o = 0;
  for (size_t i = 0; i < n; i += 3U)
  {
    uint32_t v = (uint32_t)src[i] << 16;
    if (i + 1U < n) v |= (uint32_t)src[i + 1U] << 8;
    if (i + 2U < n) v |= src[i + 2U];
    dst[o++] = (uint8_t)tab[(v >> 18) & 63U];
    dst[o++] = (uint8_t)tab[(v >> 12) & 63U];
    dst[o++] = (i + 1U < n) ? (uint8_t)tab[(v >> 6) & 63U] : (uint8_t)'=';
    dst[o++] = (i + 2U < n) ? (uint8_t)tab[v & 63U] : (uint8_t)'=';
  }
  return o;
}

/* Main loop: the whole capture as text. Blocks the main loop while it runs (audio
 * goes on on the other core). Lines: CAP,begin,<rate>,<channels>,<frames>,<events>,
 * <lp Hz>,<taps>,<stride>; CAP,ev,<frame>,<1 = ANC on>; D,<n>,<base64 of 192 bytes
 * (96 / channels frames), little-endian int16, the channels of a frame in order (mode 4:
 * reference, error; mode 8: A reference, A error, B reference, B error)>;
 * CAP,end,<frames>,<sum of all bytes>. */
#define CAP_LINE_SAMPLES 96U
static void cap_dump(void)
{
  char msg[400];
  uint32_t n = cap_n, sum = 0;
  uint32_t nch = cap_ch;
  uint32_t line_frames = CAP_LINE_SAMPLES / nch;
  const Anc *a = (cap_mode == 8) ? &anc_dual[0] : &anc;
  int len = snprintf(msg, sizeof(msg), "\nCAP,begin,%u,%lu,%lu,%lu,%lu,%lu,%lu\n", (unsigned)CAP_RATE,
                     (unsigned long)nch, (unsigned long)n, (unsigned long)cap_ev_n,
                     (unsigned long)a->lp_hz, (unsigned long)a->w_n, (unsigned long)a->w_stride);
  if (!cap_send((const uint8_t *)msg, (size_t)len))
  {
    return;
  }
  for (uint32_t i = 0; i < cap_ev_n; i++)
  {
    len = snprintf(msg, sizeof(msg), "CAP,ev,%lu,%u\n", (unsigned long)cap_ev_idx[i], cap_ev_on[i]);
    if (!cap_send((const uint8_t *)msg, (size_t)len))
    {
      return;
    }
  }
  const uint8_t *bytes = (const uint8_t *)cap_buf;
  uint32_t lines = 0;
  uint32_t frame_bytes = 2U * nch;
  for (uint32_t f = 0; f < n; f += line_frames, lines++)
  {
    uint32_t k = (n - f < line_frames) ? n - f : line_frames;
    const uint8_t *src = &bytes[frame_bytes * f];
    for (uint32_t b = 0; b < frame_bytes * k; b++)
    {
      sum += src[b];
    }
    len = snprintf(msg, sizeof(msg), "D,%lu,", (unsigned long)lines);
    len += (int)base64((uint8_t *)&msg[len], src, frame_bytes * k);
    msg[len++] = '\n';
    if (!cap_send((const uint8_t *)msg, (size_t)len))
    {
      ESP_LOGW(TAG, "dump stopped: the PC is not reading");
      return;
    }
    if ((lines & 63U) == 63U)
    {
      vTaskDelay(1);   /* let the idle task run (watchdog) */
    }
  }
  len = snprintf(msg, sizeof(msg), "CAP,end,%lu,%lu\n", (unsigned long)n, (unsigned long)sum);
  cap_send((const uint8_t *)msg, (size_t)len);
}

/* Serial commands that stand in for button presses: set by the main loop, taken by the
 * audio task at the start of a block (they skip the debounce). */
#define CMD_B1    0x01U
#define CMD_REC   0x02U
#define CMD_PLAY  0x04U
#define CMD_ANC   0x08U
#define CMD_CAL   0x10U
static volatile uint32_t cmd_presses;

/* ---- I2C and codec setup -------------------------------------------------- */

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

/* ---- I2S (replaces SAI1 + GPDMA) ------------------------------------------ */

/* The I2S driver ran out of filled speaker blocks / free mic blocks: audio_task was
 * late. Called from the I2S interrupt. */
static IRAM_ATTR bool i2s_tx_late(i2s_chan_handle_t handle, i2s_event_data_t *event, void *ctx)
{
  (void)handle; (void)event; (void)ctx;
  audio_tx_underruns++;
  return false;
}

static IRAM_ATTR bool i2s_rx_late(i2s_chan_handle_t handle, i2s_event_data_t *event, void *ctx)
{
  (void)handle; (void)event; (void)ctx;
  audio_rx_overruns++;
  return false;
}

/* Preload every TX DMA buffer with zeros (so output starts silent), then
 * start TX and RX, which starts MCLK, BCLK and the frame sync. */
static void i2s_start(void)
{
  memset(audio_tx_buf, 0, sizeof(audio_tx_buf));
  size_t loaded;
  do
  {
    ESP_ERROR_CHECK(i2s_channel_preload_data(i2s_tx, audio_tx_buf, sizeof(audio_tx_buf), &loaded));
  } while (loaded == sizeof(audio_tx_buf));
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
  /* If audio_task ever falls behind, send silence rather than repeat old audio. */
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

  /* TX: slots 0+1 (speakers). RX: slots 0-3 (mics). Same frame timing, so they
   * pair into full duplex. */
  ESP_ERROR_CHECK(i2s_channel_init_tdm_mode(i2s_tx, &tdm_cfg));
  tdm_cfg.slot_cfg.slot_mask = I2S_TDM_SLOT0 | I2S_TDM_SLOT1 | I2S_TDM_SLOT2 | I2S_TDM_SLOT3;
  ESP_ERROR_CHECK(i2s_channel_init_tdm_mode(i2s_rx, &tdm_cfg));

  const i2s_event_callbacks_t tx_cbs = { .on_send_q_ovf = i2s_tx_late };
  const i2s_event_callbacks_t rx_cbs = { .on_recv_q_ovf = i2s_rx_late };
  ESP_ERROR_CHECK(i2s_channel_register_event_callback(i2s_tx, &tx_cbs, NULL));
  ESP_ERROR_CHECK(i2s_channel_register_event_callback(i2s_rx, &rx_cbs, NULL));

  /* MCLK gets the strongest drive (~40 mA) so its edges reach full swing
   * through the jumper wire and the codec input. The other I2S outputs stay
   * at the IDF default (~20 mA). */
  gpio_set_drive_capability(PIN_I2S_MCLK, GPIO_DRIVE_CAP_3);
  i2s_start();
  ESP_LOGI(TAG, "I2S TDM running: %u Hz, %u slots x 32 bit, MCLK %u Hz, %u-frame blocks",
           AUDIO_RATE, AUDIO_TDM_SLOTS, AUDIO_MCLK_HZ, AUDIO_BLOCK_FRAMES);
}

/* ---- Audio processing (was the SAI DMA interrupt) -------------------------- */

/* Start playing the last recording (called from the audio task). */
static void Audio_StartPlayback(void)
{
  for (uint32_t ch = 0; ch < 2; ch++)
  {
    /* In the split test both outputs play the single track in rec_buf[0]. */
    uint32_t src = rec_split_test ? 0U : ch;
    rec_clip[ch] = (Audio_Clip){ rec_buf[src], recorder[src].len, 0, 0, REC_RATIO };
  }
  play_left = recorder[0].len * REC_RATIO;
  app_state = APP_PLAYING;
}

/* Mean square over ANC_MEAS_FRAMES -> dBFS of a sine with the same power. */
static float meas_db(float acc)
{
  float ms = 2.0f * acc / (float)ANC_MEAS_FRAMES;
  return (ms > 1e-14f) ? 10.0f * log10f(ms) : -140.0f;
}

/* One frame of a dual-ANC loop's level measurement (see Dual_Meas). */
static void dual_meas_add(Dual_Meas *m, const Anc *a, const Dual_Cfg *c,
                          const int32_t *mic, float anti)
{
  if (a->phase == ANC_CALIBRATE || m->enabled != a->enabled)
  {
    /* Calibrating, or paused / resumed: start a fresh window. */
    m->acc_ref = m->acc_err = m->acc_out = 0.0f;
    m->n = 0;
    m->enabled = a->enabled;
    return;
  }
  float r = (float)(mic[c->ref] - mic_meter[c->ref].dc) * (1.0f / 8388608.0f);
  float e = (float)(mic[c->err] - mic_meter[c->err].dc) * (1.0f / 8388608.0f);
  m->acc_ref += r * r;
  m->acc_err += e * e;
  m->acc_out += anti * anti;
  if (++m->n == ANC_MEAS_FRAMES)
  {
    m->ref_db = meas_db(m->acc_ref);
    m->err_db = meas_db(m->acc_err);
    m->out_db = meas_db(m->acc_out);
    if (a->enabled && a->cal_ok)
    {
      m->err_on_db = m->err_db;
      m->have_on = 1;
    }
    else
    {
      m->err_off_db = m->err_db;
      m->have_off = 1;
    }
    if (m->have_on && m->have_off)
    {
      m->reduction_db = m->err_off_db - m->err_on_db;
    }
    m->acc_ref = m->acc_err = m->acc_out = 0.0f;
    m->n = 0;
  }
}

/* ANC on / off (D6, B1 in the ANC modes, command "a"): pauses or resumes the anti-noise.
 * W is kept, so ANC resumes where it left off. Ignored while calibrating. */
static void anc_toggle(void)
{
  if (audio_mode == 4)
  {
    if (anc.phase != ANC_CALIBRATE)
    {
      anc.enabled = !anc.enabled;
    }
  }
  else if (audio_mode == 8 && dual_stage == DUAL_RUN)
  {
    dual_enabled = !dual_enabled;
    dual_apply_enabled();
  }
}

/* The one LED stands in for the STM32's three: flashing while recording, on during
 * playback; otherwise on while the tone plays (mode 3), while ANC is actually running
 * (modes 4 and 8), or while speaker 1 plays (mode 5). Called once per block. */
static void led_update(void)
{
  static int last = -1;
  int on = 0;
  if (app_state == APP_RECORDING)
  {
    on = led_flash;
  }
  else if (app_state == APP_PLAYING)
  {
    on = 1;
  }
  else if (audio_mode == 3)
  {
    on = tone_enabled;
  }
  else if (audio_mode == 4)
  {
    on = (anc.phase == ANC_ON && anc.cal_ok && anc.enabled);
  }
  else if (audio_mode == 8)
  {
    on = (dual_stage == DUAL_RUN && dual_enabled
          && ((anc_dual[0].cal_ok && dual_loop_on[0]) || (anc_dual[1].cal_ok && dual_loop_on[1])));
  }
  else if (audio_mode == 5)
  {
    on = (spk_frames < SPK_ID_FRAMES);
  }
  if (on != last)
  {
    last = on;
    gpio_set_level(PIN_LED, on ? LED_ON : LED_OFF);
  }
}

/* Process one block: rx holds AUDIO_BLOCK_FRAMES frames of mic samples (slot 0,
 * slot 1), tx receives the matching speaker samples. Runs in audio_task. */
static void Audio_ProcessBlock(const uint32_t *rx, uint32_t *tx)
{
  uint32_t t_start = esp_cpu_get_cycle_count();
  uint32_t anc_sum = 0, anc_count = 0, anc_max = 0;

  /* Buttons are read once per block (167 us) but debounced per frame, so the 20 ms
   * of Audio_ButtonPressed still applies. Serial commands count as a press. */
  uint8_t b1_pin = (gpio_get_level(PIN_B1_BTN) == 0);
  uint8_t play_pin = (gpio_get_level(PIN_PLAY_BTN) == 0);
  uint8_t anc_pin = (gpio_get_level(PIN_ANC_BTN) == 0);
  uint8_t cal_pin = (gpio_get_level(PIN_CAL_BTN) == 0);
  uint32_t cmds = __atomic_exchange_n(&cmd_presses, 0U, __ATOMIC_ACQ_REL);

  /* Dual ANC split over the cores: hand this block's B samples to core 0 (see
   * anc_b_task). b_owned: core 0 owns loop B this block, so the frame loop leaves it
   * alone; b_sent: a job went out and its result is collected after the frame loop;
   * b_discard: B was reset during the block, so its result is stale. */
  uint8_t b_owned = dual_split && audio_mode == 8 && anc_last_mode == 8 && app_state == APP_IDLE
                    && !anc_restart && dual_stage != DUAL_CAL_A;
  uint8_t b_sent = 0;
  b_discard = 0;
  if (b_owned)
  {
    if (b_idle())
    {
      const Dual_Cfg *c = &dual_cfg[1];
      for (uint32_t f = 0; f < AUDIO_BLOCK_FRAMES; f++)
      {
        b_job.ref[f] = (float)Audio_FromSai24(rx[AUDIO_MICS * f + c->ref]) * (1.0f / 8388608.0f);
        b_job.err[f] = (float)Audio_FromSai24(rx[AUDIO_MICS * f + c->err]) * (1.0f / 8388608.0f);
      }
      __atomic_store_n(&b_req_seq, b_req_seq + 1U, __ATOMIC_RELEASE);
      xTaskNotifyGive(anc_b_handle);
      b_sent = 1;
    }
    else
    {
      b_skipped++;   /* still on the last block: B misses this one */
    }
  }
  else if (!b_idle())
  {
    b_wait_idle();   /* "split" just turned off, or a mode change: B must be finished */
  }
  int32_t blk_mic[AUDIO_BLOCK_FRAMES][AUDIO_MICS];   /* for B's level measurement */

  for (uint32_t f = 0; f < AUDIO_BLOCK_FRAMES; f++)
  {
    int32_t mic[AUDIO_MICS];
    int32_t codec_in[2];
    /* AIN2 / AIN3: only metered, for the four-mic monitor. Mics 1 and 2 (AIN0 / AIN1)
     * follow, with the STM32's stream bookkeeping. */
    for (uint32_t ch = 2; ch < AUDIO_MICS; ch++)
    {
      mic[ch] = Audio_FromSai24(rx[AUDIO_MICS * f + ch]);
      Audio_MeterAdd((Audio_Meter *)&mic_meter[ch], mic[ch]);
      int32_t dev = mic[ch] - mic_meter[ch].dc;
      uint32_t mag = (dev < 0) ? (uint32_t)(-(int64_t)dev) : (uint32_t)dev;
      if (mag > mic4_peak[ch])
      {
        mic4_peak[ch] = mag;
      }
    }
    for (uint32_t ch = 0; ch < 2; ch++)
    {
      codec_in[ch] = Audio_FromSai24(rx[AUDIO_MICS * f + ch]);
      if (stream_mode == 3)
      {
        Audio_MeterAdd(&codec_meter[ch], codec_in[ch]);
        int32_t cdev = codec_in[ch] - codec_meter[ch].dc;
        uint32_t cmag = (cdev < 0) ? (uint32_t)(-(int64_t)cdev) : (uint32_t)cdev;
        if (cmag > stream_peak[2U + ch])
        {
          stream_peak[2U + ch] = cmag;
        }
      }
      mic[ch] = codec_in[ch];
      Audio_MeterAdd((Audio_Meter *)&mic_meter[ch], mic[ch]);
      int32_t dev = mic[ch] - mic_meter[ch].dc;
      uint32_t mag = (dev < 0) ? (uint32_t)(-(int64_t)dev) : (uint32_t)dev;
      if (mag > stream_peak[ch])
      {
        stream_peak[ch] = mag;
      }
    }

    memcpy(blk_mic[f], mic, sizeof(mic));
    uint8_t b1_raw = b1_pin;
    /* B1 toggles the tone (mode 3) or ANC (mode 4, after calibration); in the other
     * modes it starts a recording. */
    uint8_t tone_mode = (audio_mode == 3) && (app_state == APP_IDLE);
    uint8_t anc_mode = (audio_mode == 4 || audio_mode == 8) && (app_state == APP_IDLE);
    uint8_t b1_cmd = (f == 0U) && (cmds & CMD_B1);
    if (Audio_ButtonPressed(&tone_button, (tone_mode || anc_mode) && b1_raw)
        || (b1_cmd && (tone_mode || anc_mode)))
    {
      if (tone_mode)
      {
        tone_enabled = !tone_enabled;
      }
      else
      {
        anc_toggle();
      }
    }
    uint8_t rec_raw = !tone_mode && !anc_mode && b1_raw;
    uint8_t rec_cmd = (f == 0U) && ((cmds & CMD_REC) || (b1_cmd && !tone_mode && !anc_mode));
    if (Audio_ButtonPressed(&rec_button, rec_raw) || rec_cmd)
    {
      Audio_RecStart(&recorder[0]);
      Audio_RecStart(&recorder[1]);
      app_state = APP_RECORDING;
      led_count = 0;
      led_flash = 1;
      rec_frames = 0;
    }
    /* ANC buttons: act while idle (not while recording or playing back). */
    uint8_t anc_press = Audio_ButtonPressed(&anc_button, anc_pin) || ((f == 0U) && (cmds & CMD_ANC));
    uint8_t cal_press = Audio_ButtonPressed(&cal_button, cal_pin) || ((f == 0U) && (cmds & CMD_CAL));
    if (anc_press)
    {
      anc_btn_presses++;
    }
    if (cal_press)
    {
      cal_btn_presses++;
    }
    if (app_state == APP_IDLE)
    {
      uint8_t in_anc = (audio_mode == 4 || audio_mode == 8);
      if (cal_press)
      {
        if (!in_anc)
        {
          audio_mode = anc_home_mode;
        }
        anc_restart = 1;
      }
      else if (anc_press)
      {
        if (!in_anc)
        {
          audio_mode = anc_home_mode;   /* entering an ANC mode calibrates first */
        }
        else
        {
          anc_toggle();
        }
      }
    }
    uint8_t play_cmd = (f == 0U) && (cmds & CMD_PLAY);
    if ((Audio_ButtonPressed(&play_button, play_pin) || play_cmd)
        && app_state != APP_RECORDING && recorder[0].len > 0)
    {
      Audio_StartPlayback();
    }

    int32_t out[2] = { 0, 0 };
    if (cap_active && (audio_mode != cap_mode || app_state != APP_IDLE || anc_restart))
    {
      /* Left the ANC mode (or recalibrating) mid-capture: keep what was recorded. */
      cap_active = 0;
      cap_done = 1;
    }
    if (app_state == APP_RECORDING)
    {
      uint8_t second_half = (rec_split_test && rec_frames >= REC_SPLIT_FRAMES) ? 1U : 0U;
      rec_frames++;
      if (++led_count == LED_FLASH_FRAMES)
      {
        led_count = 0;
        led_flash ^= 1U;
      }
      uint8_t full;
      if (rec_split_test)
      {
        full = Audio_RecAdd(&recorder[0], second_half ? mic[1] : mic[0]);
      }
      else
      {
        full = Audio_RecAdd(&recorder[0], mic[0]);
        full |= Audio_RecAdd(&recorder[1], mic[1]);
      }
      if (full)
      {
        /* Recording done: play it back straight away. */
        Audio_StartPlayback();
      }
    }
    else if (app_state == APP_PLAYING)
    {
      out[0] = Audio_ClipNext(&rec_clip[0]);
      out[1] = Audio_ClipNext(&rec_clip[1]);
      if (--play_left == 0U)
      {
        app_state = APP_IDLE;
      }
    }
    else if (audio_mode == 0)
    {
      out[0] = Audio_ClipNext(&clip);
      out[1] = out[0];
    }
    else if (audio_mode == 1)
    {
      out[0] = mic[0];
      out[1] = mic[1];
    }
    else if (audio_mode == 3)
    {
      out[0] = tone_enabled ? Audio_ToneNext(&tone) : 0;
      out[1] = out[0];
    }
    else if (audio_mode == 4)
    {
      if (anc_last_mode != 4 || anc_restart)
      {
        /* Entering the demo, or the recalibrate button: start again from calibration. */
        anc_restart = 0;
        Anc_Init(&anc, 48000.0f, ANC_PROBE_LEVEL);
        anc_meas_have_on = anc_meas_have_off = 0;
        anc_reduction_db = anc_reduction_vs_ref_db = 0.0f;
        anc.continuous = anc_continuous;
        Audio_ToneSet(&anc_noise, ANC_HZ, 48000.0f, ANC_NOISE_LEVEL);
        anc_lp_applied_single = UINT32_MAX;   /* Anc_Init cleared the low-pass */
      }
      uint32_t lp_hz = anc_lp_hz;
      uint32_t lp_key = lp_hz | (anc_dil << 24);   /* lp <= 20000 < 2^24 */
      if (lp_key != anc_lp_applied_single)
      {
        Anc_SetMaxStride(&anc, lp_key >> 24);
        Anc_SetLowpass(&anc, 48000.0f, (float)lp_hz);
        anc_lp_applied_single = lp_key;
      }
      Anc_Phase phase_before = anc.phase;
      uint32_t t_anc = esp_cpu_get_cycle_count();
      float anti = Anc_Process(&anc, (float)mic[0] * (1.0f / 8388608.0f),
                               (float)mic[1] * (1.0f / 8388608.0f));
      uint32_t dt = esp_cpu_get_cycle_count() - t_anc;
      cap_frame(mic);
      anc_cycles_last = dt;
      volatile uint32_t *phase_max = (phase_before == ANC_CALIBRATE) ? &anc_cycles_max_cal
                                     : (phase_before == ANC_OFF) ? &anc_cycles_max_off : &anc_cycles_max_on;
      if (dt > *phase_max)
      {
        *phase_max = dt;
      }
      anc_sum += dt;
      anc_count++;
      if (dt > anc_max)
      {
        anc_max = dt;
      }
      /* Level measurement (see anc_reduction_db). */
      if (anc.phase == ANC_CALIBRATE || anc_meas_enabled != anc.enabled)
      {
        /* Calibrating, or B1 pressed: start a fresh window. */
        anc_meas_acc[0] = anc_meas_acc[1] = 0.0f;
        anc_meas_out_acc = 0.0f;
        anc_meas_clip0 = anc.clip_count;
        anc_meas_n = 0;
        anc_meas_enabled = anc.enabled;
      }
      else
      {
        for (uint32_t ch = 0; ch < 2; ch++)
        {
          float v = (float)(mic[ch] - mic_meter[ch].dc) * (1.0f / 8388608.0f);
          anc_meas_acc[ch] += v * v;
        }
        anc_meas_out_acc += anti * anti;
        if (++anc_meas_n == ANC_MEAS_FRAMES)
        {
          float out_ms = 2.0f * anc_meas_out_acc / (float)ANC_MEAS_FRAMES;
          anc_out_db = (out_ms > 1e-14f) ? 10.0f * log10f(out_ms) : -140.0f;
          anc_clip_pct = 100.0f * (float)(anc.clip_count - anc_meas_clip0) / (float)ANC_MEAS_FRAMES;
          float xf_ms = 2.0f * anc.xf_energy / (float)anc.w_n;
          anc_xf_db = (xf_ms > 1e-14f) ? 10.0f * log10f(xf_ms) : -140.0f;
          anc_xf_floor_db = 10.0f * log10f(2.0f * anc.xf_floor);
          anc_meas_out_acc = 0.0f;
          anc_meas_clip0 = anc.clip_count;
          /* Mean square -> dBFS of a sine with the same power (peak = sqrt(2) * rms). */
          float db[2];
          for (uint32_t ch = 0; ch < 2; ch++)
          {
            float ms = 2.0f * anc_meas_acc[ch] / (float)ANC_MEAS_FRAMES;
            db[ch] = (ms > 1e-14f) ? 10.0f * log10f(ms) : -140.0f;
            anc_meas_acc[ch] = 0.0f;
          }
          anc_meas_n = 0;
          anc_mic1_db = db[0];
          anc_mic2_db = db[1];
          if (anc.enabled && anc.cal_ok)
          {
            anc_mic2_on_db = db[1];
            anc_rel_on_db = db[1] - db[0];
            anc_meas_have_on = 1;
          }
          else
          {
            anc_mic2_off_db = db[1];
            anc_rel_off_db = db[1] - db[0];
            anc_meas_have_off = 1;
          }
          if (anc_meas_have_on && anc_meas_have_off)
          {
            anc_reduction_db = anc_mic2_off_db - anc_mic2_on_db;
            anc_reduction_vs_ref_db = anc_rel_off_db - anc_rel_on_db;
          }
        }
      }

      /* Anti-noise on ANC_SPEAKER, the noise tone on the other output. The noise source
       * must be silent while the anti-noise speaker -> mic 2 path is learned. */
      out[ANC_SPEAKER] = (int32_t)(anti * 8388607.0f);
      out[NOISE_SPEAKER] = (!SINGLE_ANC_ONLY && anc_play_noise && anc.phase != ANC_CALIBRATE)
                             ? Audio_ToneNext(&anc_noise) : 0;
    }
    else if (audio_mode == 5)
    {
      if (anc_last_mode != 5)
      {
        Audio_ToneSet(&spk_tone[0], 440.0f, 48000.0f, 0.25f);
        Audio_ToneSet(&spk_tone[1], 880.0f, 48000.0f, 0.25f);
        spk_frames = 0;
      }
      uint32_t which = (spk_frames < SPK_ID_FRAMES) ? 0U : 1U;
      if (spk_frames == 0U || spk_frames == SPK_ID_FRAMES)
      {
        spk_report = (uint8_t)(which + 1U);
      }
      out[which] = Audio_ToneNext(&spk_tone[which]);
      if (++spk_frames == 2U * SPK_ID_FRAMES)
      {
        spk_frames = 0;
      }
    }
    else if (audio_mode == 6)
    {
      if (anc_last_mode != 6)
      {
        Audio_ToneSet(&xtalk_tone, XTALK_HZ, 48000.0f, XTALK_LEVEL);
        Audio_ToneLevelInit(&xtalk_level[0], XTALK_HZ, 48000.0f);
        Audio_ToneLevelInit(&xtalk_level[1], XTALK_HZ, 48000.0f);
        xtalk_frames = 0;
        xtalk_on = 1;
      }
      out[ANC_SPEAKER] = xtalk_on ? Audio_ToneNext(&xtalk_tone) : 0;
      if (xtalk_frames >= XTALK_SETTLE)
      {
        Audio_ToneLevelAdd(&xtalk_level[0], mic[0]);
        Audio_ToneLevelAdd(&xtalk_level[1], mic[1]);
      }
      if (++xtalk_frames == XTALK_FRAMES)
      {
        volatile float *dst = xtalk_on ? xtalk_on_db : xtalk_off_db;
        for (uint32_t ch = 0; ch < 2; ch++)
        {
          dst[ch] = Audio_ToneLevelTake(&xtalk_level[ch]);
          xtalk_gain_db[ch] = xtalk_on_db[ch] - xtalk_off_db[ch];
        }
        xtalk_report_on = xtalk_on;
        xtalk_report = 1;
        xtalk_on ^= 1U;
        xtalk_frames = 0;
      }
    }
    else if (audio_mode == 8)
    {
      if (anc_last_mode != 8 || anc_restart)
      {
        /* Entering dual ANC, or the recalibrate button: both loops from calibration. */
        anc_restart = 0;
        b_wait_idle();
        b_discard = 1;
        for (uint32_t i = 0; i < 2U; i++)
        {
          Anc_Init(&anc_dual[i], 48000.0f, ANC_PROBE_LEVEL);
          anc_dual[i].continuous = 1;
          memset(&dual_meas[i], 0, sizeof(dual_meas[i]));
        }
        dual_enabled = 1;
        dual_stage = DUAL_CAL_A;
        anc_lp_applied_dual = UINT32_MAX;   /* Anc_Init cleared the low-pass */
      }
      uint32_t lp_hz = anc_lp_hz;
      uint32_t lp_key = lp_hz | (anc_dil << 24);
      if (lp_key != anc_lp_applied_dual)
      {
        b_wait_idle();
        b_discard = 1;
        for (uint32_t i = 0; i < 2U; i++)
        {
          Anc_SetMaxStride(&anc_dual[i], lp_key >> 24);
          Anc_SetLowpass(&anc_dual[i], 48000.0f, (float)lp_hz);
        }
        anc_lp_applied_dual = lp_key;
      }
      if (dual_loop_req)
      {
        /* "a A" / "a B": switch one loop; W is kept, as for the button. */
        uint8_t req = __atomic_exchange_n(&dual_loop_req, 0, __ATOMIC_ACQ_REL);
        for (uint32_t i = 0; i < 2U; i++)
        {
          if (req & (1U << i))
          {
            dual_loop_on[i] = !dual_loop_on[i];
          }
        }
        if (dual_stage == DUAL_RUN)
        {
          dual_apply_enabled();
        }
      }
      float anti[2] = { 0.0f, 0.0f };
      uint32_t t_anc = esp_cpu_get_cycle_count();
      /* A always runs (held silent while B calibrates); B starts once A is calibrated,
       * here or on core 0 (b_owned). */
      for (uint32_t i = 0; i < 2U; i++)
      {
        if (i == 1U && (dual_stage == DUAL_CAL_A || b_owned))
        {
          break;
        }
        const Dual_Cfg *c = &dual_cfg[i];
        anti[i] = Anc_Process(&anc_dual[i], (float)mic[c->ref] * (1.0f / 8388608.0f),
                              (float)mic[c->err] * (1.0f / 8388608.0f));
      }
      uint32_t dt = esp_cpu_get_cycle_count() - t_anc;
      anc_cycles_last = dt;
      if (dt > anc_cycles_max_on)
      {
        anc_cycles_max_on = dt;   /* both loops together (A only when split) */
      }
      anc_sum += dt;
      anc_count++;
      if (dt > anc_max)
      {
        anc_max = dt;
      }
      if (dual_stage == DUAL_CAL_A && anc_dual[0].phase != ANC_CALIBRATE)
      {
        dual_stage = DUAL_CAL_B;
        anc_dual[0].enabled = 0;   /* A silent while B learns its path */
      }
      else if (!b_owned && dual_stage == DUAL_CAL_B && anc_dual[1].phase != ANC_CALIBRATE)
      {
        dual_stage = DUAL_RUN;
        dual_apply_enabled();
      }
      cap_frame(mic);
      for (uint32_t i = 0; i < (b_owned ? 1U : 2U); i++)
      {
        dual_meas_add(&dual_meas[i], &anc_dual[i], &dual_cfg[i], mic, anti[i]);
        out[dual_cfg[i].spk] = (int32_t)(anti[i] * 8388607.0f);
      }
    }
    /* audio_mode 7 (four-mic monitor): the speakers stay silent (out = 0); the levels
     * are measured above for every mode. */
    uint8_t mode_now = (app_state == APP_IDLE) ? audio_mode : 0xFF;
    anc_last_mode = mode_now;
    tx[2 * f] = Audio_ToSai24(out[0]);
    tx[2 * f + 1] = Audio_ToSai24(out[1]);

    /* Streams: hand data to the main loop, which does the slow work. */
    if (++stream_frames >= MIC_STREAM_FRAMES)
    {
      mic_report[0] = stream_peak[0];
      mic_report_anc = (audio_mode == 4 && app_state == APP_IDLE)
                         ? ((anc.phase == ANC_ON && !anc.enabled) ? (uint8_t)ANC_OFF : (uint8_t)anc.phase)
                         : 0xFFU;
      mic_report[1] = stream_peak[1];
      mic_report[2] = stream_peak[2];
      mic_report[3] = stream_peak[3];
      mic4_report[0] = stream_peak[0];
      mic4_report[1] = stream_peak[1];
      for (uint32_t ch = 2; ch < AUDIO_MICS; ch++)
      {
        mic4_report[ch] = mic4_peak[ch];
        mic4_peak[ch] = 0;
      }
      mic_report_ready = 1;
      for (uint32_t i = 0; i < 4U; i++)
      {
        stream_peak[i] = 0;
      }
      stream_frames = 0;
    }
    int32_t spec_src = (spec_ch < 2U) ? mic[spec_ch] : codec_in[spec_ch - 2U];
    if (spec_collecting && Audio_SpectrumAdd(&spectrum, spec_src))
    {
      __atomic_thread_fence(__ATOMIC_RELEASE);
      spec_collecting = 0;
    }
  }

  if (b_sent)
  {
    /* Collect loop B from core 0: its anti-noise into the speaker block, its levels. */
    uint32_t t_wait = esp_cpu_get_cycle_count();
    while (!b_idle() && esp_cpu_get_cycle_count() - t_start < ANC_B_DEADLINE)
    {
    }
    uint32_t waited = esp_cpu_get_cycle_count() - t_wait;
    if (waited > b_wait_max)
    {
      b_wait_max = waited;
    }
    if (!b_idle())
    {
      b_late++;   /* B's speaker stays silent this block */
    }
    else if (!b_discard && audio_mode == 8 && app_state == APP_IDLE)
    {
      const Dual_Cfg *c = &dual_cfg[1];
      for (uint32_t f = 0; f < AUDIO_BLOCK_FRAMES; f++)
      {
        float anti = b_job.out[f];
        dual_meas_add(&dual_meas[1], &anc_dual[1], c, blk_mic[f], anti);
        tx[2U * f + c->spk] = Audio_ToSai24((int32_t)(anti * 8388607.0f));
      }
      if (dual_stage == DUAL_CAL_B && anc_dual[1].phase != ANC_CALIBRATE)
      {
        dual_stage = DUAL_RUN;
        dual_apply_enabled();
      }
    }
  }

  led_update();
  audio_frames += AUDIO_BLOCK_FRAMES;
  audio_blocks++;
  if (anc_count != 0U)
  {
    portENTER_CRITICAL(&anc_win_lock);
    anc_win_sum += anc_sum;
    anc_win_count += anc_count;
    if (anc_max > anc_win_max)
    {
      anc_win_max = anc_max;
    }
    portEXIT_CRITICAL(&anc_win_lock);
  }
  uint32_t cycles = esp_cpu_get_cycle_count() - t_start;
  if (cycles > AUDIO_BLOCK_FRAMES * AUDIO_FRAME_CYCLES)
  {
    audio_overruns++;
  }
  if (cycles > audio_isr_max_cycles)
  {
    audio_isr_max_cycles = cycles;
  }
  if (cycles > audio_win_max_cycles)
  {
    audio_win_max_cycles = cycles;
  }
}

/* The STM32 ran Audio_ProcessBlock() from the SAI DMA half / complete interrupts.
 * Here the blocking read waits for the next mic block (the DMA has just filled it),
 * and the write queues the matching speaker block, so the loop runs once per block
 * in step with the I2S clock. Alone on core 1 at high priority, so nothing else can
 * delay it by a block. */
static void audio_task(void *arg)
{
  (void)arg;
  size_t n;

  /* The DMA ran while the codec was set up: drop the mic blocks that piled up, so
   * the mic -> speaker delay starts (and stays) at its minimum. */
  while (i2s_channel_read(i2s_rx, audio_rx_buf, sizeof(audio_rx_buf), &n, 0) == ESP_OK)
  {
  }
  audio_tx_underruns = 0;
  audio_rx_overruns = 0;

  while (1)
  {
    if (i2s_channel_read(i2s_rx, audio_rx_buf, sizeof(audio_rx_buf), &n, 100) != ESP_OK)
    {
      audio_sai_errors++;
      continue;
    }
    Audio_ProcessBlock(audio_rx_buf, audio_tx_buf);
    if (i2s_channel_write(i2s_tx, audio_tx_buf, sizeof(audio_tx_buf), &n, 100) != ESP_OK)
    {
      audio_sai_errors++;
    }
  }
}

/* ---- Serial commands (were debugger Live Watch edits) ---------------------- */

static void print_help(void)
{
  ESP_LOGI(TAG, "Commands (type + Enter):");
  ESP_LOGI(TAG, "  0..8   audio_mode: 0 song, 1 mic passthrough, 2 silence, 3 tone,");
  ESP_LOGI(TAG, "         4 ANC demo (recalibrates), 5 speaker ID test, 6 crosstalk test,");
  ESP_LOGI(TAG, "         7 four-mic level monitor (AIN0-AIN3),");
  ESP_LOGI(TAG, "         8 dual ANC: A = AIN0/AIN1 -> %s, B = AIN2/AIN3 -> %s (recalibrates)",
           ANC_SPEAKER ? "R" : "L", ANC_SPEAKER ? "L" : "R");
  ESP_LOGI(TAG, "  s0..s3 stream_mode: 0 off, 1 MIC levels, 2 FFT, 3 LVL+FFT (tools/*.py)");
  ESP_LOGI(TAG, "  b      B1 / BOOT button: tone on/off (3), ANC pause (4), else record");
  ESP_LOGI(TAG, "  r      record 10 s (both mics), then play back");
  ESP_LOGI(TAG, "  p      play the last recording again");
  ESP_LOGI(TAG, "  a      ANC on/off (D6 button): pause/resume, or start the last ANC mode");
  ESP_LOGI(TAG, "  a A    dual ANC: switch loop A alone on/off (a B: loop B); kept across cal");
  ESP_LOGI(TAG, "  split  dual ANC: loop B on core 0 (default) / both loops on core 1");
  ESP_LOGI(TAG, "  cal    recalibrate ANC (D7 button): restart the ANC mode from calibration");
  ESP_LOGI(TAG, "  n      ANC demo: noise tone on the other output (%s) on/off",
           NOISE_SPEAKER ? "R+/R-" : "L+/L-");
  ESP_LOGI(TAG, "  c      ANC demo: continuous / alternating 3 s off-on (next calibration)");
  ESP_LOGI(TAG, "  lp N   ANC only below N Hz (now %lu; 0 = full band), takes effect at once",
           (unsigned long)anc_lp_hz);
  ESP_LOGI(TAG, "  dil N  ANC filter tap spacing up to N (1-%u, now %lu; 1 = original 64 taps)",
           (unsigned)ANC_W_STRIDE_MAX, (unsigned long)anc_dil);
  ESP_LOGI(TAG, "  cap N  mode 4: capture both mics N s (max %u; mode 8: all 4 mics, max %u), ANC toggling",
           (unsigned)CAP_MAX_S, (unsigned)(CAP_MAX_S / 2U));
  ESP_LOGI(TAG, "         every 2 s; capm N: you toggle");
  ESP_LOGI(TAG, "  dump   send the capture to the PC (tools/sweep_capture.py)");
  ESP_LOGI(TAG, "  split  record test: mic 1 first half, mic 2 second half");
  ESP_LOGI(TAG, "  ?      status");
}

static const char *anc_phase_name(void)
{
  if (anc.phase == ANC_CALIBRATE) return "calibrating";
  if (!anc.cal_ok) return (anc.cal_fail == ANC_CAL_SNR_LOW) ? "kept off (cal SNR too low)"
                                                            : "kept off (path too long)";
  if (anc.phase == ANC_OFF) return "off period";
  return anc.enabled ? "ON" : "paused";
}

/* Why a loop is not making anti-noise ("" if it is, or will once calibrated). */
static const char *loop_off_reason(const Anc *a, uint32_t i)
{
  if (a->phase == ANC_CALIBRATE) return "";
  if (a->cal_fail == ANC_CAL_SNR_LOW) return "kept off: cal SNR too low (speaker not heard; check it is plugged in and next to its error mic)";
  if (a->cal_fail == ANC_CAL_DELAY_LONG) return "kept off: path too long (speaker too far from its error mic)";
  if (!dual_loop_on[i]) return "off (a A / a B)";
  if (!dual_enabled) return "paused";
  return "";
}

static const char *dual_state_name(void)
{
  if (dual_stage == DUAL_CAL_A) return ANC_SPEAKER ? "dual: calibrating A (R speaker)" : "dual: calibrating A (L speaker)";
  if (dual_stage == DUAL_CAL_B) return ANC_SPEAKER ? "dual: calibrating B (L speaker)" : "dual: calibrating B (R speaker)";
  if (!dual_enabled) return "dual: paused";
  uint8_t run_a = anc_dual[0].cal_ok && dual_loop_on[0];
  uint8_t run_b = anc_dual[1].cal_ok && dual_loop_on[1];
  if (run_a && run_b) return "dual: ON (A and B)";
  if (run_a) return "dual: ON (A only; B off, see ?)";
  if (run_b) return "dual: ON (B only; A off, see ?)";
  return "dual: both off (see ?)";
}

/* Latest 100 ms peak of an input in dBFS (0 dBFS = 24-bit full scale). */
static float meter_db(uint32_t ch)
{
  uint32_t p = mic_meter[ch].peak;
  return (p > 0U) ? 20.0f * log10f((float)p / 8388608.0f) : -140.0f;
}

static void print_status(void)
{
  static const char *const states[] = { "idle", "recording", "playing" };
  ESP_LOGI(TAG, "mode %u, stream %u, %s, mic1 %lu%% mic2 %lu%% of full scale",
           audio_mode, stream_mode, states[app_state],
           (unsigned long)mic_meter[0].peak_pct, (unsigned long)mic_meter[1].peak_pct);
  ESP_LOGI(TAG, "audio: blocks %lu, max block %lu cycles (budget %lu), overruns %lu, "
                "tx underruns %lu, rx overruns %lu, errors %lu",
           (unsigned long)audio_blocks, (unsigned long)audio_isr_max_cycles,
           (unsigned long)(AUDIO_BLOCK_FRAMES * AUDIO_FRAME_CYCLES), (unsigned long)audio_overruns,
           (unsigned long)audio_tx_underruns, (unsigned long)audio_rx_overruns,
           (unsigned long)audio_sai_errors);
  if (audio_mode == 4 || audio_mode == 8)
  {
    if (anc_lp_hz == 0U)
    {
      ESP_LOGI(TAG, "ANC frequency limit: off (full band)");
    }
    else
    {
      ESP_LOGI(TAG, "ANC frequency limit: below %lu Hz", (unsigned long)anc_lp_hz);
    }
    const Anc *fa = (audio_mode == 4) ? &anc : &anc_dual[0];
    ESP_LOGI(TAG, "ANC filter: %lu taps x %lu samples apart (%.1f ms; dil %lu)",
             (unsigned long)fa->w_n, (unsigned long)fa->w_stride,
             (double)((float)(fa->w_n * fa->w_stride) / 48.0f), (unsigned long)anc_dil);
  }
  if (audio_mode == 4)
  {
    ESP_LOGI(TAG, "ANC: %s, %s, noise tone %s, cal SNR %.1f dB, residual %.1f dB",
             anc_phase_name(), anc.continuous ? "continuous" : "alternating",
             anc_play_noise ? "on" : "off", anc.cal_snr_db, anc.cal_residual_db);
    ESP_LOGI(TAG, "ANC: mic1 %.1f mic2 %.1f dBFS, mic2 on %.1f / paused %.1f, reduction %.1f dB "
                  "(vs ref %.1f)",
             anc_mic1_db, anc_mic2_db, anc_mic2_on_db, anc_mic2_off_db, anc_reduction_db,
             anc_reduction_vs_ref_db);
    ESP_LOGI(TAG, "ANC: anti-noise %.1f dBFS, clipping %.1f%%, xf %.1f / floor %.1f dB, resets %lu, "
                  "faults %lu, cycles max cal %lu off %lu on %lu",
             anc_out_db, anc_clip_pct, anc_xf_db, anc_xf_floor_db, (unsigned long)anc.resets,
             (unsigned long)anc.faults,
             (unsigned long)anc_cycles_max_cal, (unsigned long)anc_cycles_max_off,
             (unsigned long)anc_cycles_max_on);
  }
  if (audio_mode == 8)
  {
    if (dual_split)
    {
      ESP_LOGI(TAG, "%s; split: A on core 1 (max %lu cycles per frame, budget %lu), B on core 0 "
                    "(max %lu per block, budget %lu); core 1 waited for B max %lu cycles, B late %lu, "
                    "skipped %lu",
               dual_state_name(), (unsigned long)anc_cycles_max_on, (unsigned long)AUDIO_FRAME_CYCLES,
               (unsigned long)b_cycles_max, (unsigned long)(AUDIO_BLOCK_FRAMES * AUDIO_FRAME_CYCLES),
               (unsigned long)b_wait_max, (unsigned long)b_late, (unsigned long)b_skipped);
    }
    else
    {
      ESP_LOGI(TAG, "%s; both loops on core 1: max %lu cycles per frame (budget %lu)",
               dual_state_name(), (unsigned long)anc_cycles_max_on, (unsigned long)AUDIO_FRAME_CYCLES);
    }
    for (uint32_t i = 0; i < 2U; i++)
    {
      const Dual_Cfg *c = &dual_cfg[i];
      const Anc *a = &anc_dual[i];
      const Dual_Meas *m = &dual_meas[i];
      const char *why = loop_off_reason(a, i);
      ESP_LOGI(TAG, "ANC %s (ref AIN%u, err AIN%u, %s): %s%s, cal SNR %.1f dB, delay %lu samples, "
                    "resets %lu, faults %lu",
               c->name, c->ref, c->err, c->spk ? "R" : "L", (*why != '\0') ? "" : "running", why,
               a->cal_snr_db, (unsigned long)a->path_delay, (unsigned long)a->resets,
               (unsigned long)a->faults);
      ESP_LOGI(TAG, "ANC %s: ref %.1f err %.1f dBFS, err on %.1f / paused %.1f, reduction %.1f dB, "
                    "anti-noise %.1f dBFS",
               c->name, m->ref_db, m->err_db, m->err_on_db, m->err_off_db, m->reduction_db, m->out_db);
    }
  }
  if (audio_mode == 7)
  {
    ESP_LOGI(TAG, "MIC4: AIN0 %.1f | AIN1 %.1f | AIN2 %.1f | AIN3 %.1f dBFS (peak)",
             meter_db(0), meter_db(1), meter_db(2), meter_db(3));
  }
  if (audio_mode == 6)
  {
    ESP_LOGI(TAG, "XTALK: the anti-noise speaker lifts mic1 by %.1f dB, mic2 by %.1f dB at %.0f Hz",
             xtalk_gain_db[0], xtalk_gain_db[1], XTALK_HZ);
  }
}

static void handle_command(const char *line)
{
  while (*line == ' ')
  {
    line++;
  }
  if (SINGLE_ANC_ONLY && strcmp(line, "8") == 0)
  {
    ESP_LOGI(TAG, "dual ANC is disabled (SINGLE_ANC_ONLY in main.c): staying in mode %u", audio_mode);
  }
  else if (line[0] >= '0' && line[0] <= '8' && line[1] == '\0')
  {
    audio_mode = (uint8_t)(line[0] - '0');
    if (audio_mode == 4 || audio_mode == 8)
    {
      anc_home_mode = audio_mode;
    }
    ESP_LOGI(TAG, "audio_mode = %u", audio_mode);
  }
  else if (line[0] == 's' && line[1] >= '0' && line[1] <= '3' && line[2] == '\0')
  {
    stream_mode = (uint8_t)(line[1] - '0');
    if (stream_mode != 0)
    {
      uart_test_periodic = 0;
    }
    ESP_LOGI(TAG, "stream_mode = %u", stream_mode);
  }
  else if (strcmp(line, "b") == 0)
  {
    __atomic_or_fetch(&cmd_presses, CMD_B1, __ATOMIC_ACQ_REL);
  }
  else if (strcmp(line, "r") == 0)
  {
    __atomic_or_fetch(&cmd_presses, CMD_REC, __ATOMIC_ACQ_REL);
  }
  else if (strcmp(line, "p") == 0)
  {
    __atomic_or_fetch(&cmd_presses, CMD_PLAY, __ATOMIC_ACQ_REL);
  }
  else if (strcmp(line, "a") == 0)
  {
    __atomic_or_fetch(&cmd_presses, CMD_ANC, __ATOMIC_ACQ_REL);
  }
  else if (line[0] == 'a' && line[1] == ' ' && line[2] != '\0' && line[3] == '\0'
           && (line[2] == 'A' || line[2] == 'a' || line[2] == 'B' || line[2] == 'b'))
  {
    uint32_t i = (line[2] == 'A' || line[2] == 'a') ? 0U : 1U;
    if (audio_mode != 8)
    {
      ESP_LOGW(TAG, "a A / a B: only in dual ANC (mode 8)");
      return;
    }
    __atomic_or_fetch(&dual_loop_req, (uint8_t)(1U << i), __ATOMIC_ACQ_REL);
    ESP_LOGI(TAG, "ANC %s: switching %s", dual_cfg[i].name, dual_loop_on[i] ? "off" : "on");
  }
  else if (strcmp(line, "split") == 0)
  {
    dual_split = !dual_split;
    anc_cycles_max_on = 0;
    b_cycles_max = b_wait_max = 0;
    ESP_LOGI(TAG, "dual ANC: %s (timing maxima reset)",
             dual_split ? "loop A on core 1, loop B on core 0" : "both loops on core 1");
  }
  else if (strcmp(line, "cal") == 0)
  {
    __atomic_or_fetch(&cmd_presses, CMD_CAL, __ATOMIC_ACQ_REL);
  }
  else if (SINGLE_ANC_ONLY && strcmp(line, "n") == 0)
  {
    ESP_LOGI(TAG, "noise tone is disabled (SINGLE_ANC_ONLY in main.c): %s stays silent",
             NOISE_SPEAKER ? "R+/R-" : "L+/L-");
  }
  else if (strcmp(line, "n") == 0)
  {
    anc_play_noise = !anc_play_noise;
    ESP_LOGI(TAG, "ANC noise tone on %s: %s", NOISE_SPEAKER ? "R+/R-" : "L+/L-",
             anc_play_noise ? "on" : "off");
  }
  else if (line[0] == 'l' && line[1] == 'p' && (line[2] == '\0' || line[2] == ' '))
  {
    if (line[2] == ' ')
    {
      char *end;
      long hz = strtol(&line[3], &end, 10);
      if (end == &line[3] || *end != '\0' || hz < 0 || hz > 20000)
      {
        ESP_LOGW(TAG, "lp: give a cutoff in Hz, e.g. \"lp 800\" (0 = no limit)");
        return;
      }
      anc_lp_hz = (uint32_t)hz;
    }
    if (anc_lp_hz == 0U)
    {
      ESP_LOGI(TAG, "ANC frequency limit: off (full band)");
    }
    else
    {
      ESP_LOGI(TAG, "ANC frequency limit: below %lu Hz (-3 dB there, -12 dB/octave above)",
               (unsigned long)anc_lp_hz);
    }
  }
  else if (strncmp(line, "cap", 3) == 0
           && (line[3] == '\0' || line[3] == ' ' || (line[3] == 'm' && (line[4] == '\0' || line[4] == ' '))))
  {
    uint8_t manual = (line[3] == 'm');
    const char *arg = &line[manual ? 4 : 3];
    long secs = CAP_MAX_S;
    if (*arg == ' ')
    {
      char *end;
      secs = strtol(arg + 1, &end, 10);
      if (end == arg + 1 || *end != '\0' || secs < 1 || secs > (long)CAP_MAX_S)
      {
        ESP_LOGW(TAG, "cap: give a length 1-%u s, e.g. \"cap 60\"", (unsigned)CAP_MAX_S);
        return;
      }
    }
    uint8_t ok4 = (audio_mode == 4 && anc.phase != ANC_CALIBRATE && anc.cal_ok);
    uint8_t ok8 = (audio_mode == 8 && dual_stage == DUAL_RUN && (anc_dual[0].cal_ok || anc_dual[1].cal_ok));
    if (app_state != APP_IDLE || !(ok4 || ok8))
    {
      ESP_LOGW(TAG, "cap: needs mode 4 or 8 with ANC calibrated (cal OK) and not recording");
      return;
    }
    if (cap_active || cap_start_req)
    {
      ESP_LOGW(TAG, "cap: a capture is already running");
      return;
    }
    if (cap_buf == NULL)
    {
      /* PSRAM, once: 96 KB per second of 2 channels; fall back to less if not free. */
      for (uint32_t s = CAP_MAX_S; s >= 8U && cap_buf == NULL; s /= 2U)
      {
        cap_buf = heap_caps_malloc((size_t)s * CAP_RATE * 2U * sizeof(int16_t), MALLOC_CAP_SPIRAM);
        cap_buf_samples = cap_buf ? s * CAP_RATE * 2U : 0U;
      }
      if (cap_buf == NULL)
      {
        ESP_LOGE(TAG, "cap: no PSRAM for the capture buffer");
        return;
      }
    }
    cap_mode = ok8 ? 8U : 4U;
    cap_ch = ok8 ? 4U : 2U;
    uint32_t frames = (uint32_t)secs * CAP_RATE;
    if (frames > cap_buf_samples / cap_ch)
    {
      frames = cap_buf_samples / cap_ch;   /* 4 channels: half the seconds */
    }
    cap_len = frames;
    cap_auto = !manual;
    cap_done = 0;
    cap_start_req = 1;
    ESP_LOGI(TAG, "CAP,started,%lu (%.1f s of %s at %u Hz; ANC %s)",
             (unsigned long)frames, (double)((float)frames / (float)CAP_RATE),
             ok8 ? "AIN0-AIN3 (A ref, A err, B ref, B err)" : "reference + error mic", (unsigned)CAP_RATE,
             manual ? "on/off by D6 / a" : "starts paused, toggles every 2 s");
  }
  else if (strcmp(line, "dump") == 0)
  {
    if (cap_active || cap_n == 0U || cap_buf == NULL)
    {
      ESP_LOGW(TAG, "dump: %s", cap_active ? "capture still running" : "nothing captured yet (cap N)");
      return;
    }
    cap_dump_req = 1;
  }
  else if (line[0] == 'd' && line[1] == 'i' && line[2] == 'l' && (line[3] == '\0' || line[3] == ' '))
  {
    if (line[3] == ' ')
    {
      char *end;
      long n = strtol(&line[4], &end, 10);
      if (end == &line[4] || *end != '\0' || n < 1 || n > (long)ANC_W_STRIDE_MAX)
      {
        ESP_LOGW(TAG, "dil: give a tap spacing 1-%u, e.g. \"dil 8\" (1 = original filter)",
                 (unsigned)ANC_W_STRIDE_MAX);
        return;
      }
      anc_dil = (uint32_t)n;
    }
    ESP_LOGI(TAG, "ANC filter tap spacing: up to %lu (%s); W restarts if the spacing changes",
             (unsigned long)anc_dil, anc_dil == 1U ? "original 64 adjacent taps" : "dilated, 128 taps");
  }
  else if (strcmp(line, "c") == 0)
  {
    anc_continuous = !anc_continuous;
    ESP_LOGI(TAG, "ANC demo: %s from the next calibration (command 4)",
             anc_continuous ? "continuous" : "alternating 3 s off / 3 s on");
  }
  else if (strcmp(line, "split") == 0)
  {
    rec_split_test = !rec_split_test;
    ESP_LOGI(TAG, "recording split test: %s", rec_split_test ? "on" : "off");
  }
  else if (strcmp(line, "?") == 0 || strcmp(line, "status") == 0)
  {
    print_status();
  }
  else if (strcmp(line, "help") == 0 || strcmp(line, "h") == 0)
  {
    print_help();
  }
  else
  {
    ESP_LOGW(TAG, "unknown command \"%s\" (type help)", line);
  }
}

/* Append ",<v>" with a minus sign if needed. */
static size_t format_int(uint8_t *buf, int32_t v)
{
  size_t n = 0;
  buf[n++] = ',';
  if (v < 0)
  {
    buf[n++] = '-';
    v = -v;
  }
  n += uart_format_uint(&buf[n], (uint32_t)v);
  return n;
}


void app_main(void)
{
  gpio_reset_pin(PIN_LED);
  gpio_set_direction(PIN_LED, GPIO_MODE_OUTPUT);
  gpio_set_level(PIN_LED, LED_OFF);
  /* BOOT has an external pull-up on the XIAO; D6, D7 and D10 need the internal one. */
  gpio_config_t btn = {
    .pin_bit_mask = (1ULL << PIN_B1_BTN) | (1ULL << PIN_PLAY_BTN)
                    | (1ULL << PIN_ANC_BTN) | (1ULL << PIN_CAL_BTN),
    .mode = GPIO_MODE_INPUT,
    .pull_up_en = GPIO_PULLUP_ENABLE,
  };
  gpio_config(&btn);

  /* USB serial link first, so everything after it (logs and streams) goes through
   * the driver. Audio still runs if this fails. */
  if (!uart_comm_init())
  {
    ESP_LOGE(TAG, "USB serial driver failed: no commands or streams");
  }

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
    .mclk_hz = AUDIO_MCLK_HZ,     /* 24.576 MHz, divided by 2 in the codec */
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
  for (uint8_t ch = 0; ch < 4; ch++)
  {
    ADAU1372_SetPgaGain(&codec, ch, MIC_PGA_GAIN);   /* AIN2/AIN3 for the four-mic monitor */
  }

  /* Recordings in PSRAM (the STM32 kept them in a static array). */
  for (uint32_t ch = 0; ch < 2; ch++)
  {
    rec_buf[ch] = heap_caps_malloc(REC_LEN * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    if (rec_buf[ch] == NULL)
    {
      ESP_LOGE(TAG, "Could not allocate %u bytes of PSRAM for the recordings", REC_LEN * 2U);
      abort();
    }
    recorder[ch] = (Audio_Recorder){ rec_buf[ch], REC_LEN, 0, 0, 0, REC_RATIO };
  }

  if (stream_mode != 0)
  {
    uart_test_periodic = 0;
  }
  uart_set_line_handler(handle_command);
  Audio_SpectrumInit();
  Audio_ToneSet(&tone, TONE_HZ, 48000.0f, TONE_LEVEL);
  Audio_SpectrumStart(&spectrum);
  spec_collecting = (stream_mode == 2 || stream_mode == 3);

  /* As in the STM32 version (Audio_StopSai, then Audio_Start): the clocks only ran
   * to supply MCLK during codec setup, so stop them and start audio fresh, with the
   * codec fully configured when the first frame arrives. */
  ESP_ERROR_CHECK(i2s_channel_disable(i2s_rx));
  ESP_ERROR_CHECK(i2s_channel_disable(i2s_tx));
  vTaskDelay(pdMS_TO_TICKS(2));
  i2s_start();
  /* Loop B's task first: audio_task wakes it by its handle. Same priority as the audio
   * task, above everything else on core 0 except the system's IPC task. */
  xTaskCreatePinnedToCore(anc_b_task, "anc_b", 3072, NULL, AUDIO_TASK_PRIO, &anc_b_handle, ANC_B_CORE);
  xTaskCreatePinnedToCore(audio_task, "audio", 4096, NULL, AUDIO_TASK_PRIO, NULL, AUDIO_TASK_CORE);

  ESP_LOGI(TAG, "Running. audio_mode %u, stream_mode %u. Type help for commands.",
           audio_mode, stream_mode);

  uint8_t last_vol = 0xFF;
  uint32_t last_anc_presses = 0, last_cal_presses = 0;
  const char *last_anc_state = NULL;
  uint32_t time_last_ms = 0;
  uint32_t mic4_log_ms = 0;
  uint8_t mic4_was_on = 0;
  uint8_t time_msg[48];
  size_t time_msg_len = 0;

  while (1)
  {
    /* Audio runs in audio_task on the other core; this loop does the slow work, and
     * nothing here can make the audio late. */
    uart_comm_poll();

    /* DAC volume: -12 dB for mic passthrough to keep feedback down, 0 dB otherwise.
     * Each step above 0x00 is 0.375 dB quieter. Changing it takes ~1 ms of I2C,
     * so it only happens when the setting changes. */
    uint8_t vol = (app_state == APP_IDLE && audio_mode == 1) ? 0x20 : 0x00;
    if (vol != last_vol)
    {
      last_vol = vol;
      ADAU1372_SetDacVolume(&codec, 0, vol);
      ADAU1372_SetDacVolume(&codec, 1, vol);
    }


    /* Four-mic monitor without the stream: the four levels once a second. */
    uint8_t mic4_on = (audio_mode == 7 && app_state == APP_IDLE);
    uint32_t mic4_now = (uint32_t)(esp_timer_get_time() / 1000);
    if (mic4_on && !mic4_was_on)
    {
      ESP_LOGI(TAG, "Four-mic monitor: AIN0-AIN3 levels once a second (s1 streams MIC4 lines)");
      mic4_log_ms = mic4_now;
    }
    mic4_was_on = mic4_on;
    if (mic4_on && stream_mode != 1 && mic4_now - mic4_log_ms >= 1000U)
    {
      mic4_log_ms = mic4_now;
      ESP_LOGI(TAG, "AIN0 %6.1f | AIN1 %6.1f | AIN2 %6.1f | AIN3 %6.1f dBFS",
               meter_db(0), meter_db(1), meter_db(2), meter_db(3));
    }

    /* Audio stalls as they happen (at most once a second), so a glitch heard can be
     * matched to one: "AUDIO,stall,<overruns>,<tx underruns>,<rx overruns>,<longest
     * block since the last line, cycles>". The audio recovers by itself after each one
     * (same mic -> speaker delay); an ANC loop that went wrong shows in "faults" (?). */
    {
      static uint32_t last_stall_check_ms, last_overruns, last_underruns, last_rx_overruns;
      uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
      if (now_ms - last_stall_check_ms >= 1000U)
      {
        last_stall_check_ms = now_ms;
        uint32_t o = audio_overruns, u = audio_tx_underruns, r = audio_rx_overruns;
        if (o != last_overruns || u != last_underruns || r != last_rx_overruns)
        {
          ESP_LOGW(TAG, "AUDIO,stall,%lu,%lu,%lu,%lu", (unsigned long)o, (unsigned long)u,
                   (unsigned long)r, (unsigned long)audio_win_max_cycles);
          last_overruns = o;
          last_underruns = u;
          last_rx_overruns = r;
        }
        audio_win_max_cycles = 0;
      }
    }

    /* Button feedback (not on the STM32, which had Live Watch): each press, and what
     * the ANC is doing whenever that changes. */
    if (cap_done)
    {
      cap_done = 0;
      ESP_LOGI(TAG, "CAP,done,%lu,%lu (%.1f s, %lu ANC on/off changes); \"dump\" sends it",
               (unsigned long)cap_n, (unsigned long)cap_ev_n, (double)((float)cap_n / (float)CAP_RATE),
               (unsigned long)cap_ev_n);
    }
    if (cap_dump_req)
    {
      cap_dump_req = 0;
      cap_dump();
    }
    uint32_t presses = anc_btn_presses;
    if (presses != last_anc_presses)
    {
      last_anc_presses = presses;
      ESP_LOGI(TAG, "ANC on/off button (D6)%s", app_state != APP_IDLE ? ": ignored while recording / playing"
                     : ((audio_mode == 4 && anc.phase == ANC_CALIBRATE)
                        || (audio_mode == 8 && dual_stage != DUAL_RUN)) ? ": ignored while calibrating" : "");
    }
    presses = cal_btn_presses;
    if (presses != last_cal_presses)
    {
      last_cal_presses = presses;
      ESP_LOGI(TAG, "Recalibrate button (D7)%s", app_state != APP_IDLE ? ": ignored while recording / playing" : "");
    }
    const char *anc_state = (app_state != APP_IDLE) ? "not running"
                            : (audio_mode == 4) ? anc_phase_name()
                            : (audio_mode == 8) ? dual_state_name() : "not running";
    if (anc_state != last_anc_state)
    {
      last_anc_state = anc_state;
      ESP_LOGI(TAG, "ANC: %s", anc_state);
    }

    /* Crosstalk test results: "XTALK,<on|off>,<mic1>,<mic2>" in tenths of a dB. */
    if (xtalk_report)
    {
      volatile float *src = xtalk_report_on ? xtalk_on_db : xtalk_off_db;
      uint8_t msg[48];
      size_t n = 6;
      memcpy(msg, "XTALK,", 6);
      if (xtalk_report_on)
      {
        memcpy(&msg[n], "on", 2);
        n += 2;
      }
      else
      {
        memcpy(&msg[n], "off", 3);
        n += 3;
      }
      for (uint32_t ch = 0; ch < 2; ch++)
      {
        n += format_int(&msg[n], (int32_t)lroundf(src[ch] * 10.0f));
      }
      msg[n++] = '\r';
      msg[n++] = '\n';
      if (uart_send(msg, n))
      {
        xtalk_report = 0;
      }
    }

    /* Speaker identification test: say which speaker just started. */
    if (spk_report)
    {
      const char *msg = (spk_report == 1U) ? "SPK,1,left,low\r\n" : "SPK,2,right,high\r\n";
      if (uart_send((const uint8_t *)msg, strlen(msg)))
      {
        spk_report = 0;
      }
    }

    /* Anc_Process() timing, once a second while the ANC demo runs. */
    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    if ((audio_mode == 4 || audio_mode == 8) && now_ms - time_last_ms >= 1000U)
    {
      time_last_ms = now_ms;
      /* Take and reset the window atomically with respect to the audio task. */
      portENTER_CRITICAL(&anc_win_lock);
      uint32_t sum = anc_win_sum, count = anc_win_count, wmax = anc_win_max;
      anc_win_sum = 0;
      anc_win_count = 0;
      anc_win_max = 0;
      portEXIT_CRITICAL(&anc_win_lock);
      if (count != 0U)
      {
        size_t n = 5;
        memcpy(time_msg, "TIME,", 5);
        n += uart_format_uint(&time_msg[n], sum / count);
        time_msg[n++] = ',';
        n += uart_format_uint(&time_msg[n], wmax);
        time_msg[n++] = ',';
        n += uart_format_uint(&time_msg[n], audio_isr_max_cycles);
        time_msg[n++] = '\r';
        time_msg[n++] = '\n';
        time_msg_len = n;
      }
    }
    if (time_msg_len != 0U && uart_send(time_msg, time_msg_len))
    {
      time_msg_len = 0;
    }

    /* ANC calibration result: "ANC,cal,<snr>,<1 = ANC on | 0 = kept off>,<leak removed>",
     * dB in tenths. */
    if (anc.report && anc.report_phase == ANC_CALIBRATE)
    {
      uint8_t msg[40];
      size_t n = 7;
      memcpy(msg, "ANC,cal", 7);
      n += format_int(&msg[n], (int32_t)lroundf(anc.cal_snr_db * 10.0f));
      msg[n++] = ',';
      msg[n++] = anc.cal_ok ? '1' : '0';
      /* How much of the anti-noise leaking into the reference mic is removed. */
      n += format_int(&msg[n], (int32_t)lroundf(anc.leak_reduction_db * 10.0f));
      msg[n++] = '\r';
      msg[n++] = '\n';
      if (uart_send(msg, n))
      {
        anc.report = 0;
        uint32_t d = anc.path_delay;
        ESP_LOGI(TAG, "ANC calibrated: SNR %.1f dB, residual %.1f dB, %s. Speaker (%s) -> mic 2 "
                      "delay %lu samples (%.2f ms; the model covers %u)",
                 anc.cal_snr_db, anc.cal_residual_db,
                 anc.cal_ok ? "ANC on" : (anc.cal_fail == ANC_CAL_SNR_LOW) ? "ANC KEPT OFF: SNR too low"
                                                                           : "ANC KEPT OFF: path too long",
                 ANC_SPEAKER ? "R+/R-" : "L+/L-",
                 (unsigned long)d, (double)d * 1000.0 / 48000.0, ANC_S_TAPS);
      }
    }

    /* Dual ANC results (log lines only; the PC scripts read the single demo's lines):
     * each loop's calibration, then its levels every 3 s. */
    for (uint32_t i = 0; i < 2U; i++)
    {
      Anc *a = &anc_dual[i];
      if (!a->report)
      {
        continue;
      }
      const Dual_Cfg *c = &dual_cfg[i];
      if (a->report_phase == ANC_CALIBRATE)
      {
        uint32_t d = a->path_delay;
        ESP_LOGI(TAG, "ANC %s calibrated: SNR %.1f dB, residual %.1f dB, %s. Speaker (%s) -> AIN%u "
                      "delay %lu samples (%.2f ms; the model covers %u)",
                 c->name, a->cal_snr_db, a->cal_residual_db,
                 a->cal_ok ? "on" : (a->cal_fail == ANC_CAL_SNR_LOW) ? "KEPT OFF: SNR too low"
                                                                     : "KEPT OFF: path too long",
                 c->spk ? "R+/R-" : "L+/L-", c->err, (unsigned long)d, (double)d * 1000.0 / 48000.0,
                 ANC_S_TAPS);
      }
      else if (stream_mode == 0)
      {
        const Dual_Meas *m = &dual_meas[i];
        ESP_LOGI(TAG, "ANC %s: error mic AIN%u %.1f dBFS (%s), reduction %.1f dB",
                 c->name, c->err, a->level_on_db, a->enabled ? "on" : "paused", m->reduction_db);
      }
      a->report = 0;
    }

    /* ANC demo results: one line per measured period, retried until there is room. */
    if (anc.report && anc.report_phase != ANC_CALIBRATE)
    {
      uint8_t was_off = (anc.report_phase == ANC_OFF);
      /* Paused with B1: the level was measured with the anti-noise silent. */
      uint8_t label_off = was_off || !anc.enabled;
      uint8_t msg[48];
      size_t n;
      if (label_off)
      {
        memcpy(msg, "ANC,off", 7);
      }
      else
      {
        memcpy(msg, "ANC,on", 6);
      }
      n = label_off ? 7U : 6U;
      n += format_int(&msg[n], (int32_t)lroundf((was_off ? anc.level_off_db : anc.level_on_db) * 10.0f));
      if (!label_off && !anc.continuous)
      {
        /* Alternating mode: the reduction against the OFF period before it. */
        n += format_int(&msg[n], (int32_t)lroundf(anc.reduction_db * 10.0f));
      }
      msg[n++] = '\r';
      msg[n++] = '\n';
      if (uart_send(msg, n))
      {
        anc.report = 0;
      }
    }

    if (mic_report_ready && stream_mode == 3)
    {
      /* Kept until there is room (the link is busy with spectrum lines), so levels and
       * spectra take turns. */
      if (!(spec_quiet_uart && spec_collecting))
      {
        uint8_t msg[64];
        size_t n = 3;
        memcpy(msg, "LVL", 3);
        for (uint32_t i = 0; i < 4U; i++)
        {
          msg[n++] = ',';
          n += uart_format_uint(&msg[n], mic_report[i]);
        }
        msg[n++] = '\r';
        msg[n++] = '\n';
        if (uart_send(msg, n))
        {
          mic_report_ready = 0;
        }
      }
    }
    else if (mic_report_ready)
    {
      mic_report_ready = 0;
      if (stream_mode == 1 && (audio_mode == 5 || audio_mode == 7 || audio_mode == 8)
          && app_state == APP_IDLE)
      {
        /* Four-mic monitor, speaker ID test (which mics hear which speaker) and dual ANC:
         * all four inputs. In dual ANC each loop's phase
         * follows, as in the MIC line: 0 = calibrating (or waiting), 1 = off / paused,
         * 2 = on. */
        uint8_t msg[64];
        size_t n = 4;
        memcpy(msg, "MIC4", 4);
        for (uint32_t ch = 0; ch < AUDIO_MICS; ch++)
        {
          msg[n++] = ',';
          n += uart_format_uint(&msg[n], mic4_report[ch]);
        }
        if (audio_mode == 8)
        {
          for (uint32_t i = 0; i < 2U; i++)
          {
            const Anc *a = &anc_dual[i];
            uint32_t ph = (a->phase == ANC_CALIBRATE || (i == 1U && dual_stage == DUAL_CAL_A)) ? 0U
                          : (a->enabled && a->cal_ok) ? 2U : 1U;
            msg[n++] = ',';
            n += uart_format_uint(&msg[n], ph);
          }
        }
        msg[n++] = '\r';
        msg[n++] = '\n';
        uart_send(msg, n);
      }
      else if (stream_mode == 1)
      {
        /* If there is no room this report is skipped, never waited for. */
        uint8_t msg[32];
        size_t n = 4;
        memcpy(msg, "MIC,", 4);
        n += uart_format_uint(&msg[n], mic_report[0]);
        msg[n++] = ',';
        n += uart_format_uint(&msg[n], mic_report[1]);
        if (mic_report_anc != 0xFFU)
        {
          /* ANC demo running: add its phase so the plot can mark the ON periods. */
          msg[n++] = ',';
          n += uart_format_uint(&msg[n], mic_report_anc);
        }
        msg[n++] = '\r';
        msg[n++] = '\n';
        uart_send(msg, n);
      }
    }

    uint8_t spec_stream = (stream_mode == 2 || stream_mode == 3);
    if (spec_stream && !spec_collecting && spectrum.phase == 0U)
    {
      /* Stream just switched on, or the last spectrum was sent: start collecting. */
      Audio_SpectrumStart(&spectrum);
      __atomic_thread_fence(__ATOMIC_RELEASE);
      spec_collecting = 1;
    }
    else if (spec_stream && !spec_collecting)
    {
      /* The audio task has collected a full set of samples: run the FFT, format the
       * line, and send it once there is room. */
      __atomic_thread_fence(__ATOMIC_ACQUIRE);
      if (spec_len == 0U)
      {
        while (!Audio_SpectrumStep(&spectrum))
        {
        }
        memcpy(spec_line, "FFT,", 4);
        spec_len = 4;
        spec_line[spec_len++] = (uint8_t)('0' + spec_ch);
        for (uint32_t k = 0; k < SPEC_BINS; k++)
        {
          spec_line[spec_len++] = ',';
          spec_len += uart_format_uint(&spec_line[spec_len], spectrum.db[k]);
        }
        spec_line[spec_len++] = '\r';
        spec_line[spec_len++] = '\n';
      }
      if (uart_send(spec_line, spec_len))
      {
        spec_len = 0;
        spec_ch = (uint8_t)((spec_ch + 1U) % ((stream_mode == 3) ? 4U : 2U));
        Audio_SpectrumStart(&spectrum);   /* phase 0: collection restarts above */
      }
    }

    /* 1 ms: the STM32 loop spun, but the MIC stream (50 ms) and the rest only need
     * a few passes per report. */
    vTaskDelay(1);
  }
}
