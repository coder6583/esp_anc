/**
  * @file    anc.h
  * @brief   Feedforward adaptive noise cancellation (FxLMS) with a reference mic and
  *          an error (feedback) mic.
  *
  * The reference mic hears the noise early; the anti-noise is that signal through an
  * adaptive FIR filter W, played on the anti-noise speaker. The error mic sits where
  * quiet is wanted, and W is adapted sample by sample (least mean squares) to make the
  * error mic as quiet as possible.
  *
  * The anti-noise reaches the error mic through the "secondary path" (DMA buffers,
  * codec, speaker, air, mic), which delays and colours it. An FIR model of that path,
  * S_hat, is learned at start-up by playing quiet white noise on the anti-noise speaker.
  * The reference is filtered through S_hat before the W update (filtered-x LMS), which
  * keeps the adaptation stable despite the path's delay of a few milliseconds.
  *
  * Sequence: CALIBRATE (white noise on the anti-noise speaker; the noise source must be
  * silent), then either ANC on continuously (a->continuous = 1, the default), or
  * alternating OFF (no anti-noise) and ON (adapting anti-noise) periods to measure the
  * reduction. The error mic level is measured at the end of every period.
  *
  * Limits: periodic noise (hums, tones) can be cancelled with any placement. Random
  * broadband noise can only be cancelled if it reaches the reference mic earlier than
  * the error mic by more than the secondary path delay (about 2 ms here, ~70 cm).
  *
  * No hardware access: call Anc_Process() once per frame.
  */
#ifndef ANC_H
#define ANC_H

#include <stdint.h>

/* Both lengths must be multiples of 4. The cost per sample is about W + S + W
 * multiply-adds while ANC is on, run in the audio interrupt. */
#define ANC_W_TAPS 64U    /* adaptive filter length (1.3 ms at 48 kHz) */
#define ANC_S_TAPS 128U   /* secondary path model length (2.7 ms at 48 kHz; the path is
                           * ~0.33 ms of buffers + codec filters + air) */
#define ANC_F_TAPS 64U    /* feedback (anti-noise -> reference mic) model length, placed
                           * around the secondary path delay found during calibration */

typedef enum
{
  ANC_CALIBRATE,
  ANC_OFF,
  ANC_ON
} Anc_Phase;

typedef struct
{
  /* Settings (Anc_Init). */
  float    probe_amp;     /* calibration white noise peak, fraction of full scale */
  float    mu_s;          /* secondary path identification step (normalized), after the fast start */
  float    min_cal_snr_db; /* below this, the path model is not trusted and ANC stays off */
  float    mu_w;          /* anti-noise filter step (normalized) */
  float    leak;          /* per-sample weight decay; keeps W bounded when it cannot cancel */
  float    max_out;       /* anti-noise limit, fraction of full scale (hearing safety) */
  uint8_t  continuous;    /* 1 = ANC stays on after calibration; 0 = alternate OFF / ON */
  uint8_t  enabled;       /* 0 = paused: anti-noise silent and W frozen (kept, so ANC
                             resumes where it left off); the histories stay up to date */
  uint32_t settle;        /* samples ignored at the start of each OFF / ON period */
  uint32_t quiet_len;     /* calibration: silence first, to measure the error mic background */
  uint32_t cal_len;       /* calibration: white noise on the anti-noise speaker, samples */
  uint32_t period_len;    /* length of each OFF / ON period, samples */
  uint32_t measure_len;   /* level measurement at the end of each period, samples */

  /* Reference low-pass (Anc_SetLowpass): limits the ANC to frequencies below lp_hz. */
  uint8_t  lp_on;
  float    lp_hz;
  float    lp_b0, lp_b1, lp_b2, lp_a1, lp_a2, lp_z1, lp_z2;

  /* Filters. */
  float w[ANC_W_TAPS];
  float s_hat[ANC_S_TAPS];
  float f_hat[ANC_F_TAPS];            /* anti-noise -> reference mic leakage, delays
                                         f_offset .. f_offset + ANC_F_TAPS - 1 */
  uint32_t f_offset;
  uint8_t  neutralize;                /* 1 = subtract the predicted leakage from the reference */

  /* Histories, newest first, stored twice so a window never wraps. */
  float    x_hist[2U * ANC_S_TAPS];   /* reference */
  float    u_hist[2U * ANC_S_TAPS];   /* calibration noise */
  float    xf_hist[2U * ANC_W_TAPS];  /* reference filtered through s_hat */
  float    y_hist[2U * ANC_S_TAPS];   /* anti-noise speaker output through the same DC
                                         blocker as the reference, every phase */
  float    y_x1, y_y1;                /* that DC blocker's state */
  uint32_t xi, ui, fi, yi;
  float    xf_energy;                 /* sum of xf^2 over the W window (running) */
  float    x_energy;                  /* sum of reference^2 over the S window (running) */
  float    s_energy;                  /* sum of s_hat^2 (set by calibration) */
  float    s_band;                    /* s_hat's power gain over the band the reference
                                         low-pass passes (= s_energy without it): the
                                         step normalization's estimate of xf power per
                                         unit of reference power */
  float    bg_white;                  /* reference background as white-noise power (the
                                         measured background / the low-pass's power gain
                                         at calibration), so xf_floor can follow lp changes */

  /* DC blockers for the two mics. */
  float ref_x1, ref_y1, err_x1, err_y1;
  uint32_t rng;

  /* Sequencing and measurement. */
  Anc_Phase phase;
  uint32_t  t;
  float     acc;          /* sum of error^2 (or calibration residual^2) over the window */
  float     cal_err_acc;  /* sum of error^2 during calibration, for cal_residual_db */
  float     quiet_acc;    /* sum of error^2 during the silent part of calibration */
  float     quiet_ref_acc; /* sum of reference^2 during the same silence */
  float     xf_floor;     /* floor on the filtered reference power in the W step: the
                             room background through s_hat, + 6 dB (set by calibration) */
  uint32_t  quiet_count;
  uint32_t  count;

  /* Results, readable from the debugger. */
  float    level_off_db;  /* error mic level, last OFF period (dBFS, sine-equivalent) */
  float    level_on_db;   /* same, last ON period */
  float    reduction_db;  /* level_off_db - level_on_db */
  float    cal_residual_db; /* how well s_hat predicts the error mic during calibration */
  float    leak_reduction_db; /* how much of the anti-noise leaking into the reference mic
                                 the feedback model removes (calibration, dB, positive = good) */
  float    leak_acc, leak_resid_acc;
  float    cal_snr_db;    /* calibration noise vs. the error mic's own background, in dB:
                             how clearly the error mic hears the anti-noise speaker */
  uint8_t  cal_ok;        /* 1 = path model trusted; 0 = ANC stays off (anti-noise silent) */
  uint32_t cycles;        /* completed OFF+ON cycles */
  uint32_t clip_score;    /* +4 per anti-noise sample at the output limit, -1 per other */
  uint32_t resets;        /* times W was cleared because it ran away (debugger) */
  uint32_t clip_count;    /* anti-noise samples that hit max_out (running total) */
  uint8_t  report;        /* set when a period's level has just been measured */
  Anc_Phase report_phase; /* which period that was (ANC_CALIBRATE, ANC_OFF or ANC_ON) */
} Anc;

void Anc_Init(Anc *a, float fs, float probe_level);

/* Limit the ANC to frequencies below hz: a 2nd-order Butterworth low-pass on the
 * reference (-3 dB at hz, -12 dB per octave above), so the anti-noise has no content
 * above it either. hz <= 0 turns it off (the default after Anc_Init). Can be called
 * at any time between Anc_Process() calls; it resets only the filter's own state. */
void Anc_SetLowpass(Anc *a, float fs, float hz);

/* One frame: ref = reference mic, err = error mic (both -1..1). Returns the anti-noise
 * speaker sample (-1..1). The noise source must be silent while a->phase is
 * ANC_CALIBRATE. */
float Anc_Process(Anc *a, float ref, float err);

#endif /* ANC_H */
