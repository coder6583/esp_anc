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
#define ANC_W_TAPS 64U    /* baseline (algo 0) adaptive filter length (1.3 ms at 48 kHz) */
#ifndef ANC_S_TAPS
#define ANC_S_TAPS 128U   /* secondary path model length (2.7 ms at 48 kHz; the path is
                           * ~0.33 ms of buffers + codec filters + air). Must cover the
                           * delay plus the speaker's low-frequency ringing: check the
                           * validation residual in 50-500 Hz ("path" command) */
#endif
#define ANC_F_TAPS 64U    /* feedback (anti-noise -> reference mic) model length, placed
                           * around the secondary path delay found during calibration */

/* Snore algorithm (algo 1): frequency-weighted, dilated, leaky, normalized FxLMS.
 * W has w_taps coefficients spaced w_stride samples apart: y = sum W[k] x[n - D k].
 * ANC_XH is the (power of two) history length; it must hold w_taps * w_stride samples
 * and ANC_S_TAPS. Raise it together with the maxima below. */
#define ANC_W_TAPS_MAX   128U
#define ANC_STRIDE_MAX   8U
#define ANC_XH           1024U
_Static_assert((ANC_XH & (ANC_XH - 1U)) == 0U, "ANC_XH must be a power of two");
_Static_assert(ANC_W_TAPS_MAX * ANC_STRIDE_MAX <= ANC_XH, "ANC_XH too short for W");
_Static_assert(ANC_S_TAPS <= ANC_XH, "ANC_XH too short for S_hat");

typedef enum
{
  ANC_CALIBRATE,
  ANC_OFF,
  ANC_ON
} Anc_Phase;

/* Biquad coefficients (normalized, a0 = 1) and state (transposed direct form II). */
typedef struct { float b0, b1, b2, a1, a2; } Anc_Bq;
typedef struct { float z1, z2; } Anc_BqState;

/* Algorithm settings, applied with Anc_Configure() after Anc_Init(). Every snore
 * feature can be turned off on its own (the "off" value is given), so their effects can
 * be measured one at a time. algo 0 ignores everything except algo. */
typedef struct
{
  uint8_t  algo;             /* 0 = original FxLMS (baseline), 1 = snore algorithm */
  uint32_t w_taps;           /* W length, multiple of 4, <= ANC_W_TAPS_MAX (baseline 64) */
  uint32_t w_stride;         /* W tap spacing D, 1..ANC_STRIDE_MAX (off = 1) */
  float    dc_pole;          /* mic DC blocker pole (baseline 0.995 = 38 Hz; 0.9995 = 3.8 Hz) */
  float    err_weight_hz;    /* error / filtered-x weighting low-pass, Hz (off = 0) */
  float    mu_w;             /* W step (normalized) */
  float    leak;             /* W leakage per sample (baseline 2e-5) */
  uint32_t update_interval;  /* W update every N samples, 1..16. A multiple of w_stride
                                computes the filtered reference only every w_stride
                                samples (sparse mode): far less CPU */
  uint32_t update_phase;     /* which sample of the N (stagger the two loops) */
  uint8_t  cal_mode;         /* 0 = baseline (3 s white noise); 1 = 6 s low-frequency-
                                weighted noise + 2 s validation */
  float    min_band_snr_db;  /* cal_mode 1: calibration SNR needed in 50-500 Hz */
  float    max_band_resid_db; /* cal_mode 1: validation residual allowed in 50-500 Hz */
  uint8_t  gate;             /* 1 = adapt only while the reference hears noise (off = 0) */
  float    gate_on_db;       /* reference band power above calibration background: start */
  float    gate_off_db;      /* ... and stop (hysteresis) */
  float    gate_fade_s;      /* silence longer than this fades the anti-noise out */
  float    ramp_s;           /* anti-noise fade in / out time (pause, gate); 0 = instant */
} Anc_Config;

/* Statistics since the last Anc_TakeStats() (sums over n samples; diagnostics). */
typedef struct
{
  uint32_t n;
  uint32_t adapt_n;          /* samples on which W adaptation was allowed */
  uint32_t clip_n;
  float    ref2, err2, errw2, xf2, out2, out_peak;
} Anc_Stats;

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

  /* Filters. */
  float w[ANC_W_TAPS_MAX];            /* algo 0 uses the first ANC_W_TAPS */
  float s_hat[ANC_S_TAPS];
  float f_hat[ANC_F_TAPS];            /* anti-noise -> reference mic leakage, delays
                                         f_offset .. f_offset + ANC_F_TAPS - 1 */
  uint32_t f_offset;
  uint8_t  neutralize;                /* 1 = subtract the predicted leakage from the reference */
  /* Cross path (two loops side by side, set before calibration): also learn this
   * speaker -> the other loop's error mic, and adapt W to quiet both error mics. */
  uint8_t  cross;
  float    s_cross[ANC_S_TAPS];
  float    xc_hist[2U * ANC_W_TAPS];  /* reference filtered through s_cross */
  uint32_t ci;
  float    xc_energy;                 /* sum of xc^2 over the W window (running) */
  float    eo_x1, eo_y1;              /* DC blocker of the other error mic */
  float    cross_db;                  /* s_cross energy vs s_hat energy (calibration), dB */
  /* Reference low-pass (Anc_SetLowpass): limits the ANC to frequencies below lp_hz. */
  uint8_t  lp_on;
  float    lp_hz;
  float    lp_b0, lp_b1, lp_b2, lp_a1, lp_a2, lp_z1, lp_z2;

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

  /* ---- Snore algorithm (algo 1) ---- */
  uint8_t  algo;
  uint32_t w_taps, w_stride;
  float    dc_pole;
  uint8_t  wt_on;                     /* error / filtered-x weighting */
  Anc_Bq   wt;                        /* the weighting low-pass (shared coefficients) */
  Anc_BqState wt_e, wt_xf;            /* ... its two independent states */
  float    xh[2U * ANC_XH];           /* reference history (doubled), newest first */
  float    fh[2U * ANC_XH];           /* weighted filtered-x history (doubled) */
  uint32_t xhi, fhi;
  float    fe[ANC_STRIDE_MAX];        /* filtered-x energy over the dilated taps, one per
                                         tap phase (sample index mod w_stride) */
  uint32_t ph;                        /* current tap phase */
  uint32_t fe_recalc;                 /* countdown to recomputing one phase's energy */
  uint32_t upd_interval, upd_count;
  float    leak_eff;                  /* leakage per update (from leak and the interval) */
  /* Sparse updates (update interval a multiple of w_stride): W only ever updates on tap
   * phase upd_cls, so the filtered reference is computed only for that phase and kept
   * here, contiguous (xs[k] = xf[n - D k]), with its energy. The weighted reference
   * H(x) for it is kept every sample in x_hist (xf = S_hat * H(x) = H(S_hat * x)). */
  uint8_t  sparse;
  uint32_t upd_cls;
  float    xs[2U * ANC_W_TAPS_MAX];
  uint32_t xsi;
  float    xs_energy;
  uint32_t xs_recalc;
  float    s_w_energy;                /* energy of s_hat through the weighting filter */
  /* Calibration, cal_mode 1. */
  uint8_t  cal_mode;
  uint32_t val_len;                   /* validation length, samples */
  Anc_Bq   cal_hp, cal_lp;            /* probe band 20-1000 Hz */
  Anc_BqState cal_hp_s, cal_lp_s;
  float    cal_band_gain;             /* scales the band part to ~unit RMS */
  float    u_energy;                  /* sum of u^2 over the S window (running) */
  Anc_Bq   band_hp, band_lp;          /* 50-500 Hz measurement band */
  Anc_BqState be_hp, be_lp, br_hp, br_lp;  /* error mic and residual in that band */
  float    q_eb_acc, v_e_acc, v_r_acc, v_eb_acc, v_rb_acc;
  uint32_t v_count;
  float    min_band_snr_db, max_band_resid_db;
  float    cal_snr_band_db;           /* calibration SNR within 50-500 Hz */
  float    val_resid_db;              /* validation residual (broadband), dB */
  float    val_resid_band_db;         /* validation residual within 50-500 Hz, dB */
  uint32_t path_delay;                /* largest s_hat tap */
  /* Adaptation gate. */
  uint8_t  gate;
  Anc_Bq   gate_lp;
  Anc_BqState gate_s;
  float    gate_pw;                   /* smoothed reference band power */
  float    gate_att, gate_rel;        /* smoothing coefficients */
  float    gate_bg;                   /* that power during calibration's silence */
  float    gate_on_ratio, gate_off_ratio;
  uint32_t gate_fade_len, gate_quiet;
  uint8_t  gate_present;              /* noise present (adapting) */
  /* Anti-noise ramp. */
  float    out_gain, ramp_step;
  /* Diagnostics. */
  Anc_Stats st;
  volatile uint8_t st_reset;          /* set by Anc_TakeStats, cleared by Anc_Process */
} Anc;

void Anc_Init(Anc *a, float fs, float probe_level);

/* Defaults: preset 0 = baseline, 1 = snore algorithm (all features on). */
void Anc_DefaultConfig(Anc_Config *c, uint8_t preset);
/* Apply settings: after Anc_Init(), before the first Anc_Process(). */
void Anc_Configure(Anc *a, float fs, const Anc_Config *c);
/* Settings that may change while ANC runs (between Anc_Process() calls): step size,
 * leakage, update interval and gate. */
void Anc_SetAdapt(Anc *a, const Anc_Config *c);
/* Copy and restart the statistics (any task; Anc_Process restarts them on its next call). */
void Anc_TakeStats(Anc *a, Anc_Stats *out);
/* s_hat's response at hz (not real-time: call from the main loop). */
void Anc_PathResponse(const Anc *a, float fs, float hz, float *mag_db, float *phase_deg);
/* 2nd-order Butterworth low-pass (highpass = 0) or high-pass design, and one sample of
 * it (for measurement filters outside the ANC). */
void Anc_BqDesign(Anc_Bq *c, float fs, float hz, uint8_t highpass);
float Anc_BqRun(const Anc_Bq *c, Anc_BqState *s, float x);
/* Root-sum-square of W's coefficients. */
float Anc_WNorm(const Anc *a);

/* Limit the ANC to frequencies below hz: a 2nd-order Butterworth low-pass on the
 * reference (-3 dB at hz, -12 dB per octave above), so the anti-noise has no content
 * above it either. hz <= 0 turns it off (the default after Anc_Init). Can be called
 * at any time between Anc_Process() calls; it resets only the filter's own state. */
void Anc_SetLowpass(Anc *a, float fs, float hz);

/* One frame: ref = reference mic, err = error mic, err_other = the other loop's error
 * mic (only used with a->cross; pass 0 otherwise), all -1..1. Returns the anti-noise
 * speaker sample (-1..1). The noise source must be silent while a->phase is
 * ANC_CALIBRATE. */
float Anc_Process(Anc *a, float ref, float err, float err_other);

#endif /* ANC_H */
