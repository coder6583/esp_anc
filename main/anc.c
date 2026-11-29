/**
  * @file    anc.c
  * @brief   Feedforward adaptive noise cancellation (FxLMS) with a reference mic and
  *          an error (feedback) mic.
  */
#include "anc.h"
#include <math.h>
#include <string.h>

#define ANC_MU_S_FAST   0.05f    /* first 0.5 s of calibration: S_hat converges in ~0.1 s */
#define ANC_MU_S        0.005f   /* rest of calibration: smaller steps average out interference */
#define ANC_MIN_CAL_SNR_DB (-10.0f) /* below this the path model is too noisy to use */
/* W step (normalized). 0.005 settles in ~0.1-0.5 s in simulation but leaves little
 * margin for a secondary path model that is slightly off on the real setup; 0.001 is
 * slower (~1-2 s) and more forgiving. */
#define ANC_MU_W        0.001f
#define ANC_LEAK        2e-5f    /* W decays with a ~1 s time constant if nothing drives it */
#define ANC_DC_POLE     0.995f   /* DC blocker corner ~40 Hz at 48 kHz */
/* Anti-noise limit: -12 dBFS, the level of the test tones. The loudest the speaker can
 * ever play during ANC, even if the filter runs away. Raise only with care. */
#define ANC_MAX_OUT     0.25f
/* When W would play more than the limit, W is scaled down so it plays exactly the limit
 * (output-constrained FxLMS). A noise too loud to cancel fully is then cancelled partly
 * and steadily, instead of W pumping between the limit and a reset. */
/* Floor on the filtered reference power (per sample) in the W step normalization.
 * Without it a quiet room (power near 0) makes every step huge: W wanders far on
 * background noise and the next real sound comes out amplified. Set at the end of
 * calibration to the reference mic's own background (measured in the silent start)
 * passed through s_hat, times ANC_XF_FLOOR_GAIN, so any real sound adapts at full speed
 * and only silence is slowed. A fixed floor was too high for a weak reference and
 * starved the adaptation. ANC_XF_POWER_MIN is a lower bound for a perfectly silent mic. */
#define ANC_XF_FLOOR_GAIN 4.0f    /* +6 dB */
/* Weight of the raw-reference term in the step normalization (see anc_step). It only
 * needs to cover the first few ms of a new sound; larger slows adaptation at
 * frequencies where the speaker -> mic 2 path is weak. */
#define ANC_REF_NORM_WEIGHT 0.1f
#define ANC_XF_POWER_MIN  1e-12f
/* Runaway detector: if the anti-noise keeps hitting the limit (more than 1 sample in 5
 * for a while; a howl through the speaker 1 -> mic 1 leak clips on every peak), W has
 * run away: clear it and start adapting again. Always clipping trips it in 25 ms. */
#define ANC_CLIP_RESET  4800U
#define ANC_EPS         1e-9f
#ifndef ANC_MU_F
#define ANC_MU_F        0.01f    /* feedback model learning step (second half of calibration) */
#endif
/* 1 = learn the anti-noise -> reference mic leak during calibration and subtract it
 * while ANC runs (feedback neutralization); 0 = off. Can also be set per instance with
 * a->neutralize before calibration ends. */
#define ANC_NEUTRALIZE  0
#define ANC_F_LEAD      24U      /* feedback model starts this many samples before the
                                    secondary path peak (the reference mic has no air delay) */

/* 1 = run the per-sample code from SRAM (copied there with .data at start-up). Off: on
 * the STM32U5 the CPU fetches SRAM code over the same bus as the data it works on, so it
 * is slower than flash through the instruction cache, which has its own bus. */
#define ANC_RUN_FROM_RAM 0
#if defined(__arm__) && ANC_RUN_FROM_RAM
#define ANC_RAMFUNC __attribute__((section(".data_anc_ramfunc"), noinline))
#elif defined(ESP_PLATFORM)
/* ESP32-S3: run from IRAM. From flash, the code goes through the instruction cache,
 * which the other core's work can evict: a miss costs thousands of cycles in the middle
 * of an audio block. */
#include "esp_attr.h"
#define ANC_RAMFUNC IRAM_ATTR
#else
#define ANC_RAMFUNC
#endif

/* ---- Snore algorithm (algo 1) constants; the tunable ones are in Anc_Config. ---- */
#define SN_CAL_QUIET_S    0.5f
#define SN_CAL_IDENT_S    6.0f
#define SN_CAL_VAL_S      2.0f
#define SN_CAL_LO_HZ      20.0f    /* probe band */
#define SN_CAL_HI_HZ      1000.0f
/* Probe = band part (unit RMS, 20-1000 Hz) * BAND + uniform white (+/-1) * WHITE,
 * clipped to +/-1, times probe_amp. The white part keeps every s_hat tap identifiable;
 * the band part puts ~10 dB more power where the ANC works than plain white noise. */
#define SN_CAL_BAND_MIX   0.4f
#define SN_CAL_WHITE_MIX  0.4f
#define SN_BAND_LO_HZ     50.0f    /* measurement band for calibration and diagnostics */
#define SN_BAND_HI_HZ     500.0f
#define SN_VAL_SETTLE     (2U * ANC_S_TAPS)   /* validation samples skipped at its start */
#define SN_FE_RECALC      61U      /* recompute one phase's energy every this many samples
                                      (prime, so every phase gets its turn) */
#define SN_GATE_HZ        500.0f   /* gate detector band (DC blocker .. this low-pass) */
#define SN_GATE_ATTACK_S  0.005f
#define SN_GATE_RELEASE_S 0.150f

static void bq_design(Anc_Bq *c, float fs, float hz, uint8_t highpass)
{
  /* 2nd-order Butterworth (RBJ cookbook, Q = 1/sqrt(2)). */
  float w0 = 2.0f * 3.14159265f * hz / fs;
  float cw = cosf(w0);
  float alpha = sinf(w0) / (2.0f * 0.70710678f);
  float a0 = 1.0f + alpha;
  if (highpass)
  {
    c->b0 = 0.5f * (1.0f + cw) / a0;
    c->b1 = -(1.0f + cw) / a0;
  }
  else
  {
    c->b0 = 0.5f * (1.0f - cw) / a0;
    c->b1 = (1.0f - cw) / a0;
  }
  c->b2 = c->b0;
  c->a1 = -2.0f * cw / a0;
  c->a2 = (1.0f - alpha) / a0;
}

void Anc_DefaultConfig(Anc_Config *c, uint8_t preset)
{
  memset(c, 0, sizeof(*c));
  c->algo = preset ? 1U : 0U;
  c->update_interval = 1;
  c->update_phase = 0;
  c->min_band_snr_db = 10.0f;
  c->max_band_resid_db = -3.0f;
  c->gate_on_db = 6.0f;
  c->gate_off_db = 3.0f;
  c->gate_fade_s = 3.0f;
  c->ramp_s = 0.05f;
  if (preset)
  {
    c->w_taps = 128;
    c->w_stride = 8;
    c->dc_pole = 0.9995f;
    c->err_weight_hz = 500.0f;
    /* W updates once per 8 samples, on one tap phase (sparse mode: the filtered
     * reference is then computed for that phase only, ~8x less of the heavy work). An
     * update 8x larger (mu 0.008) adapts as fast per second as mu 0.001 on every sample;
     * the simulation gives identical results. Every sample: set upd 1 with mu 0.001. */
    c->update_interval = 8;
    c->mu_w = 0.008f;
    c->leak = 2e-6f;   /* per sample; Anc_SetAdapt converts it to per update */
    c->cal_mode = 1;
    c->gate = 1;
  }
  else
  {
    /* Baseline values (used by algo 1 too if only algo is switched). */
    c->w_taps = ANC_W_TAPS;
    c->w_stride = 1;
    c->dc_pole = ANC_DC_POLE;
    c->err_weight_hz = 0.0f;
    c->mu_w = ANC_MU_W;
    c->leak = ANC_LEAK;
    c->cal_mode = 0;
    c->gate = 0;
  }
}

void Anc_SetAdapt(Anc *a, const Anc_Config *c)
{
  a->mu_w = c->mu_w;
  a->leak = c->leak;
  uint32_t n = c->update_interval;
  if (n < 1U) n = 1U;
  if (n > 16U) n = 16U;
  uint32_t d = a->w_stride ? a->w_stride : 1U;
  uint8_t sparse = ((n % d) == 0U);
  uint32_t cls = c->update_phase % d;
  if (n != a->upd_interval || sparse != a->sparse || cls != a->upd_cls)
  {
    a->upd_interval = n;
    a->sparse = sparse;
    a->upd_cls = cls;
    /* Sparse: counts update-phase samples (one in d); otherwise every sample. */
    a->upd_count = sparse ? 0U : c->update_phase % n;
    /* The compact history starts over (refills within w_taps * d samples). */
    memset(a->xs, 0, sizeof(a->xs));
    a->xsi = 0;
    a->xs_energy = 0.0f;
    a->xs_recalc = SN_FE_RECALC;
  }
  /* Same decay per second whatever the interval: (1 - leak)^N per update. */
  a->leak_eff = 1.0f - powf(1.0f - c->leak, (float)n);
  if (a->gate != c->gate)
  {
    a->gate = c->gate;
    a->gate_present = 1;   /* start adapting; the detector decides from here */
    a->gate_quiet = 0;
  }
}

void Anc_Configure(Anc *a, float fs, const Anc_Config *c)
{
  a->algo = c->algo;
  if (a->algo == 0U)
  {
    return;   /* the baseline keeps Anc_Init's settings */
  }
  uint32_t taps = c->w_taps & ~3U;
  if (taps < 4U) taps = 4U;
  if (taps > ANC_W_TAPS_MAX) taps = ANC_W_TAPS_MAX;
  uint32_t d = c->w_stride;
  if (d < 1U) d = 1U;
  if (d > ANC_STRIDE_MAX) d = ANC_STRIDE_MAX;
  while (taps * d > ANC_XH) taps -= 4U;
  a->w_taps = taps;
  a->w_stride = d;
  a->dc_pole = (c->dc_pole > 0.9f && c->dc_pole < 1.0f) ? c->dc_pole : ANC_DC_POLE;
  a->wt_on = (c->err_weight_hz > 0.0f && c->err_weight_hz < 0.45f * fs);
  if (a->wt_on)
  {
    bq_design(&a->wt, fs, c->err_weight_hz, 0);
  }
  a->cal_mode = c->cal_mode;
  if (a->cal_mode)
  {
    a->quiet_len = (uint32_t)(SN_CAL_QUIET_S * fs);
    a->cal_len = (uint32_t)(SN_CAL_IDENT_S * fs);
    a->val_len = (uint32_t)(SN_CAL_VAL_S * fs);
  }
  else
  {
    a->val_len = 0;
  }
  bq_design(&a->cal_hp, fs, SN_CAL_LO_HZ, 1);
  bq_design(&a->cal_lp, fs, SN_CAL_HI_HZ, 0);
  /* Butterworth (2nd order) noise bandwidth = 1.11 x cutoff: the band part of white
   * noise (variance 1/3) keeps ~1.11 (hi - lo) / (fs / 2) of its power. */
  float frac = 1.1107f * (SN_CAL_HI_HZ - SN_CAL_LO_HZ) / (0.5f * fs);
  a->cal_band_gain = 1.0f / sqrtf(frac / 3.0f);
  bq_design(&a->band_hp, fs, SN_BAND_LO_HZ, 1);
  bq_design(&a->band_lp, fs, SN_BAND_HI_HZ, 0);
  a->min_band_snr_db = c->min_band_snr_db;
  a->max_band_resid_db = c->max_band_resid_db;
  bq_design(&a->gate_lp, fs, SN_GATE_HZ, 0);
  a->gate_att = 1.0f - expf(-1.0f / (SN_GATE_ATTACK_S * fs));
  a->gate_rel = 1.0f - expf(-1.0f / (SN_GATE_RELEASE_S * fs));
  a->gate_on_ratio = powf(10.0f, c->gate_on_db / 10.0f);
  a->gate_off_ratio = powf(10.0f, c->gate_off_db / 10.0f);
  a->gate_fade_len = (uint32_t)(c->gate_fade_s * fs);
  a->ramp_step = (c->ramp_s > 0.0f) ? 1.0f / (c->ramp_s * fs) : 1.0f;
  a->fe_recalc = SN_FE_RECALC;
  a->gate = 0xFFU;   /* force Anc_SetAdapt to initialize the gate state */
  a->upd_interval = 0;   /* ... and the update schedule */
  Anc_SetAdapt(a, c);
}

void Anc_BqDesign(Anc_Bq *c, float fs, float hz, uint8_t highpass)
{
  bq_design(c, fs, hz, highpass);
}

ANC_RAMFUNC float Anc_BqRun(const Anc_Bq *c, Anc_BqState *s, float x)
{
  float y = c->b0 * x + s->z1;
  s->z1 = c->b1 * x - c->a1 * y + s->z2;
  s->z2 = c->b2 * x - c->a2 * y;
  return y;
}

void Anc_TakeStats(Anc *a, Anc_Stats *out)
{
  *out = a->st;
  a->st_reset = 1;
}

void Anc_PathResponse(const Anc *a, float fs, float hz, float *mag_db, float *phase_deg)
{
  float re = 0.0f, im = 0.0f;
  float w = 2.0f * 3.14159265f * hz / fs;
  for (uint32_t k = 0; k < ANC_S_TAPS; k++)
  {
    re += a->s_hat[k] * cosf(w * (float)k);
    im -= a->s_hat[k] * sinf(w * (float)k);
  }
  float m2 = re * re + im * im;
  *mag_db = (m2 > 1e-20f) ? 10.0f * log10f(m2) : -200.0f;
  *phase_deg = atan2f(im, re) * (180.0f / 3.14159265f);
}

float Anc_WNorm(const Anc *a)
{
  uint32_t n = (a->algo == 0U) ? ANC_W_TAPS : a->w_taps;
  float s = 0.0f;
  for (uint32_t k = 0; k < n; k++)
  {
    s += a->w[k] * a->w[k];
  }
  return sqrtf(s);
}

void Anc_Init(Anc *a, float fs, float probe_level)
{
  memset(a, 0, sizeof(*a));
  a->probe_amp = probe_level;
  a->mu_s = ANC_MU_S;
  a->min_cal_snr_db = ANC_MIN_CAL_SNR_DB;
  a->mu_w = ANC_MU_W;
  a->leak = ANC_LEAK;
  a->xf_floor = 1e-6f;   /* replaced at the end of calibration */
  a->max_out = ANC_MAX_OUT;
  a->continuous = 1;
  a->enabled = 1;
  a->settle = (uint32_t)(0.5f * fs);
  a->quiet_len = (uint32_t)(0.5f * fs);
  a->cal_len = (uint32_t)(3.0f * fs);
  a->period_len = (uint32_t)(3.0f * fs);
  a->measure_len = (uint32_t)(1.0f * fs);
  a->rng = 22222U;
  a->neutralize = ANC_NEUTRALIZE;
  a->f_offset = 1;
  a->phase = ANC_CALIBRATE;
  /* algo 0 until Anc_Configure; these keep the snore fields consistent with it. */
  a->w_taps = ANC_W_TAPS;
  a->w_stride = 1;
  a->dc_pole = ANC_DC_POLE;
  a->upd_interval = 1;
  a->leak_eff = ANC_LEAK;
  a->ramp_step = 1.0f;
}

void Anc_SetLowpass(Anc *a, float fs, float hz)
{
  a->lp_z1 = a->lp_z2 = 0.0f;
  if (!(hz > 0.0f) || hz >= 0.45f * fs)
  {
    a->lp_on = 0;
    a->lp_hz = 0.0f;
    return;
  }
  /* 2nd-order Butterworth low-pass (RBJ cookbook, Q = 1/sqrt(2)): -3 dB at hz, then
   * -12 dB per octave. */
  float w0 = 2.0f * 3.14159265f * hz / fs;
  float c = cosf(w0);
  float alpha = sinf(w0) / (2.0f * 0.70710678f);
  float a0 = 1.0f + alpha;
  a->lp_b0 = 0.5f * (1.0f - c) / a0;
  a->lp_b1 = (1.0f - c) / a0;
  a->lp_b2 = a->lp_b0;
  a->lp_a1 = -2.0f * c / a0;
  a->lp_a2 = (1.0f - alpha) / a0;
  a->lp_hz = hz;
  a->lp_on = 1;
}

/* Push a sample into a doubled history of length n; returns the newest-first window. */
ANC_RAMFUNC static float *push(float *hist, uint32_t *idx, uint32_t n, float v)
{
  *idx = (*idx == 0U) ? n - 1U : *idx - 1U;
  hist[*idx] = v;
  hist[*idx + n] = v;
  return &hist[*idx];
}

/* n must be a multiple of 4. Four accumulators keep the FPU's multiply-add pipeline
 * busy; this runs once or twice per sample in the audio interrupt. */
ANC_RAMFUNC static float dot(const float *a, const float *b, uint32_t n)
{
  float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f, s3 = 0.0f;
  for (uint32_t i = 0; i < n; i += 4U)
  {
    s0 += a[i] * b[i];
    s1 += a[i + 1U] * b[i + 1U];
    s2 += a[i + 2U] * b[i + 2U];
    s3 += a[i + 3U] * b[i + 3U];
  }
  return (s0 + s1) + (s2 + s3);
}

/* w[k] = keep * w[k] + g1 * x1[k] + g2 * x2[k], n a multiple of 4 (cross-path update). */
ANC_RAMFUNC static void axpy2(float *w, float keep, float g1, const float *x1, float g2,
                              const float *x2, uint32_t n)
{
  for (uint32_t i = 0; i < n; i += 4U)
  {
    w[i] = keep * w[i] + g1 * x1[i] + g2 * x2[i];
    w[i + 1U] = keep * w[i + 1U] + g1 * x1[i + 1U] + g2 * x2[i + 1U];
    w[i + 2U] = keep * w[i + 2U] + g1 * x1[i + 2U] + g2 * x2[i + 2U];
    w[i + 3U] = keep * w[i + 3U] + g1 * x1[i + 3U] + g2 * x2[i + 3U];
  }
}

/* w[k] = keep * w[k] + g * x[k], n a multiple of 4. */
ANC_RAMFUNC static void axpy(float *w, float keep, float g, const float *x, uint32_t n)
{
  for (uint32_t i = 0; i < n; i += 4U)
  {
    w[i] = keep * w[i] + g * x[i];
    w[i + 1U] = keep * w[i + 1U] + g * x[i + 1U];
    w[i + 2U] = keep * w[i + 2U] + g * x[i + 2U];
    w[i + 3U] = keep * w[i + 3U] + g * x[i + 3U];
  }
}

ANC_RAMFUNC static float dc_block(float x, float *x1, float *y1)
{
  float y = x - *x1 + ANC_DC_POLE * *y1;
  *x1 = x;
  *y1 = y;
  return y;
}

static float level_db(const Anc *a)
{
  /* 10*log10(2 * mean square): a sine of peak A reads 20*log10(A). */
  float ms = a->acc / (float)a->count;
  return (ms > 1e-14f) ? 10.0f * log10f(2.0f * ms) : -140.0f;
}

static void next_phase(Anc *a, Anc_Phase phase)
{
  a->phase = phase;
  a->t = 0;
  a->acc = 0.0f;
  a->count = 0;
}

/* Find the secondary path delay (largest s_hat tap) and place the feedback model's
 * window just before it: the leakage into the reference mic goes through the same DMA
 * and codec delay, without the air path to the error mic. */
static void place_feedback_model(Anc *a)
{
  uint32_t peak = 0;
  for (uint32_t k = 1; k < ANC_S_TAPS; k++)
  {
    if (fabsf(a->s_hat[k]) > fabsf(a->s_hat[peak]))
    {
      peak = k;
    }
  }
  uint32_t off = (peak > ANC_F_LEAD) ? peak - ANC_F_LEAD : 1U;
  if (off + ANC_F_TAPS > ANC_S_TAPS)
  {
    off = ANC_S_TAPS - ANC_F_TAPS;
  }
  a->f_offset = off;
}

/* Window of past anti-noise samples for the feedback model: element j is the output
 * from f_offset + j samples before the current frame (the current frame's own output is
 * not known yet when the reference is cleaned). */
static const float *feedback_window(const Anc *a)
{
  return &a->y_hist[a->yi + a->f_offset - 1U];
}

static float anc_step(Anc *a, float ref, float err, float err_other);
static float snore_step(Anc *a, float ref, float err);

ANC_RAMFUNC float Anc_Process(Anc *a, float ref, float err, float err_other)
{
  if (a->algo != 0U)
  {
    return snore_step(a, ref, err);
  }
  float out = anc_step(a, ref, err, err_other);
  /* Every output goes into the history, so the feedback model always sees what was played.
   * It goes through the same DC blocker as the reference: the leakage arrives in the
   * reference DC-blocked, and an unfiltered prediction would leave a low-frequency
   * residual that can feed back through W and grow. */
  push(a->y_hist, &a->yi, ANC_S_TAPS, dc_block(out, &a->y_x1, &a->y_y1));
  return out;
}

ANC_RAMFUNC static float anc_step(Anc *a, float ref, float err, float err_other)
{
  float x = dc_block(ref, &a->ref_x1, &a->ref_y1);
  float e = dc_block(err, &a->err_x1, &a->err_y1);
  /* The other loop's error mic (cross path); 0 and unused when a->cross is 0. */
  float eo = a->cross ? dc_block(err_other, &a->eo_x1, &a->eo_y1) : 0.0f;
  float out = 0.0f;

  if (a->phase == ANC_CALIBRATE && a->neutralize && a->t >= a->quiet_len + a->cal_len / 2U)
  {
    /* Second half of calibration: learn the anti-noise -> reference mic leakage. */
    const float *yw = feedback_window(a);
    float leak = x - dot(a->f_hat, yw, ANC_F_TAPS);
    float g = ANC_MU_F * leak
              / ((float)ANC_F_TAPS * a->probe_amp * a->probe_amp / 3.0f + ANC_EPS);
    axpy(a->f_hat, 1.0f, g, yw, ANC_F_TAPS);
    if (a->t >= a->quiet_len + (3U * a->cal_len) / 4U)
    {
      a->leak_acc += x * x;
      a->leak_resid_acc += leak * leak;
    }
  }
  else if (a->phase != ANC_CALIBRATE && a->neutralize && a->cal_ok)
  {
    /* Remove the predicted anti-noise leakage from the reference. */
    x -= dot(a->f_hat, feedback_window(a), ANC_F_TAPS);
  }
  if (a->lp_on)
  {
    /* Band-limit the reference (transposed direct form II). W is linear, so the
     * anti-noise then has nothing above the cutoff either: the ANC leaves the treble
     * alone instead of adding to it where it cannot cancel. */
    float y = a->lp_b0 * x + a->lp_z1;
    a->lp_z1 = a->lp_b1 * x - a->lp_a1 * y + a->lp_z2;
    a->lp_z2 = a->lp_b2 * x - a->lp_a2 * y;
    x = y;
  }
  uint32_t xslot = (a->xi == 0U) ? ANC_S_TAPS - 1U : a->xi - 1U;
  float x_oldest = a->x_hist[xslot];
  float *xw = push(a->x_hist, &a->xi, ANC_S_TAPS, x);
  a->x_energy += x * x - x_oldest * x_oldest;
  /* Recomputed on a different sample from xf_energy, so no sample pays for both. */
  if ((a->t & 1023U) == 512U || a->x_energy < 0.0f)
  {
    a->x_energy = dot(xw, xw, ANC_S_TAPS);   /* clear accumulated rounding */
  }

  if (a->phase == ANC_CALIBRATE && a->t < a->quiet_len)
  {
    /* Silent start: measure the error mic's own background (after the DC blocker settles). */
    if (a->t >= a->quiet_len / 4U)
    {
      a->quiet_acc += e * e;
      a->quiet_ref_acc += x * x;
      a->quiet_count++;
    }
    a->t++;
    return 0.0f;
  }

  if (a->phase == ANC_CALIBRATE)
  {
    uint32_t tc = a->t - a->quiet_len;   /* samples into the white noise part */

    /* Uniform white noise in +/-probe_amp; its power is probe_amp^2 / 3. */
    a->rng = a->rng * 1664525U + 1013904223U;
    float u = a->probe_amp * ((float)(a->rng >> 8) * (2.0f / 16777216.0f) - 1.0f);
    float *uw = push(a->u_hist, &a->ui, ANC_S_TAPS, u);

    /* NLMS: make s_hat * u predict what the error mic hears. */
    float resid = e - dot(a->s_hat, uw, ANC_S_TAPS);
    float mu = (tc < a->quiet_len) ? ANC_MU_S_FAST : a->mu_s;
    float g = mu * resid
              / ((float)ANC_S_TAPS * a->probe_amp * a->probe_amp / 3.0f + ANC_EPS);
    axpy(a->s_hat, 1.0f, g, uw, ANC_S_TAPS);
    if (a->cross)
    {
      /* Same probe, same NLMS: learn this speaker -> the other loop's error mic. */
      float resid_c = eo - dot(a->s_cross, uw, ANC_S_TAPS);
      float gc = mu * resid_c
                 / ((float)ANC_S_TAPS * a->probe_amp * a->probe_amp / 3.0f + ANC_EPS);
      axpy(a->s_cross, 1.0f, gc, uw, ANC_S_TAPS);
    }
    if (tc + 1U == a->cal_len / 2U)
    {
      /* s_hat has converged: place the feedback model for the second half. */
      place_feedback_model(a);
    }
    if (tc >= a->cal_len / 2U)
    {
      /* Residual vs. the error mic level over the second half: lower is a better model. */
      a->acc += resid * resid;
      a->cal_err_acc += e * e;
      a->count++;
    }
    out = u;

    if (++a->t == a->quiet_len + a->cal_len)
    {
      a->cal_residual_db = (a->acc > 0.0f && a->cal_err_acc > 0.0f)
                             ? 10.0f * log10f(a->acc / a->cal_err_acc) : 0.0f;
      /* SNR of the calibration noise at the error mic: (with noise - background) / background. */
      float with_noise = a->cal_err_acc / (float)a->count;
      float background = a->quiet_acc / (float)(a->quiet_count ? a->quiet_count : 1U);
      float heard = with_noise - background;
      a->cal_snr_db = (heard > 0.0f && background > 0.0f) ? 10.0f * log10f(heard / background)
                      : (heard > 0.0f ? 60.0f : -60.0f);
      a->cal_ok = (a->cal_snr_db >= a->min_cal_snr_db);
      /* Step floor: the reference background through s_hat (white-noise estimate). */
      float ref_bg = a->quiet_ref_acc / (float)(a->quiet_count ? a->quiet_count : 1U);
      a->s_energy = dot(a->s_hat, a->s_hat, ANC_S_TAPS);
      if (a->cross)
      {
        float sc = dot(a->s_cross, a->s_cross, ANC_S_TAPS);
        a->cross_db = (sc > 0.0f && a->s_energy > 0.0f) ? 10.0f * log10f(sc / a->s_energy) : -140.0f;
      }
      a->xf_floor = ANC_XF_FLOOR_GAIN * ref_bg * a->s_energy;
      if (a->xf_floor < ANC_XF_POWER_MIN)
      {
        a->xf_floor = ANC_XF_POWER_MIN;
      }
      a->leak_reduction_db = (a->leak_acc > 0.0f && a->leak_resid_acc > 0.0f)
                               ? 10.0f * log10f(a->leak_acc / a->leak_resid_acc) : 0.0f;
      a->report_phase = ANC_CALIBRATE;
      a->report = 1;
      next_phase(a, a->continuous ? ANC_ON : ANC_OFF);
    }
    return out;
  }

  /* Reference filtered through the secondary path model (kept up to date in OFF too,
   * so the history is valid when ON starts). */
  float xf = dot(a->s_hat, xw, ANC_S_TAPS);
  /* Energy of the W window, updated as the oldest sample drops out: the slot the new
   * sample goes into still holds the sample from ANC_W_TAPS steps ago. */
  uint32_t slot = (a->fi == 0U) ? ANC_W_TAPS - 1U : a->fi - 1U;
  float oldest = a->xf_hist[slot];
  float *fw = push(a->xf_hist, &a->fi, ANC_W_TAPS, xf);
  a->xf_energy += xf * xf - oldest * oldest;
  if ((a->t & 1023U) == 0U || a->xf_energy < 0.0f)
  {
    a->xf_energy = dot(fw, fw, ANC_W_TAPS);   /* clear accumulated rounding */
  }
  /* Cross path: the reference through this speaker -> other error mic model. */
  float *cw = NULL;
  if (a->cross)
  {
    float xc = dot(a->s_cross, xw, ANC_S_TAPS);
    uint32_t cslot = (a->ci == 0U) ? ANC_W_TAPS - 1U : a->ci - 1U;
    float c_oldest = a->xc_hist[cslot];
    cw = push(a->xc_hist, &a->ci, ANC_W_TAPS, xc);
    a->xc_energy += xc * xc - c_oldest * c_oldest;
    if ((a->t & 1023U) == 256U || a->xc_energy < 0.0f)
    {
      a->xc_energy = dot(cw, cw, ANC_W_TAPS);
    }
  }

  if (a->phase == ANC_ON && a->cal_ok && a->enabled)
  {
    out = dot(a->w, xw, ANC_W_TAPS);
    float mag = fabsf(out);
    uint8_t clipped = (mag > a->max_out);
    float scale = 1.0f;
    if (clipped)
    {
      scale = a->max_out / mag;
      out *= scale;
    }
    if (clipped)
    {
      a->clip_count++;
      a->clip_score += 4U;
    }
    else if (a->clip_score > 0U)
    {
      a->clip_score--;
    }
    if (a->clip_score >= ANC_CLIP_RESET)
    {
      /* Runaway: silence the anti-noise and start over. */
      memset(a->w, 0, sizeof(a->w));
      a->clip_score = 0;
      a->resets++;
      out = 0.0f;
    }

    /* FxLMS, normalized by the energy of the filtered reference in the window (NLMS;
     * follows sudden sounds at once), with a floor for a quiet room (see above). */
    float p = a->xf_energy + a->xc_energy;   /* xc_energy is 0 without the cross path */
    /* When a sound starts, the error mic hears it before the filtered reference has
     * built up (s_hat delays it): also normalize by the raw reference energy through
     * s_hat's gain, which rises as soon as the reference mic hears the sound. */
    float p_ref = a->x_energy * a->s_energy * ((float)ANC_W_TAPS / (float)ANC_S_TAPS)
                  * ANC_REF_NORM_WEIGHT;
    if (p < p_ref)
    {
      p = p_ref;
    }
    if (p < (float)ANC_W_TAPS * a->xf_floor)
    {
      p = (float)ANC_W_TAPS * a->xf_floor;
    }
    float g = a->mu_w * e / p;
    /* Leaky FxLMS: w = (1 - leak) * w - g * xf, scaled to the limit when over it. */
    float keep = (1.0f - a->leak) * scale;
    if (a->cross)
    {
      /* Two-error-mic FxLMS: minimize both error mics, each through its own path model. */
      axpy2(a->w, keep, -g, fw, -(a->mu_w * eo / p), cw, ANC_W_TAPS);
    }
    else
    {
      axpy(a->w, keep, -g, fw, ANC_W_TAPS);
    }
  }

  uint32_t measure_from = a->period_len - a->measure_len;
  if (a->t >= measure_from && a->t >= a->settle)
  {
    a->acc += e * e;
    a->count++;
  }

  if (++a->t == a->period_len)
  {
    if (a->phase == ANC_OFF)
    {
      a->level_off_db = level_db(a);
      a->report_phase = ANC_OFF;
      a->report = 1;
      next_phase(a, ANC_ON);
    }
    else
    {
      a->level_on_db = level_db(a);
      if (!a->continuous)
      {
        a->reduction_db = a->level_off_db - a->level_on_db;
      }
      a->cycles++;
      a->report_phase = ANC_ON;
      a->report = 1;
      next_phase(a, a->continuous ? ANC_ON : ANC_OFF);
    }
  }
  return out;
}

/* ======================================================================================
 * Snore algorithm (algo 1): frequency-weighted, dilated, leaky, normalized FxLMS.
 *
 *   x   = LP_ref(DC(ref))                       reference (optional low-pass, lp_hz)
 *   e   = DC(err),  ef = H(e)                   error, and weighted error (H = wt)
 *   xf  = H(S_hat * x)                          weighted filtered reference
 *   y   = sum_k W[k] x[n - D k]                 dilated control filter (D = w_stride)
 *   W  <- (1 - leak) scale W - mu ef xf[n - D k] / max(Pxf, onset, floor)
 *   Pxf = sum_k xf[n - D k]^2                   over the same dilated taps
 *
 * H weights the error toward the snoring band; the identical filter (own state) on the
 * filtered reference keeps the gradient matched to it. S_hat stays at the native rate.
 * The histories are doubled power-of-two buffers, so every window is contiguous.
 * ====================================================================================*/

ANC_RAMFUNC static inline float bq_run(const Anc_Bq *c, Anc_BqState *s, float x)
{
  float y = c->b0 * x + s->z1;
  s->z1 = c->b1 * x - c->a1 * y + s->z2;
  s->z2 = c->b2 * x - c->a2 * y;
  return y;
}

ANC_RAMFUNC static inline float dc_block_p(float x, float *x1, float *y1, float pole)
{
  float y = x - *x1 + pole * *y1;
  *x1 = x;
  *y1 = y;
  return y;
}

/* sum w[k] * h[k * d], n a multiple of 4. */
ANC_RAMFUNC static float sdot(const float *w, const float *h, uint32_t n, uint32_t d)
{
  float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f, s3 = 0.0f;
  const uint32_t d4 = 4U * d;
  for (uint32_t i = 0; i < n; i += 4U, h += d4)
  {
    s0 += w[i] * h[0];
    s1 += w[i + 1U] * h[d];
    s2 += w[i + 2U] * h[2U * d];
    s3 += w[i + 3U] * h[3U * d];
  }
  return (s0 + s1) + (s2 + s3);
}

/* sdot with the stride as a constant, so the four loads use fixed offsets (the general
 * version computes every address). */
#define SDOT_FIXED(NAME, D)                                                            \
  ANC_RAMFUNC static float NAME(const float *w, const float *h, uint32_t n)            \
  {                                                                                    \
    float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f, s3 = 0.0f;                                  \
    for (uint32_t i = 0; i < n; i += 4U, h += 4U * (D))                                \
    {                                                                                  \
      s0 += w[i] * h[0];                                                               \
      s1 += w[i + 1U] * h[(D)];                                                        \
      s2 += w[i + 2U] * h[2U * (D)];                                                   \
      s3 += w[i + 3U] * h[3U * (D)];                                                   \
    }                                                                                  \
    return (s0 + s1) + (s2 + s3);                                                      \
  }
SDOT_FIXED(sdot2, 2U)
SDOT_FIXED(sdot4, 4U)
SDOT_FIXED(sdot8, 8U)

ANC_RAMFUNC static float sdot_any(const float *w, const float *h, uint32_t n, uint32_t d)
{
  switch (d)
  {
    case 1U: return dot(w, h, n);
    case 2U: return sdot2(w, h, n);
    case 4U: return sdot4(w, h, n);
    case 8U: return sdot8(w, h, n);
    default: return sdot(w, h, n, d);
  }
}

/* w[k] = keep * w[k] + g * h[k * d], n a multiple of 4. */
ANC_RAMFUNC static void saxpy(float *w, float keep, float g, const float *h, uint32_t n,
                              uint32_t d)
{
  const uint32_t d4 = 4U * d;
  for (uint32_t i = 0; i < n; i += 4U, h += d4)
  {
    w[i] = keep * w[i] + g * h[0];
    w[i + 1U] = keep * w[i + 1U] + g * h[d];
    w[i + 2U] = keep * w[i + 2U] + g * h[2U * d];
    w[i + 3U] = keep * w[i + 3U] + g * h[3U * d];
  }
}

/* Next calibration probe sample (the exact value is what the speaker plays). */
ANC_RAMFUNC static float snore_probe(Anc *a)
{
  a->rng = a->rng * 1664525U + 1013904223U;
  float wn = (float)(a->rng >> 8) * (2.0f / 16777216.0f) - 1.0f;   /* uniform +/-1 */
  if (a->cal_mode == 0U)
  {
    return a->probe_amp * wn;
  }
  float b = bq_run(&a->cal_lp, &a->cal_lp_s, bq_run(&a->cal_hp, &a->cal_hp_s, wn));
  float v = SN_CAL_BAND_MIX * a->cal_band_gain * b + SN_CAL_WHITE_MIX * wn;
  if (v > 1.0f) v = 1.0f;
  if (v < -1.0f) v = -1.0f;
  return a->probe_amp * v;
}

static float ratio_db(float num, float den)
{
  return (num > 0.0f && den > 0.0f) ? 10.0f * log10f(num / den) : (num > 0.0f ? 60.0f : -60.0f);
}

/* End of calibration: results, trust decision, normalization floors. Once per run. */
static void snore_finish_cal(Anc *a)
{
  float qn = (float)(a->quiet_count ? a->quiet_count : 1U);
  float background = a->quiet_acc / qn;
  float bg_band = a->q_eb_acc / qn;
  if (a->cal_mode)
  {
    float vn = (float)(a->v_count ? a->v_count : 1U);
    float e_ms = a->v_e_acc / vn, eb_ms = a->v_eb_acc / vn;
    a->cal_snr_db = ratio_db(e_ms - background, background);
    a->cal_snr_band_db = ratio_db(eb_ms - bg_band, bg_band);
    a->val_resid_db = ratio_db(a->v_r_acc, a->v_e_acc);
    a->val_resid_band_db = ratio_db(a->v_rb_acc, a->v_eb_acc);
    a->cal_residual_db = a->val_resid_db;
    a->cal_ok = (a->cal_snr_db >= a->min_cal_snr_db)
                && (a->cal_snr_band_db >= a->min_band_snr_db)
                && (a->val_resid_band_db <= a->max_band_resid_db);
  }
  else
  {
    /* Baseline calibration: identification residual over its second half. */
    float with_noise = a->cal_err_acc / (float)(a->count ? a->count : 1U);
    a->cal_residual_db = (a->acc > 0.0f && a->cal_err_acc > 0.0f)
                           ? 10.0f * log10f(a->acc / a->cal_err_acc) : 0.0f;
    a->cal_snr_db = ratio_db(with_noise - background, background);
    a->cal_snr_band_db = 0.0f;
    a->val_resid_db = a->val_resid_band_db = 0.0f;
    a->cal_ok = (a->cal_snr_db >= a->min_cal_snr_db);
  }
  for (uint32_t k = 0; k < ANC_S_TAPS; k++)
  {
    if (!(a->s_hat[k] == a->s_hat[k]))
    {
      a->cal_ok = 0;   /* NaN in the model */
      break;
    }
  }
  uint32_t peak = 0;
  for (uint32_t k = 1; k < ANC_S_TAPS; k++)
  {
    if (fabsf(a->s_hat[k]) > fabsf(a->s_hat[peak])) peak = k;
  }
  a->path_delay = peak;
  a->s_energy = dot(a->s_hat, a->s_hat, ANC_S_TAPS);
  /* Energy of the weighted path H * s_hat (its impulse response, 2 S long): the gain
   * from reference power to filtered-x power for a white reference. */
  if (a->wt_on)
  {
    Anc_BqState s = { 0.0f, 0.0f };
    float en = 0.0f;
    for (uint32_t k = 0; k < 2U * ANC_S_TAPS; k++)
    {
      float v = bq_run(&a->wt, &s, (k < ANC_S_TAPS) ? a->s_hat[k] : 0.0f);
      en += v * v;
    }
    a->s_w_energy = en;
  }
  else
  {
    a->s_w_energy = a->s_energy;
  }
  /* Step floor: the reference background through the weighted path, +6 dB (per tap). */
  float ref_bg = a->quiet_ref_acc / qn;
  a->xf_floor = ANC_XF_FLOOR_GAIN * ref_bg * a->s_w_energy;
  if (a->xf_floor < ANC_XF_POWER_MIN) a->xf_floor = ANC_XF_POWER_MIN;
  /* Gate background: the detector's power during the silence (never 0). */
  if (a->gate_bg < 1e-14f) a->gate_bg = 1e-14f;
  a->gate_present = 1;
  a->gate_quiet = 0;
  a->out_gain = 0.0f;
  memset(a->w, 0, sizeof(a->w));
  a->report_phase = ANC_CALIBRATE;
  a->report = 1;
}

ANC_RAMFUNC static float snore_step(Anc *a, float ref, float err)
{
  if (a->st_reset)
  {
    memset(&a->st, 0, sizeof(a->st));
    a->st_reset = 0;
  }
  float x = dc_block_p(ref, &a->ref_x1, &a->ref_y1, a->dc_pole);
  float e = dc_block_p(err, &a->err_x1, &a->err_y1, a->dc_pole);
  if (a->lp_on)
  {
    /* Optional reference low-pass (Anc_SetLowpass, command "lp"): feeds both W and the
     * filtered reference, so the two always see the same reference. */
    float y = a->lp_b0 * x + a->lp_z1;
    a->lp_z1 = a->lp_b1 * x - a->lp_a1 * y + a->lp_z2;
    a->lp_z2 = a->lp_b2 * x - a->lp_a2 * y;
    x = y;
  }
  /* Reference history; x_energy = sum over the S window (onset normalization). */
  float x_drop = a->xh[a->xhi + ANC_S_TAPS - 1U];
  float *xw = push(a->xh, &a->xhi, ANC_XH, x);
  a->x_energy += x * x - x_drop * x_drop;
  if ((a->t & 1023U) == 512U || a->x_energy < 0.0f)
  {
    a->x_energy = dot(xw, xw, ANC_S_TAPS);
  }
  /* Weighted reference H(x), contiguous over the S window. The filtered reference is
   * xf = S_hat * H(x), the same as H(S_hat * x) (both linear, time-invariant), but it can
   * now be computed only on the samples that need it. Kept up to date in every phase. */
  float hx = a->wt_on ? bq_run(&a->wt, &a->wt_xf, x) : x;
  float *hxw = push(a->x_hist, &a->xi, ANC_S_TAPS, hx);
  /* Gate detector: smoothed reference power in the DC .. SN_GATE_HZ band. */
  float xg = bq_run(&a->gate_lp, &a->gate_s, x);
  float pg = xg * xg;
  a->gate_pw += ((pg > a->gate_pw) ? a->gate_att : a->gate_rel) * (pg - a->gate_pw);

  if (a->phase == ANC_CALIBRATE)
  {
    /* Error in the 50-500 Hz band (calibration background and validation only). */
    float eb = bq_run(&a->band_lp, &a->be_lp, bq_run(&a->band_hp, &a->be_hp, e));
    if (a->t < a->quiet_len)
    {
      if (a->t >= a->quiet_len / 4U)
      {
        a->quiet_acc += e * e;
        a->quiet_ref_acc += x * x;
        a->q_eb_acc += eb * eb;
        /* The smoothed detector itself (it rides near the peaks of the power, so its
         * average is well above the plain mean square). */
        a->gate_bg += a->gate_pw;
        a->quiet_count++;
      }
      if (a->t + 1U == a->quiet_len && a->quiet_count)
      {
        a->gate_bg /= (float)a->quiet_count;
      }
      a->t++;
      return 0.0f;
    }
    uint32_t tc = a->t - a->quiet_len;
    float u = snore_probe(a);
    float u_drop = a->u_hist[a->ui + ANC_S_TAPS - 1U];
    float *uw = push(a->u_hist, &a->ui, ANC_S_TAPS, u);
    a->u_energy += u * u - u_drop * u_drop;
    if ((tc & 1023U) == 0U || a->u_energy < 0.0f)
    {
      a->u_energy = dot(uw, uw, ANC_S_TAPS);
    }
    float resid = e - dot(a->s_hat, uw, ANC_S_TAPS);
    if (tc < a->cal_len)
    {
      /* Identification (NLMS). cal_mode 1 normalizes by the probe's actual energy in the
       * window; the baseline by white noise's theoretical power. */
      float mu = (tc < a->quiet_len) ? ANC_MU_S_FAST : a->mu_s;   /* fast first 0.5 s */
      float pw = a->cal_mode
                   ? a->u_energy + 1e-3f * (float)ANC_S_TAPS * a->probe_amp * a->probe_amp + ANC_EPS
                   : (float)ANC_S_TAPS * a->probe_amp * a->probe_amp / 3.0f + ANC_EPS;
      axpy(a->s_hat, 1.0f, mu * resid / pw, uw, ANC_S_TAPS);
      if (a->cal_mode == 0U && tc >= a->cal_len / 2U)
      {
        a->acc += resid * resid;
        a->cal_err_acc += e * e;
        a->count++;
      }
    }
    else if (tc - a->cal_len >= SN_VAL_SETTLE)
    {
      /* Validation: frozen s_hat against a fresh stretch of probe. */
      float rb = bq_run(&a->band_lp, &a->br_lp, bq_run(&a->band_hp, &a->br_hp, resid));
      a->v_e_acc += e * e;
      a->v_r_acc += resid * resid;
      a->v_eb_acc += eb * eb;
      a->v_rb_acc += rb * rb;
      a->v_count++;
    }
    else
    {
      (void)bq_run(&a->band_lp, &a->br_lp, bq_run(&a->band_hp, &a->br_hp, resid));
    }
    if (++a->t == a->quiet_len + a->cal_len + a->val_len)
    {
      snore_finish_cal(a);
      next_phase(a, a->continuous ? ANC_ON : ANC_OFF);
    }
    return u;
  }

  /* ---- Running (ON, or OFF in alternating mode). ---- */
  const uint32_t K = a->w_taps, D = a->w_stride;
  const uint32_t ph = a->ph;   /* tap phase of this sample (index mod D) */
  a->ph = (ph + 1U == D) ? 0U : ph + 1U;
  float ef = a->wt_on ? bq_run(&a->wt, &a->wt_e, e) : e;
  float xf = 0.0f;
  float *fw = NULL;            /* filtered-reference window for this sample's update */
  float pxf;
  if (a->sparse)
  {
    /* Only phase upd_cls is ever used by an update: compute xf there only (one sample
     * in D), into the compact history. */
    if (ph == a->upd_cls)
    {
      xf = dot(a->s_hat, hxw, ANC_S_TAPS);
      float drop = a->xs[a->xsi + K - 1U];
      fw = push(a->xs, &a->xsi, K, xf);
      a->xs_energy += xf * xf - drop * drop;
      if (--a->xs_recalc == 0U || a->xs_energy < 0.0f)
      {
        a->xs_recalc = SN_FE_RECALC;
        a->xs_energy = dot(fw, fw, K);
      }
      a->st.xf2 += xf * xf;
    }
    pxf = a->xs_energy;
  }
  else
  {
    /* Every sample: the full filtered-x history and one energy per tap phase. The sample
     * leaving phase ph's window is the one K * D samples old. */
    xf = dot(a->s_hat, hxw, ANC_S_TAPS);
    float f_drop = a->fh[a->fhi + K * D - 1U];
    fw = push(a->fh, &a->fhi, ANC_XH, xf);
    a->fe[ph] += xf * xf - f_drop * f_drop;
    if (--a->fe_recalc == 0U || a->fe[ph] < 0.0f)
    {
      a->fe_recalc = SN_FE_RECALC;
      float s = 0.0f;
      for (uint32_t k = 0; k < K; k++)
      {
        s += fw[k * D] * fw[k * D];
      }
      a->fe[ph] = s;
    }
    a->st.xf2 += xf * xf;
    pxf = a->fe[ph];
  }
  a->xf_energy = pxf;

  /* Gate: noise present above the calibration background (hysteresis). */
  if (a->gate)
  {
    if (a->gate_present)
    {
      if (a->gate_pw < a->gate_bg * a->gate_off_ratio)
      {
        a->gate_present = 0;
      }
    }
    else if (a->gate_pw > a->gate_bg * a->gate_on_ratio)
    {
      a->gate_present = 1;
    }
    a->gate_quiet = a->gate_present ? 0U : a->gate_quiet + (a->gate_quiet < a->gate_fade_len ? 1U : 0U);
  }
  uint8_t faded = a->gate && !a->gate_present && a->gate_quiet >= a->gate_fade_len;
  uint8_t run = (a->phase == ANC_ON && a->cal_ok);
  float target = (run && a->enabled && !faded) ? 1.0f : 0.0f;
  if (a->out_gain < target)
  {
    a->out_gain += a->ramp_step;
    if (a->out_gain > target) a->out_gain = target;
  }
  else if (a->out_gain > target)
  {
    a->out_gain -= a->ramp_step;
    if (a->out_gain < target) a->out_gain = target;
  }

  float out = 0.0f;
  uint8_t adapted = 0;
  if (run && (a->out_gain > 0.0f || target > 0.0f))
  {
    float y = sdot_any(a->w, xw, K, D);
    float mag = fabsf(y);
    float scale = 1.0f;
    uint8_t clipped = (mag > a->max_out);
    if (!(mag < 1e3f))
    {
      /* NaN / infinity / absurd: start W over. */
      memset(a->w, 0, sizeof(a->w));
      a->resets++;
      y = 0.0f;
      clipped = 0;
    }
    else if (clipped)
    {
      scale = a->max_out / mag;
      y *= scale;
    }
    if (clipped)
    {
      a->clip_count++;
      a->clip_score += 4U;
      a->st.clip_n++;
    }
    else if (a->clip_score > 0U)
    {
      a->clip_score--;
    }
    if (a->clip_score >= ANC_CLIP_RESET)
    {
      memset(a->w, 0, sizeof(a->w));
      a->clip_score = 0;
      a->resets++;
      y = 0.0f;
      scale = 1.0f;
      clipped = 0;
    }
    out = y * a->out_gain;

    /* Adapt only at full output (the ramp changes what the error mic hears) and while
     * noise is present; otherwise W and its leakage are frozen. */
    uint8_t allowed = a->enabled && a->out_gain >= 1.0f && (!a->gate || a->gate_present);
    if (allowed)
    {
      a->st.adapt_n++;
    }
    uint8_t due = 0;
    if (allowed && fw != NULL)
    {
      due = a->sparse ? (++a->upd_count >= a->upd_interval / D)
                      : (++a->upd_count >= a->upd_interval);
    }
    if (due)
    {
      a->upd_count = 0;
      float p = pxf;
      float p_ref = (float)K * (a->x_energy / (float)ANC_S_TAPS) * a->s_w_energy * ANC_REF_NORM_WEIGHT;
      if (p < p_ref) p = p_ref;
      if (p < (float)K * a->xf_floor) p = (float)K * a->xf_floor;
      float keep = (1.0f - a->leak_eff) * scale, g = -(a->mu_w * ef / p);
      if (a->sparse)
      {
        axpy(a->w, keep, g, fw, K);        /* compact history: contiguous */
      }
      else
      {
        saxpy(a->w, keep, g, fw, K, D);
      }
      adapted = 1;
    }
    if (clipped && !adapted)
    {
      /* Output constraint without an update: W still scaled to the limit. */
      axpy(a->w, scale, 0.0f, a->w, K);
    }
  }

  a->st.n++;
  a->st.ref2 += x * x;
  a->st.err2 += e * e;
  a->st.errw2 += ef * ef;
  a->st.out2 += out * out;
  if (fabsf(out) > a->st.out_peak) a->st.out_peak = fabsf(out);

  /* Period measurement, as the baseline (level_on_db / level_off_db). */
  uint32_t measure_from = a->period_len - a->measure_len;
  if (a->t >= measure_from && a->t >= a->settle)
  {
    a->acc += e * e;
    a->count++;
  }
  if (++a->t == a->period_len)
  {
    if (a->phase == ANC_OFF)
    {
      a->level_off_db = level_db(a);
      a->report_phase = ANC_OFF;
      a->report = 1;
      next_phase(a, ANC_ON);
    }
    else
    {
      a->level_on_db = level_db(a);
      if (!a->continuous)
      {
        a->reduction_db = a->level_off_db - a->level_on_db;
      }
      a->cycles++;
      a->report_phase = ANC_ON;
      a->report = 1;
      next_phase(a, a->continuous ? ANC_ON : ANC_OFF);
    }
  }
  return out;
}
