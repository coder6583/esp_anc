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
#define ANC_MIN_CAL_SNR_DB 15.0f  /* below this the path model is too noisy to use: on the
                                   * board, loops calibrated at -10..+10 dB (speaker unplugged
                                   * or far from the error mic) added sound and howled; good
                                   * placements give 20-46 dB */
/* Largest usable speaker -> error mic delay (largest s_hat tap). A peak in the last
 * samples of the model means the real path is longer than the model (or the model is
 * noise): its phase is wrong, and the loop howls. Good placements measure 60-90. */
#define ANC_MAX_PATH_DELAY (ANC_S_TAPS - 16U)
/* W step (normalized). 0.005 settles in ~0.1-0.5 s in simulation but leaves little
 * margin for a secondary path model that is slightly off on the real setup; 0.001 is
 * slower (~1-2 s) and more forgiving. */
#define ANC_MU_W        0.001f
#define ANC_LEAK        2e-5f    /* W decays with a ~1 s time constant if nothing drives it */
#define ANC_DC_POLE     0.9995f  /* DC blocker corner ~3.8 Hz at 48 kHz (time constant
                                  * 2000 samples, 42 ms); low enough to leave snoring's
                                  * 50-100 Hz fundamental untouched */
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
/* ESP32-S3: run the per-sample code from internal RAM. From flash it goes through the
 * cache both cores share, and whenever the other core (logging, USB) evicts it, a
 * sample stalls on the reload: about 1 block in 100 overran its 167 us with the
 * dilated W until this was set. */
#include "esp_attr.h"
#define ANC_RAMFUNC IRAM_ATTR
#else
#define ANC_RAMFUNC
#endif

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
  a->fs = fs;
  a->w_stride = 1U;
  a->max_stride = ANC_W_STRIDE_MAX;
  a->w_n = ANC_W_TAPS_DENSE;
  a->clip_scale = 1.0f;
}

/* Tap spacing for the current low-pass: the widest (up to max_stride) whose Nyquist
 * frequency, fs / (2 * stride), is at least twice the cutoff, so the low-pass has
 * already removed what the spaced taps cannot tell apart. No low-pass: adjacent taps. */
static void update_stride(Anc *a)
{
  uint32_t d = 1U;
  if (a->lp_on)
  {
    float lim = a->fs / (4.0f * a->lp_hz);
    d = (lim >= (float)a->max_stride) ? a->max_stride : (lim >= 1.0f ? (uint32_t)lim : 1U);
  }
  if (d < 1U)
  {
    d = 1U;
  }
  if (d == a->w_stride)
  {
    return;
  }
  /* A different spacing is a different filter: start W and its history again. */
  a->w_stride = d;
  a->w_n = (d == 1U) ? ANC_W_TAPS_DENSE : ANC_W_TAPS;
  memset(a->w, 0, sizeof(a->w));
  memset(a->xf_hist, 0, sizeof(a->xf_hist));
  a->fi = 0;
  a->xf_energy = 0.0f;
  a->upd_phase = 0;
  a->clip_scale = 1.0f;
}

void Anc_SetMaxStride(Anc *a, uint32_t n)
{
  a->max_stride = (n < 1U) ? 1U : (n > ANC_W_STRIDE_MAX ? ANC_W_STRIDE_MAX : n);
  update_stride(a);
}

/* Step normalization terms for the current low-pass (after calibration). */
static void set_band(Anc *a, float e_l, float e_ls)
{
  a->s_band = e_ls / e_l;
  a->xf_floor = ANC_XF_FLOOR_GAIN * a->bg_white * e_ls;
  if (a->xf_floor < ANC_XF_POWER_MIN)
  {
    a->xf_floor = ANC_XF_POWER_MIN;
  }
}

/* Power gains of the reference low-pass alone (e_l) and of the low-pass followed by
 * s_hat (e_ls), from their impulse responses; without the low-pass 1 and s_energy.
 * The speaker -> mic path is much weaker at low frequencies than its all-band average
 * (s_energy), so with the low-pass on, s_energy overstates the xf power ~15-25 dB.
 * Done ANC_BAND_CHUNK iterations per sample (band_step) to keep each sample short. */
#define ANC_LP_TAIL    384U   /* samples after s_hat for the low-pass to ring out */
#define ANC_BAND_CHUNK 32U
static void band_start(Anc *a, uint8_t from_cal)
{
  a->band_busy = 1;
  a->band_cal = from_cal;
  a->band_n = 0;
  a->band_z1 = a->band_z2 = a->band_q1 = a->band_q2 = 0.0f;
  a->band_sl = a->band_sls = 0.0f;
}

ANC_RAMFUNC static void band_step(Anc *a)
{
  if (!a->band_busy)
  {
    return;
  }
  float e_l = 1.0f, e_ls = a->s_energy;
  if (a->lp_on)
  {
    uint32_t end = a->band_n + ANC_BAND_CHUNK;
    for (; a->band_n < end && a->band_n < ANC_S_TAPS + ANC_LP_TAIL; a->band_n++)
    {
      uint32_t n = a->band_n;
      float in = (n < ANC_S_TAPS) ? a->s_hat[n] : 0.0f;
      float y = a->lp_b0 * in + a->band_z1;
      a->band_z1 = a->lp_b1 * in - a->lp_a1 * y + a->band_z2;
      a->band_z2 = a->lp_b2 * in - a->lp_a2 * y;
      a->band_sls += y * y;
      float d = (n == 0U) ? 1.0f : 0.0f;
      float h = a->lp_b0 * d + a->band_q1;
      a->band_q1 = a->lp_b1 * d - a->lp_a1 * h + a->band_q2;
      a->band_q2 = a->lp_b2 * d - a->lp_a2 * h;
      a->band_sl += h * h;
    }
    if (a->band_n < ANC_S_TAPS + ANC_LP_TAIL)
    {
      return;   /* more next sample */
    }
    e_l = (a->band_sl > 0.0f) ? a->band_sl : 1.0f;
    e_ls = a->band_sls;
  }
  if (a->band_cal)
  {
    a->bg_white = a->bg_meas / e_l;
  }
  set_band(a, e_l, e_ls);
  a->band_busy = 0;
}

void Anc_SetLowpass(Anc *a, float fs, float hz)
{
  a->fs = fs;
  a->lp_z1 = a->lp_z2 = 0.0f;
  if (!(hz > 0.0f) || hz >= 0.45f * fs)
  {
    a->lp_on = 0;
    a->lp_hz = 0.0f;
  }
  else
  {
    /* 2nd-order Butterworth low-pass (RBJ cookbook, Q = 1/sqrt(2)). */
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
  update_stride(a);
  if (a->phase != ANC_CALIBRATE)
  {
    /* s_hat is known: follow the new band (calibration does this itself). A
     * calibration result still being worked out keeps its flag. */
    band_start(a, (uint8_t)(a->band_busy && a->band_cal));
  }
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

/* sum of w[k] * x[k * d], k < n (a multiple of 4): the dilated W's output. */
ANC_RAMFUNC static float dot_stride(const float *w, const float *x, uint32_t n, uint32_t d)
{
  float s0 = 0.0f, s1 = 0.0f, s2 = 0.0f, s3 = 0.0f;
  const uint32_t d4 = 4U * d;
  for (uint32_t i = 0; i < n; i += 4U, x += d4)
  {
    s0 += w[i] * x[0];
    s1 += w[i + 1U] * x[d];
    s2 += w[i + 2U] * x[2U * d];
    s3 += w[i + 3U] * x[3U * d];
  }
  return (s0 + s1) + (s2 + s3);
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
ANC_RAMFUNC static const float *feedback_window(const Anc *a)
{
  return &a->y_hist[a->yi + a->f_offset - 1U];
}

static float anc_step(Anc *a, float ref, float err);

/* A NaN or infinity anywhere in the loop never goes away by itself: it reaches the
 * output, the output goes into y_hist, the feedback model puts it back into the
 * reference, and the low-pass and DC blocker states keep it forever, so the loop goes
 * silent for good. Clear everything that adapts or remembers (W, histories, filter
 * states, running energies) and carry on; the path models from calibration are kept. */
static void anc_recover(Anc *a)
{
  memset(a->w, 0, sizeof(a->w));
  memset(a->xl_hist, 0, sizeof(a->xl_hist));
  memset(a->xf_hist, 0, sizeof(a->xf_hist));
  memset(a->y_hist, 0, sizeof(a->y_hist));
  memset(a->u_hist, 0, sizeof(a->u_hist));
  a->lp_z1 = a->lp_z2 = 0.0f;
  a->ref_x1 = a->ref_y1 = a->err_x1 = a->err_y1 = a->y_x1 = a->y_y1 = 0.0f;
  a->xf_energy = a->x_energy = 0.0f;
  a->clip_scale = 1.0f;
  a->clip_score = 0;
  a->faults++;
}

ANC_RAMFUNC float Anc_Process(Anc *a, float ref, float err)
{
  float out = anc_step(a, ref, err);
  /* The output is limited to max_out (calibration: probe_amp), so anything outside
   * +/-1 is a fault; the comparison is also false for NaN. */
  if (!(fabsf(out) <= 1.0f))
  {
    anc_recover(a);
    out = 0.0f;
  }
  /* Every output goes into the history, so the feedback model always sees what was played.
   * It goes through the same DC blocker as the reference: the leakage arrives in the
   * reference DC-blocked, and an unfiltered prediction would leave a low-frequency
   * residual that can feed back through W and grow. */
  push(a->y_hist, &a->yi, ANC_S_TAPS, dc_block(out, &a->y_x1, &a->y_y1));
  return out;
}

ANC_RAMFUNC static float anc_step(Anc *a, float ref, float err)
{
  float x = dc_block(ref, &a->ref_x1, &a->ref_y1);
  float e = dc_block(err, &a->err_x1, &a->err_y1);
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
     * alone instead of adding to it where it cannot cancel. The filtered reference
     * (xf) is made from this same x, so W's update stays consistent. */
    float y = a->lp_b0 * x + a->lp_z1;
    a->lp_z1 = a->lp_b1 * x - a->lp_a1 * y + a->lp_z2;
    a->lp_z2 = a->lp_b2 * x - a->lp_a2 * y;
    x = y;
  }
  float *xw = push(a->xl_hist, &a->li, ANC_W_SPAN, x);
  float x_oldest = xw[ANC_S_TAPS];   /* the sample just leaving the s_hat window */
  a->x_energy += x * x - x_oldest * x_oldest;
  /* Recomputed on a different sample from xf_energy, so no sample pays for both. */
  if ((a->t & 1023U) == 512U || a->x_energy < 0.0f)
  {
    a->x_energy = dot(xw, xw, ANC_S_TAPS);   /* clear accumulated rounding */
  }

  if (a->phase == ANC_CALIBRATE && a->t < a->quiet_len)
  {
    /* Silent start: measure the error mic's own background (after the DC blocker settles:
     * half of quiet_len is ~6 time constants). */
    if (a->t >= a->quiet_len / 2U)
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
      uint32_t peak = 0;
      for (uint32_t k = 1; k < ANC_S_TAPS; k++)
      {
        if (fabsf(a->s_hat[k]) > fabsf(a->s_hat[peak]))
        {
          peak = k;
        }
      }
      a->path_delay = peak;
      a->cal_fail = (a->cal_snr_db < a->min_cal_snr_db) ? ANC_CAL_SNR_LOW
                    : (peak > ANC_MAX_PATH_DELAY) ? ANC_CAL_DELAY_LONG : ANC_CAL_GOOD;
      a->cal_ok = (a->cal_fail == ANC_CAL_GOOD);
      /* Step floor: the reference background through s_hat (white-noise estimate),
       * over the band the low-pass passes. */
      float ref_bg = a->quiet_ref_acc / (float)(a->quiet_count ? a->quiet_count : 1U);
      a->s_energy = dot(a->s_hat, a->s_hat, ANC_S_TAPS);
      /* All-band estimate until band_step has the in-band one (a few ms). */
      a->bg_white = ref_bg;
      set_band(a, 1.0f, a->s_energy);
      a->bg_meas = ref_bg;
      band_start(a, 1);
      a->leak_reduction_db = (a->leak_acc > 0.0f && a->leak_resid_acc > 0.0f)
                               ? 10.0f * log10f(a->leak_acc / a->leak_resid_acc) : 0.0f;
      a->report_phase = ANC_CALIBRATE;
      a->report = 1;
      next_phase(a, a->continuous ? ANC_ON : ANC_OFF);
    }
    return out;
  }

  band_step(a);

  /* W is updated every w_stride samples. Its gradient needs the filtered reference
   * at the taps' delays, 0, w_stride, 2 * w_stride ..., which are exactly the update
   * samples: xf is computed only there, one value per update. */
  const uint32_t n_w = a->w_n;
  uint8_t update = (a->upd_phase == 0U);
  if (++a->upd_phase >= a->w_stride)
  {
    a->upd_phase = 0;
  }
  float *fw = &a->xf_hist[a->fi];
  if (update)
  {
    /* Reference filtered through the secondary path model (kept up to date in OFF too,
     * so the history is valid when ON starts). */
    float xf = dot(a->s_hat, xw, ANC_S_TAPS);
    /* Energy of the W window, updated as the oldest value drops out: the slot the new
     * value goes into still holds the one from n_w updates ago. */
    uint32_t slot = (a->fi == 0U) ? n_w - 1U : a->fi - 1U;
    float oldest = a->xf_hist[slot];
    fw = push(a->xf_hist, &a->fi, n_w, xf);
    a->xf_energy += xf * xf - oldest * oldest;
    if ((++a->upd_count & 1023U) == 0U || a->xf_energy < 0.0f)
    {
      a->xf_energy = dot(fw, fw, n_w);   /* clear accumulated rounding */
    }
  }

  if (a->phase == ANC_ON && a->cal_ok && a->enabled)
  {
    out = (a->w_stride == 1U) ? dot(a->w, xw, n_w) : dot_stride(a->w, xw, n_w, a->w_stride);
    float mag = fabsf(out);
    uint8_t clipped = (mag > a->max_out);
    float scale = 1.0f;
    if (clipped)
    {
      scale = a->max_out / mag;
      out *= scale;
      if (scale < a->clip_scale)
      {
        a->clip_scale = scale;   /* W is scaled at the next update */
      }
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
      a->clip_scale = 1.0f;
    }

    if (update)
    {
      /* FxLMS, normalized by the energy of the filtered reference in the window (NLMS;
       * follows sudden sounds at once), with a floor for a quiet room (see above). */
      float p = a->xf_energy;
      /* When a sound starts, the error mic hears it before the filtered reference has
       * built up (s_hat delays it): also normalize by the raw reference energy through
       * s_hat's gain, which rises as soon as the reference mic hears the sound. */
      float p_ref = a->x_energy * a->s_band * ((float)n_w / (float)ANC_S_TAPS)
                    * ANC_REF_NORM_WEIGHT;
      if (p < p_ref)
      {
        p = p_ref;
      }
      if (p < (float)n_w * a->xf_floor)
      {
        p = (float)n_w * a->xf_floor;
      }
      /* mu_w and leak are per sample: one update stands for w_stride samples. */
      float g = a->mu_w * (float)a->w_stride * e / p;
      /* Leaky FxLMS: w = (1 - leak) * w - g * xf, scaled to the limit when over it. */
      float keep = (1.0f - a->leak * (float)a->w_stride) * a->clip_scale;
      axpy(a->w, keep, -g, fw, n_w);
      a->clip_scale = 1.0f;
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
