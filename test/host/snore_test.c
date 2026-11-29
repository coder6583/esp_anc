/* Host simulation of the snore algorithm (algo 1) in main/anc.c, compared with the
 * baseline (algo 0) and with each snore feature on its own. Not part of the firmware.
 * Build and run from the project root:
 *   gcc -Wall -Wextra -O2 -Imain test/host/snore_test.c main/anc.c -lm -o build/snore_test && build/snore_test
 *
 * Simulated room (delays in samples at 48 kHz, roughly the measured board):
 *   reference = noise(n - dr) + hiss
 *   error     = gp * noise(n - dp) + gs * SPK(anti)(n - ds) + hiss
 * SPK is a small speaker: 2nd-order high-pass at SPK_HZ (weak bass) and a resonance.
 * ds = 60 matches the ~60-sample path delay the board calibrates to.
 * The score is the error mic's noise power in 50-500 Hz with ANC on vs. the same run
 * with ANC paused (same noise, same seed), in dB: positive = quieter.
 *
 * These are simulations: they show the algorithm works as designed and is stable; they
 * do not predict the dB on the real hardware.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "anc.h"

#define FS     48000.0f
#define HIST   4096
#define SPK_HZ 120.0f
static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

typedef enum { SNORE, SNORE_INTERMITTENT, BAND_NOISE, TONE } Noise;

static uint32_t seed;
static float rnd(void)
{
  seed = seed * 1103515245u + 12345u;
  return (float)(seed >> 8) / 8388608.0f - 1.0f;
}

typedef struct { float b0, b1, b2, a1, a2, z1, z2; } Bq;
static void bq_set(Bq *q, float hz, int hp, float Q)
{
  float w0 = 2.0f * (float)M_PI * hz / FS, c = cosf(w0), al = sinf(w0) / (2.0f * Q), a0 = 1.0f + al;
  q->b0 = (hp ? 0.5f * (1.0f + c) : 0.5f * (1.0f - c)) / a0;
  q->b1 = (hp ? -(1.0f + c) : (1.0f - c)) / a0;
  q->b2 = q->b0;
  q->a1 = -2.0f * c / a0;
  q->a2 = (1.0f - al) / a0;
  q->z1 = q->z2 = 0.0f;
}
static void bq_bp(Bq *q, float hz, float Q)   /* constant 0 dB peak band-pass */
{
  float w0 = 2.0f * (float)M_PI * hz / FS, c = cosf(w0), al = sinf(w0) / (2.0f * Q), a0 = 1.0f + al;
  q->b0 = al / a0; q->b1 = 0.0f; q->b2 = -al / a0;
  q->a1 = -2.0f * c / a0; q->a2 = (1.0f - al) / a0;
  q->z1 = q->z2 = 0.0f;
}
static float bq(Bq *q, float x)
{
  float y = q->b0 * x + q->z1;
  q->z1 = q->b1 * x - q->a1 * y + q->z2;
  q->z2 = q->b2 * x - q->a2 * y;
  return y;
}

/* Snoring: a pulse train (f0 drifting 90-130 Hz, jittered) through two vocal-tract
 * resonances, 50-500 Hz band. Intermittent: 1.5 s snore, 2.5 s silence (breathing). */
static Bq f1, f2, nb_hp, nb_lp;
static float phase_acc;
static void noise_reset(void)
{
  bq_bp(&f1, 160.0f, 2.0f);
  bq_bp(&f2, 330.0f, 3.0f);
  bq_set(&nb_hp, 50.0f, 1, 0.7071f);
  bq_set(&nb_lp, 500.0f, 0, 0.7071f);
  phase_acc = 0.0f;
}
static float noise_sample(Noise type, int n)
{
  float t = (float)n / FS;
  if (type == TONE) return 0.1f * sinf(2.0f * (float)M_PI * 150.0f * t);
  if (type == BAND_NOISE) return 0.6f * bq(&nb_lp, bq(&nb_hp, rnd()));
  float f0 = 110.0f + 20.0f * sinf(2.0f * (float)M_PI * 0.3f * t);
  phase_acc += f0 / FS;
  float pulse = 0.0f;
  if (phase_acc >= 1.0f) { phase_acc -= 1.0f; pulse = 1.0f + 0.3f * rnd(); }
  float v = bq(&f1, pulse) + 0.6f * bq(&f2, pulse) + 0.02f * rnd();
  float env = 1.0f;
  if (type == SNORE_INTERMITTENT)
  {
    float c = fmodf(t, 4.0f);
    env = (c < 1.5f) ? sinf((float)M_PI * c / 1.5f) : 0.0f;
  }
  return 0.25f * env * bq(&nb_lp, bq(&nb_hp, v));
}

typedef struct
{
  const char *name;
  Noise noise;
  int dr, dp, ds;
  float gp, gs;
} Room;

static Anc anc;
static float at(const float *b, int n, int d) { return b[((n - d) % HIST + HIST) % HIST]; }

typedef struct { float band_db; float max_out; unsigned resets; float clip_pct; int cal_ok; } Result;

/* Calibrate (noise silent), then run `seconds`; measure the error mic's 50-500 Hz power
 * over the last `meas` seconds. enabled = 0 pauses ANC for the whole run (reference). */
static Result run(const Room *r, const Anc_Config *cfg, float seconds, float meas, int enabled)
{
  static float noise_h[HIST], anti_h[HIST], spk_h[HIST];
  memset(noise_h, 0, sizeof(noise_h));
  memset(anti_h, 0, sizeof(anti_h));
  memset(spk_h, 0, sizeof(spk_h));
  Bq spk_hp, spk_res, m_hp, m_lp;
  bq_set(&spk_hp, SPK_HZ, 1, 0.9f);
  bq_bp(&spk_res, 2500.0f, 1.0f);
  bq_set(&m_hp, 50.0f, 1, 0.7071f);
  bq_set(&m_lp, 500.0f, 0, 0.7071f);
  noise_reset();
  seed = 7;
  Anc_Init(&anc, FS, 0.1f);
  anc.continuous = 1;
  Anc_Configure(&anc, FS, cfg);
  Result res = { 0 };
  float ref = 0.0f, err = 0.0f, acc = 0.0f;
  long cnt = 0, clips0 = -1;
  int start = -1;
  for (int n = 0; n < (int)(60.0f * FS); n++)
  {
    float anti = Anc_Process(&anc, ref, err, 0.0f);
    int cal = (anc.phase == ANC_CALIBRATE);
    if (!cal && start < 0)
    {
      start = n;
      anc.enabled = (uint8_t)enabled;
      clips0 = (long)anc.clip_count;
    }
    if (!cal && fabsf(anti) > res.max_out) res.max_out = fabsf(anti);
    float noise = cal ? 0.0f : noise_sample(r->noise, n - (start < 0 ? 0 : start));
    noise_h[n % HIST] = noise;
    anti_h[n % HIST] = anti;
    float s = bq(&spk_hp, anti);
    spk_h[n % HIST] = s + 0.3f * bq(&spk_res, s);
    ref = at(noise_h, n, r->dr) + 3e-5f * rnd();
    err = r->gp * at(noise_h, n, r->dp) + r->gs * at(spk_h, n, r->ds) + 3e-5f * rnd();
    float eb = bq(&m_lp, bq(&m_hp, err));
    if (start >= 0)
    {
      float t = (float)(n - start) / FS;
      if (t >= seconds - meas) { acc += eb * eb; cnt++; }
      if (t >= seconds) break;
    }
  }
  res.band_db = 10.0f * log10f(acc / (float)(cnt ? cnt : 1) + 1e-20f);
  res.resets = anc.resets;
  res.clip_pct = 100.0f * (float)((long)anc.clip_count - clips0) / (seconds * FS);
  res.cal_ok = anc.cal_ok;
  return res;
}

static float attenuation(const char *label, const Room *r, const Anc_Config *cfg, float seconds,
                         float meas, Result *on_out)
{
  Result off = run(r, cfg, seconds, meas, 0);
  Result on = run(r, cfg, seconds, meas, 1);
  float att = off.band_db - on.band_db;
  printf("  %-30s cal %s band SNR %5.1f resid %6.1f dB | 50-500 Hz attenuation %6.1f dB | "
         "max out %.3f clip %.2f%% resets %u\n",
         label, on.cal_ok ? "ok  " : "FAIL", anc.cal_snr_band_db, anc.val_resid_band_db, att,
         on.max_out, on.clip_pct, on.resets);
  if (on_out) *on_out = on;
  return att;
}

int main(void)
{
  Room snore_c  = { "snoring, ref 1.9 ms early (causal)",   SNORE, 5, 95, 60, 0.5f, 0.3f };
  Room snore_nc = { "snoring, ref 0.4 ms early (NOT causal)", SNORE, 5, 25, 60, 0.5f, 0.3f };
  Room band_c   = { "50-500 Hz noise, causal",              BAND_NOISE, 5, 95, 60, 0.5f, 0.3f };
  Room band_nc  = { "50-500 Hz noise, NOT causal",          BAND_NOISE, 5, 25, 60, 0.5f, 0.3f };
  Room inter    = { "intermittent snoring, causal",         SNORE_INTERMITTENT, 5, 95, 60, 0.5f, 0.3f };

  Anc_Config base, full;
  Anc_DefaultConfig(&base, 0);
  base.algo = 1;            /* algo 1 with every feature off = the baseline algorithm */
  Anc_DefaultConfig(&full, 1);
  full.min_band_snr_db = 0.0f;   /* the simulated speaker is weak below 120 Hz */

  const Room *rooms[] = { &snore_c, &snore_nc, &band_c, &band_nc };
  for (unsigned i = 0; i < sizeof(rooms) / sizeof(rooms[0]); i++)
  {
    const Room *r = rooms[i];
    printf("%s\n", r->name);
    Anc_Config c0;
    Anc_DefaultConfig(&c0, 0);
    float a_orig = attenuation("original (algo 0)", r, &c0, 20.0f, 5.0f, NULL);
    float a_base = attenuation("algo 1, all features off", r, &base, 20.0f, 5.0f, NULL);
    CHECK(fabsf(a_orig - a_base) < 1.0f);   /* algo 1 reduces to the baseline */
    Anc_Config c;
    c = base; c.dc_pole = 0.9995f;                          attenuation("+ DC blocker 3.8 Hz only", r, &c, 20.0f, 5.0f, NULL);
    c = base; c.err_weight_hz = 500.0f;                     attenuation("+ error weighting only", r, &c, 20.0f, 5.0f, NULL);
    c = base; c.w_taps = 128; c.w_stride = 8;               attenuation("+ dilated W 128x8 only", r, &c, 20.0f, 5.0f, NULL);
    c = base; c.leak = 2e-6f;                               attenuation("+ leak 2e-6 only", r, &c, 20.0f, 5.0f, NULL);
    c = base; c.cal_mode = 1; c.min_band_snr_db = 0.0f;     attenuation("+ new calibration only", r, &c, 20.0f, 5.0f, NULL);
    c = full; c.gate = 0;                                   attenuation("all, gate off", r, &c, 20.0f, 5.0f, NULL);
    Result on;
    float a_full = attenuation("all (snore preset)", r, &full, 20.0f, 5.0f, &on);
    c = full; c.update_interval = 1; c.mu_w = 0.001f;
    float a_rate = attenuation("all, update every sample", r, &c, 20.0f, 5.0f, NULL);
    CHECK(on.cal_ok);
    CHECK(on.max_out <= 0.25f + 1e-6f);
    CHECK(a_full > -1.0f);   /* never makes it worse */
    CHECK(fabsf(a_full - a_rate) < 0.5f);   /* sparse updates = every-sample updates */
    if (r == &snore_c || r == &band_c)
    {
      CHECK(a_full > a_orig);   /* the point of the change, where causality allows it */
    }
  }

  /* Intermittent snoring with the gate: W kept through the silences, no output during
   * long silences, no runaway. */
  printf("%s\n", inter.name);
  Anc_Config c0;
  Anc_DefaultConfig(&c0, 0);
  attenuation("original (algo 0)", &inter, &c0, 24.0f, 8.0f, NULL);
  Anc_Config ng = full;
  ng.gate = 0;
  attenuation("all, gate off", &inter, &ng, 24.0f, 8.0f, NULL);
  Result on;
  float a = attenuation("all (snore preset)", &inter, &full, 24.0f, 8.0f, &on);
  CHECK(a > 3.0f);
  CHECK(on.resets == 0);

  /* Silence after calibration: the gate must keep W frozen and the output faded. */
  {
    Room quiet = snore_c;
    Anc_Init(&anc, FS, 0.1f);
    anc.continuous = 1;
    Anc_Configure(&anc, FS, &full);
    float mx = 0.0f, last = 0.0f;
    seed = 3;
    for (int n = 0; n < (int)(20.0f * FS); n++)
    {
      uint8_t was_cal = (anc.phase == ANC_CALIBRATE);
      float out = Anc_Process(&anc, 3e-5f * rnd(), 3e-5f * rnd() + 0.3f * last, 0.0f);
      last = was_cal ? out : 0.0f;   /* the error mic hears the probe: calibration passes */
      if (!was_cal && fabsf(out) > mx) mx = fabsf(out);
    }
    (void)quiet;
    printf("silence only: max anti-noise %.2e, W norm %.2e, gate %s, output gain %.2f\n",
           mx, Anc_WNorm(&anc), anc.gate_present ? "present" : "quiet", anc.out_gain);
    CHECK(mx < 1e-3f);
    CHECK(Anc_WNorm(&anc) < 1e-3f);
    CHECK(anc.cal_ok);
    CHECK(anc.out_gain == 0.0f);
  }

  printf("snore tests: %s (%d failures)\n", fails ? "FAILED" : "passed", fails);
  return fails != 0;
}
