/* Host simulation test for main/anc.c (not part of the firmware build).
 * Build and run from the project root:
 *   gcc -Wall -Wextra -O2 -Imain test/host/anc_test.c main/anc.c -lm -o build/anc_test && build/anc_test
 *
 * Simulated room (delays in samples at 48 kHz):
 *   reference mic = gr * noise(n - dr) + gfb * anti(n - dfb)          (feedback from anti speaker)
 *   error mic     = gp * noise(n - dp) + gs * (anti(n - ds) - 0.4 * anti(n - ds - 6)) + hiss
 * The secondary path delay ds includes the DMA and codec latency (~100 samples on the board).
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "anc.h"

#define FS   48000.0f
#define HIST 4096
#define CAL_S 3.5f   /* 0.5 s quiet + 3 s white noise */
static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

typedef enum { TONE, TWO_TONES, WHITE, LOW_TONE, SNORE } Noise;

typedef struct
{
  const char *name;
  Noise noise;
  float gr, gp, gs, gfb;
  int dr, dp, ds, dfb;
  float hum;        /* electrical interference on the error mic only (60 Hz + harmonics) */
  uint8_t weak_lf;  /* 1 = secondary path weak at low frequencies like the board's small
                     * speaker (-25 dB at 200 Hz vs its high-frequency gain) */
} Room;

static float at(const float *buf, int n, int d)
{
  return buf[((n - d) % HIST + HIST) % HIST];
}

static uint32_t seed = 1;
static float rnd(void)
{
  seed = seed * 1103515245u + 12345u;
  return (float)(seed >> 8) / 8388608.0f - 1.0f;   /* -1..1 */
}

static float noise_sample(Noise type, int n)
{
  float t = (float)n / FS;
  switch (type)
  {
    case TONE:      return 0.25f * sinf(2.0f * (float)M_PI * 500.0f * t);
    case SNORE:
    {
      /* Snore-like: 95 Hz fundamental wobbling +/-3 %, 6 harmonics, a slow breath
       * envelope, plus breathy noise. Quasi-periodic, so predictable only over the
       * pitch period, not by a reference that hears it early. */
      float ph = 2.0f * (float)M_PI * 95.0f
                 * (t - 0.03f / (2.0f * (float)M_PI * 0.3f) * cosf(2.0f * (float)M_PI * 0.3f * t));
      float v = 0.0f;
      for (int k = 1; k <= 6; k++) v += sinf((float)k * ph + 0.7f * (float)k) / (float)k;
      float env = 0.6f + 0.4f * sinf(2.0f * (float)M_PI * 0.25f * t);
      return 0.02f * env * v + 0.002f * rnd();
    }
    case LOW_TONE:  return 0.05f * sinf(2.0f * (float)M_PI * 200.0f * t);
    case TWO_TONES: return 0.15f * sinf(2.0f * (float)M_PI * 300.0f * t)
                         + 0.15f * sinf(2.0f * (float)M_PI * 700.0f * t + 1.0f);
    default:        return 0.1f * rnd();
  }
}

static Anc anc;   /* large: keep off the stack */
static float max_anti;

static uint8_t neutralize = 1;
/* The simulated noise is loud (-12 dBFS tones), so most cases need more anti-noise than
 * the firmware's hearing-safety limit allows; they run with a high limit. */
static float test_max_out = 0.9f;
static float quiet_s = 0.0f;   /* noise source silent this long after calibration */
static float max_anti_quiet;   /* largest anti-noise during that silence */
static float test_lp_hz = 0.0f;   /* reference low-pass (Anc_SetLowpass), 0 = off */
static uint8_t test_enabled = 1;
static uint32_t test_dil = ANC_W_STRIDE_MAX;   /* Anc_SetMaxStride */  /* 0 = ANC paused after calibration (OFF level) */
#define TEST_MU_W 0.005f   /* the algorithm's tuned step size; the firmware's may differ */
static int poison_at = -1;     /* sample at which a NaN is put into the reference low-pass state */
static uint8_t out_bad;        /* an output that was NaN, infinite or beyond +/-1 */

static void run(const Room *r, float seconds, uint8_t continuous)
{
  static float noise_h[HIST], anti_h[HIST];
  float ref = 0.0f, err = 0.0f;

  for (int i = 0; i < HIST; i++) noise_h[i] = anti_h[i] = 0.0f;
  seed = 1;
  Anc_Init(&anc, FS, 0.1f);
  anc.continuous = continuous;
  anc.neutralize = neutralize;
  anc.mu_w = TEST_MU_W;
  anc.max_out = test_max_out;
  Anc_SetMaxStride(&anc, test_dil);
  Anc_SetLowpass(&anc, FS, test_lp_hz);
  max_anti = 0.0f;
  max_anti_quiet = 0.0f;
  int quiet_end = -1;
  for (int n = 0; n < (int)(seconds * FS); n++)
  {
    uint8_t was_cal = (anc.phase == ANC_CALIBRATE);
    if (!was_cal) anc.enabled = test_enabled;
    if (n == poison_at) anc.lp_z1 = NAN;
    float anti = Anc_Process(&anc, ref, err);
    if (!(fabsf(anti) <= 1.0f)) out_bad = 1;
    /* From the first sample after calibration (the last calibration sample is probe noise). */
    if (!was_cal && fabsf(anti) > max_anti) max_anti = fabsf(anti);
    /* The noise source is silent during calibration, as the firmware does. */
    if (anc.phase != ANC_CALIBRATE && quiet_end < 0) quiet_end = n + (int)(quiet_s * FS);
    uint8_t quiet = (anc.phase == ANC_CALIBRATE) || n < quiet_end;
    if (!was_cal && quiet && fabsf(anti) > max_anti_quiet) max_anti_quiet = fabsf(anti);
    float noise = quiet ? 0.0f : noise_sample(r->noise, n);
    noise_h[n % HIST] = noise;
    anti_h[n % HIST] = anti;
    float hiss = 1e-4f * rnd();   /* about -80 dBFS */
    ref = r->gr * at(noise_h, n, r->dr) + r->gfb * at(anti_h, n, r->dfb) + hiss;
    float t = (float)n / FS;
    float hum = r->hum * (sinf(2.0f * (float)M_PI * 60.0f * t) + 0.5f * sinf(2.0f * (float)M_PI * 180.0f * t));
    float path = r->weak_lf ? at(anti_h, n, r->ds) - 0.95f * at(anti_h, n, r->ds + 1)
                            : at(anti_h, n, r->ds) - 0.4f * at(anti_h, n, r->ds + 6);
    err = r->gp * at(noise_h, n, r->dp) + r->gs * path + hiss + hum;
  }
}

static float check(const Room *r, float min_reduction_db)
{
  run(r, CAL_S + 6.0f * 5.0f, 0);   /* calibration + 5 OFF/ON cycles */
  printf("%-34s cal SNR %5.1f dB, off %6.1f dBFS, on %6.1f dBFS, reduction %5.1f dB\n",
         r->name, anc.cal_snr_db, anc.level_off_db, anc.level_on_db, anc.reduction_db);
  CHECK(anc.cycles == 5);
  CHECK(anc.cal_ok);
  if (r->hum == 0.0f)
  {
    /* Without interference the model predicts the error mic almost perfectly. With hum
     * the residual includes the hum, which no model can predict, so it is not checked. */
    CHECK(anc.cal_residual_db < -20.0f);
  }
  if (min_reduction_db > 0.0f)
  {
    CHECK(anc.reduction_db > min_reduction_db);
  }
  return anc.reduction_db;
}

int main(void)
{
  /*                 name                                noise      gr    gp    gs    gfb    dr   dp   ds   dfb */
  Room tone      = { "500 Hz tone, 2.3 ms path",          TONE,      0.5f, 0.4f, 0.3f, 0.0f,  10,  60, 110, 0, 0.0f, 0 };
  Room tones     = { "300 + 700 Hz, 2.3 ms path",         TWO_TONES, 0.5f, 0.4f, 0.3f, 0.0f,  10,  60, 110, 0, 0.0f, 0 };
  Room feedback  = { "500 Hz tone, anti leaks into ref",  TONE,      0.5f, 0.4f, 0.3f, 0.1f,  10,  60, 110, 40, 0.0f, 0 };
  Room causal    = { "white noise, ref 2.7 ms early",     WHITE,     0.5f, 0.4f, 0.3f, 0.0f,   5, 135, 110, 0, 0.0f, 0 };
  Room noncausal = { "white noise, ref NOT early enough", WHITE,     0.5f, 0.4f, 0.3f, 0.0f,  10,  60, 110, 0, 0.0f, 0 };
  /* Error mic dominated by electrical hum that no anti-noise can cancel. */
  Room hum       = { "500 Hz tone + loud hum on mic 2",   TONE,      0.5f, 0.05f, 0.3f, 0.0f, 10,  60, 110, 0, 0.25f, 0 };

  check(&tone, 20.0f);
  check(&tones, 20.0f);
  check(&feedback, 15.0f);
  check(&causal, 10.0f);
  float nc = check(&noncausal, 0.0f);
  CHECK(nc < 3.0f);   /* documents the physical limit: no real reduction, and no blow-up */
  CHECK(nc > -3.0f);

  /* Continuous mode: ANC never switches off; compare with the OFF level measured above. */
  check(&tone, 20.0f);
  float off = anc.level_off_db;
  run(&tone, CAL_S + 15.0f, 1);
  printf("%-34s continuous: on %6.1f dBFS vs off %6.1f dBFS\n", tone.name, anc.level_on_db, off);
  CHECK(anc.phase == ANC_ON && anc.cycles == 5);
  CHECK(anc.level_on_db < off - 20.0f);

  /* Error mic swamped by hum it cannot cancel: ANC must never make things worse. Either
   * the calibration is judged untrustworthy and ANC stays silent, or it runs safely. */
  run(&hum, CAL_S + 6.0f * 5.0f, 0);
  printf("%-34s cal SNR %5.1f dB (%s), off %6.1f, on %6.1f, reduction %5.1f dB, max anti %.2f\n",
         hum.name, anc.cal_snr_db, anc.cal_ok ? "trusted" : "ANC kept off",
         anc.level_off_db, anc.level_on_db, anc.reduction_db, max_anti);
  CHECK(anc.reduction_db > -1.0f);
  CHECK(max_anti < 0.5f);
  /* Moderate hum: calibration SNR ~1.5 dB, below the 15 dB minimum. The loop must stay
   * silent (a model that marginal howled on the board) and change nothing. */
  Room some_hum = hum;
  some_hum.name = "500 Hz tone + moderate hum";
  some_hum.gp = 0.4f;
  some_hum.hum = 0.02f;
  run(&some_hum, CAL_S + 6.0f * 5.0f, 0);
  printf("%-34s cal SNR %5.1f dB (%s), reduction %5.1f dB, max anti %.3f\n", some_hum.name,
         anc.cal_snr_db, anc.cal_ok ? "trusted" : "kept off", anc.reduction_db, max_anti);
  CHECK(!anc.cal_ok && anc.cal_fail == ANC_CAL_SNR_LOW);
  CHECK(max_anti == 0.0f);
  CHECK(fabsf(anc.reduction_db) < 1.0f);
  /* Light hum: the speaker is heard clearly enough to calibrate and cancel the tone. */
  some_hum.name = "500 Hz tone + light hum";
  some_hum.hum = 0.002f;
  check(&some_hum, 10.0f);

  /* Speaker far from the error mic: the path (126 samples) runs past the end of the
   * model's useful range. Kept off, whatever the SNR, rather than howl. */
  Room far = tone;
  far.name = "500 Hz tone, path past the model";
  far.ds = 126;
  run(&far, CAL_S + 6.0f, 0);
  printf("%-34s cal SNR %5.1f dB, delay %u samples, %s\n", far.name, anc.cal_snr_db,
         (unsigned)anc.path_delay, anc.cal_ok ? "trusted" : "kept off");
  CHECK(!anc.cal_ok && anc.cal_fail == ANC_CAL_DELAY_LONG);
  CHECK(max_anti == 0.0f);

  /* Anti-noise leaking strongly into the reference mic through the electronics (supply /
   * ground), with the same DMA delay as the secondary path but no air delay. */
  Room leaky = { "500 Hz tone, strong electrical leak", TONE, 0.5f, 0.4f, 0.3f, 0.6f, 10, 60, 110, 100, 0.0f, 0 };
  neutralize = 0;
  run(&leaky, CAL_S + 6.0f * 5.0f, 0);
  float red_without = anc.reduction_db;
  printf("%-34s without neutralization: reduction %5.1f dB\n", leaky.name, red_without);
  neutralize = 1;
  run(&leaky, CAL_S + 6.0f * 5.0f, 0);
  printf("%-34s with neutralization:    reduction %5.1f dB, leak removed %5.1f dB (window %u..%u)\n",
         leaky.name, anc.reduction_db, anc.leak_reduction_db, anc.f_offset, anc.f_offset + ANC_F_TAPS - 1U);
  CHECK(anc.leak_reduction_db > 30.0f);
  CHECK(anc.reduction_db > 20.0f);
  /* A pure tone is cancelled even without neutralization (the leak only changes the
   * gain and phase W has to find), so with it the result must be at least as good. */
  CHECK(anc.reduction_db > red_without - 3.0f);

  /* Broadband noise with a strong electrical leak: the leak colours the reference, which
   * W cannot absorb, so here neutralization makes the difference. */
  Room leaky_wb = { "white noise (causal), strong leak", WHITE, 0.5f, 0.4f, 0.3f, 0.6f, 5, 135, 110, 100, 0.0f, 0 };
  neutralize = 0;
  run(&leaky_wb, CAL_S + 6.0f * 5.0f, 0);
  float wb_without = anc.reduction_db;
  neutralize = 1;
  run(&leaky_wb, CAL_S + 6.0f * 5.0f, 0);
  printf("%-34s reduction without %5.1f dB, with %5.1f dB (leak removed %4.1f dB)\n",
         leaky_wb.name, wb_without, anc.reduction_db, anc.leak_reduction_db);
  CHECK(anc.reduction_db > 8.0f);
  CHECK(anc.reduction_db > wb_without + 3.0f);

  /* Quiet room for 5 s after calibration (only -80 dBFS hiss), then the tone starts.
   * The filter must not wander off on the hiss and then blast the tone out amplified. */
  quiet_s = 5.0f;
  run(&tone, CAL_S + 5.0f + 10.0f, 1);
  quiet_s = 0.0f;
  printf("%-34s quiet 5 s first: max anti while quiet %.4f, max %.2f, on %6.1f dBFS, resets %u\n",
         tone.name, max_anti_quiet, max_anti, anc.level_on_db, (unsigned)anc.resets);
  CHECK(max_anti_quiet < 0.01f);
  CHECK(max_anti < 0.6f);          /* no burst at the limit when the tone starts */
  CHECK(anc.level_on_db < off - 20.0f);
  CHECK(anc.resets == 0);

  /* Hearing safety: the firmware's limit (-12 dBFS) is below the ~0.33 this tone needs.
   * The anti-noise must never exceed the limit, must not pump through resets, and should
   * still cancel part of the tone. */
  test_max_out = 0.25f;
  run(&tone, CAL_S + 15.0f, 1);
  test_max_out = 0.9f;
  printf("%-34s limit 0.25: max anti %.3f, resets %u, on %6.1f dBFS vs off %6.1f\n",
         tone.name, max_anti, (unsigned)anc.resets, anc.level_on_db, off);
  CHECK(max_anti <= 0.25f + 1e-6f);
  CHECK(anc.resets == 0);
  CHECK(anc.level_on_db < off - 3.0f);

  /* Small speaker (weak below ~500 Hz) with the ANC limited to 400 Hz, as on the board:
   * the step normalization must use the path's gain in that band, not its all-band
   * average, or every step is ~30x too small and a 200 Hz tone takes many seconds to
   * cancel. Level 2-3 s after calibration vs the same with ANC paused. */
  Room lowpath = { "200 Hz tone, weak LF path, lp 400", LOW_TONE, 0.5f, 0.4f, 1.0f, 0.0f, 10, 60, 110, 0, 0.0f, 1 };
  test_lp_hz = 400.0f;
  test_enabled = 0;
  run(&lowpath, CAL_S + 3.0f, 1);
  float lp_off = anc.level_on_db;
  test_enabled = 1;
  run(&lowpath, CAL_S + 3.0f, 1);
  printf("%-34s cal SNR %5.1f dB, 2-3 s after start: off %6.1f, on %6.1f dBFS, reduction %5.1f dB\n",
         lowpath.name, anc.cal_snr_db, lp_off, anc.level_on_db, lp_off - anc.level_on_db);
  CHECK(anc.cal_ok);
  CHECK(lp_off - anc.level_on_db > 20.0f);

  /* Dilated W (lp 400 -> 128 taps 8 apart, 21 ms) vs the original 64 adjacent taps on
   * a snore-like sound, small speaker, reference NOT early enough for causal ANC: only
   * the quasi-periodic part can be cancelled, by prediction over the pitch period. */
  Room snore = { "snore-like, weak LF path, ref late", SNORE, 0.5f, 0.4f, 1.0f, 0.0f, 10, 60, 110, 0, 0.0f, 1 };
  test_enabled = 0;
  run(&snore, CAL_S + 12.0f, 1);
  float sn_off = anc.level_on_db;
  test_enabled = 1;
  test_dil = 1;
  run(&snore, CAL_S + 12.0f, 1);
  float sn_dense = sn_off - anc.level_on_db;
  printf("%-34s 64 adjacent taps:  w_n %u stride %u, reduction %5.1f dB\n", snore.name,
         (unsigned)anc.w_n, (unsigned)anc.w_stride, sn_dense);
  CHECK(anc.w_stride == 1U && anc.w_n == ANC_W_TAPS_DENSE);
  test_dil = ANC_W_STRIDE_MAX;
  run(&snore, CAL_S + 12.0f, 1);
  float sn_dil = sn_off - anc.level_on_db;
  printf("%-34s 128 taps x 8:      w_n %u stride %u, reduction %5.1f dB, resets %u\n", snore.name,
         (unsigned)anc.w_n, (unsigned)anc.w_stride, sn_dil, (unsigned)anc.resets);
  CHECK(anc.w_stride == 8U && anc.w_n == ANC_W_TAPS);
  CHECK(anc.resets == 0);
  CHECK(sn_dil > sn_dense + 3.0f);

  /* A NaN in the loop (here: the reference low-pass state, which on its own would keep it
   * forever) must not silence the loop for good: Anc_Process clears the loop's state,
   * counts a fault, and W adapts again. lp 400, dilated W, continuous, as on the board. */
  out_bad = 0;
  poison_at = (int)((CAL_S + 3.0f) * FS);
  run(&tone, CAL_S + 15.0f, 1);
  poison_at = -1;
  printf("%-34s NaN injected 3 s after cal: faults %u, any bad output %s, on %6.1f dBFS vs off %6.1f\n",
         tone.name, (unsigned)anc.faults, out_bad ? "YES" : "no", anc.level_on_db, off);
  CHECK(anc.faults == 1U);
  CHECK(!out_bad);
  CHECK(anc.level_on_db < off - 20.0f);
  test_lp_hz = 0.0f;

  printf("anc tests: %s (%d failures)\n", fails ? "FAILED" : "passed", fails);
  return fails != 0;
}
