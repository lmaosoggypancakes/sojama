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
// #define ANC_MU_W        0.005f   /* W settles in roughly 0.1-0.5 s */
#define ANC_MU_W        0.0001f   /* W settles in roughly 0.1-0.5 s */
#define ANC_LEAK        2e-5f    /* W decays with a ~1 s time constant if nothing drives it */
#define ANC_DC_POLE     0.995f   /* DC blocker corner ~40 Hz at 48 kHz */
#define ANC_MAX_OUT     0.9f     /* anti-noise limit */
#define ANC_EPS         1e-9f
#ifndef ANC_MU_F
#define ANC_MU_F        0.01f    /* feedback model learning step (second half of calibration) */
#endif
#define ANC_F_LEAD      24U      /* feedback model starts this many samples before the
                                    secondary path peak (the reference mic has no air delay) */

/* On the STM32, run the per-sample code from SRAM (copied there with .data at start-up)
 * to avoid flash wait states. */
#if defined(__arm__)
#define ANC_RAMFUNC __attribute__((section(".data_anc_ramfunc"), noinline))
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
  a->continuous = 1;
  a->settle = (uint32_t)(0.5f * fs);
  a->quiet_len = (uint32_t)(0.5f * fs);
  a->cal_len = (uint32_t)(3.0f * fs);
  a->period_len = (uint32_t)(3.0f * fs);
  a->measure_len = (uint32_t)(1.0f * fs);
  a->rng = 22222U;
  a->neutralize = 1;
  a->f_offset = 1;
  a->phase = ANC_CALIBRATE;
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

static float dc_block(float x, float *x1, float *y1)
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

static float anc_step(Anc *a, float ref, float err);

ANC_RAMFUNC float Anc_Process(Anc *a, float ref, float err)
{
  float out = anc_step(a, ref, err);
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

  if (a->phase == ANC_CALIBRATE && a->t >= a->quiet_len + a->cal_len / 2U)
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
  float *xw = push(a->x_hist, &a->xi, ANC_S_TAPS, x);

  if (a->phase == ANC_CALIBRATE && a->t < a->quiet_len)
  {
    /* Silent start: measure the error mic's own background (after the DC blocker settles). */
    if (a->t >= a->quiet_len / 4U)
    {
      a->quiet_acc += e * e;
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
      a->cal_ok = (a->cal_snr_db >= a->min_cal_snr_db);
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
  float *fw = push(a->xf_hist, &a->fi, ANC_W_TAPS, xf);
  a->xf_power += 0.001f * (xf * xf - a->xf_power);

  if (a->phase == ANC_ON && a->cal_ok)
  {
    out = dot(a->w, xw, ANC_W_TAPS);
    // out = 0.0f;
    if (out > ANC_MAX_OUT)
    {
      out = ANC_MAX_OUT;
    }
    else if (out < -ANC_MAX_OUT)
    {
      out = -ANC_MAX_OUT;
    }

    /* FxLMS, normalized by the filtered reference power. */
    float g = a->mu_w * e / ((float)ANC_W_TAPS * a->xf_power + ANC_EPS);
    /* Leaky FxLMS: w = (1 - leak) * w - g * xf. */
    axpy(a->w, 1.0f - a->leak, -g, fw, ANC_W_TAPS);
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
