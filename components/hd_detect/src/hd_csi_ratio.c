/**
 * @file hd_csi_ratio.c
 * @brief CSI amplitude ratio — common-mode noise cancellation feature.
 */
#include "hd_csi_ratio.h"
#include <math.h>
#include <stdbool.h>
#include <string.h>

/* ---- State ------------------------------------------------------------- */
static float s_ratio_ema       = 1.0f;  /* slow baseline of ratio value      */
static float s_ratio_base_mean = 0.0f;  /* adaptive mean of ratio deviation  */
static float s_ratio_base_var  = 1.0f;  /* adaptive variance                  */
static bool  s_init_done       = false;

/* ---- Public API -------------------------------------------------------- */

void hd_csi_ratio_init(void)  { hd_csi_ratio_reset(); }

void hd_csi_ratio_reset(void)
{
    s_ratio_ema       = 1.0f;
    s_ratio_base_mean = 0.0f;
    s_ratio_base_var  = 1.0f;
    s_init_done       = false;
}

float hd_csi_ratio_update(const float *selected)
{
    /* ---- Compute group means ------------------------------------------ */
    int half = HD_SC_N_SELECT / 2;
    if (half <= 0) return 0.0f;  /* safety: HD_SC_N_SELECT must be even and >= 2 */
    float sum_a = 0.0f, sum_b = 0.0f;
    for (int i = 0; i < half; i++)        sum_a += selected[i];
    for (int i = half; i < HD_SC_N_SELECT; i++) sum_b += selected[i];

    float mean_a = sum_a / (float)half;
    float mean_b = sum_b / (float)half;
    float ratio  = mean_a / (mean_b + HD_RATIO_EPS);

    /* ---- Bootstrap baseline on first frame ----------------------------- */
    if (!s_init_done) {
        s_ratio_ema = ratio;
        s_init_done = true;
        return 0.0f;
    }

    /* ---- Update slow ratio EMA ---------------------------------------- */
    s_ratio_ema += HD_RATIO_EMA_ALPHA * (ratio - s_ratio_ema);

    /* ---- Deviation from baseline -------------------------------------- */
    float dev = ratio - s_ratio_ema;

    /* ---- Adaptive normalisation (same scheme as motion_z) ------------- */
    float err = dev - s_ratio_base_mean;
    s_ratio_base_mean += HD_RATIO_BASE_BETA * err;
    s_ratio_base_var  += HD_RATIO_BASE_BETA * (err * err - s_ratio_base_var);

    float denom = sqrtf(s_ratio_base_var + HD_RATIO_EPS);
    return (dev - s_ratio_base_mean) / denom;
}
