/**
 * @file hd_preprocess.c
 * @brief Hampel outlier suppression + slow-EMA baseline detrend.
 *        HT20/HT40: operates on n_bins / n_sc passed at runtime.
 */
#include "hd_preprocess.h"
#include <math.h>
#include <string.h>
#include <stdbool.h>

/* Arrays sized to MAX so HT40 state fits without reallocation */
float hd_pp_amp_base[HD_N_BINS_MAX];
float hd_pp_mad_ema[HD_N_BINS_MAX];

static bool s_pp_warmup_done = false;

void hd_pp_init(void)  { hd_pp_reset(); }

void hd_pp_reset(void)
{
    memset(hd_pp_amp_base, 0, sizeof(hd_pp_amp_base));
    memset(hd_pp_mad_ema,  0, sizeof(hd_pp_mad_ema));
    s_pp_warmup_done = false;
}

float hd_pp_process(const int16_t *raw_bins,
                    float         *out_detrended,
                    float         *out_amp_sc,
                    int            n_bins,
                    int            n_sc)
{
    float sum_det  = 0.0f;
    float sum_det2 = 0.0f;

    /* Clamp to valid range — guard against zero or oversized arguments */
    if (n_bins <= 0) return 0.0f;
    if (n_sc   <= 0) return 0.0f;
    if (n_bins > HD_N_BINS_MAX) n_bins = HD_N_BINS_MAX;
    if (n_sc   > HD_N_SC_MAX)   n_sc   = HD_N_SC_MAX;

    for (int i = 0; i < n_bins; i++) {
        float amp      = fabsf((float)raw_bins[HD_BIN_START + i]);
        float baseline = hd_pp_amp_base[i];
        float mad      = hd_pp_mad_ema[i];

        float amp_clean = amp;
        if (s_pp_warmup_done) {
            float thr = HD_PP_HAMPEL_K * HD_PP_MAD_SCALE * (mad + 1e-3f);
            if (fabsf(amp - baseline) > thr) amp_clean = baseline;
        }

        float det = amp_clean - baseline;
        if (out_detrended) out_detrended[i] = det;

        sum_det  += det;
        sum_det2 += det * det;

        float err = amp_clean - hd_pp_amp_base[i];
        hd_pp_amp_base[i] += HD_PP_ALPHA_BASE * err;
        hd_pp_mad_ema[i]  += HD_PP_ALPHA_MAD * (fabsf(err) - hd_pp_mad_ema[i]);
    }

    s_pp_warmup_done = true;

    /* Per-subcarrier amplitude */
    if (out_amp_sc) {
        for (int k = 0; k < n_sc; k++) {
            int base = HD_BIN_START + k * 2;
            float re = (float)raw_bins[base];
            float im = (float)raw_bins[base + 1];
            out_amp_sc[k] = sqrtf(re * re + im * im);
        }
    }

    /* Subcarrier spread (std-dev across detrended bins) */
    float fn    = (float)n_bins;
    float mean  = sum_det / fn;
    float var   = (sum_det2 / fn) - (mean * mean);
    return sqrtf(var < 0.0f ? 0.0f : var);
}
