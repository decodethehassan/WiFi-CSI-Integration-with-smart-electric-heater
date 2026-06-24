/**
 * @file hd_preprocess.h
 * @brief Per-subcarrier Hampel outlier suppression + slow-EMA baseline detrend.
 *
 * HT20/HT40: pass the actual active bin count (n_bins) and SC count (n_sc)
 * from hd_detect.c.  Static arrays are sized to HD_N_BINS_MAX / HD_N_SC_MAX
 * so the same buffers serve both modes with no reallocation.
 */
#pragma once
#include "hd_config.h"
#include <stdint.h>

#define HD_PP_ALPHA_BASE    0.001f
#define HD_PP_ALPHA_MAD     0.002f
#define HD_PP_HAMPEL_K      3.5f
#define HD_PP_MAD_SCALE     1.4826f

/* Exported for NVS persistence — sized to MAX so HT40 state fits */
extern float hd_pp_amp_base[HD_N_BINS_MAX];
extern float hd_pp_mad_ema[HD_N_BINS_MAX];

void  hd_pp_init(void);
void  hd_pp_reset(void);

/**
 * @param raw_bins      Gain-compensated int16 array, length HD_N_BINS_RAW_MAX.
 * @param out_detrended Detrended interleaved values, length n_bins.
 * @param out_amp_sc    Per-SC amplitude sqrt(re²+im²), length n_sc. May be NULL.
 * @param n_bins        Active interleaved bin count (HD_N_BINS_HT20 or HT40).
 * @param n_sc          Active subcarrier count (HD_N_SC_HT20 or HT40).
 * @return              Subcarrier spread (std-dev across detrended bins).
 */
float hd_pp_process(const int16_t *raw_bins,
                    float         *out_detrended,
                    float         *out_amp_sc,
                    int            n_bins,
                    int            n_sc);
