/**
 * @file hd_phase.h
 * @brief CSI phase sanitization — HT20/HT40 runtime-adaptive.
 *
 * The SC range and linear-fit parameters are computed dynamically from
 * the n_sc argument, so HT40 frames (116 SCs) are handled identically
 * to HT20 frames (56 SCs) without any recompilation.
 */
#pragma once
#include "hd_config.h"
#include <stdint.h>

void  hd_phase_init(void);
void  hd_phase_reset(void);

/**
 * @param raw_buf   info->buf (int8 interleaved real/imag).
 * @param out_phase Sanitized phase vector, length n_sc.  May be NULL.
 * @param n_sc      Active subcarrier count (HD_N_SC_HT20 or HD_N_SC_HT40).
 * @return          Variance of the sanitized phase vector.
 */
float hd_phase_process(const int8_t *raw_buf,
                       float        *out_phase,
                       int           n_sc);
