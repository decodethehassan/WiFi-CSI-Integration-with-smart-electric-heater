/**
 * @file hd_csi_ratio.h
 * @brief CSI amplitude ratio feature — cancels common-mode hardware noise.
 *
 * Why this works
 * --------------
 * AGC changes, temperature drift, and router power fluctuations affect all
 * subcarriers proportionally (common-mode).  Dividing the mean amplitude of
 * one spatial group of subcarriers by another cancels these effects — the
 * ratio stays at 1.0 in a stable environment regardless of absolute level.
 *
 * Human motion breaks the spatial symmetry between subcarrier groups (because
 * different subcarriers sample different Fresnel zones), causing the ratio to
 * deviate.  This deviation is a pure motion signal with very low noise floor.
 *
 * Implementation
 * --------------
 * The selected HD_SC_N_SELECT subcarriers are split into two equal halves:
 *   group A: selected[0  .. HD_SC_N_SELECT/2 - 1]
 *   group B: selected[HD_SC_N_SELECT/2 .. HD_SC_N_SELECT - 1]
 *
 * ratio = mean(A) / (mean(B) + ε)
 *
 * A slow EMA tracks the long-term ratio baseline.  The deviation from that
 * baseline is normalised with an adaptive std-dev to produce ratio_z.
 *
 * Memory: 6 floats ≈ 24 bytes.
 */
#pragma once
#include "hd_config.h"

/* ---- Tuning ------------------------------------------------------------ */
/** EMA alpha for the slow ratio baseline (τ ≈ 200 frames at 30 fps). */
#define HD_RATIO_EMA_ALPHA   0.005f
/** Adaptive baseline beta (same scheme as motion_z normalisation). */
#define HD_RATIO_BASE_BETA   0.01f
/** Small floor to prevent division by zero. */
#define HD_RATIO_EPS         1e-4f

/* ---- API --------------------------------------------------------------- */

void  hd_csi_ratio_init(void);
void  hd_csi_ratio_reset(void);

/**
 * @brief Compute ratio feature from one frame of selected subcarriers.
 *
 * @param selected  Compact selected amplitude vector, length HD_SC_N_SELECT
 *                  (output of hd_sc_apply_mask).
 * @return          Normalised ratio deviation z-score.
 *                  ≈ 0 in stable empty room; rises with asymmetric motion.
 */
float hd_csi_ratio_update(const float *selected);
