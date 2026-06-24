/**
 * @file hd_bg_pca.h
 * @brief Streaming rank-2 PCA background model using Oja's algorithm.
 *
 * Rank-2 vs rank-1 (v2)
 * ----------------------
 * Two principal vectors W[0] and W[1] track the two dominant static
 * multipath components.  Residual energy E_res = ‖x_c − W Wᵀ x_c‖² / DIM
 * is smaller in empty rooms (two components explain most of the variance)
 * and larger when motion disrupts the static structure.
 *
 * Memory: (rank+1) × HD_PCA_DIM floats ≈ (3 × 32 × 4) = 384 bytes.
 *
 * Exported state: hd_pca_W, hd_pca_mu, hd_pca_frame_count
 * (accessed by hd_calibration.c for NVS persistence)
 */
#pragma once
#include "hd_config.h"
#include <stdbool.h>

/* ---- Tuning ------------------------------------------------------------ */
#define HD_PCA_ETA0      0.01f     /* initial Oja learning rate              */
#define HD_PCA_ETA_MIN   0.001f    /* learning rate floor                    */
#define HD_PCA_ETA_DECAY 0.001f    /* decay: η = η₀/(1 + n × DECAY)         */
#define HD_PCA_MU_ALPHA  0.005f    /* centering EMA (~200 frames)            */

/* ---- Exported state (persisted via hd_calibration.c) ------------------- */
extern float hd_pca_W[HD_PCA_RANK][HD_PCA_DIM];
extern float hd_pca_mu[HD_PCA_DIM];
extern int   hd_pca_frame_count;

/* ---- API --------------------------------------------------------------- */

void  hd_bg_pca_init(void);
void  hd_bg_pca_reset(void);

/**
 * @brief Update the rank-2 background model and return residual energy.
 *
 * @param x            Selected subcarrier amplitude vector, length HD_PCA_DIM
 *                     (output of hd_sc_apply_mask).
 * @param is_occupied  When true, E_res is computed but the Oja learning step
 *                     is skipped — W[0], W[1] are frozen.  This prevents the
 *                     background model from absorbing sustained human presence
 *                     into its principal components, which would gradually
 *                     reduce E_res and cause missed detections after hours of
 *                     continuous occupancy.  The slow centering mean μ is still
 *                     updated regardless, since it tracks the DC offset which
 *                     drifts with temperature and gain independently of motion.
 * @return             E_res = ‖x_c − W Wᵀ x_c‖² / HD_PCA_DIM
 */
float hd_bg_pca_update(const float *x, bool is_occupied);

int   hd_bg_pca_frame_count(void);
