/**
 * @file hd_subcarrier.h
 * @brief Fisher-score subcarrier selection — HT20/HT40 auto-adaptive.
 *
 * In HT20 mode: Fisher scoring covers 56 SCs, selects best 32.
 * In HT40 mode: Fisher scoring covers 116 SCs, still selects best 32.
 *
 * The downstream output (hd_sc_apply_mask → 32-element vector) is
 * identical regardless of frame width. PCA, SPRT, and all other modules
 * always receive exactly HD_SC_N_SELECT = 32 values.
 *
 * Static arrays are sized to HD_N_SC_MAX (116). HT20 operation simply
 * leaves the upper entries at zero — no performance cost.
 */
#pragma once
#include "hd_config.h"
#include <stdbool.h>
#include <stdint.h>

#define HD_SC_MIN_FRAMES_PER_CLASS  200
#define HD_SC_RECOMPUTE_PERIOD_S    180
#define HD_SC_EMA_FAST              0.05f
#define HD_SC_EMA_SLOW              0.005f

void  hd_sc_init(void);
void  hd_sc_reset(void);

/**
 * @param amp_sc   Per-SC amplitude array, length n_sc (HT20=56, HT40=116).
 * @param occupied Current stable occupancy label.
 * @param n_sc     Number of active subcarriers in amp_sc.
 */
void  hd_sc_frame_update(const float *amp_sc, bool occupied, int n_sc);

void  hd_sc_recompute_mask(void);

/**
 * @param amp_sc  Input: full per-SC amplitude, length n_sc (active).
 * @param out     Output: selected amplitudes, length HD_SC_N_SELECT (always 32).
 * @param n_sc    Active subcarrier count.
 */
void  hd_sc_apply_mask(const float *amp_sc, float *out, int n_sc);

bool  hd_sc_mask_is_valid(void);
float hd_sc_fisher_score(int k);
void  hd_sc_rssi_update(float rssi);

/**
 * Returns true if a mask NVS write is pending (triggered by
 * hd_sc_recompute_mask() detecting a new mask hash).
 * Check this after calling hd_sc_recompute_mask() and dispatch to a
 * low-priority save task instead of writing NVS from the CSI callback.
 */
bool hd_sc_save_pending(void);

/**
 * Execute any pending NVS mask save.
 * Call ONLY from a task context, never from the CSI callback or an ISR.
 * Clears the pending flag after the write completes.
 */
void hd_sc_flush_save(void);
