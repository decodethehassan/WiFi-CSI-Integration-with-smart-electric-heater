/**
 * @file hd_model.h
 * @brief Unified ML inference: GBT scaffold with Platt scaling.
 *
 * H-6 fix: hd_sigmoid() now calls lr_sigmoid() to avoid duplicating
 * the same function. GBT placeholder arrays remain static since they
 * are only referenced from this header's inline functions.
 */
#pragma once
#include "lr_model.h"
#include "hd_calibration.h"
#include "hd_config.h"
#include <math.h>

/* ---- GBT node structure ------------------------------------------------ */
typedef struct {
    int   feat_idx;    /* -1 = leaf */
    float threshold;
    int   children[2]; /* left=0 (<=), right=1 (>) — index into tree array */
    float leaf_val;    /* only used when feat_idx == -1 */
} hd_tree_node_t;

/* ---- Default: zero trees (pure LR fallback) ---------------------------- */
#define HD_GBT_N_TREES  0     /* set to >0 after export_gbt.py populates arrays */
#define HD_GBT_LR       0.15f /* learning rate used during training */
#define HD_GBT_BIAS     0.0f  /* initial bias term from training */

/* Fix 2.3: placeholder arrays only compiled when GBT is active, to avoid
 * -Wunused-variable warnings from every translation unit that includes
 * this header.  export_gbt.py populates these with real data. */
#if HD_GBT_N_TREES > 0
static const hd_tree_node_t *const HD_GBT_TREES[] = { NULL };  /* empty */
static const int HD_GBT_TREE_SIZES[] = { 0 };
#endif

/* H-6 fix: reuse lr_sigmoid from lr_model.h instead of duplicating */
#define hd_sigmoid lr_sigmoid

/* ---- GBT inference (active only when HD_GBT_N_TREES > 0) -------------- */
static inline float hd_gbt_predict(const float *feat)
{
#if HD_GBT_N_TREES == 0
    (void)feat;
    return -1.0f;   /* sentinel: fall back to LR */
#else
    float score = HD_GBT_BIAS;
    for (int t = 0; t < HD_GBT_N_TREES; t++) {
        const hd_tree_node_t *tree = HD_GBT_TREES[t];
        int node = 0;
        while (tree[node].feat_idx >= 0) {
            int fi = tree[node].feat_idx;
            node   = feat[fi] <= tree[node].threshold
                     ? tree[node].children[0]
                     : tree[node].children[1];
        }
        score += HD_GBT_LR * tree[node].leaf_val;
    }
    return hd_sigmoid(score);
#endif
}

/* ---- Unified predict: GBT if available, else LR ----------------------- */
/**
 * @param feat_x1k  Full expanded feature vector, length HD_FEAT_TOTAL.
 *                  First HD_FEAT_LR entries are the original LR features.
 *                  All values in x1000 integer units (matching lr_model.h).
 * @return          Calibrated occupancy probability in [0, 1].
 */
static inline float hd_model_predict(const float *feat_x1k)
{
    float p_raw;

    float gbt = hd_gbt_predict(feat_x1k);
    if (gbt >= 0.0f) {
        p_raw = gbt;   /* GBT path */
    } else {
        /* LR path: pass first HD_FEAT_LR features */
        p_raw = lr_predict_prob_occupied(feat_x1k);
    }

    /* Platt scaling: p_cal = sigma(sigma_p * logit(p_raw) + b_p) */
    float eps   = 1e-7f;
    float logit = logf((p_raw + eps) / (1.0f - p_raw + eps));
    return hd_sigmoid(g_platt.sigma * logit + g_platt.bias);
}
