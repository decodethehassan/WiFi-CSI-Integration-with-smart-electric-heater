/**
 * @file hd_config.h
 * @brief Shared dimension constants for the hd_detect component.
 *
 * HT20 / HT40 auto-detection
 * ---------------------------
 * The component detects the CSI frame width on every callback and adjusts
 * the active bin range automatically.  No user configuration is needed.
 *
 *   HT20 (20 MHz, most common):  56 usable subcarriers, info->len = 128
 *   HT40 (40 MHz, some routers): 116 usable subcarriers, info->len = 256
 *
 * All static arrays are sized to the HT40 maximum (HD_N_SC_MAX / HD_N_BINS_MAX).
 * At runtime only the active subcarriers are processed, so HT20 operation
 * uses identical code paths with no wasted cycles on the unused entries.
 *
 * Everything downstream of subcarrier selection (PCA, SPRT, CSI ratio,
 * Doppler) always receives exactly HD_SC_N_SELECT = 32 values regardless
 * of the frame width.  Those modules are completely unaffected by HT40.
 */
#pragma once

/* ---- HT20 active range -------------------------------------------------- */
#define HD_BIN_START        8        /* first interleaved byte (skip guard)   */
#define HD_BIN_END_HT20     120      /* one-past-last byte, HT20              */
#define HD_N_BINS_HT20      (HD_BIN_END_HT20 - HD_BIN_START)   /* 112        */
#define HD_N_SC_HT20        (HD_N_BINS_HT20 / 2)               /* 56         */

/* ---- HT40 active range -------------------------------------------------- */
#define HD_BIN_END_HT40     240      /* one-past-last byte, HT40              */
#define HD_N_BINS_HT40      (HD_BIN_END_HT40 - HD_BIN_START)   /* 232        */
#define HD_N_SC_HT40        (HD_N_BINS_HT40 / 2)               /* 116        */

/* ---- Detection threshold (frames shorter than this are HT20) ------------ */
/* info->len >= HD_LEN_HT40_MIN  →  treat as HT40 frame                      */
#define HD_LEN_HT40_MIN     200

/* ---- Raw buffer size max (must accommodate HT40 frame) ------------------ */
#define HD_N_BINS_RAW_MAX   256      /* max info->len seen in practice        */

/* ---- Array sizing — always use MAX so HT20 and HT40 share same arrays --- */
#define HD_N_BINS_MAX       HD_N_BINS_HT40   /* 232 — static array size      */
#define HD_N_SC_MAX         HD_N_SC_HT40     /* 116 — static array size      */

/* ---- Legacy aliases (used internally; resolve to HT20 defaults) --------- */
/* Modules that still reference these will work correctly for HT20.          */
/* The actual active count is passed as a runtime parameter.                 */
#define HD_N_BINS           HD_N_BINS_HT20
#define HD_N_SC             HD_N_SC_HT20
#define HD_BIN_END          HD_BIN_END_HT20
#define HD_N_BINS_RAW       128

/* ---- Subcarrier selection (fixed output size — HT20 and HT40 identical) - */
#define HD_SC_N_SELECT      32       /* top-N SCs fed to PCA + downstream    */

/* ---- PCA ---------------------------------------------------------------- */
#define HD_PCA_DIM          HD_SC_N_SELECT   /* 32 — unchanged               */
#define HD_PCA_RANK         2

/* ---- Doppler DFT -------------------------------------------------------- */
#define HD_DOP_WIN          16

/* ---- Feature vector ----------------------------------------------------- */
#define HD_FEAT_LR          9
#define HD_FEAT_TOTAL       13

/* ---- NVS namespace ------------------------------------------------------ */
#define HD_NVS_NS           "hd_det"
