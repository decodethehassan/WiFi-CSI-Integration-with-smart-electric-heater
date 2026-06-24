/**
 * @file hd_allan.h
 * @brief Allan variance — multi-timescale signal stability discriminant.
 *
 * What it does
 * ------------
 * Allan variance measures how stable a signal is at different timescales
 * simultaneously.  It computes the average squared difference between
 * consecutive non-overlapping averages at lag τ:
 *
 *   AVAR(τ) = (1 / (2(N-2τ))) × Σ [ x̄(t+τ) - x̄(t) ]²
 *
 * Why this catches noise that SPRT misses
 * ----------------------------------------
 * Environmental noise (HVAC, relay clicks, passing traffic) is STATIONARY —
 * its statistical properties are the same at every timescale.  Its AVAR
 * values are roughly flat or gently declining across lags.
 *
 * Human presence is NON-STATIONARY — volatile at short timescales (because
 * humans move in bursts) but persistent at long ones (because humans stay
 * in rooms for minutes to hours).  Its AVAR is elevated at short lags and
 * remains elevated at longer lags in a distinctive shape.
 *
 * The ratio AVAR(1s) / AVAR(16s) is high for noise (both lags similar) and
 * distinctively shaped for humans (short-lag elevated relative to long).
 * This ratio is computed as the Allan discriminant feature Allan_D.
 *
 * Allan_D ≈ 0.8–1.2 → stationary noise (environmental)
 * Allan_D > 1.5     → non-stationary (human motion pattern)
 * Allan_D > 3.0     → strong non-stationary (clear human activity)
 *
 * Memory:  HD_ALLAN_MAXLAG × 2 floats ≈ 256 bytes.
 * CPU:     O(N_LAGS × MAXLAG) per second ≈ < 0.1 ms.
 */
#pragma once

/* ---- Configuration ------------------------------------------------------ */

/** Maximum lag in seconds. Ring buffer sized to this. */
#define HD_ALLAN_MAXLAG     64

/** Lags at which AVAR is computed (seconds). */
#define HD_ALLAN_LAG_SHORT   1
#define HD_ALLAN_LAG_MED     4
#define HD_ALLAN_LAG_LONG   16

/** Minimum samples before Allan discriminant is meaningful. */
#define HD_ALLAN_MIN_FILL   (HD_ALLAN_LAG_LONG * 2)   /* 32 */

/* ---- API --------------------------------------------------------------- */

void  hd_allan_init(void);
void  hd_allan_reset(void);

/**
 * @brief Push one 1-second M(t) mean into the Allan ring and update AVAR.
 *        Call once per second at the window boundary.
 *
 * @param mz_mean_1s   1-second mean of M(t) (the hybrid motion score).
 * @param out_short    AVAR at lag HD_ALLAN_LAG_SHORT. May be NULL.
 * @param out_long     AVAR at lag HD_ALLAN_LAG_LONG.  May be NULL.
 * @param out_D        Allan discriminant = AVAR_short / (AVAR_long + eps).
 *                     > 1.5 suggests non-stationary (human-like) signal.
 *                     May be NULL.
 */
void  hd_allan_update(float  mz_mean_1s,
                      float *out_short,
                      float *out_long,
                      float *out_D);

/** Returns true once enough samples have been collected for a valid result. */
int   hd_allan_ready(void);
