/**
 * @file hd_allan.c
 * @brief Allan variance multi-timescale stability discriminant.
 *
 * Implementation uses a single circular ring buffer of 1-Hz M(t) samples.
 * AVAR at lag τ is computed by sliding over the ring and averaging squared
 * consecutive-difference of τ-second block means.  We compute two lags
 * (short and long) per update.
 *
 * The Allan discriminant D = AVAR(short) / (AVAR(long) + ε) tells us:
 *   - Stationary noise: D ≈ 1  (both lags produce similar AVAR)
 *   - Human motion:     D > 1.5 (short-lag variance elevated relative to long)
 *
 * Computational cost: 2 × (MAXLAG / lag) multiplications per update.
 * At MAXLAG=64, short=1, long=16: 64 + 4 = 68 multiplications per second.
 * Negligible at any clock speed.
 */
#include "hd_allan.h"
#include <math.h>
#include <string.h>
#include <stdbool.h>

/* ---- State ------------------------------------------------------------- */
static float s_ring[HD_ALLAN_MAXLAG];
static int   s_idx  = 0;
static int   s_fill = 0;

/* ---- AVAR at a given lag ----------------------------------------------- */
/**
 * Compute AVAR(τ) from the current ring buffer content.
 * Uses the overlapping Allan variance estimator for better efficiency
 * with limited data:
 *   AVAR(τ) = 1/(2τ²(N-2τ)) × Σ_{k=0}^{N-2τ-1} (y_{k+2τ} - 2y_{k+τ} + y_k)²
 * where y_k = cumulative sum at index k, approximated here by block means.
 */
static float avar_at_lag(int tau)
{
    int n = s_fill;
    if (n < tau * 2 + 1) return 0.0f;

    /* Compute block means of length tau using the ring.
     * ring is stored newest-first from s_idx-1 going back. */
    int n_blocks = n / tau;
    if (n_blocks < 2) return 0.0f;

    /* Extract block means in chronological order (oldest first) */
    /* Max blocks we handle = MAXLAG / 1 = 64 */
    float bm[HD_ALLAN_MAXLAG];
    int n_bm = 0;
    int oldest_start = (s_idx - s_fill + HD_ALLAN_MAXLAG) % HD_ALLAN_MAXLAG;

    for (int b = 0; b < n_blocks && n_bm < HD_ALLAN_MAXLAG; b++) {
        float sum = 0.0f;
        for (int i = 0; i < tau; i++) {
            int ri = (oldest_start + b * tau + i) % HD_ALLAN_MAXLAG;
            sum += s_ring[ri];
        }
        bm[n_bm++] = sum / (float)tau;
    }

    /* AVAR = (1/(2*(n_bm-1))) × Σ (bm[k+1] - bm[k])² */
    if (n_bm < 2) return 0.0f;
    float acc = 0.0f;
    for (int k = 0; k < n_bm - 1; k++) {
        float d = bm[k + 1] - bm[k];
        acc += d * d;
    }
    return acc / (2.0f * (float)(n_bm - 1));
}

/* ---- Public API -------------------------------------------------------- */

void hd_allan_init(void)  { hd_allan_reset(); }

void hd_allan_reset(void)
{
    memset(s_ring, 0, sizeof(s_ring));
    s_idx  = 0;
    s_fill = 0;
}

int hd_allan_ready(void) { return s_fill >= HD_ALLAN_MIN_FILL; }

void hd_allan_update(float mz_mean_1s,
                     float *out_short,
                     float *out_long,
                     float *out_D)
{
    /* Push into ring */
    s_ring[s_idx] = mz_mean_1s;
    s_idx = (s_idx + 1) % HD_ALLAN_MAXLAG;
    if (s_fill < HD_ALLAN_MAXLAG) s_fill++;

    if (s_fill < HD_ALLAN_MIN_FILL) {
        /* Not enough data yet — return neutral values */
        if (out_short) *out_short = 0.0f;
        if (out_long)  *out_long  = 0.0f;
        if (out_D)     *out_D     = 1.0f;
        return;
    }

    float avar_s = avar_at_lag(HD_ALLAN_LAG_SHORT);
    float avar_l = avar_at_lag(HD_ALLAN_LAG_LONG);
    float D      = avar_s / (avar_l + 1e-6f);

    if (out_short) *out_short = avar_s;
    if (out_long)  *out_long  = avar_l;
    if (out_D)     *out_D     = D;
}
