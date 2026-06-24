/**
 * @file hd_doppler.c
 * @brief 16-point real DFT for breathing and micro-motion band energy.
 *
 * We compute only the bins we need (2–8 out of 9 unique bins).
 * Full 16-point DFT would be 16×16=256 mults; we do 7×16=112 — fine at 1 Hz.
 *
 * DFT formula for bin k:
 *   X[k] = Σ_{n=0}^{N-1}  x[n] × cos(2π k n / N)  + j × ...
 *   Power[k] = X_re[k]² + X_im[k]²  (we use both parts for accuracy)
 */
#include "hd_doppler.h"
#include <math.h>
#include <string.h>
#include <stdbool.h>
/* Portable pi constant — M_PI is POSIX only, not guaranteed in strict C99 */
#define HD_PI 3.14159265358979323846f

/* ---- State -------------------------------------------------------------- */
static float s_ring[HD_DOP_WIN];   /* circular buffer of mz_mean values     */
static int   s_idx  = 0;
static int   s_fill = 0;

/* ---- Pre-computed DFT twiddle factors ----------------------------------- */
/* cos_tbl[k][n] = cosf(2π k n / HD_DOP_WIN), k=2..8, n=0..15
 * sin_tbl[k][n] = sinf(2π k n / HD_DOP_WIN)
 * Stored only for k = HD_DOP_BREATH_LO..HD_DOP_MICRO_HI
 * Index offset: [k - HD_DOP_BREATH_LO][n]
 */
#define K_COUNT  (HD_DOP_MICRO_HI - HD_DOP_BREATH_LO + 1)   /* 7 */

static float s_cos_tbl[K_COUNT][HD_DOP_WIN];
static float s_sin_tbl[K_COUNT][HD_DOP_WIN];
static bool  s_tbl_ready = false;

static void build_tables(void)
{
    if (s_tbl_ready) return;
    float two_pi_over_N = 2.0f * HD_PI / (float)HD_DOP_WIN;
    for (int ki = 0; ki < K_COUNT; ki++) {
        int k = ki + HD_DOP_BREATH_LO;
        for (int n = 0; n < HD_DOP_WIN; n++) {
            float arg           = two_pi_over_N * (float)k * (float)n;
            s_cos_tbl[ki][n]    = cosf(arg);
            s_sin_tbl[ki][n]    = sinf(arg);
        }
    }
    s_tbl_ready = true;
}

/* ---- Public API --------------------------------------------------------- */

void hd_doppler_init(void)
{
    build_tables();
    hd_doppler_reset();
}

void hd_doppler_reset(void)
{
    memset(s_ring, 0, sizeof(s_ring));
    s_idx  = 0;
    s_fill = 0;
}

int hd_doppler_fill(void) { return s_fill; }

void hd_doppler_update(float mz_mean_1s, float *out_breath, float *out_micro)
{
    /* Push into ring buffer */
    s_ring[s_idx] = mz_mean_1s;
    s_idx = (s_idx + 1) % HD_DOP_WIN;
    if (s_fill < HD_DOP_WIN) s_fill++;

    float breath_power = 0.0f;
    float micro_power  = 0.0f;

    if (s_fill < 2) {
        if (out_breath) *out_breath = 0.0f;
        if (out_micro)  *out_micro  = 0.0f;
        return;
    }

    /* Compute DFT for each required bin */
    float inv_N = 1.0f / (float)HD_DOP_WIN;
    int   fill  = s_fill;

    for (int ki = 0; ki < K_COUNT; ki++) {
        float Xre = 0.0f, Xim = 0.0f;
        /* Iterate over the last fill samples in time order */
        int read_start = (s_idx - fill + HD_DOP_WIN) % HD_DOP_WIN;
        for (int n = 0; n < fill; n++) {
            float sample = s_ring[(read_start + n) % HD_DOP_WIN];
            Xre += sample * s_cos_tbl[ki][n % HD_DOP_WIN];
            Xim += sample * s_sin_tbl[ki][n % HD_DOP_WIN];
        }
        float power = (Xre * Xre + Xim * Xim) * inv_N;

        int k = ki + HD_DOP_BREATH_LO;
        if (k >= HD_DOP_BREATH_LO && k <= HD_DOP_BREATH_HI) {
            breath_power += power;
        }
        if (k >= HD_DOP_MICRO_LO  && k <= HD_DOP_MICRO_HI)  {
            micro_power  += power;
        }
    }

    if (out_breath) *out_breath = breath_power;
    if (out_micro)  *out_micro  = micro_power;
}
