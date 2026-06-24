/**
 * @file hd_phase.c
 * @brief CSI phase sanitization — runtime-adaptive for HT20 and HT40.
 *
 * All constants that were compile-time in the original (SC_FIRST, SC_LAST,
 * INV_N, K_MEAN, s_k_var) are now computed inline from n_sc each call.
 * This adds a trivial one-time loop of n_sc iterations per frame, which
 * at the 1–100 Hz frame rate has zero measurable CPU impact.
 */
#include "hd_phase.h"
#include <math.h>
#include <string.h>

/* Portable pi constant — M_PI is POSIX only, not guaranteed in strict C99 */
#define HD_PI 3.14159265358979323846f

void hd_phase_init(void)  { hd_phase_reset(); }
void hd_phase_reset(void) { /* no persistent state */ }

float hd_phase_process(const int8_t *raw_buf,
                       float        *out_phase,
                       int           n_sc)
{
    if (n_sc <= 0 || n_sc > HD_N_SC_MAX) return 0.0f;

    /* SC index range — skip 4 guard subcarriers at each edge of the bin range */
    int sc_first = HD_BIN_START / 2;          /* HT20: 4,  HT40: 4           */
    int sc_last  = sc_first + n_sc;           /* HT20: 60, HT40: 120         */

    /* Pre-compute linear fit constants for this frame width */
    float k_mean = (float)(sc_first + sc_last - 1) * 0.5f;
    float k_var  = 0.0f;
    for (int k = sc_first; k < sc_last; k++) {
        float dk = (float)k - k_mean;
        k_var += dk * dk;
    }
    float inv_n = 1.0f / (float)n_sc;

    /* ---- 1. Extract raw phase ------------------------------------------ */
    /* Static: removes 464 bytes from Wi-Fi RX task stack. Safe because
     * hd_phase_process() is only called from the CSI callback which is
     * non-reentrant (single Wi-Fi RX task).                              */
    static float ph[HD_N_SC_MAX];
    for (int i = 0; i < n_sc; i++) {
        int k    = sc_first + i;
        float re = (float)raw_buf[k * 2];
        float im = (float)raw_buf[k * 2 + 1];
        ph[i]    = atan2f(im, re);
    }

    /* ---- 2. Consecutive-difference phase unwrap ------------------------- */
    for (int i = 1; i < n_sc; i++) {
        float diff = ph[i] - ph[i - 1];
        if      (diff >  HD_PI) ph[i] -= 2.0f * HD_PI;
        else if (diff < -HD_PI) ph[i] += 2.0f * HD_PI;
    }

    /* ---- 3. Least-squares linear fit ------------------------------------ */
    float sum_phi = 0.0f, sum_kphi = 0.0f;
    for (int i = 0; i < n_sc; i++) {
        sum_phi  += ph[i];
        float dk  = (float)(sc_first + i) - k_mean;
        sum_kphi += dk * ph[i];
    }
    float phi_mean = sum_phi * inv_n;
    float slope    = (k_var > 1e-6f) ? (sum_kphi / k_var) : 0.0f;

    /* ---- 4. Subtract linear trend, compute variance --------------------- */
    float var_acc = 0.0f, var_acc2 = 0.0f;
    for (int i = 0; i < n_sc; i++) {
        float k_trend = slope * ((float)(sc_first + i) - k_mean) + phi_mean;
        float san     = ph[i] - k_trend;
        if (out_phase) out_phase[i] = san;
        var_acc  += san;
        var_acc2 += san * san;
    }

    float mean = var_acc * inv_n;
    float var  = (var_acc2 * inv_n) - (mean * mean);
    return (var < 0.0f) ? 0.0f : var;
}
