/**
 * @file hd_bg_pca.c
 * @brief Streaming rank-2 PCA via Oja's rule + Gram-Schmidt deflation.
 *
 * Update order per frame:
 *  1. Update mean μ (slow EMA)
 *  2. Center: x_c = x − μ
 *  3. Oja step for W[0]: W[0] += η × x_c × (W[0]ᵀ x_c)
 *  4. Normalize W[0]
 *  5. Deflate: x_r = x_c − (W[0]ᵀ x_c) × W[0]
 *  6. Oja step for W[1]: W[1] += η × x_r × (W[1]ᵀ x_r)
 *  7. Gram-Schmidt: W[1] -= (W[1]ᵀ W[0]) × W[0]; normalize W[1]
 *  8. E_res = ‖x_c − W[0](W[0]ᵀ x_c) − W[1](W[1]ᵀ x_r)‖² / DIM
 */
#include "hd_bg_pca.h"
#include <math.h>
#include <string.h>
#include <stdbool.h>

/* ---- Exported state ---------------------------------------------------- */
float hd_pca_W[HD_PCA_RANK][HD_PCA_DIM];
float hd_pca_mu[HD_PCA_DIM];
int   hd_pca_frame_count = 0;

static bool s_initialized = false;

/* ---- Vector helpers ---------------------------------------------------- */

static float dot(const float *a, const float *b, int n)
{
    float s = 0.0f;
    for (int i = 0; i < n; i++) s += a[i] * b[i];
    return s;
}

static void normalize(float *v, int n)
{
    float norm = sqrtf(dot(v, v, n) + 1e-12f);
    float inv  = 1.0f / norm;
    for (int i = 0; i < n; i++) v[i] *= inv;
}

/* ---- Public API --------------------------------------------------------- */

void hd_bg_pca_init(void)  { hd_bg_pca_reset(); }

void hd_bg_pca_reset(void)
{
    memset(hd_pca_W,  0, sizeof(hd_pca_W));
    memset(hd_pca_mu, 0, sizeof(hd_pca_mu));
    hd_pca_frame_count = 0;
    s_initialized = false;
}

int hd_bg_pca_frame_count(void) { return hd_pca_frame_count; }

float hd_bg_pca_update(const float *x, bool is_occupied)
{
    /* ---- Bootstrap first frame ----------------------------------------- */
    if (!s_initialized) {
        float norm_sq = 0.0f;
        for (int i = 0; i < HD_PCA_DIM; i++) {
            hd_pca_mu[i]    = x[i];
            hd_pca_W[0][i]  = x[i];
            hd_pca_W[1][i]  = (i < HD_PCA_DIM / 2) ? 1.0f : -1.0f; /* init ortho */
            norm_sq += x[i] * x[i];
        }
        normalize(hd_pca_W[0], HD_PCA_DIM);
        normalize(hd_pca_W[1], HD_PCA_DIM);
        /* Gram-Schmidt on W[1] vs W[0] */
        float c = dot(hd_pca_W[1], hd_pca_W[0], HD_PCA_DIM);
        for (int i = 0; i < HD_PCA_DIM; i++) hd_pca_W[1][i] -= c * hd_pca_W[0][i];
        normalize(hd_pca_W[1], HD_PCA_DIM);
        s_initialized = true;
        hd_pca_frame_count = 1;
        return 0.0f;
    }

    if (hd_pca_frame_count < 1000000) hd_pca_frame_count++;

    /* ---- Learning rate -------------------------------------------------- */
    float eta = HD_PCA_ETA0 / (1.0f + (float)hd_pca_frame_count * HD_PCA_ETA_DECAY);
    if (eta < HD_PCA_ETA_MIN) eta = HD_PCA_ETA_MIN;

    /* ---- 1. Update mean ------------------------------------------------- */
    /* Centering mean μ is ALWAYS updated — it tracks the DC offset which
     * drifts with temperature and AGC independently of human motion.
     * Only the Oja learning step (W update) is gated on occupancy.       */
    for (int i = 0; i < HD_PCA_DIM; i++)
        hd_pca_mu[i] += HD_PCA_MU_ALPHA * (x[i] - hd_pca_mu[i]);

    /* ---- 2. Center ------------------------------------------------------ */
    /* M-1 fix: x_c and x_r are non-static locals (64 bytes each on the stack
     * per call). Safe to make static — hd_bg_pca_update() is only called from
     * wifi_csi_rx_cb which runs on the single non-reentrant Wi-Fi RX task. */
    static float x_c[HD_PCA_DIM];
    for (int i = 0; i < HD_PCA_DIM; i++) x_c[i] = x[i] - hd_pca_mu[i];

    /* ---- 3–6. Oja learning: ONLY when room is empty --------------------- */
    /* Fix 1.2: During sustained occupancy the Oja rule would gradually absorb
     * the occupied signal into the PCA background model, reducing E_res over
     * hours and causing missed detections for still occupants.  Freezing W
     * during occupancy prevents this drift while still allowing E_res to be
     * computed as a feature every frame.                                    */
    if (!is_occupied) {
        /* ---- 3. Oja step for W[0] -------------------------------------- */
        float p0 = dot(hd_pca_W[0], x_c, HD_PCA_DIM);
        for (int i = 0; i < HD_PCA_DIM; i++) hd_pca_W[0][i] += eta * x_c[i] * p0;
        normalize(hd_pca_W[0], HD_PCA_DIM);

        /* ---- 4. Deflate x_c along W[0] --------------------------------- */
        /* (recompute p0 after normalisation for deflation) */
        float p0_def = dot(hd_pca_W[0], x_c, HD_PCA_DIM);
        static float x_r_learn[HD_PCA_DIM];
        for (int i = 0; i < HD_PCA_DIM; i++) x_r_learn[i] = x_c[i] - p0_def * hd_pca_W[0][i];

        /* ---- 5. Oja step for W[1] on deflated residual ----------------- */
        float p1 = dot(hd_pca_W[1], x_r_learn, HD_PCA_DIM);
        for (int i = 0; i < HD_PCA_DIM; i++) hd_pca_W[1][i] += eta * x_r_learn[i] * p1;

        /* ---- 6. Gram-Schmidt: remove W[0] component from W[1] ---------- */
        float c01 = dot(hd_pca_W[1], hd_pca_W[0], HD_PCA_DIM);
        for (int i = 0; i < HD_PCA_DIM; i++) hd_pca_W[1][i] -= c01 * hd_pca_W[0][i];
        normalize(hd_pca_W[1], HD_PCA_DIM);
    }

    /* ---- 7. Residual energy (always computed) --------------------------- */
    float p0_new = dot(hd_pca_W[0], x_c, HD_PCA_DIM);
    static float x_r[HD_PCA_DIM];
    for (int i = 0; i < HD_PCA_DIM; i++) x_r[i] = x_c[i] - p0_new * hd_pca_W[0][i];

    float p1_new = dot(hd_pca_W[1], x_r, HD_PCA_DIM);
    float E_res  = 0.0f;
    for (int i = 0; i < HD_PCA_DIM; i++) {
        float r = x_r[i] - p1_new * hd_pca_W[1][i];
        E_res += r * r;
    }
    return E_res / (float)HD_PCA_DIM;
}
