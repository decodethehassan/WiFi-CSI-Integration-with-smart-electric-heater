/**
 * @file hd_install_calib.c
 * @brief Automatic install-time and online calibration for SPRT + Platt.
 *
 * Runs silently during normal device operation. app_main.c needs no changes.
 * All fitted parameters are saved to NVS and loaded on the next boot so the
 * device is fully calibrated from the first power-on after install.
 */
#include "hd_install_calib.h"
#include "hd_sprt.h"
#include "hd_calibration.h"
#include "hd_decision.h"
#include "rom/ets_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>
#include <string.h>
#include <stdbool.h>

/* M-6 fix: cap Welford counters to prevent int overflow and float precision loss */
#define WELFORD_MAX_N  100000

/* ---- State ------------------------------------------------------------- */
static hd_ical_state_t s_state     = HD_ICAL_IDLE;
static int             s_empty_cnt = 0;   /* seconds of empty collected   */
static int             s_occ_cnt   = 0;   /* occupied samples collected   */
static int             s_stable_streak = 0; /* consecutive stable-occ secs */
static int             s_night_cnt = 0;   /* night empty samples          */

/* finalise_* must not call hd_calib_save() from the Wi-Fi RX task. */
static volatile bool   s_ical_save_pending = false;

bool hd_ical_save_pending(void)       { return s_ical_save_pending; }
void hd_ical_clear_save_pending(void) { s_ical_save_pending = false; }

/* ---- Welford accumulators for empty Gaussian --------------------------- */
static float s_e_mean  = 0.0f;
static float s_e_m2    = 0.0f;
static int   s_e_n     = 0;

/* ---- Welford for occupied Gaussian ------------------------------------ */
static float s_o_mean  = 0.0f;
static float s_o_m2    = 0.0f;
static int   s_o_n     = 0;

/* ---- Welford for night empty ------------------------------------------ */
static float s_ne_mean = 0.0f;
static float s_ne_m2   = 0.0f;
static int   s_ne_n    = 0;

/* ---- Platt fitting state ---------------------------------------------- */
#define PLATT_BUF 100
static float s_platt_logit[PLATT_BUF];
static float s_platt_label[PLATT_BUF];
static int   s_platt_idx   = 0;
static int   s_platt_fill  = 0;
static int   s_platt_n_emp = 0;
static int   s_platt_n_occ = 0;

/* ---- Helpers ----------------------------------------------------------- */

static void welford_update(float *mean, float *m2, int *n, float x)
{
    if (*n >= WELFORD_MAX_N) return;
    (*n)++;
    float delta  = x - *mean;
    *mean       += delta / (float)(*n);
    float delta2 = x - *mean;
    *m2         += delta * delta2;
}

static float welford_var(float m2, int n)
{
    return (n > 1) ? (m2 / (float)(n - 1)) : 0.1f;
}

static bool is_night_hour(int hour)
{
    return (hour >= 0);
}

/* ---- Platt sigmoid fit ------------------------------------------------- */
static void fit_platt(void)
{
    if (s_platt_fill < 20) return;
    if (s_platt_n_emp < HD_ICAL_PLATT_MIN || s_platt_n_occ < HD_ICAL_PLATT_MIN) return;

    float sigma = g_platt.sigma;
    float bias  = g_platt.bias;

    for (int iter = 0; iter < 10; iter++) {
        float grad_s = 0.0f, grad_b = 0.0f;
        float n_inv = 1.0f / (float)s_platt_fill;
        for (int i = 0; i < s_platt_fill; i++) {
            float z   = sigma * s_platt_logit[i] + bias;
            float p   = 1.0f / (1.0f + expf(-z));
            float err = p - s_platt_label[i];
            grad_s += err * s_platt_logit[i];
            grad_b += err;
        }
        sigma -= 0.1f * grad_s * n_inv;
        bias  -= 0.1f * grad_b * n_inv;
    }

    if (sigma < 0.3f) sigma = 0.3f;
    if (sigma > 3.0f) sigma = 3.0f;
    if (bias  < -3.0f) bias = -3.0f;
    if (bias  >  3.0f) bias =  3.0f;

    if (!isfinite(sigma) || !isfinite(bias)) {
        ets_printf("ICAL_PLATT,nan_abort,sigma=%d,bias=%d\n",
                   (int)isinf(sigma), (int)isinf(bias));
        return;
    }

    taskENTER_CRITICAL(&g_sprt_platt_mux);
    g_platt.sigma = sigma;
    g_platt.bias  = bias;
    taskEXIT_CRITICAL(&g_sprt_platt_mux);

    printf("ICAL_PLATT,fitted,sigma=%.3f,bias=%.3f\n",
           (double)sigma, (double)bias);
}

/* ---- Finalise empty phase --------------------------------------------- */
#define HD_ICAL_EMPTY_SIGMA_MAX   0.50f

static void finalise_empty(bool full_window_done)
{
    if (s_e_n < 60) return;

    float var = welford_var(s_e_m2, s_e_n);
    float std = sqrtf(var < 0.001f ? 0.001f : var);

    if (std > HD_ICAL_EMPTY_SIGMA_MAX) {
        printf("ICAL_EMPTY,WARN,high_sigma=%.3f(cap=%.2f),possible_contamination\n",
               (double)std, (double)HD_ICAL_EMPTY_SIGMA_MAX);
        std = HD_ICAL_EMPTY_SIGMA_MAX;
    }

    if (s_e_mean > HD_ICAL_EMPTY_MU_WARN_MAX) {
        printf("ICAL_EMPTY,WARN,high_mu=%.3f(target<%.2f),possible_presence_or_bad_empty_calibration\n",
               (double)s_e_mean, (double)HD_ICAL_EMPTY_MU_WARN_MAX);
    }

    if (full_window_done && s_e_mean <= HD_ICAL_EMPTY_MU_ACCEPT_MAX) {
        printf("ICAL_EMPTY,ACCEPT,practical_mu=%.3f(limit=%.2f)\n",
               (double)s_e_mean, (double)HD_ICAL_EMPTY_MU_ACCEPT_MAX);
    } else if (full_window_done && s_e_mean > HD_ICAL_EMPTY_MU_ACCEPT_MAX) {
        printf("ICAL_EMPTY,WARN,above_practical_accept=%.3f(limit=%.2f),accepting_but_review_installation\n",
               (double)s_e_mean, (double)HD_ICAL_EMPTY_MU_ACCEPT_MAX);
    }

    taskENTER_CRITICAL(&g_sprt_platt_mux);
    g_sprt_params.mu_e    = s_e_mean;
    g_sprt_params.sigma_e = std;
    taskEXIT_CRITICAL(&g_sprt_platt_mux);

    hd_sprt_recompute_thresholds();
    s_ical_save_pending = true;

    printf("ICAL_EMPTY,done,n=%d,mu=%.3f,sigma=%.3f\n",
           s_e_n, (double)s_e_mean, (double)std);
}

/* ---- Finalise occupied model ------------------------------------------ */
static void finalise_occupied(void)
{
    if (s_o_n < HD_ICAL_OCC_MIN) return;

    float var = welford_var(s_o_m2, s_o_n);
    float std = sqrtf(var < 0.001f ? 0.001f : var);

    if (s_o_mean <= g_sprt_params.mu_e + 0.1f) {
        printf("ICAL_OCC,sanity_fail,mu_o=%.3f <= mu_e=%.3f\n",
               (double)s_o_mean, (double)g_sprt_params.mu_e);
        return;
    }

    taskENTER_CRITICAL(&g_sprt_platt_mux);
    g_sprt_params.mu_o    = s_o_mean;
    g_sprt_params.sigma_o = std;
    taskEXIT_CRITICAL(&g_sprt_platt_mux);

    hd_sprt_recompute_thresholds();
    s_ical_save_pending = true;

    printf("ICAL_OCC,updated,n=%d,mu=%.3f,sigma=%.3f\n",
           s_o_n, (double)s_o_mean, (double)std);
}

/* ---- Finalise night empty model --------------------------------------- */
static void finalise_night_empty(void)
{
    if (s_ne_n < HD_ICAL_NIGHT_MIN) return;

    float var = welford_var(s_ne_m2, s_ne_n);
    float std = sqrtf(var < 0.001f ? 0.001f : var);

    taskENTER_CRITICAL(&g_sprt_platt_mux);
    g_sprt_params.mu_e_night    = s_ne_mean;
    g_sprt_params.sigma_e_night = std;
    g_sprt_params.night_valid   = true;
    taskEXIT_CRITICAL(&g_sprt_platt_mux);

    hd_sprt_recompute_thresholds();
    s_ical_save_pending = true;

    printf("ICAL_NIGHT,updated,n=%d,mu=%.3f,sigma=%.3f\n",
           s_ne_n, (double)s_ne_mean, (double)std);
}

/* ---- Public API -------------------------------------------------------- */

void hd_ical_start(void)
{
    s_state          = HD_ICAL_EMPTY;
    s_empty_cnt      = 0;
    s_occ_cnt        = 0;
    s_stable_streak  = 0;
    s_night_cnt      = 0;
    s_e_mean = s_e_m2 = 0.0f; s_e_n = 0;
    s_o_mean = s_o_m2 = 0.0f; s_o_n = 0;
    s_ne_mean= s_ne_m2= 0.0f; s_ne_n= 0;
    s_platt_idx = s_platt_fill = s_platt_n_emp = s_platt_n_occ = 0;
    s_ical_save_pending = false;

    ets_printf("ICAL,started,phase=EMPTY,target_s=%d\n", HD_ICAL_STD_S);
}

void hd_ical_set_idle(void)
{
    s_state = HD_ICAL_IDLE;
}

hd_ical_state_t hd_ical_get_state(void) { return s_state; }

float hd_ical_empty_progress(void)
{
    if (s_state != HD_ICAL_EMPTY) return 1.0f;
    return (float)s_empty_cnt / (float)HD_ICAL_STD_S;
}

int hd_ical_occ_sample_count(void) { return s_o_n; }

void hd_ical_update(float M, float lr_logit, bool stable_occ, int hour_of_day)
{
    if (s_state == HD_ICAL_IDLE || s_state == HD_ICAL_DONE) goto online_phase;

    if (s_state == HD_ICAL_EMPTY) {
        if (M < 0.5f) {
            welford_update(&s_e_mean, &s_e_m2, &s_e_n, M);
            s_empty_cnt++;

            if (s_platt_n_emp < PLATT_BUF / 2) {
                s_platt_logit[s_platt_idx] = lr_logit;
                s_platt_label[s_platt_idx] = 0.0f;
                s_platt_idx = (s_platt_idx + 1) % PLATT_BUF;
                if (s_platt_fill < PLATT_BUF) s_platt_fill++;
                s_platt_n_emp++;
            }
        }

        float empty_var = welford_var(s_e_m2, s_e_n);
        bool min_time_reached = (s_e_n >= HD_ICAL_MIN_S / 2);
        bool early_var_ok = (min_time_reached && empty_var < HD_ICAL_EARLY_VAR);
        bool early_mu_ok  = (min_time_reached && s_e_mean < HD_ICAL_EARLY_MU_MAX);
        bool early = (early_var_ok && early_mu_ok);
        bool done  = (s_empty_cnt >= HD_ICAL_STD_S);

        if (done || early) {
            finalise_empty(done);
            s_state = HD_ICAL_RUNNING;
            ets_printf("ICAL,phase=RUNNING,empty_secs=%d,early=%d\n",
                       s_empty_cnt, (int)early);
        }

        if (!early && early_var_ok && !early_mu_ok &&
            s_empty_cnt > 0 && (s_empty_cnt % 60) == 0) {
            printf("ICAL_EARLY_BLOCKED,empty_s=%d,mu=%.3f,target<%.2f,var=%.4f\n",
                   s_empty_cnt,
                   (double)s_e_mean,
                   (double)HD_ICAL_EARLY_MU_MAX,
                   (double)empty_var);
        }

        if (s_empty_cnt > 0 && (s_empty_cnt % 60) == 0) {
            printf("ICAL_PROG,empty_s=%d,n=%d,mu=%.3f\n",
                   s_empty_cnt, s_e_n, (double)s_e_mean);
        }
        return;
    }

online_phase:
    if (stable_occ) {
        s_stable_streak++;
    } else {
        s_stable_streak = 0;
    }

    if (stable_occ && s_stable_streak >= HD_ICAL_OCC_STABLE_S) {
        if (M > g_sprt_params.mu_e + 0.2f) {
            welford_update(&s_o_mean, &s_o_m2, &s_o_n, M);
            s_occ_cnt++;

            if (s_platt_n_occ < PLATT_BUF / 2) {
                s_platt_logit[s_platt_idx] = lr_logit;
                s_platt_label[s_platt_idx] = 1.0f;
                s_platt_idx = (s_platt_idx + 1) % PLATT_BUF;
                if (s_platt_fill < PLATT_BUF) s_platt_fill++;
                s_platt_n_occ++;
            }

            if (s_o_n == HD_ICAL_OCC_MIN || (s_o_n > HD_ICAL_OCC_MIN && (s_o_n % 100) == 0)) {
                finalise_occupied();
                if (s_state == HD_ICAL_RUNNING) s_state = HD_ICAL_DONE;
            }

            if (s_platt_n_emp >= HD_ICAL_PLATT_MIN && s_platt_n_occ >= HD_ICAL_PLATT_MIN) {
                fit_platt();
            }
        }
    }

    if (!stable_occ && is_night_hour(hour_of_day) && M < 0.5f) {
        welford_update(&s_ne_mean, &s_ne_m2, &s_ne_n, M);
        s_night_cnt++;
        if (s_ne_n == HD_ICAL_NIGHT_MIN ||
            (s_ne_n > HD_ICAL_NIGHT_MIN && (s_ne_n % 120) == 0)) {
            finalise_night_empty();
        }
    }

    if (!stable_occ && M < g_sprt_params.mu_e + g_sprt_params.sigma_e * 0.5f) {
        float alpha = 0.0002f;
        taskENTER_CRITICAL(&g_sprt_platt_mux);
        g_sprt_params.mu_e += alpha * (M - g_sprt_params.mu_e);
        float dev = M - g_sprt_params.mu_e;
        g_sprt_params.sigma_e += alpha * (fabsf(dev) - g_sprt_params.sigma_e);
        if (g_sprt_params.sigma_e < HD_SPRT_DEFAULT_SIGMA_E * 0.1f)
            g_sprt_params.sigma_e = HD_SPRT_DEFAULT_SIGMA_E * 0.1f;
        taskEXIT_CRITICAL(&g_sprt_platt_mux);
    }
}