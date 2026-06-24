/**
 * @file hd_sprt.c
 * @brief SPRT v5: Student-t model + temporal autocorrelation guard + spike veto.
 */
#include "hd_sprt.h"
#include <string.h>
#include <stdbool.h>

hd_sprt_params_t g_sprt_params = {
    .mu_e          = HD_SPRT_DEFAULT_MU_E,
    .sigma_e       = HD_SPRT_DEFAULT_SIGMA_E,
    .mu_o          = HD_SPRT_DEFAULT_MU_O,
    .sigma_o       = HD_SPRT_DEFAULT_SIGMA_O,
    .nu            = HD_SPRT_NU_DEFAULT,
    .mu_e_night    = HD_SPRT_DEFAULT_MU_E,
    .sigma_e_night = HD_SPRT_DEFAULT_SIGMA_E,
    .night_valid   = false,
};

static hd_sprt_t s_entry = {0};
static hd_sprt_t s_exit  = {0};

/* Temporal autocorrelation guard */
static uint8_t s_corr_ring[HD_SPRT_CORR_WIN];
static int     s_corr_idx  = 0;
static int     s_corr_fill = 0;
static int     s_corr_hits = 0;

/* Spike veto guard */
static float s_prev_M        = 0.0f;
static bool  s_spike_suspect = false;
static int   s_spike_age     = 0;
static bool  s_spike_veto    = false;

/* ---- Helpers ----------------------------------------------------------- */
static inline float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

/* Student-t LLR increment:
 * delta = 0.5*log(s0sq/s1sq) - 0.5*(nu+1)*(log(1+d1sq/nu) - log(1+d0sq/nu))
 * where d0 = (M-mu0)/s0, d1 = (M-mu1)/s1 */
static float llr_delta_t(float M,
                          float mu0, float s0,
                          float mu1, float s1,
                          float nu)
{
    float s0sq = s0*s0 + 1e-6f;
    float s1sq = s1*s1 + 1e-6f;
    float d0   = M - mu0;
    float d1   = M - mu1;
    float t0   = logf(1.0f + (d0*d0) / (nu*s0sq));
    float t1   = logf(1.0f + (d1*d1) / (nu*s1sq));
    return 0.5f*logf(s0sq/s1sq) - 0.5f*(nu+1.0f)*(t1 - t0);
}

static void corr_push(int above)
{
    if (s_corr_fill == HD_SPRT_CORR_WIN)
        s_corr_hits -= s_corr_ring[s_corr_idx];
    else
        s_corr_fill++;
    s_corr_ring[s_corr_idx] = (uint8_t)above;
    s_corr_hits += above;
    s_corr_idx = (s_corr_idx + 1) % HD_SPRT_CORR_WIN;
}

/* ---- Public API -------------------------------------------------------- */
void hd_sprt_reset_entry(void)
{
    s_entry.lambda   = 0.0f;
    memset(s_corr_ring, 0, sizeof(s_corr_ring));
    s_corr_idx = s_corr_fill = s_corr_hits = 0;
    s_prev_M = 0.0f;
    s_spike_suspect = false;
    s_spike_age = 0;
    s_spike_veto = false;
}
void hd_sprt_reset_exit(void)  { s_exit.lambda = 0.0f; }

float hd_sprt_lambda_entry(void) { return s_entry.lambda; }
float hd_sprt_lambda_exit(void)  { return s_exit.lambda;  }
float hd_sprt_B_entry(void)      { return s_entry.B; }
float hd_sprt_B_exit(void)       { return s_exit.B;  }

void hd_sprt_get_guard_state(int *ch, bool *sv)
{
    if (ch) *ch = s_corr_hits;
    if (sv) *sv = s_spike_veto;
}

void hd_sprt_recompute_thresholds(void)
{
    float a, b;
    a = HD_SPRT_ALPHA_ENTRY; b = HD_SPRT_BETA_ENTRY;
    s_entry.B = logf((1.0f-b)/(a+1e-9f));
    s_entry.A = logf(b/(1.0f-a+1e-9f));
    a = HD_SPRT_ALPHA_EXIT;  b = HD_SPRT_BETA_EXIT;
    s_exit.B  = logf((1.0f-b)/(a+1e-9f));
    s_exit.A  = logf(b/(1.0f-a+1e-9f));
}

void hd_sprt_init(void)
{
    hd_sprt_reset_entry();
    hd_sprt_reset_exit();
    hd_sprt_recompute_thresholds();
}

int hd_sprt_step_entry(float M, bool is_night)
{
    const hd_sprt_params_t *p = &g_sprt_params;
    float mu_e  = (is_night && p->night_valid) ? p->mu_e_night    : p->mu_e;
    float sig_e = (is_night && p->night_valid) ? p->sigma_e_night : p->sigma_e;

    /* ---- Spike veto --------------------------------------------------- */
    s_spike_veto = false;
    float jump = M - s_prev_M;
    if (!s_spike_suspect && jump > HD_SPRT_SPIKE_THRESH) {
        s_spike_suspect = true; s_spike_age = 0;
    }
    if (s_spike_suspect) {
        s_spike_age++;
        if (M < mu_e) {
            s_spike_veto = true; s_spike_suspect = false; s_spike_age = 0;
        } else if (s_spike_age >= HD_SPRT_SPIKE_DECAY) {
            s_spike_suspect = false; s_spike_age = 0;  /* genuine motion */
        }
    }
    s_prev_M = M;

    /* ---- Student-t LLR accumulation ----------------------------------- */
    if (!s_spike_veto) {
        float delta = llr_delta_t(M, mu_e, sig_e, p->mu_o, p->sigma_o, p->nu);
        s_entry.lambda = clampf(s_entry.lambda + delta, HD_SPRT_FLOOR, HD_SPRT_CEIL);
    }

    /* ---- Temporal autocorrelation guard ------------------------------- */
    corr_push((M > mu_e + 0.5f * sig_e) ? 1 : 0);

    /* ---- Decision ----------------------------------------------------- */
    if (s_entry.lambda >= s_entry.B) {
        bool guard_ok = (s_corr_fill >= HD_SPRT_CORR_WIN &&
                         s_corr_hits >= HD_SPRT_CORR_MIN_HIT);
        if (guard_ok) { hd_sprt_reset_entry(); return +1; }
        s_entry.lambda = s_entry.B - 0.1f;  /* clamp, wait for guard */
    }
    if (s_entry.lambda <= s_entry.A) { hd_sprt_reset_entry(); return -1; }
    return 0;
}

int hd_sprt_step_exit(float M, bool paused, bool is_night)
{
    if (paused) return 0;
    const hd_sprt_params_t *p = &g_sprt_params;
    float mu_e  = (is_night && p->night_valid) ? p->mu_e_night    : p->mu_e;
    float sig_e = (is_night && p->night_valid) ? p->sigma_e_night : p->sigma_e;
    float delta = llr_delta_t(M, p->mu_o, p->sigma_o, mu_e, sig_e, p->nu);
    float B_eff = is_night ? s_exit.B / HD_SPRT_NIGHT_EXIT_ALPHA_MUL : s_exit.B;
    s_exit.lambda = clampf(s_exit.lambda + delta, HD_SPRT_FLOOR, HD_SPRT_CEIL);
    if (s_exit.lambda >= B_eff) { hd_sprt_reset_exit(); return +1; }
    if (s_exit.lambda <= s_exit.A) { hd_sprt_reset_exit(); return -1; }
    return 0;
}
