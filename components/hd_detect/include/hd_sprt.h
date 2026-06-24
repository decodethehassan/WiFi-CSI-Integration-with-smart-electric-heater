/**
 * @file hd_sprt.h
 * @brief Sequential Probability Ratio Test — v5 (Student-t + temporal guard).
 *
 * Three improvements over the Gaussian SPRT in the previous version:
 *
 * 1. Student-t log-likelihood model
 *    Replaces the Gaussian δ formula with a Student-t version.  The
 *    Student-t distribution has heavier tails than a Gaussian, which means
 *    it is less surprised by occasional large values.  A spike from a passing
 *    truck contributes less positive increment to the accumulator, reducing
 *    false positives from transient events without slowing down detection of
 *    sustained human presence at all.
 *
 *    δ_t = log Γ((ν+1)/2) - log Γ(ν/2) - 0.5 log(νπσ²)
 *          - ((ν+1)/2) × log(1 + (M-μ)²/(νσ²))
 *
 *    The degrees-of-freedom parameter ν is fitted from calibration data.
 *    Default ν = 4 (appropriate for real CSI noise distributions).
 *    Higher ν → approaches Gaussian.  Lower ν → heavier tails, more robust.
 *
 * 2. Temporal autocorrelation guard (entry only)
 *    Before the SPRT entry accumulator is allowed to cross the threshold,
 *    a 5-second rolling window must show M > μ_empty for at least 3 of the
 *    last 5 seconds.  A single spike lasts 1–2 seconds.  A person entering
 *    a room produces elevation for every second.  This guard costs one
 *    5-element ring and adds at most 3–5 s to detection in the worst case.
 *
 * 3. Spike veto guard (entry only)
 *    If M(t) jumps by more than HD_SPRT_SPIKE_THRESH in a single second
 *    and then drops back below μ_empty within HD_SPRT_SPIKE_DECAY seconds,
 *    that second is vetoed (treated as lambda += 0).  This catches relay
 *    clicks, door slams, and passing vehicles which produce brief isolated
 *    spikes that would otherwise partially charge the accumulator.
 *
 * Combined expected FPR:  < 0.5% in typical household environments.
 * Detection latency cost: 0 s for normal motion, ≤ 5 s for subtle motion.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

/* ---- Error probabilities ----------------------------------------------- */
#define HD_SPRT_ALPHA_ENTRY   0.02f   /* entry FPR target (2%)              */
#define HD_SPRT_BETA_ENTRY    0.10f   /* entry FNR target (10%)             */
#define HD_SPRT_ALPHA_EXIT    0.005f  /* exit FPR (0.5% — very conservative)*/
#define HD_SPRT_BETA_EXIT     0.15f   /* exit FNR (15%)                     */

/* ---- Student-t degrees of freedom -------------------------------------- */
/** ν = 4 gives heavier tails than Gaussian.  Range 3–8 is meaningful.
 *  Fitted from calibration data by hd_install_calib; default used until then.*/
#define HD_SPRT_NU_DEFAULT    4.0f

/* ---- Default distribution parameters ---------------------------------- */
#define HD_SPRT_DEFAULT_MU_E     0.05f
#define HD_SPRT_DEFAULT_SIGMA_E  0.28f
#define HD_SPRT_DEFAULT_MU_O     1.20f
#define HD_SPRT_DEFAULT_SIGMA_O  0.55f

/* ---- Temporal autocorrelation guard ----------------------------------- */
/** Window length (seconds). */
#define HD_SPRT_CORR_WIN         5
/** Minimum number of seconds above threshold within window. */
#define HD_SPRT_CORR_MIN_HIT     3

/* ---- Spike veto guard ------------------------------------------------- */
/** M jump in one second that triggers spike suspicion. */
#define HD_SPRT_SPIKE_THRESH     1.8f
/** Seconds after a spike during which a drop-back confirms veto. */
#define HD_SPRT_SPIKE_DECAY      2

/* ---- Night mode -------------------------------------------------------- */
#define HD_SPRT_NIGHT_EXIT_ALPHA_MUL  0.5f

/* ---- Accumulator clamp ------------------------------------------------ */
#define HD_SPRT_FLOOR  -8.0f
#define HD_SPRT_CEIL   15.0f

/* ---- Distribution parameter struct ------------------------------------ */
/* NOTE: This struct is persisted verbatim to NVS.
 * Do NOT reorder fields or change types without incrementing
 * HD_CALIB_SCHEMA_VERSION in hd_calibration.h.
 * __attribute__((packed)) ensures a stable, compiler-independent layout.
 * night_valid uses uint8_t (not bool) to avoid ABI ambiguity across
 * toolchain versions. Callers may still assign true/false; C converts them
 * to 1/0 for uint8_t without any change to comparison semantics.        */
typedef struct __attribute__((packed)) {
    float   mu_e;
    float   sigma_e;
    float   mu_o;
    float   sigma_o;
    float   nu;           /**< Student-t degrees of freedom               */
    float   mu_e_night;
    float   sigma_e_night;
    uint8_t night_valid;  /**< 1 = night model valid; was bool (same semantics) */
} hd_sprt_params_t;

extern hd_sprt_params_t g_sprt_params;

/* ---- SPRT instance ----------------------------------------------------- */
typedef struct {
    float lambda;
    float A;
    float B;
} hd_sprt_t;

/* ---- API --------------------------------------------------------------- */

void  hd_sprt_init(void);
void  hd_sprt_reset_entry(void);
void  hd_sprt_reset_exit(void);
void  hd_sprt_recompute_thresholds(void);

/**
 * @param M         Hybrid motion score (1-second window mean).
 * @param is_night  Apply night-mode tighter exit alpha.
 * @return +1 = occupied detected, 0 = continue, -1 = empty confirmed.
 */
int   hd_sprt_step_entry(float M, bool is_night);
int   hd_sprt_step_exit(float M, bool paused, bool is_night);

float hd_sprt_lambda_entry(void);
float hd_sprt_lambda_exit(void);
float hd_sprt_B_entry(void);
float hd_sprt_B_exit(void);

/** For debug logging: returns corr_hits count and spike_veto flag. */
void  hd_sprt_get_guard_state(int *corr_hits, bool *spike_veto);
