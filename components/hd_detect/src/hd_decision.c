/**
 * @file hd_decision.c
 * @brief SPRT-based occupancy decision engine — Version 4.
 */
#include "hd_decision.h"
#include <stdio.h>
#include <math.h>
#include "hd_sprt.h"
#include "rom/ets_sys.h"
#include <string.h>

static hd_dec_stage_t  s_stage        = HD_STAGE_EMPTY;
static hd_dec_state_t  s_occupancy    = HD_DEC_EMPTY;
static int             s_cooldown_rem = 0;
static bool            s_breath_hold  = false;
/* Fix 3.1: track how many consecutive seconds breath_hold has been active.
 * When this reaches HD_DEC_BREATH_HOLD_MAX_S, the hold is overridden and
 * the exit SPRT resumes.  Reset to 0 whenever breath_hold disengages.     */
static int             s_breath_hold_cnt = 0;

/* L-7 fix: named constants for LR→z-score normalisation.
 * LR_Z_CENTER: LR probability treated as "neutral" (neither empty nor occupied).
 * LR_Z_SCALE:  one standard deviation of the LR probability distribution.
 * Derived from training data: mean(lr_prob|empty) ≈ 0.25, mean(lr_prob|occ) ≈ 0.70,
 * midpoint ≈ 0.40, half-range ≈ 0.30. */
#define HD_DEC_LR_Z_CENTER    0.40f
#define HD_DEC_LR_Z_SCALE     0.30f
/* Clamp ranges to prevent extreme values from dominating M_fused */
#define HD_DEC_LR_Z_CLAMP     3.0f
#define HD_DEC_M_FUSED_MIN   -3.0f
#define HD_DEC_M_FUSED_MAX    6.0f

static inline float clampf(float v, float lo, float hi)
    { return v < lo ? lo : v > hi ? hi : v; }

static inline bool is_night(int hour)
{
    /* Fix 3.3: night_get_hour_of_day() in hd_detect.c already performs the
     * full minute-precision window check using the user-configured window.
     * It returns -1 when outside the window or when night mode is disabled.
     * hour >= 0 means "caller confirmed we are in the night window".
     *
     * The previous code applied a SECOND hardcoded check against
     * HD_DEC_NIGHT_START_H / HD_DEC_NIGHT_END_H (22 / 7) which disagreed
     * with the user's configured window if different.                      */
    return (hour >= 0);
}

void hd_decision_init(void)  { hd_decision_reset(); }

void hd_decision_reset(void)
{
    s_stage        = HD_STAGE_EMPTY;
    s_occupancy    = HD_DEC_EMPTY;
    s_cooldown_rem = 0;
    s_breath_hold  = false;
    s_breath_hold_cnt = 0;
    hd_sprt_reset_entry();
    hd_sprt_reset_exit();
}

hd_dec_state_t hd_decision_get_state(void) { return s_occupancy; }

void hd_decision_get_debug(float *lambda_entry, float *lambda_exit,
                            int *stage, bool *breath_hold)
{
    if (lambda_entry) *lambda_entry = hd_sprt_lambda_entry();
    if (lambda_exit)  *lambda_exit  = hd_sprt_lambda_exit();
    if (stage)        *stage        = (int)s_stage;
    if (breath_hold)  *breath_hold  = s_breath_hold;
}

bool hd_decision_step(float M, float lr_prob, float breath_e,
                      uint64_t ts_us, int hour_of_day,
                      hd_dec_state_t *new_state)
{
    /* Fix 1.2: guard against NaN/Inf from model output or upstream computation.
     * NaN comparisons are always false, so the clamps below would not fire and
     * NaN would propagate into the SPRT accumulator (lambda += NaN → NaN),
     * permanently freezing it because (NaN >= threshold) is always false.
     * Treat non-finite lr_prob as neutral (0.5 = no model influence).        */
    if (!isfinite(lr_prob)) lr_prob = 0.5f;
    float lr_z    = (lr_prob - HD_DEC_LR_Z_CENTER) / HD_DEC_LR_Z_SCALE;
    if (lr_z < -HD_DEC_LR_Z_CLAMP) lr_z = -HD_DEC_LR_Z_CLAMP;
    if (lr_z >  HD_DEC_LR_Z_CLAMP) lr_z =  HD_DEC_LR_Z_CLAMP;
    float M_fused = M * (1.0f - HD_DEC_LR_FUSE_W) + lr_z * HD_DEC_LR_FUSE_W;
    if (M_fused < HD_DEC_M_FUSED_MIN) M_fused = HD_DEC_M_FUSED_MIN;
    if (M_fused > HD_DEC_M_FUSED_MAX) M_fused = HD_DEC_M_FUSED_MAX;
    /* Belt-and-suspenders: if M_fused is still non-finite after clamping
     * (e.g. M itself was NaN despite the guard in hd_detect.c), force 0. */
    if (!isfinite(M_fused)) M_fused = 0.0f;

    s_breath_hold = (breath_e >= HD_DEC_BREATH_HOLD);
    /* Fix 3.1: track consecutive seconds of breath hold and cap at max.
     * After HD_DEC_BREATH_HOLD_MAX_S the exit SPRT resumes regardless of
     * breath energy, preventing HVAC/fan periodicity from holding an empty
     * room in OCCUPIED state indefinitely.                                 */
    if (s_breath_hold) {
        s_breath_hold_cnt++;
        if (s_breath_hold_cnt >= HD_DEC_BREATH_HOLD_MAX_S) {
            s_breath_hold = false;  /* override: time limit exceeded */
        }
    } else {
        s_breath_hold_cnt = 0;
    }
    if (s_cooldown_rem > 0) s_cooldown_rem--;

    bool night = is_night(hour_of_day);
    hd_dec_state_t old_occ = s_occupancy;

    if (s_stage == HD_STAGE_EMPTY) {
        /* Reset breath hold counter when in EMPTY — it only matters during
         * the OCCUPIED→EMPTY transition path.                              */
        s_breath_hold_cnt = 0;
        int r = hd_sprt_step_entry(M_fused, night);
        if (r == +1 && s_cooldown_rem == 0) {
            s_stage        = HD_STAGE_OCCUPIED;
            s_occupancy    = HD_DEC_OCCUPIED;
            s_cooldown_rem = HD_DEC_COOLDOWN_S;
            hd_sprt_reset_exit();
            printf("PRES6,%llu,1,SPRT_ENTRY,%.3f,B=%.2f\n",
                       (unsigned long long)ts_us,
                       (double)M_fused, (double)hd_sprt_B_entry());
        }
    } else {
        int r = hd_sprt_step_exit(M_fused, s_breath_hold, night);
        if (r == +1 && s_cooldown_rem == 0) {
            s_stage        = HD_STAGE_EMPTY;
            s_occupancy    = HD_DEC_EMPTY;
            s_cooldown_rem = HD_DEC_COOLDOWN_S;
            hd_sprt_reset_entry();
            printf("PRES6,%llu,0,SPRT_EXIT,%.3f,B=%.2f\n",
                       (unsigned long long)ts_us,
                       (double)M_fused, (double)hd_sprt_B_exit());
        }
    }

    if (new_state) *new_state = s_occupancy;
    return (s_occupancy != old_occ);
}
