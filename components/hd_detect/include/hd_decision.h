/**
 * @file hd_decision.h
 * @brief SPRT-based occupancy decision engine — Version 4.
 *
 * Changes from v3 (CUSUM + confirmation window)
 * ----------------------------------------------
 *  - CUSUM accumulator removed entirely
 *  - 45-second confirmation window removed entirely
 *  - Two SPRT instances replace both (entry + exit)
 *  - Breathing hold preserved (pauses exit SPRT)
 *  - Night-mode passes through to SPRT (tighter exit threshold at night)
 *  - CANDIDATE stage removed — decisions are now direct EMPTY <-> OCCUPIED
 *
 * Architecture:
 *   EMPTY --[SPRT entry: Lambda_e >= B_entry]--> OCCUPIED
 *     ^                                               |
 *     +--[SPRT exit: Lambda_x >= B_exit AND !breath]--+
 *
 * Expected latency improvement vs v3:
 *   Normal motion:  60 s -> 15-25 s   (~3x)
 *   Strong motion:  30 s -> 10-18 s   (~3x)
 *   Subtle motion:  90 s -> 30-45 s   (~2x)
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef enum { HD_DEC_EMPTY = 0, HD_DEC_OCCUPIED = 1 } hd_dec_state_t;
typedef enum { HD_STAGE_EMPTY = 0, HD_STAGE_OCCUPIED = 1 } hd_dec_stage_t;

/* Breathing hold: pauses exit SPRT so sleeping person is not declared empty */
/* Fix 3.1: raised from 0.05 to 0.15 — requires stronger breathing evidence
 * to engage the hold, preventing HVAC cycling and periodic airflow from
 * triggering false breath detection in empty rooms.                        */
#define HD_DEC_BREATH_HOLD    0.15f
/* Fix 3.1: maximum consecutive seconds that breath_hold can pause the exit
 * SPRT.  After this limit, the exit SPRT resumes regardless of breath_e.
 * Prevents an empty room with periodic interference (HVAC, fan) from being
 * held in OCCUPIED state indefinitely.  5 minutes is long enough to cover
 * genuine shallow-breathing periods while bounding the false-hold risk.    */
#define HD_DEC_BREATH_HOLD_MAX_S  300
/* Night-mode hours — DEPRECATED after Fix 3.3.
 * Night window is now determined entirely by the runtime-configurable window
 * set via hd_night_mode_enable().  night_get_hour_of_day() returns -1 when
 * outside the window, so is_night() simply checks hour >= 0.
 * Kept for backward compatibility; not referenced by any code path.        */
#define HD_DEC_NIGHT_START_H  22
#define HD_DEC_NIGHT_END_H    7
/* Post-transition cooldown */
#define HD_DEC_COOLDOWN_S     8
/* LR fusion weight in M_fused */
#define HD_DEC_LR_FUSE_W      0.30f

void hd_decision_init(void);
void hd_decision_reset(void);

bool hd_decision_step(float           M,
                      float           lr_prob,
                      float           breath_e,
                      uint64_t        ts_us,
                      int             hour_of_day,
                      hd_dec_state_t *new_state);

hd_dec_state_t hd_decision_get_state(void);

void hd_decision_get_debug(float *lambda_entry,
                           float *lambda_exit,
                           int   *stage,
                           bool  *breath_hold);
