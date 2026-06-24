/**
 * @file hd_install_calib.h
 * @brief Automatic install-time calibration for the SPRT decision engine.
 *
 * Overview
 * --------
 * On first boot (no valid NVS calibration), the component needs to learn
 * the M(t) distribution for the empty and occupied states so that the SPRT
 * thresholds are correctly derived for the specific room and placement.
 *
 * The calibration runs silently in the background with no user interaction.
 * Normal detection continues during calibration using default model params.
 *
 * Two-phase process
 * -----------------
 *
 * Phase 1 — Empty baseline (20 minutes, standard)
 *   The system is assumed empty on first install (just mounted on the wall).
 *   M(t) samples are collected and a running Gaussian (mean + variance) is
 *   fitted using Welford's algorithm. After 20 minutes the empty params
 *   μ_empty and σ_empty are saved and the SPRT thresholds are recomputed.
 *
 *   Early exit is possible only if the signal is very stable after a minimum
 *   time AND the empty mean is also low enough to indicate a genuinely clean
 *   room baseline.
 *
 *   Practical Week-2 tuning:
 *   - Ideal reporting target remains very low mu_e.
 *   - Early exit uses a stricter mu ceiling.
 *   - Full-window acceptance uses a more practical operating ceiling so the
 *     detector can move forward in sites that naturally calibrate around
 *     0.30–0.40 but still show good empty-room stability.
 *
 * Phase 2 — Occupied model (online, passive)
 *   During normal use, whenever the detector is in a stable OCCUPIED state
 *   (confirmed for > 30 consecutive seconds), M(t) samples are collected.
 *   After 200 such samples the occupied Gaussian is fitted and the SPRT
 *   thresholds are updated. This refinement continues throughout the
 *   device lifetime.
 *
 * Night-mode learning (ongoing)
 *   Separately tracks the empty distribution during night hours. After
 *   120+ night-empty samples the night SPRT model is updated.
 *
 * Platt auto-fitting
 *   After 50 empty + 50 occupied samples of the raw LR logit, a 2-parameter
 *   Platt sigmoid is fitted using 10 steps of gradient descent. The σ and b
 *   parameters are saved to NVS and used immediately.
 *
 * All results are persisted to NVS automatically.
 * app_main.c requires no changes.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

/* ---- Timing ------------------------------------------------------------ */
/** Minimum empty calibration time (seconds). */
#define HD_ICAL_MIN_S      600     /* 10 minutes  */
/** Standard empty calibration time (seconds). */
#define HD_ICAL_STD_S      1200    /* 20 minutes  */
/** Early-exit variance threshold (signal very stable → can exit earlier). */
#define HD_ICAL_EARLY_VAR  0.04f

/**
 * Week-2 practical targets:
 * Early exit remains stricter than full-window acceptance.
 */
#define HD_ICAL_EARLY_MU_MAX        0.20f
#define HD_ICAL_EMPTY_MU_WARN_MAX   0.30f
#define HD_ICAL_EMPTY_MU_ACCEPT_MAX 0.40f

/** Minimum samples for online occupied model fit. */
#define HD_ICAL_OCC_MIN    200
/** Consecutive stable-occupied seconds before collecting occ samples. */
#define HD_ICAL_OCC_STABLE_S 30
/** Night empty samples before updating night model. */
#define HD_ICAL_NIGHT_MIN  120
/** Platt samples per class before fitting. */
#define HD_ICAL_PLATT_MIN  50

/* ---- State ------------------------------------------------------------- */
typedef enum {
    HD_ICAL_IDLE     = 0,  /**< Not started (warm reboot)         */
    HD_ICAL_EMPTY    = 1,  /**< Collecting empty baseline          */
    HD_ICAL_RUNNING  = 2,  /**< Online refinement during use       */
    HD_ICAL_DONE     = 3,  /**< Fully calibrated                   */
} hd_ical_state_t;

/* ---- API --------------------------------------------------------------- */

/** Called from hd_start() automatically when no valid NVS calibration found. */
void hd_ical_start(void);

/** Reset to idle (called on hd_start() after NVS load succeeds). */
void hd_ical_set_idle(void);

/**
 * @brief Feed a 1-second sample to the calibration engine.
 *        Called every second from hd_detect.c window flush.
 *
 * @param M              Hybrid motion score for this window.
 * @param lr_logit       Raw LR logit (before sigmoid) for Platt fitting.
 * @param stable_occ     True if detector has been in stable OCCUPIED for
 *                       HD_ICAL_OCC_STABLE_S consecutive seconds.
 * @param hour_of_day    Current hour 0-23 for night-mode learning (-1 = unknown).
 */
void hd_ical_update(float M, float lr_logit, bool stable_occ, int hour_of_day);

/** Return current calibration state. */
hd_ical_state_t hd_ical_get_state(void);

/** Return progress of empty phase as fraction 0.0–1.0. */
float hd_ical_empty_progress(void);

/** Return number of occupied samples collected so far. */
int hd_ical_occ_sample_count(void);

/**
 * @brief Returns true if a finalise function (empty/occupied/night) ran since
 *        the last call to hd_ical_clear_save_pending().
 *
 * finalise_* must NOT call hd_calib_save() directly because they run inside
 * wifi_csi_rx_cb (Wi-Fi RX task) and nvs_commit() would block the task.
 */
bool hd_ical_save_pending(void);

/** Clear the save-pending flag. Called by hd_detect.c after dispatching. */
void hd_ical_clear_save_pending(void);