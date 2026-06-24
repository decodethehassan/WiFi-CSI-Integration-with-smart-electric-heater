/**
 * @file hd_calibration.h
 * @brief NVS persistence — v5 (adds schema versioning + factory reset flag).
 *
 * Schema versioning
 * -----------------
 * HD_CALIB_SCHEMA_VERSION is stored alongside calibration data. If a firmware
 * update changes the NVS data layout, increment this constant. On the next
 * boot hd_calib_load() will detect the mismatch, invalidate stale data, and
 * trigger a clean cold-start calibration automatically. No user action needed.
 *
 * Factory reset
 * -------------
 * Call hd_calib_set_factory_reset_flag() from your firmware (e.g. via a
 * factory-reset menu option or BLE command) before rebooting. On the next
 * boot hd_calib_load() will detect the flag, clear it, and return false so
 * hd_start() runs a fresh cold-start calibration. Wi-Fi credentials and
 * anything outside the hd_det NVS namespace are unaffected.
 *
 * OTA checkpoint
 * --------------
 * Call hd_checkpoint() from your OTA handler just before triggering the
 * reboot. This forces an immediate NVS save so online model refinement
 * accumulated since the last periodic auto-save is not lost.
 */
#pragma once
#include "hd_config.h"
#include "hd_sprt.h"
#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

/* Increment this when the NVS blob layout changes between firmware versions.
 * hd_calib_load() will automatically cold-start if the stored version differs.
 * v3: hd_sprt_params_t is now __attribute__((packed)); bool→uint8_t for ABI stability.
 *     BSSID is now written by hd_calib_save() (was always missing — bug fix).
 * v4: pp_blob_t and pca_blob_t are now __attribute__((packed)) (H-3 fix).
 *     hd_sprt_params_t/hd_platt_t now saved via critical-section snapshot (H-1 fix). */
#define HD_CALIB_SCHEMA_VERSION  4

typedef struct {
    float sigma;
    float bias;
} hd_platt_t;

extern hd_platt_t g_platt;

/* C-4 fix: shared spinlock protecting g_sprt_params and g_platt against
 * torn reads/writes between the Wi-Fi RX task and the NVS save task.
 * Use taskENTER_CRITICAL/taskEXIT_CRITICAL around multi-field updates. */
extern portMUX_TYPE g_sprt_platt_mux;

/**
 * Initialise calibration subsystem. Call once from hd_start() before
 * creating the NVS save task. Creates the internal save mutex that
 * prevents hd_checkpoint() from racing with hd_save_task.
 */
void hd_calib_init(void);

/** Store the AP BSSID so hd_calib_save() can persist it to NVS.
 * Call from hd_set_ap_bssid() whenever the BSSID is set or changes.
 * Must be called before the first hd_calib_save() to ensure warm-boot
 * detection works correctly.
 */
void hd_calib_set_bssid(const uint8_t bssid[6]);

/** Load calibration from NVS. Returns false (cold start) if:
 *  - No valid data found (first boot)
 *  - BSSID does not match (router changed)
 *  - Schema version mismatch (firmware updated with incompatible layout)
 *  - Factory reset flag was set
 */
bool hd_calib_load(const uint8_t bssid[6]);

/** Save all calibration state to NVS immediately. */
void hd_calib_save(void);

/** Invalidate stored calibration — next boot will cold-start. */
void hd_calib_invalidate(void);

/** Returns true if last hd_calib_load() succeeded (warm boot). */
bool hd_calib_is_warm(void);

/**
 * @brief Set a factory reset flag in NVS.
 *
 * Call this before rebooting to trigger a full cold-start recalibration on
 * the next boot. The flag is automatically cleared after it is acted on.
 * Does NOT erase Wi-Fi credentials or anything outside the hd_det namespace.
 */
void hd_calib_set_factory_reset_flag(void);
