#pragma once
#include <stdint.h>
#include <stdbool.h>

#include "esp_wifi.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * QUICK INTEGRATION GUIDE
 * ==========================================================================
 *
 * Step 1 — Register the event callback (before hd_start):
 *
 *   hd_register_event_callback(on_hd_event);
 *
 * Step 2 — Wire up CSI and start:
 *
 *   hd_set_ap_bssid(ap.bssid);
 *   esp_wifi_set_csi_rx_cb(hd_get_csi_callback(), NULL);
 *   esp_wifi_set_csi(true);
 *   hd_start();
 *
 * Step 3 — Handle events:
 *
 *   static void on_hd_event(hd_event_t event, uint64_t ts_us) {
 *       switch (event) {
 *           case HD_EVENT_CALIBRATING:
 *               // First boot only. Leave room empty for 10–20 min.
 *               // Do not act on occupancy during this phase.
 *               break;
 *           case HD_EVENT_READY:
 *               // Calibration done (or warm reboot — ready in ~10 s).
 *               // Occupancy reports are now valid.
 *               break;
 *           case HD_EVENT_OCCUPIED:
 *               // Person detected. Restore heating setpoint, etc.
 *               break;
 *           case HD_EVENT_EMPTY:
 *               // Room empty. Start setback timer, reduce setpoint, etc.
 *               break;
 *       }
 *   }
 *
 * Optional — Enable night mode (tighter exit threshold while sleeping):
 *
 *   hd_night_mode_enable(22, 0, 7, 0);   // 22:00–07:00
 *   hd_night_mode_enable(22, 30, 6, 30); // 22:30–06:30
 *
 *   Night mode requires SNTP to be running. If the system clock is not yet
 *   valid (year < 2024), night mode suspends automatically and resumes once
 *   time is restored. No action needed from the outer firmware.
 *
 *   Query current night mode state:
 *   hd_night_status_t s = hd_night_mode_status();
 *     HD_NIGHT_OFF      — disabled
 *     HD_NIGHT_PENDING  — enabled, waiting for valid system clock
 *     HD_NIGHT_ACTIVE   — enabled, clock valid, window active or upcoming
 *
 *   To disable:  hd_night_mode_disable();
 *   To change hours: call hd_night_mode_enable() again with new values.
 *
 * Optional — OTA update (save calibration before reboot):
 *
 *   hd_checkpoint();
 *   esp_restart();
 *
 * Optional — Factory reset (cold-start calibration on next boot):
 *
 *   hd_request_factory_reset();
 *   esp_restart();
 *
 * ========================================================================== */

/* ==========================================================================
 * EVENT CALLBACK
 * ========================================================================== */

typedef enum {
    HD_EVENT_CALIBRATING = 0, /**< Cold boot: learning empty-room baseline    */
    HD_EVENT_READY       = 1, /**< Calibration done — occupancy is now valid  */
    HD_EVENT_OCCUPIED    = 2, /**< Room is occupied                           */
    HD_EVENT_EMPTY       = 3, /**< Room is empty                              */
} hd_event_t;

typedef void (*hd_event_cb_t)(hd_event_t event, uint64_t ts_us);

/**
 * Register the event callback. Call before hd_start(). Pass NULL to clear.
 * The callback runs inside the Wi-Fi receive task — keep it short.
 * Post to a FreeRTOS queue or set a flag; do not block.
 */
void hd_register_event_callback(hd_event_cb_t cb);

/* ==========================================================================
 * CORE API
 * ========================================================================== */

/** Start the detection pipeline. Loads NVS calibration if available. */
void hd_start(void);

/** Stop the detection pipeline. Callback remains registered. */
void hd_stop(void);

/** Poll current occupancy. Prefer the event callback over polling. */
bool hd_get_occupancy(void);

/**
 * Set the AP BSSID so only CSI frames from your router are processed.
 * Call after Wi-Fi connects and before hd_start().
 * If the BSSID changes, NVS calibration is automatically invalidated.
 */
void hd_set_ap_bssid(const uint8_t bssid[6]);

/** Returns the CSI callback for esp_wifi_set_csi_rx_cb(). */
wifi_csi_cb_t hd_get_csi_callback(void);

/**
 * Force an immediate NVS save. Call from your OTA handler before rebooting
 * to preserve online model refinement since the last auto-save.
 * Safe to call at any time — does nothing if pipeline is not running.
 *
 * BLOCKING: calls nvs_commit() internally and may block for up to 50 ms
 * while flash is erased. Do NOT call from interrupt context or any
 * time-critical task. The OTA handler or a user-facing menu action are
 * appropriate call sites.
 */
void hd_checkpoint(void);

/**
 * Request a factory reset of calibration data.
 * Sets a persistent NVS flag. On the next boot, hd_start() discards all
 * stored calibration and runs a fresh cold-start. Wi-Fi credentials and
 * anything outside the hd_det NVS namespace are unaffected.
 * Call this before rebooting.
 */
void hd_request_factory_reset(void);

/* ==========================================================================
 * NIGHT MODE
 *
 * When enabled, two things happen during the configured night window:
 *
 *   1. Exit threshold is doubled — the detector requires twice as much
 *      evidence before declaring the room empty. This protects sleeping
 *      occupants from being declared absent during periods of stillness.
 *
 *   2. A separate night-time empty baseline is learned passively. Because
 *      the RF environment at night (no traffic, different HVAC patterns) is
 *      measurably quieter than daytime, a dedicated baseline improves
 *      detection accuracy during night hours.
 *
 * Night mode requires SNTP (or another system clock source) to be running.
 * The module reads the system clock internally — no time values need to be
 * pushed from outside. If the clock is invalid (e.g. after a reboot before
 * Wi-Fi reconnects), night mode suspends automatically and resumes once time
 * is restored. The outer firmware does not need to manage this.
 *
 * The configured hours and enabled state are NOT persisted to NVS. Call
 * hd_night_mode_enable() once during initialisation, the same way you call
 * hd_register_event_callback() and hd_set_ap_bssid().
 * ========================================================================== */

typedef enum {
    HD_NIGHT_OFF     = 0, /**< Night mode disabled                            */
    HD_NIGHT_PENDING = 1, /**< Enabled, waiting for valid system clock        */
    HD_NIGHT_ACTIVE  = 2, /**< Enabled, clock valid — night logic operating   */
} hd_night_status_t;

/**
 * Enable night mode with a specific time window.
 *
 * @param start_h   Start hour   0–23  (e.g. 22 for 22:00)
 * @param start_min Start minute 0–59  (e.g. 30 for :30)
 * @param end_h     End hour     0–23  (e.g.  7 for 07:00)
 * @param end_min   End minute   0–59  (e.g.  0 for :00)
 *
 * Examples:
 *   hd_night_mode_enable(22,  0, 7, 0);   // 22:00 – 07:00 (default window)
 *   hd_night_mode_enable(22, 30, 6, 30);  // 22:30 – 06:30
 *   hd_night_mode_enable(23,  0, 6,  0);  // 23:00 – 06:00
 *
 * Safe to call before or after hd_start(). Calling again with different
 * hours replaces the previous setting immediately.
 */
void hd_night_mode_enable(uint8_t start_h, uint8_t start_min,
                           uint8_t end_h,   uint8_t end_min);

/** Disable night mode. hour_of_day reverts to -1 (no night behaviour). */
void hd_night_mode_disable(void);

/**
 * Query current night mode state.
 *
 *   HD_NIGHT_OFF     — disabled (hd_night_mode_disable() was called or
 *                      hd_night_mode_enable() was never called)
 *   HD_NIGHT_PENDING — enabled, but system clock not yet valid (SNTP not
 *                      synced). Night logic is suspended; will resume
 *                      automatically once clock is valid.
 *   HD_NIGHT_ACTIVE  — enabled and clock is valid. Night-window logic is
 *                      in effect (whether or not currently inside the window).
 *
 * Use this to check if night mode is on without keeping external state.
 */
hd_night_status_t hd_night_mode_status(void);

/* ==========================================================================
 * LEGACY — kept for backwards compatibility
 * ========================================================================== */
typedef void (*hd_cb_t)(bool occupied, uint64_t ts_us);
void hd_register_callback(hd_cb_t cb);

#ifdef __cplusplus
}
#endif
