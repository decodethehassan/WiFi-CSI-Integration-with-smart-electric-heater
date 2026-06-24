/**
 * @file hd_calibration.c
 * @brief NVS persistence — v5. Saves SPRT distribution params + Platt.
 *        Adds schema version check and factory reset flag.
 */
#include "hd_calibration.h"
#include "hd_preprocess.h"
#include "hd_bg_pca.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_err.h"
#include "rom/ets_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <string.h>

/* Mutex guarding all calls to hd_calib_save().
 * Prevents hd_checkpoint() (called from OTA/user task) racing with
 * hd_save_task, which both use the same static pp/pca blobs inside
 * hd_calib_save(). Created once by hd_calib_init() called from hd_start(). */
static SemaphoreHandle_t s_save_mux = NULL;

#define KEY_PP      "hd_pp_s"
#define KEY_PCA     "hd_pca_s"
#define KEY_PLATT   "hd_platt"
#define KEY_SPRT    "hd_sprt"
#define KEY_BSSID   "hd_bssid"
#define KEY_VALID   "hd_valid"
#define KEY_SCHEMA  "hd_schema"   /* uint8: HD_CALIB_SCHEMA_VERSION          */
#define KEY_FRESET  "hd_freset"   /* uint8: set to 1 to request factory reset */

hd_platt_t g_platt = { .sigma = 1.0f, .bias = 0.0f };

/* C-4 fix: shared spinlock for atomic access to g_sprt_params and g_platt.
 * WRITE side: hd_install_calib.c (finalise_empty/occupied/night/platt)
 * READ  side: hd_calib_save() snapshot before NVS write.
 * Hold time is ~100–200 ns (a few memcpy calls). */
portMUX_TYPE g_sprt_platt_mux = portMUX_INITIALIZER_UNLOCKED;

static bool    s_is_warm      = false;
static uint8_t s_saved_bssid[6] = {0};  /* set via hd_calib_set_bssid() */

void hd_calib_set_bssid(const uint8_t bssid[6])
{
    if (bssid) memcpy(s_saved_bssid, bssid, 6);
}

void hd_calib_init(void)
{
    /* Create the save mutex once. Called from hd_start() before the save
     * task is created, so there is no race on first creation.             */
    if (s_save_mux == NULL) {
        s_save_mux = xSemaphoreCreateMutex();
        if (s_save_mux == NULL) {
            ets_printf("CALIB_ERR: save mutex create failed — hd_checkpoint may race\n");
        }
    }
}

extern float hd_pp_amp_base[HD_N_BINS_MAX];
extern float hd_pp_mad_ema[HD_N_BINS_MAX];
extern float hd_pca_W[HD_PCA_RANK][HD_PCA_DIM];
extern float hd_pca_mu[HD_PCA_DIM];
extern int   hd_pca_frame_count;

/* pp_blob sized to MAX so HT40 baselines are fully persisted.
 * H-3 fix: __attribute__((packed)) ensures stable layout across toolchain versions.
 * pca_blob_t ends with int fc after float arrays — packing prevents any implicit
 * padding that a future compiler change could silently introduce.          */
typedef struct __attribute__((packed)) {
    float amp_base[HD_N_BINS_MAX];
    float mad_ema[HD_N_BINS_MAX];
} pp_blob_t;
typedef struct __attribute__((packed)) {
    float W[HD_PCA_RANK][HD_PCA_DIM];
    float mu[HD_PCA_DIM];
    int   fc;
} pca_blob_t;

static bool nvs_open_rw(nvs_handle_t *h) { return nvs_open(HD_NVS_NS, NVS_READWRITE, h) == ESP_OK; }
/* nvs_open_ro removed: hd_calib_load now uses a single READWRITE handle (M-2 fix). */

bool hd_calib_load(const uint8_t bssid[6])
{
    nvs_handle_t h;

    /* M-2 fix: open once in READWRITE for the entire load sequence.
     * The previous code opened NVS three times (RW for factory-reset check,
     * RO for schema/BSSID, RO again for blobs) adding unnecessary latency.
     * A single READWRITE handle covers all reads and the conditional writes. */
    if (!nvs_open_rw(&h)) {
        ets_printf("CALIB: nvs_open failed on load\n");
        s_is_warm = false;
        return false;
    }

    /* ---- 1. Check factory reset flag ---------------------------------- */
    {
        uint8_t freset = 0;
        nvs_get_u8(h, KEY_FRESET, &freset);
        if (freset) {
            nvs_set_u8(h, KEY_FRESET, 0);
            nvs_set_u8(h, KEY_VALID,  0);
            /* H-4 fix: also erase subcarrier mask so stale mask is not
             * reloaded on cold start. Keys are owned by hd_subcarrier.c
             * but written to the same NVS namespace — erase them here so
             * factory reset is authoritative for all HD calibration data. */
            nvs_erase_key(h, "sc_mask");
            nvs_erase_key(h, "sc_order");
            nvs_commit(h);
            nvs_close(h);
            ets_printf("CALIB: factory reset flag found — cold start\n");
            s_is_warm = false;
            return false;
        }
    }

    /* ---- 2. Schema version check -------------------------------------- */
    uint8_t stored_schema = 0;
    nvs_get_u8(h, KEY_SCHEMA, &stored_schema);
    if (stored_schema != HD_CALIB_SCHEMA_VERSION) {
        nvs_set_u8(h, KEY_VALID, 0);
        nvs_commit(h);
        nvs_close(h);
        ets_printf("CALIB: schema mismatch (stored=%u expected=%u) — cold start\n",
                   (unsigned)stored_schema, (unsigned)HD_CALIB_SCHEMA_VERSION);
        s_is_warm = false;
        return false;
    }

    /* ---- 3. BSSID and valid flag check -------------------------------- */
    uint8_t stored[6] = {0}; size_t bssid_sz = 6;
    bool bssid_ok = (nvs_get_blob(h, KEY_BSSID, stored, &bssid_sz) == ESP_OK) &&
                    (memcmp(stored, bssid, 6) == 0);
    uint8_t valid = 0; nvs_get_u8(h, KEY_VALID, &valid);

    if (!bssid_ok || !valid) {
        nvs_close(h);
        ets_printf("CALIB: cold start (bssid_ok=%d valid=%u)\n",
                   bssid_ok, (unsigned)valid);
        return false;
    }

    /* ---- 4. Load calibration blobs ------------------------------------ */
    /* Medium-2 fix: load into local temporaries first; only copy to live
     * module state if EVERY blob succeeds. Previously, PP was copied to live
     * arrays before PCA was attempted — if PCA failed, the function returned
     * false (cold start) but hd_pp_amp_base already contained NVS data,
     * causing a silent inconsistency between warm PP state and cold SPRT/PCA. */
    static pp_blob_t  pp;   /* static: large structs, avoid stack pressure */
    static pca_blob_t pca;
    hd_platt_t       platt_load = {0};
    hd_sprt_params_t sprt_load  = {0};
    bool ok = true;

    size_t sz = sizeof(pp_blob_t);
    if (nvs_get_blob(h, KEY_PP, &pp, &sz) != ESP_OK)   { ok = false; }

    sz = sizeof(pca_blob_t);
    if (nvs_get_blob(h, KEY_PCA, &pca, &sz) != ESP_OK) { ok = false; }

    sz = sizeof(hd_platt_t);
    if (nvs_get_blob(h, KEY_PLATT, &platt_load, &sz) != ESP_OK) { ok = false; }

    sz = sizeof(hd_sprt_params_t);
    if (nvs_get_blob(h, KEY_SPRT, &sprt_load, &sz) != ESP_OK)   { ok = false; }

    nvs_close(h);

    if (ok) {
        /* All blobs loaded — apply atomically to live module state */
        memcpy(hd_pp_amp_base, pp.amp_base, sizeof(hd_pp_amp_base));
        memcpy(hd_pp_mad_ema,  pp.mad_ema,  sizeof(hd_pp_mad_ema));
        memcpy(hd_pca_W,  pca.W,  sizeof(hd_pca_W));
        memcpy(hd_pca_mu, pca.mu, sizeof(hd_pca_mu));
        hd_pca_frame_count = pca.fc;
        g_platt       = platt_load;
        g_sprt_params = sprt_load;
        hd_sprt_recompute_thresholds();
    }
    s_is_warm = ok;
    if (ok) printf("CALIB: warm load ok (schema=%u pca_n=%d platt=%.2f/%.2f mu_e=%.3f mu_o=%.3f)\n",
                   (unsigned)HD_CALIB_SCHEMA_VERSION,
                   hd_pca_frame_count,
                   (double)g_platt.sigma, (double)g_platt.bias,
                   (double)g_sprt_params.mu_e, (double)g_sprt_params.mu_o);
    else ets_printf("CALIB: warm load failed (blob read error) — cold start\n");
    return ok;
}

void hd_calib_save(void)
{
    /* Take save mutex — prevents hd_checkpoint() from racing with hd_save_task.
     * Both paths call this function and share static pp/pca blobs inside. */
    if (s_save_mux) { xSemaphoreTake(s_save_mux, portMAX_DELAY); }

    nvs_handle_t h;
    if (!nvs_open_rw(&h)) {
        ets_printf("CALIB_ERR: nvs_open failed\n");
        /* H-5 fix: release mutex before returning — otherwise save is
         * permanently blocked and all future calibration data is lost. */
        if (s_save_mux) { xSemaphoreGive(s_save_mux); }
        return;
    }

    /* Medium-1 fix: track whether any blob write fails. KEY_VALID=1 is only
     * written if every blob succeeds. A partial write (e.g. NVS nearly full)
     * previously marked incomplete data as valid, causing subtle warm-load
     * inconsistencies on the next boot. */
    bool any_err = false;
    esp_err_t err = ESP_OK;

    /* Write schema version on every save so it stays current */
    nvs_set_u8(h, KEY_SCHEMA, HD_CALIB_SCHEMA_VERSION);

    /* C-1 fix: persist BSSID so hd_calib_load() warm-boot check succeeds.
     * s_saved_bssid is set by hd_calib_set_bssid() called from hd_set_ap_bssid(). */
    if ((err = nvs_set_blob(h, KEY_BSSID, s_saved_bssid, 6)) != ESP_OK) {
        ets_printf("CALIB_ERR: set BSSID %d\n", (int)err);
        any_err = true;
    }

    /* Medium-1 fix: make pp and pca static to reduce stack pressure in save task.
     * Safe — hd_calib_save() is only ever called from the single hd_save_task
     * (or from hd_checkpoint() which is a user-initiated blocking call).
     * Making them static moves 2244 bytes from save-task stack to BSS. */
    /* Fix 1.3 (production review): split the critical section.
     *
     * SPRT + Platt (37 bytes): protected by spinlock — these are written
     * field-by-field in the Wi-Fi RX task (finalise_*) and must be read
     * atomically.  Hold time ~0.2 µs.
     *
     * PP + PCA (2,244 bytes): copied OUTSIDE the critical section.  These
     * arrays change very slowly (EMA alpha 0.001–0.005), so a torn read of
     * one frame is cosmetically imperfect but functionally harmless.  The
     * previous version held interrupts disabled for ~15 µs to copy all of
     * this, which on single-core ESP32-C6 risks interrupt starvation.       */
    static pp_blob_t pp;
    static pca_blob_t pca;

    /* ---- Small structs: critical-section snapshot ----------------------- */
    hd_sprt_params_t sprt_snap;
    hd_platt_t       platt_snap;
    taskENTER_CRITICAL(&g_sprt_platt_mux);
    memcpy(&sprt_snap,  &g_sprt_params, sizeof(sprt_snap));
    memcpy(&platt_snap, &g_platt,       sizeof(platt_snap));
    taskEXIT_CRITICAL(&g_sprt_platt_mux);

    /* ---- Large arrays: copied outside critical section ------------------- */
    memcpy(pp.amp_base, hd_pp_amp_base, sizeof(hd_pp_amp_base));
    memcpy(pp.mad_ema,  hd_pp_mad_ema,  sizeof(hd_pp_mad_ema));
    memcpy(pca.W,  hd_pca_W,  sizeof(hd_pca_W));
    memcpy(pca.mu, hd_pca_mu, sizeof(hd_pca_mu));
    pca.fc = hd_pca_frame_count;

    if ((err = nvs_set_blob(h, KEY_PP, &pp, sizeof(pp_blob_t))) != ESP_OK) {
        ets_printf("CALIB_ERR: set PP %d\n", (int)err);
        any_err = true;
    }

    if ((err = nvs_set_blob(h, KEY_PCA, &pca, sizeof(pca_blob_t))) != ESP_OK) {
        ets_printf("CALIB_ERR: set PCA %d\n", (int)err);
        any_err = true;
    }

    if ((err = nvs_set_blob(h, KEY_PLATT, &platt_snap, sizeof(hd_platt_t))) != ESP_OK) {
        ets_printf("CALIB_ERR: set PLATT %d\n", (int)err);
        any_err = true;
    }

    if ((err = nvs_set_blob(h, KEY_SPRT, &sprt_snap, sizeof(hd_sprt_params_t))) != ESP_OK) {
        ets_printf("CALIB_ERR: set SPRT %d\n", (int)err);
        any_err = true;
    }

    /* Medium-1 fix: only mark valid if every blob write succeeded.
     * If any blob failed (e.g. NVS full), leave KEY_VALID at its previous
     * value rather than marking a partially-written dataset as good.      */
    if (!any_err) {
        nvs_set_u8(h, KEY_VALID, 1);
    } else {
        ets_printf("CALIB_ERR: partial write — KEY_VALID not updated\n");
    }

    if ((err = nvs_commit(h)) != ESP_OK)
        ets_printf("CALIB_ERR: commit %d\n", (int)err);

    nvs_close(h);
    if (s_save_mux) { xSemaphoreGive(s_save_mux); }
}

void hd_calib_invalidate(void)
{
    nvs_handle_t h;
    if (!nvs_open_rw(&h)) return;
    nvs_set_u8(h, KEY_VALID, 0);
    /* M-9 fix: check nvs_commit return value */
    esp_err_t err = nvs_commit(h);
    if (err != ESP_OK) {
        ets_printf("CALIB_ERR: invalidate commit failed %d — stale data may persist\n", (int)err);
    }
    nvs_close(h);
    s_is_warm = false;
    ets_printf("CALIB: invalidated\n");
}

bool hd_calib_is_warm(void) { return s_is_warm; }

void hd_calib_set_factory_reset_flag(void)
{
    nvs_handle_t h;
    if (!nvs_open_rw(&h)) {
        ets_printf("CALIB_ERR: cannot set factory reset flag\n");
        return;
    }
    nvs_set_u8(h, KEY_FRESET, 1);
    nvs_commit(h);
    nvs_close(h);
    ets_printf("CALIB: factory reset flag set — will cold start on next boot\n");
}
