/**
 * @file hd_subcarrier.c
 * @brief Fisher-score subcarrier selection — HT20/HT40 auto-adaptive.
 *
 * Arrays sized to HD_N_SC_MAX (116).  The active count n_sc is passed
 * at runtime so HT20 (56) and HT40 (116) frames are both handled.
 * Fisher scoring and mask selection always cover only the active SCs.
 * Output is always exactly HD_SC_N_SELECT = 32 subcarriers.
 */
#include "hd_subcarrier.h"
#include <stdio.h>
#include "hd_config.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "rom/ets_sys.h"
#include <string.h>
#include <math.h>
#include <stdlib.h>

typedef struct {
    float mu_fast;
    float mu_slow;
    float var_slow;
    float count;
} sc_ema_t;

/* Arrays sized to MAX so the same memory serves HT20 and HT40 */
static sc_ema_t s_emp[HD_N_SC_MAX];
static sc_ema_t s_occ[HD_N_SC_MAX];

static uint8_t  s_mask[HD_N_SC_MAX];
static uint8_t  s_ordered[HD_SC_N_SELECT];
static float    s_fisher[HD_N_SC_MAX];
static bool     s_mask_valid  = false;
static int      s_active_n_sc = HD_N_SC_HT20;  /* updated on first frame */
static uint32_t s_mask_nvs_hash = 0;  /* simple hash to skip identical NVS writes */
/* C-3 fix: NVS writes must not happen from the Wi-Fi RX task.
 * hd_sc_recompute_mask() sets this flag; the save task calls hd_sc_flush_save(). */
static volatile bool s_sc_save_pending = false;

/* Guard: only load NVS mask once at first hd_sc_init() call (first boot).
 * On subsequent calls (Wi-Fi reconnect), mask and order arrays are preserved
 * in RAM so we skip the NVS read and the EMA reset that would discard
 * accumulated Fisher scores. */
static bool s_nvs_mask_loaded = false;

/* RSSI shift debounce: require HD_SC_RSSI_SHIFT_MIN_FRAMES consecutive frames
 * above the threshold before actually resetting the mask. Prevents transient
 * power-supply or heater-motor interference from wiping learned state. */
#define HD_SC_RSSI_SHIFT_THRESH    6.0f   /* dB                                 */
/* Fix 3.5: increased from 5 to 30 frames (~0.3 s at 100 fps).  The previous
 * 5-frame debounce was too short — a person walking past the router or brief
 * multi-path fluctuations could trigger a mask reset, discarding learned
 * Fisher scores.  30 frames requires a sustained shift, consistent with a
 * genuine channel change (e.g. router power management, channel switch).    */
#define HD_SC_RSSI_SHIFT_MIN_FRAMES 30
static int s_rssi_shift_cnt = 0;

/* Fix 3.5: dual-speed RSSI tracking.
 * s_rssi_ema (alpha 0.005): slow baseline for long-term level tracking.
 * s_rssi_fast (alpha 0.10):  faster reference for shift detection.
 * Comparing instantaneous RSSI against the slow 0.005 EMA caused false shift
 * detections during gradual power changes — the EMA lagged so far behind
 * that the gap eventually exceeded the threshold.  The fast EMA tracks the
 * actual level within ~10 frames, so only genuine step-changes trigger.     */
static float    s_rssi_ema  = -65.0f;
static float    s_rssi_fast = -65.0f;
#define HD_SC_RSSI_EMA_SLOW   0.005f
#define HD_SC_RSSI_EMA_FAST   0.10f
static bool     s_rssi_init = false;

#define KEY_MASK "sc_mask"
#define KEY_ORD  "sc_order"

static void apply_default_mask(void)
{
    int n    = s_active_n_sc;
    int half = (n - HD_SC_N_SELECT) / 2;
    if (half < 0) half = 0;
    memset(s_mask, 0, sizeof(s_mask));
    for (int i = 0; i < HD_SC_N_SELECT && (half + i) < n; i++) {
        s_mask[half + i] = 1;
        s_ordered[i]     = (uint8_t)(half + i);
    }
    s_mask_valid = false;
}

static uint32_t mask_hash(void)
{
    uint32_t h = 0x811c9dc5u;
    for (int i = 0; i < HD_SC_N_SELECT; i++)
        h = (h ^ (uint32_t)s_ordered[i]) * 0x01000193u;
    return h;
}

static void nvs_save_mask(void)
{
    nvs_handle_t h;
    if (nvs_open(HD_NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_blob(h, KEY_MASK, s_mask,    sizeof(s_mask));
    nvs_set_blob(h, KEY_ORD,  s_ordered, sizeof(s_ordered));
    nvs_commit(h); nvs_close(h);
}

static bool nvs_load_mask(void)
{
    nvs_handle_t h;
    if (nvs_open(HD_NVS_NS, NVS_READONLY, &h) != ESP_OK) return false;
    size_t sz = sizeof(s_mask);
    bool ok = (nvs_get_blob(h, KEY_MASK, s_mask, &sz) == ESP_OK);
    if (ok) { sz = sizeof(s_ordered); ok = (nvs_get_blob(h, KEY_ORD, s_ordered, &sz) == ESP_OK); }
    nvs_close(h);
    return ok;
}

/* H-7 note: s_sort_scores is a temporary pointer used only during hd_sc_recompute_mask().
 * hd_sc_recompute_mask() is called exclusively from the 1-second window flush
 * inside wifi_csi_rx_cb, which runs on the single Wi-Fi receive task.
 * It is NOT safe to call hd_sc_recompute_mask() from any other task.
 * TODO: replace with qsort_r() when available in ESP-IDF toolchain. */
static float *s_sort_scores = NULL;

static int cmp_fisher_desc(const void *a, const void *b)
{
    float fa = s_sort_scores[*(const uint8_t *)a];
    float fb = s_sort_scores[*(const uint8_t *)b];
    return (fa < fb) ? 1 : (fa > fb) ? -1 : 0;
}

void hd_sc_init(void)
{
    hd_sc_reset();
    if (!s_nvs_mask_loaded) {
        /* First call only: load mask from NVS (or apply default).
         * On reconnects hd_sc_reset() clears EMAs but the mask/order arrays
         * loaded here are intentionally preserved across reconnects. */
        if (!nvs_load_mask()) {
            apply_default_mask();
            ets_printf("SC: default mask (n_sc=%d)\n", s_active_n_sc);
        } else {
            s_mask_valid = true;
            ets_printf("SC: NVS mask loaded\n");
        }
        s_nvs_mask_loaded = true;
    } else {
        ets_printf("SC: reconnect — mask preserved, EMA reset\n");
    }
}

void hd_sc_reset(void)
{
    memset(s_emp,    0, sizeof(s_emp));
    memset(s_occ,    0, sizeof(s_occ));
    memset(s_fisher, 0, sizeof(s_fisher));
    s_rssi_init = false;  /* re-bootstrap both RSSI EMAs on next frame */
}

void hd_sc_rssi_update(float rssi)
{
    if (!s_rssi_init) { s_rssi_ema = rssi; s_rssi_fast = rssi; s_rssi_init = true; return; }
    /* Fix 3.5: compare instantaneous RSSI against the fast-tracking EMA
     * instead of the very slow 0.005 EMA.  The fast EMA converges within
     * ~10 frames, so only genuine step-changes (router power management,
     * channel switch) produce a sustained gap above the threshold.
     * The slow EMA is still maintained for long-term level tracking.       */
    float ref = s_rssi_fast;
    s_rssi_ema  += HD_SC_RSSI_EMA_SLOW * (rssi - s_rssi_ema);
    s_rssi_fast += HD_SC_RSSI_EMA_FAST * (rssi - s_rssi_fast);
    if (fabsf(rssi - ref) > HD_SC_RSSI_SHIFT_THRESH) {
        s_rssi_shift_cnt++;
        if (s_rssi_shift_cnt >= HD_SC_RSSI_SHIFT_MIN_FRAMES) {
            /* Sustained shift — genuine channel change or strong interference */
            printf("SC: RSSI shift %.1f dB sustained %d frames, resetting mask\n",
                   (double)fabsf(rssi - ref), s_rssi_shift_cnt);
            apply_default_mask();
            hd_sc_reset();
            s_rssi_shift_cnt = 0;
        }
    } else {
        s_rssi_shift_cnt = 0;  /* transient spike — reset debounce counter */
    }
}

void hd_sc_frame_update(const float *amp_sc, bool occupied, int n_sc)
{
    /* Update only the SCs that are active in this frame */
    if (n_sc > HD_N_SC_MAX) n_sc = HD_N_SC_MAX;
    /* Track active count so default mask and Fisher scoring cover the right range */
    if (n_sc != s_active_n_sc) {
        /* Mode change (HT20↔HT40): reset statistics and mask */
        s_active_n_sc = n_sc;
        memset(s_emp, 0, sizeof(s_emp));
        memset(s_occ, 0, sizeof(s_occ));
        apply_default_mask();
        ets_printf("SC: mode change, reset n_sc=%d\n", n_sc);
    }

    sc_ema_t *cls = occupied ? s_occ : s_emp;
    for (int k = 0; k < n_sc; k++) {
        float x   = amp_sc[k];
        float err = x - cls[k].mu_slow;
        cls[k].mu_fast  += HD_SC_EMA_FAST * (x   - cls[k].mu_fast);
        cls[k].mu_slow  += HD_SC_EMA_SLOW * err;
        cls[k].var_slow += HD_SC_EMA_SLOW * (err * err - cls[k].var_slow);
        if (cls[k].count < 1e6f) cls[k].count += 1.0f;
    }
}

void hd_sc_recompute_mask(void)
{
    int n = s_active_n_sc;
    if (s_emp[0].count < HD_SC_MIN_FRAMES_PER_CLASS ||
        s_occ[0].count < HD_SC_MIN_FRAMES_PER_CLASS) {
        printf("SC: not enough data (emp=%.0f occ=%.0f n_sc=%d)\n",
                   (double)s_emp[0].count, (double)s_occ[0].count, n);
        return;
    }

    uint8_t idx[HD_N_SC_MAX];
    for (int k = 0; k < n; k++) {
        float dm   = s_occ[k].mu_slow - s_emp[k].mu_slow;
        float den  = s_occ[k].var_slow + s_emp[k].var_slow + 1e-4f;
        float stab = 1.0f / (1.0f + s_emp[k].var_slow * 10.0f);
        s_fisher[k] = (dm * dm / den) * stab;
        idx[k]      = (uint8_t)k;
    }

    s_sort_scores = s_fisher;
    qsort(idx, n, 1, cmp_fisher_desc);
    s_sort_scores = NULL;

    /* Cap selection to min(HD_SC_N_SELECT, n) */
    int sel = HD_SC_N_SELECT < n ? HD_SC_N_SELECT : n;
    memset(s_mask, 0, sizeof(s_mask));
    for (int i = 0; i < sel; i++) {
        s_ordered[i]   = idx[i];
        s_mask[idx[i]] = 1;
    }
    s_mask_valid = true;
    uint32_t new_hash = mask_hash();
    if (new_hash != s_mask_nvs_hash) {
        /* Update hash immediately to prevent duplicate save requests if
         * hd_sc_recompute_mask() fires again before the save task runs. */
        s_mask_nvs_hash = new_hash;
        s_sc_save_pending = true;   /* save task calls hd_sc_flush_save() */
    }
    printf("SC: mask updated n_sc=%d top=SC%u(%.3f) low=SC%u(%.3f)\n",
               n, idx[0], (double)s_fisher[idx[0]],
               idx[sel-1], (double)s_fisher[idx[sel-1]]);
}

void hd_sc_apply_mask(const float *amp_sc, float *out, int n_sc)
{
    for (int i = 0; i < HD_SC_N_SELECT; i++) {
        int k = (int)s_ordered[i];
        /* Guard: if mask was built for fewer SCs than current frame, clamp */
        out[i] = (k < n_sc) ? amp_sc[k] : 0.0f;
    }
}

bool  hd_sc_mask_is_valid(void)     { return s_mask_valid; }
float hd_sc_fisher_score(int k)     { return (k>=0&&k<HD_N_SC_MAX)?s_fisher[k]:0.0f; }

bool hd_sc_save_pending(void) { return s_sc_save_pending; }

void hd_sc_flush_save(void)
{
    /* Only call from a task context — nvs_commit() blocks ~10-50 ms. */
    if (!s_sc_save_pending) return;
    nvs_save_mask();
    s_sc_save_pending = false;
}
