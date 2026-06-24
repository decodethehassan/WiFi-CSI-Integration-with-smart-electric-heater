/**
 * @file hd_detect.c
 * @brief CSI occupancy detection — Version 5.
 *
 * Pipeline:
 *   - HT20/HT40 auto-detection (runtime frame-width adaptive)
 *   - Hampel preprocessing + phase sanitization
 *   - Fisher subcarrier selection (dual EMA, stability-weighted)
 *   - Rank-2 streaming PCA background model
 *   - CSI amplitude ratio (hardware noise cancellation)
 *   - Doppler DFT (breathing + micro-motion detection)
 *   - Allan variance discriminant (stationarity feature)
 *   - Student-t SPRT with temporal guard + spike veto
 *   - Automatic install calibration (no user action)
 *   - Production logging flag (HD_LOG_VERBOSE)
 *
 * M(t) hybrid score (weights sum to 1.0):
 * M(t) = 0.23×motionz + 0.28×Eres + 0.18×spread + 0.14×doppler + 0.10×ratio + 0.07×allan
 *
 * Public API: UNCHANGED from original.
 */

#include "hd_detect.h"
#include "hd_config.h"
#include "hd_preprocess.h"
#include "hd_phase.h"
#include "hd_subcarrier.h"
#include "hd_bg_pca.h"
#include "hd_doppler.h"
#include "hd_csi_ratio.h"
#include "hd_calibration.h"
#include "hd_decision.h"
#include "hd_sprt.h"
#include "hd_allan.h"
#include "hd_install_calib.h"
#include "hd_model.h"
#include "lr_model.h"

#include "esp_system.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_sntp.h"
#include "rom/ets_sys.h"
#include "esp_csi_gain_ctrl.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>
#include <math.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdatomic.h>

/* ==========================================================================
 * COMPILE-TIME CONFIGURATION
 * ========================================================================== */
#define CONFIG_FORCE_GAIN     0
#if CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32C3 || \
    CONFIG_IDF_TARGET_ESP32C5 || CONFIG_IDF_TARGET_ESP32C6 || \
    CONFIG_IDF_TARGET_ESP32C61
/* Fix 2.2: renamed from CONFIG_GAIN_CONTROL — the CONFIG_ prefix is reserved
 * for Kconfig-generated symbols in ESP-IDF.  Using HD_ prefix avoids silent
 * overrides if an integrator adds an unrelated CONFIG_GAIN_CONTROL symbol. */
#define HD_GAIN_CONTROL 1
#endif
/* L-1 fix: use #ifndef to avoid redefinition across files */
#ifndef ESP_IF_WIFI_STA
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
#define ESP_IF_WIFI_STA ESP_MAC_WIFI_STA
#endif
#endif

/* ---- NVS save task notification bits (C-2, C-3) ------------------------ */
#define HD_SAVE_BIT_CALIB  (1UL << 0)   /* request hd_calib_save()     */
#define HD_SAVE_BIT_MASK   (1UL << 1)   /* request hd_sc_flush_save()  */

/* ---- Build-mode logging control ----------------------------------------- */
/* Set HD_LOG_VERBOSE 0 for production firmware. Suppresses per-frame MOTION
 * lines and per-second PRESENCE4_STATUS lines that flood the UART.
 * PRES6 transitions, PERF5 snapshots, and calibration events are always
 * logged since they are infrequent and operationally important.           */
/* HD_LOG_VERBOSE comes from Kconfig (Component config → HD Detect).
 * Set via menuconfig or add CONFIG_HD_LOG_VERBOSE=n to sdkconfig.defaults
 * for production builds. Falls back to 1 (verbose) if Kconfig not available. */
#ifdef CONFIG_HD_LOG_VERBOSE
#define HD_LOG_VERBOSE CONFIG_HD_LOG_VERBOSE
#else
#define HD_LOG_VERBOSE 1
#endif

/* Hybrid score weights (must sum to 1.0) */
#define M_W_MOTIONZ   0.23f
#define M_W_ERES      0.28f
#define M_W_SPREAD    0.18f
#define M_W_DOPPLER   0.14f
#define M_W_RATIO     0.10f
#define M_W_ALLAN     0.07f  /* Allan discriminant weight — sums to 1.00 */

/* Adaptive normalisation */
#define MOTION_EMA_ALPHA   0.15f
#define BASELINE_BETA      0.01f
#define BASELINE_EPS       1e-3f
#define ERES_EMA_ALPHA     0.15f
#define ERES_BASE_BETA     0.01f
#define ERES_BASE_EPS      1e-6f
#define SPREAD_EMA_ALPHA   0.15f
#define SPREAD_BASE_BETA   0.01f
#define SPREAD_BASE_EPS    1e-4f
#define DOP_EMA_ALPHA      0.20f
#define DOP_BASE_BETA      0.02f
#define DOP_BASE_EPS       1e-6f

/* Fix 2.1: Clamp adaptive z-score output to prevent explosive spikes after
 * long stable periods when the running variance has shrunk to near-eps.
 * ±8 corresponds to an event well beyond any plausible signal; anything
 * larger is noise or a measurement artefact.                              */
#define ADAPTIVE_Z_MAX     8.0f

#define SCALE_1K(x)        ((int32_t)lrintf((x) * 1000.0f))
#ifdef CONFIG_HD_MOTION_PRINT_DIV
#define MOTION_PRINT_DIV   CONFIG_HD_MOTION_PRINT_DIV
#else
#define MOTION_PRINT_DIV   1
#endif

/* Maintenance periods */
#define SC_RECOMPUTE_S   HD_SC_RECOMPUTE_PERIOD_S
#ifdef CONFIG_HD_CALIB_SAVE_INTERVAL_S
#define CALIB_SAVE_S     CONFIG_HD_CALIB_SAVE_INTERVAL_S
#else
#define CALIB_SAVE_S     7200  /* matches Kconfig default */
#endif

/* Performance */
#define P5_ENABLE          1
#define P5_LOG_PERIOD_MS   5000
#define P5_WARN_US         200000
#define P5_WARN_COOLDOWN_MS 30000  /* max one PERF5_WARN log per 30 s */
#define P5_EMA_ALPHA       0.10f
#define CSI_RATE_LOG_MS    1000

#define WIN_PERIOD_MS   1000
#define W5_LEN          5
#define W20_LEN         20

/* ==========================================================================
 * STATE
 * H-4 fix: use _Atomic for variables accessed across task boundaries.
 * ========================================================================== */
static atomic_bool    s_hd_running  = false;
static atomic_bool    s_hd_occupied = false;
/* Fix 4.4 note: these function pointers are written once (before hd_start)
 * and read from the Wi-Fi RX task.  On 32-bit ESP32 targets, aligned pointer
 * writes are naturally atomic. volatile prevents compiler caching.  Using
 * _Atomic on function-pointer typedefs is avoided due to portability concerns
 * with some GCC versions; volatile is sufficient for the actual use pattern. */
static volatile hd_cb_t       s_hd_cb      = NULL;
static volatile hd_event_cb_t s_event_cb   = NULL;
static uint8_t        s_ap_bssid[6] = {0};
static bool           s_have_bssid  = false;

/* M-2 fix: debug-mode reentrancy check for CSI callback */
#ifndef NDEBUG
static atomic_int     s_csi_cb_depth = 0;
#endif

/* C-2/C-3: dedicated low-priority task for all NVS writes.
 * Created once in hd_start(); remains alive for the device lifetime.
 * Never call hd_calib_save() or hd_sc_flush_save() from the Wi-Fi RX task. */
static TaskHandle_t   s_save_task_handle = NULL;

/* ==========================================================================
 * NIGHT MODE STATE
 * ========================================================================== */
/* H-4 fix: use _Atomic for cross-task access. */
static atomic_bool     s_night_enabled   = false;
static atomic_uint     s_night_start_min = 22 * 60;
static atomic_uint     s_night_end_min   =  7 * 60;

/* Returns the current hour_of_day (0-23) ONLY when night mode is enabled,
 * SNTP has successfully synchronised the system clock, AND the current time
 * is within the configured night window. Returns -1 in all other cases so
 * downstream code (SPRT, calibration) treats it as "not night".
 *
 * Using sntp_get_sync_status() instead of a hardcoded year threshold means:
 *   - No constant to maintain across firmware versions.
 *   - Automatically resumes as soon as SNTP completes after a reconnect —
 *     if the heater was offline for hours and then reconnects, night mode
 *     picks up correctly on the very next 1-second window flush after SNTP
 *     returns SNTP_SYNC_STATUS_COMPLETED, with no extra code required.
 *
 * Requirement: the outer firmware must initialise and start SNTP (e.g. via
 * esp_netif_sntp_init / sntp_setservername + sntp_init) before or shortly
 * after Wi-Fi connects.  This module never calls sntp_init itself.        */
static int night_get_hour_of_day(void)
{
    if (!atomic_load(&s_night_enabled)) return -1;
    /* SNTP not yet synced — clock cannot be trusted */
    if (sntp_get_sync_status() != SNTP_SYNC_STATUS_COMPLETED) return -1;
    time_t now = time(NULL);
    struct tm tm_info;
    localtime_r(&now, &tm_info);
    /* Read window atomically */
    uint32_t start = atomic_load(&s_night_start_min);
    uint32_t end   = atomic_load(&s_night_end_min);
    uint32_t cur   = (uint32_t)(tm_info.tm_hour * 60 + tm_info.tm_min);
    bool in_window;
    if (start > end) {
        /* Window spans midnight e.g. 22:00–07:00 */
        in_window = (cur >= start || cur < end);
    } else {
        /* Window does not span midnight e.g. 01:00–06:00 */
        in_window = (cur >= start && cur < end);
    }
    return in_window ? tm_info.tm_hour : -1;
}

/* Clock validity check used by hd_night_mode_status().
 * Returns true only once SNTP has completed at least one sync. */
static bool night_clock_valid(void)
{
    return (sntp_get_sync_status() == SNTP_SYNC_STATUS_COMPLETED);
}

/* Motion pipeline */
static int16_t s_prev_bins[HD_N_BINS_RAW_MAX];  /* sized to HT40 max */
static bool    s_prev_valid     = false;
static float   s_motion_ema     = 0.0f, s_base_mean  = 0.0f, s_base_var  = 1.0f;
static float   s_eres_ema       = 0.0f, s_eres_base_mean = 0.0f, s_eres_base_var = 1.0f;
static float   s_spread_ema     = 0.0f, s_spread_base_mean = 0.0f, s_spread_base_var = 1.0f;
static float   s_dop_ema        = 0.0f, s_dop_base_mean = 0.0f, s_dop_base_var = 1.0f;

/* M-1 note: s_seq is uint32_t. At 100 CSI frames/s it wraps after ~497 days.
 * After wraparound:
 *   - s_seq < 100 (gain recording) never re-fires — s_gain_baseline_set remains
 *     true from the original trigger so no re-acquisition is needed. Safe.
 *   - s_seq == 100 (gain baseline latch) never re-fires. Same reason. Safe.
 *   - s_seq % MOTION_PRINT_DIV: modulo of a wrapped uint32_t is always correct. Safe.
 * No code change required. */
static uint32_t s_seq             = 0;
static bool     s_headers_printed = false;
/* Warmup: suppress decisions until pipeline has seen enough packets */
#define HD_WARMUP_PKT_COUNT  100
static uint32_t s_warmup_pkt_count = 0;
static bool     s_warmup_done      = false;
static uint8_t  s_agc_gain = 0;
static int8_t   s_fft_gain = 0;
static uint8_t  s_gain_ab  = 0;   /* AGC gain baseline — reset on reconnect */
static int8_t   s_gain_fb  = 0;   /* FFT gain baseline */
static bool     s_gain_baseline_set = false;

/* Maintenance counters */
static int s_sc_cnt   = 0;
static int s_save_cnt = 0;

/* CSI rate */
static uint32_t s_csi_cnt = 0, s_rate_last = 0, s_rate_max = 0;
static int64_t  s_rate_t0 = 0;

/* Perf */
static int64_t  s_p5_last = 0;
static uint32_t s_p5_last_us = 0, s_p5_max_us = 0;
static float    s_p5_ema = 0.0f;
static int64_t  s_p5_warn_last = 0;  /* timestamp of last PERF5_WARN — rate limited */

/* 1-second window */
typedef struct {
    int64_t start_us;
    int32_t count;
    float   mz_mean, mz_m2, mz_max, rssi_mean;
    float   eres_z_mean, spread_z_mean, dop_z_mean, ratio_z_mean;
    float   phase_var_mean, coherence_mean, allan_D_mean;
} win_acc_t;

static win_acc_t s_win = {0};

typedef struct {
    int   len, idx, fill;
    float mean_buf[W20_LEN], var_buf[W20_LEN];
    float sum_mean, sum_var;
    /* L-3 fix: sumsq_mean and sumsq_var were computed on every push but never
     * read anywhere. Removed to eliminate dead multiplications at 100 fps.  */
} ring_t;

static ring_t s_r5  = { .len = W5_LEN  };
static ring_t s_r20 = { .len = W20_LEN };

/* Legacy P4 */
#define P4_STATUS_MS  1000
#define P4_COOL_MS    3000
#define P4_TH_ON      400
#define P4_TH_OFF     300
#define P4_K_ON       3
#define P4_K_OFF      5
#define P4_N          5
typedef enum { P4_EMPTY=0, P4_OCC=1 } p4_t;
static p4_t s_p4=P4_EMPTY; static int s_on=0, s_off=0;
static int64_t s_p4_chg=0, s_p4_stat=0;
static uint16_t s_ph[P4_N]; static int s_pi=0, s_pf=0;

/* ==========================================================================
 * UTILITIES
 * ========================================================================== */
static inline int64_t now_us(void)       { return esp_timer_get_time(); }
static inline int64_t us_to_ms(int64_t u){ return u / 1000; }

static inline float adaptive_z(float val, float *ema, float *bm, float *bv,
                                float alpha, float beta, float eps)
{
    *ema += alpha * (val - *ema);
    float err = *ema - *bm;
    *bm  += beta * err;
    *bv  += beta * (err*err - *bv);
    float z = (*ema - *bm) / sqrtf(*bv + eps);
    /* Fix 2.1: clamp z-score to prevent explosive spikes.  After long stable
     * periods *bv converges toward eps, making the denominator ~sqrt(eps).
     * A modest disturbance then produces z-scores of 30–50× which can
     * overwhelm the SPRT guards.  Clamping to ±8 prevents this.           */
    if (z >  ADAPTIVE_Z_MAX) z =  ADAPTIVE_Z_MAX;
    if (z < -ADAPTIVE_Z_MAX) z = -ADAPTIVE_Z_MAX;
    return z;
}

static inline void rmean(float *m, float v, int n)
    { *m += (v - *m) / (float)n; }

static void ring_reset(ring_t *r)
{
    memset(r->mean_buf,0,sizeof(r->mean_buf));
    memset(r->var_buf, 0,sizeof(r->var_buf));
    r->idx=r->fill=0; r->sum_mean=r->sum_var=0.0f;
}

static void ring_push(ring_t *r, float mv, float vv)
{
    if (r->fill==r->len) {
        float om=r->mean_buf[r->idx], ov=r->var_buf[r->idx];
        r->sum_mean-=om;
        r->sum_var -=ov;
    } else r->fill++;
    r->mean_buf[r->idx]=mv; r->var_buf[r->idx]=vv;
    r->sum_mean+=mv;
    r->sum_var +=vv;
    if(++r->idx>=r->len) {
        r->idx=0;
        /* Fix 4.2: recompute sums from scratch once per full ring cycle to
         * eliminate accumulated floating-point rounding error from the
         * incremental add-subtract scheme. Cost: 5 or 20 additions every
         * 5 or 20 seconds respectively — completely negligible.            */
        float sm=0.0f, sv=0.0f;
        for(int i=0;i<r->fill;i++){ sm+=r->mean_buf[i]; sv+=r->var_buf[i]; }
        r->sum_mean=sm; r->sum_var=sv;
    }
}
static float rmom(const ring_t *r){ return r->fill>0?r->sum_mean/(float)r->fill:0.0f; }
static float rmov(const ring_t *r){ return r->fill>0?r->sum_var /(float)r->fill:0.0f; }

static void win_reset(int64_t t)
{
    s_win.start_us=t; s_win.count=0;
    s_win.mz_mean=s_win.mz_m2=s_win.eres_z_mean=s_win.spread_z_mean=0.0f;
    s_win.dop_z_mean=s_win.ratio_z_mean=s_win.phase_var_mean=s_win.coherence_mean=s_win.allan_D_mean=0.0f;
    s_win.mz_max=-1e9f; s_win.rssi_mean=0.0f;
}

/* ==========================================================================
 * CSV HEADERS
 * ========================================================================== */
static void print_headers_once(void)
{
    if (s_headers_printed) return;
    s_headers_printed = true;
    ets_printf("HDR_MOTION,type,seq,mac,rssi,nf,fft,agc,ch,ts,"
               "raw_x1k,ema_x1k,bmean_x1k,bvar_x1k,mz_x1k\n");
    ets_printf("HDR_ML,type,ts,ph,rule,lr,"
               "f0,f1,f2,f3,f4,f5,f6,f7,f8,"
               "M_x1k,eres_x1k,spread_x1k,breath_x1k,micro_x1k,"
               "phase_x1k,coh_x1k,ratio_x1k\n");
    ets_printf("HDR_PROTO,type,env,step,id,label,remain_s,ts\n");
    ets_printf("HDR_P4,type,ts,state,reason,avg_x1k,raw_x1k\n");
    ets_printf("HDR_PRES6,type,ts,state_reason,val,detail\n");
    ets_printf("HDR_ICAL,type,ts,phase,progress,occ_n\n");
    ets_printf("HDR_CSI_RATE,type,ts,cbps,max\n");
    ets_printf("HDR_P5,type,ts,us,max,ema10,heap,minh,large,hwm,cbps\n");
}

/* ==========================================================================
 * LEGACY P4
 * ========================================================================== */
static inline void p4_reset_prob(void){ memset(s_ph,0,sizeof(s_ph)); s_pi=s_pf=0; }
static inline uint16_t p4_avg(uint16_t p)
{
    s_ph[s_pi]=p; s_pi=(s_pi+1)%P4_N; if(s_pf<P4_N)s_pf++;
    uint32_t s=0; for(int i=0;i<s_pf;i++)s+=s_ph[i]; return(uint16_t)(s/(uint32_t)s_pf);
}
static void p4_step(uint64_t ts, int pr, int pa)
{
    int64_t t=now_us();
    if(!s_p4_stat)s_p4_stat=t;
    if(us_to_ms(t-s_p4_stat)>=P4_STATUS_MS){
#if HD_LOG_VERBOSE
        ets_printf("PRESENCE4_STATUS,%llu,%d,%d,%d\n",(unsigned long long)ts,(int)s_p4,pa,pr);
#endif
        s_p4_stat=t;
    }
    if(s_p4_chg&&us_to_ms(t-s_p4_chg)<P4_COOL_MS)return;
    if(s_p4==P4_EMPTY){
        if(pa>=P4_TH_ON)s_on++;else s_on=0;
        if(s_on>=P4_K_ON){s_p4=P4_OCC;s_on=s_off=0;s_p4_chg=t;
            /* PRESENCE4 transitions logged regardless of HD_LOG_VERBOSE — infrequent */
            ets_printf("PRESENCE4,%llu,1,1,%d,%d\n",(unsigned long long)ts,pa,pr);}
    }else{
        if(pa<=P4_TH_OFF)s_off++;else s_off=0;
        if(s_off>=P4_K_OFF){s_p4=P4_EMPTY;s_on=s_off=0;s_p4_chg=t;
            ets_printf("PRESENCE4,%llu,0,2,%d,%d\n",(unsigned long long)ts,pa,pr);}
    }
}

/* ==========================================================================
 * PERF EMITTER
 * ========================================================================== */
static void p5_emit(uint64_t ts)
{
#if P5_ENABLE
    float le, lx; int st; bool bh;
    hd_decision_get_debug(&le, &lx, &st, &bh);
    hd_ical_state_t ics = hd_ical_get_state();
    int corr_h; bool spk_v;
    hd_sprt_get_guard_state(&corr_h, &spk_v);
    /* Note (3.3): g_sprt_params.mu_e / mu_o are read without the spinlock here.
     * Individual 32-bit aligned float reads are atomic on RISC-V.  The only
     * risk is reading mu_e from before an update and mu_o from after — a
     * cosmetic inconsistency in a diagnostic log line, not a functional issue.
     * Taking the spinlock here would disable interrupts inside a printf chain
     * (several µs) for no functional benefit.                                */
    printf("PRES6_DBG,%llu,stage=%d,le=%.2f,lx=%.2f,breath=%d,"
               "Be=%.2f,Bx=%.2f,mu_e=%.3f,mu_o=%.3f,"
               "corr=%d,spike=%d,allan_D=%.2f\n",
               (unsigned long long)ts, st,
               (double)le, (double)lx, (int)bh,
               (double)hd_sprt_B_entry(), (double)hd_sprt_B_exit(),
               (double)g_sprt_params.mu_e, (double)g_sprt_params.mu_o,
               corr_h, (int)spk_v, (double)s_win.allan_D_mean);
    printf("ICAL_STATUS,%llu,state=%d,prog=%.2f,occ_n=%d\n",
               (unsigned long long)ts, (int)ics,
               (double)hd_ical_empty_progress(),
               hd_ical_occ_sample_count());
    uint32_t heap  = esp_get_free_heap_size();
    uint32_t minh  = esp_get_minimum_free_heap_size();
    uint32_t large = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
    uint32_t hwm   = (uint32_t)uxTaskGetStackHighWaterMark(NULL)*sizeof(StackType_t);
    printf("PERF5,%llu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu\n",
               (unsigned long long)ts,
               (unsigned long)s_p5_last_us,(unsigned long)s_p5_max_us,
               (unsigned long)(uint32_t)(s_p5_ema*10.0f),
               (unsigned long)heap,(unsigned long)minh,
               (unsigned long)large,(unsigned long)hwm,
               (unsigned long)s_rate_last);
#endif
}

/* ==========================================================================
 * NVS SAVE TASK  (C-2, C-3 fix)
 *
 * All NVS writes (hd_calib_save and hd_sc_flush_save) are dispatched here
 * via xTaskNotify so the Wi-Fi RX task is never blocked by flash erase.
 *
 * Priority must be BELOW the Wi-Fi task (typically prio 23 in IDF) and
 * below pipeline_task.  Priority 3 ensures no detection latency impact.
 *
 * Stack 3072 bytes: adequate. The large pp_blob_t (1856 B) and pca_blob_t
 * (388 B) in hd_calib_save() are now static locals (Low-1 fix), so they
 * live in BSS rather than on this task's stack. Remaining stack usage is
 * dominated by NVS internal call frames (~200–400 bytes).
 * ========================================================================== */
static void hd_save_task(void *arg)
{
    (void)arg;
    for (;;) {
        uint32_t bits = 0;
        /* Block indefinitely; notified by wifi_csi_rx_cb via xTaskNotify */
        xTaskNotifyWait(0, UINT32_MAX, &bits, portMAX_DELAY);

        if (bits & HD_SAVE_BIT_CALIB) {
            hd_calib_save();
        }
        if (bits & HD_SAVE_BIT_MASK) {
            hd_sc_flush_save();
        }
    }
}

/* ==========================================================================
 * RESET
 * ========================================================================== */
/* ==========================================================================
 * EVENT CALLBACK
 * ========================================================================== */
void hd_register_event_callback(hd_event_cb_t cb) { s_event_cb = cb; }

static void fire_event(hd_event_t ev, uint64_t ts_us)
{
    if (s_event_cb) s_event_cb(ev, ts_us);
}

static void reset_all(void)
{
    s_prev_valid=false;
    s_motion_ema=s_base_mean=0.0f; s_base_var=1.0f;
    s_eres_ema=s_eres_base_mean=0.0f; s_eres_base_var=1.0f;
    s_spread_ema=s_spread_base_mean=0.0f; s_spread_base_var=1.0f;
    s_dop_ema=s_dop_base_mean=0.0f; s_dop_base_var=1.0f;
    s_seq=0; s_headers_printed=false;
    s_warmup_pkt_count=0; s_warmup_done=false;
    s_sc_cnt=s_save_cnt=0;
    s_p4=P4_EMPTY; s_on=s_off=0; s_p4_chg=s_p4_stat=0; p4_reset_prob();
    int64_t t=now_us(); win_reset(t); ring_reset(&s_r5); ring_reset(&s_r20);
    s_csi_cnt=s_rate_last=s_rate_max=0; s_rate_t0=0;
    s_gain_ab=0; s_gain_fb=0; s_gain_baseline_set=false;
    s_p5_last=s_p5_last_us=s_p5_max_us=0; s_p5_ema=0.0f; s_p5_warn_last=0;
    atomic_store(&s_hd_occupied, false);
    hd_pp_reset(); hd_phase_reset();
    /* L-2 note: hd_sc_reset() clears EMA statistics ONLY (s_emp, s_occ, s_fisher,
     * s_rssi_init). It does NOT clear s_mask, s_ordered, or s_mask_valid — the
     * NVS-loaded mask intentionally survives reconnects and reset_all() calls.
     * Do NOT add memset(s_mask,...) here. See hd_sc_reset() in hd_subcarrier.c. */
    hd_sc_reset();
    hd_bg_pca_reset(); hd_doppler_reset(); hd_csi_ratio_reset();
    hd_allan_reset(); hd_decision_reset(); hd_sprt_init();
}

/* ==========================================================================
 * CSI CALLBACK
 * ========================================================================== */
static void wifi_csi_rx_cb(void *ctx, wifi_csi_info_t *info)
{
    (void)ctx;
    if (!atomic_load(&s_hd_running) || !info || !info->buf) return;

    /* M-2 fix: debug-mode reentrancy assertion. If this fires, the assumption
     * that the CSI callback is single-threaded has been violated. */
#ifndef NDEBUG
    int depth = atomic_fetch_add(&s_csi_cb_depth, 1);
    if (depth != 0) {
        ets_printf("FATAL: CSI callback reentrancy detected! depth=%d\n", depth + 1);
    }
#endif

    if (s_have_bssid && memcmp(info->mac, s_ap_bssid, 6) != 0) {
#ifndef NDEBUG
        atomic_fetch_sub(&s_csi_cb_depth, 1);
#endif
        return;
    }

    const wifi_pkt_rx_ctrl_t *rx = &info->rx_ctrl;

    /* ---- Rate monitor -------------------------------------------------- */
    s_csi_cnt++;
    int64_t tnow = esp_timer_get_time();
    if (!s_rate_t0) s_rate_t0 = tnow;
    if (us_to_ms(tnow - s_rate_t0) >= CSI_RATE_LOG_MS) {
        s_rate_last = s_csi_cnt;
        if (s_rate_last > s_rate_max) s_rate_max = s_rate_last;
        print_headers_once();
        ets_printf("CSI_RATE,%llu,%u,%u\n",(unsigned long long)rx->timestamp,
                   (unsigned)s_rate_last,(unsigned)s_rate_max);
        s_csi_cnt=0; s_rate_t0=tnow;
    }

    /* ---- Gain compensation -------------------------------------------- */
    float cg = 1.0f;
#if HD_GAIN_CONTROL
    esp_csi_gain_ctrl_get_rx_gain(rx, &s_agc_gain, &s_fft_gain);
    if (s_seq < 100) {
        esp_csi_gain_ctrl_record_rx_gain(s_agc_gain, s_fft_gain);
    } else if (s_seq == 100 && !s_gain_baseline_set) {
        esp_csi_gain_ctrl_get_rx_gain_baseline(&s_gain_ab, &s_gain_fb);
        s_gain_baseline_set = true;
#if CONFIG_FORCE_GAIN
        esp_csi_gain_ctrl_set_rx_force_gain(s_gain_ab, s_gain_fb);
#endif
    }
    esp_csi_gain_ctrl_get_gain_compensation(&cg, s_agc_gain, s_fft_gain);
    /* Guard against NaN/Inf from gain API — clamp to sane range */
    if (!isnormal(cg) || cg <= 0.0f || cg > 16.0f) cg = 1.0f;
#endif

    /* ---- Auto-detect HT20 / HT40 frame width ------------------------------ */
    int len = info->len;
    if (len > HD_N_BINS_RAW_MAX) len = HD_N_BINS_RAW_MAX;

    /* Determine active bin range from frame length */
    int active_bin_end  = (len >= HD_LEN_HT40_MIN) ? HD_BIN_END_HT40 : HD_BIN_END_HT20;
    int active_n_bins   = active_bin_end - HD_BIN_START;
    int active_n_sc     = active_n_bins / 2;

    /* Log mode on first frame and on mode change */
    /* s_last_mode: intentionally static so CSI_MODE is only logged on first
     * frame and on actual mode change. reset_all() does not reset it because
     * the mode is a hardware property, not detector state. */
    static int s_last_mode = 0;
    int this_mode = (len >= HD_LEN_HT40_MIN) ? 40 : 20;
    if (this_mode != s_last_mode) {
        ets_printf("CSI_MODE,HT%d,len=%d,n_sc=%d\n", this_mode, len, active_n_sc);
        s_last_mode = this_mode;
    }

    if (len < active_bin_end) {
#ifndef NDEBUG
        atomic_fetch_sub(&s_csi_cb_depth, 1);
#endif
        return;   /* frame too short for active range */
    }

    /* Static arrays: saves ~1.4 KB of Wi-Fi task stack. Safe because the
     * CSI callback is not reentrant (single Wi-Fi RX task).             */
    static int16_t cb[HD_N_BINS_RAW_MAX];
    static float   det_s[HD_N_BINS_MAX];
    static float   amp_sc_s[HD_N_SC_MAX];
    /* M-1 fix: sel was a non-static local (128 bytes on the stack per call).
     * Safe to make static — CSI callback is non-reentrant.              */
    static float   sel[HD_SC_N_SELECT];
    for (int i=0; i<len && i<HD_N_BINS_RAW_MAX; i++) cb[i]=(int16_t)(cg*(float)((int16_t)info->buf[i]));

    /* ==== Layer 1a: Phase ============================================== */
    float phase_var = hd_phase_process((const int8_t *)info->buf, NULL, active_n_sc);

    /* ==== Layer 1b: Preprocessing ====================================== */
    float sc_spread = hd_pp_process(cb, det_s, amp_sc_s, active_n_bins, active_n_sc);

    /* ==== Layer 2: Subcarrier selection ================================ */
    hd_sc_rssi_update((float)rx->rssi);
    hd_sc_apply_mask(amp_sc_s, sel, active_n_sc);
    bool stable_occ = (hd_decision_get_state() == HD_DEC_OCCUPIED);
    hd_sc_frame_update(amp_sc_s, stable_occ, active_n_sc);

    /* ==== Layer 3: PCA ================================================= */
    /* Fix 1.2: pass occupancy state so PCA freezes Oja learning during
     * sustained presence — prevents background model from absorbing human
     * signal and eroding E_res over hours of continuous occupancy.        */
    float e_res_raw = hd_bg_pca_update(sel, stable_occ);
    float e_res_z   = adaptive_z(e_res_raw,
                                  &s_eres_ema, &s_eres_base_mean, &s_eres_base_var,
                                  ERES_EMA_ALPHA, ERES_BASE_BETA, ERES_BASE_EPS);
    float spread_z  = adaptive_z(sc_spread,
                                  &s_spread_ema, &s_spread_base_mean, &s_spread_base_var,
                                  SPREAD_EMA_ALPHA, SPREAD_BASE_BETA, SPREAD_BASE_EPS);

    /* ==== Layer 3b: CSI ratio (new in v4) ============================== */
    float ratio_z = hd_csi_ratio_update(sel);

    /* ==== Layer 4: motion_raw ========================================== */
    float sad=0.0f; int nd=0;
    if (s_prev_valid) {
        for (int k=HD_BIN_START; k<active_bin_end; k++) {
            sad += fabsf((float)cb[k]-(float)s_prev_bins[k]); nd++;
        }
    }
    for (int i=0; i<len && i<HD_N_BINS_RAW_MAX; i++) s_prev_bins[i]=cb[i];
    s_prev_valid=true;

    float mraw = nd>0 ? sad/(float)nd : 0.0f;
    s_motion_ema += MOTION_EMA_ALPHA*(mraw-s_motion_ema);
    { float e=s_motion_ema-s_base_mean; s_base_mean+=BASELINE_BETA*e;
      s_base_var+=BASELINE_BETA*(e*e-s_base_var); }
    float denom = sqrtf(s_base_var+BASELINE_EPS);
    float mz    = denom>0.0f ? (s_motion_ema-s_base_mean)/denom : 0.0f;

    /* Coherence proxy */
    float mamp=0.0f; for(int k=0;k<active_n_sc;k++) mamp+=amp_sc_s[k]; mamp/=(float)active_n_sc;
    float coh = 1.0f/(1.0f+sc_spread/(mamp+1e-3f));

    /* ---- MOTION log line (unchanged) ---------------------------------- */
    print_headers_once();
#if HD_LOG_VERBOSE
    if (MOTION_PRINT_DIV<=1||(s_seq%MOTION_PRINT_DIV)==0) {
        ets_printf("MOTION,%u," MACSTR ",%d,%d,%d,%d,%d,%llu,%ld,%ld,%ld,%ld,%ld\n",
                   (unsigned)s_seq,MAC2STR(info->mac),
                   (int)rx->rssi,(int)rx->noise_floor,
                   (int)s_fft_gain,(int)s_agc_gain,(int)rx->channel,
                   (unsigned long long)rx->timestamp,
                   (long)SCALE_1K(mraw),(long)SCALE_1K(s_motion_ema),
                   (long)SCALE_1K(s_base_mean),(long)SCALE_1K(s_base_var),
                   (long)SCALE_1K(mz));
    }
#endif /* HD_LOG_VERBOSE */

    /* ==== Window accumulation ========================================== */
    int64_t tus = now_us();
    if (!s_win.start_us) win_reset(tus);
    s_win.count++;
    int cnt = s_win.count;
    float d=mz-s_win.mz_mean; s_win.mz_mean+=d/(float)cnt;
    s_win.mz_m2+=d*(mz-s_win.mz_mean);
    if(mz>s_win.mz_max) s_win.mz_max=mz;
    rmean(&s_win.rssi_mean,      (float)rx->rssi, cnt);
    rmean(&s_win.eres_z_mean,    e_res_z,         cnt);
    rmean(&s_win.spread_z_mean,  spread_z,        cnt);
    rmean(&s_win.ratio_z_mean,   ratio_z,         cnt);
    rmean(&s_win.phase_var_mean, phase_var,       cnt);
    rmean(&s_win.coherence_mean, coh,             cnt);
    /* Allan_D accumulated as running mean — updated at window flush */

    if (us_to_ms(tus-s_win.start_us) < WIN_PERIOD_MS) {
        s_seq++;
#ifndef NDEBUG
        atomic_fetch_sub(&s_csi_cb_depth, 1);
#endif
        return;
    }

    /* ==================================================================
     * 1-SECOND WINDOW FLUSH
     * ================================================================== */
    int64_t p5t0 = esp_timer_get_time();

    float mzv1 = (cnt>=2) ? s_win.mz_m2/(float)(cnt-1) : 0.0f;
    ring_push(&s_r5,  s_win.mz_mean, mzv1);
    ring_push(&s_r20, s_win.mz_mean, mzv1);

    float mm5=rmom(&s_r5), mv5=rmov(&s_r5);
    float mm20=rmom(&s_r20), mv20=rmov(&s_r20);

    /* Doppler DFT */
    float breath_e=0.0f, micro_e=0.0f;
    hd_doppler_update(s_win.mz_mean, &breath_e, &micro_e);
    float dop_raw = breath_e + micro_e;
    float dop_z   = adaptive_z(dop_raw,
                                &s_dop_ema, &s_dop_base_mean, &s_dop_base_var,
                                DOP_EMA_ALPHA, DOP_BASE_BETA, DOP_BASE_EPS);

    /* Feature vector (14 features: 9 original + 5 new) */
    float feat[HD_FEAT_TOTAL];
    feat[0]  = (float)SCALE_1K(s_win.mz_mean);
    feat[1]  = (float)SCALE_1K(s_win.mz_max);
    feat[2]  = (float)SCALE_1K(mzv1);
    feat[3]  = (float)SCALE_1K(s_win.rssi_mean);
    feat[4]  = (float)SCALE_1K(mm5);
    feat[5]  = (float)SCALE_1K(mv5);
    feat[6]  = (float)SCALE_1K(mm20);
    feat[7]  = (float)SCALE_1K(mv20);
    feat[8]  = (float)SCALE_1K(s_win.mz_mean - mm5);
    feat[9]  = (float)SCALE_1K(breath_e);
    feat[10] = (float)SCALE_1K(micro_e);
    feat[11] = (float)SCALE_1K(s_win.phase_var_mean);
    feat[12] = (float)SCALE_1K(s_win.coherence_mean);

    /* ML inference */
    float p_occ = hd_model_predict(feat);
    /* Fix 1.2: guard model output against NaN/Inf from corrupt Platt params,
     * degenerate LR scaler values, or numerical overflow. NaN would propagate
     * into lr_logit, M_fused, and the SPRT accumulator. Clamp to [0, 1].   */
    if (!isfinite(p_occ) || p_occ < 0.0f) p_occ = 0.0f;
    if (p_occ > 1.0f) p_occ = 1.0f;
    int32_t lr_x1k = (int32_t)lrintf(p_occ*1000.0f);
    if (lr_x1k < 0) {
        lr_x1k = 0;
    }
    if (lr_x1k > 1000) {
        lr_x1k = 1000;
    }
    /* Raw LR logit for Platt fitting */
    float eps7=1e-7f;
    float lr_logit = logf((p_occ+eps7)/(1.0f-p_occ+eps7));

    /* ==== Allan variance discriminant ================================= */
    float allan_short = 0.0f, allan_long = 0.0f, allan_D = 1.0f;
    hd_allan_update(s_win.mz_mean, &allan_short, &allan_long, &allan_D);
    /* Normalise: D > 1.5 suggests non-stationary (human). Clamp to [0, 4]. */
    float allan_z = (allan_D - 1.0f);   /* 0 = stationary, >0.5 = human-like */
    if (allan_z < 0.0f)  allan_z = 0.0f;
    if (allan_z > 4.0f)  allan_z = 4.0f;
    s_win.allan_D_mean = allan_D;

    /* ==== Hybrid score M(t) =========================================== */
    float mzp  = s_win.mz_mean    >0.0f ? s_win.mz_mean    : 0.0f;
    float erp  = s_win.eres_z_mean>0.0f ? s_win.eres_z_mean: 0.0f;
    float spp  = s_win.spread_z_mean>0.0f?s_win.spread_z_mean:0.0f;
    float dpp  = dop_z             >0.0f ? dop_z             : 0.0f;
    float rap  = s_win.ratio_z_mean>0.0f ? s_win.ratio_z_mean: 0.0f;

    float allp = allan_z > 0.0f ? allan_z : 0.0f;
    float M = M_W_MOTIONZ * mzp
            + M_W_ERES    * erp
            + M_W_SPREAD  * spp
            + M_W_DOPPLER * dpp
            + M_W_RATIO   * rap
            + M_W_ALLAN   * allp;
    /* Guard: if any upstream computation produced NaN/Inf, clamp M to 0.
     * NaN fed to the SPRT accumulator would freeze it permanently because
     * (lambda + NaN = NaN) and (NaN >= threshold) is always false. */
    if (!isfinite(M)) M = 0.0f;

    /* ML log (original 9 + 5 appended) */
#if HD_LOG_VERBOSE
    ets_printf("ML,%llu,%d,0,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,"
               "%ld,%ld,%ld,%ld,%ld,%ld\n",
               (unsigned long long)rx->timestamp, 1, (long)lr_x1k, (long)lr_x1k,
               (long)(int32_t)feat[0],(long)(int32_t)feat[1],
               (long)(int32_t)feat[2],(long)(int32_t)feat[3],
               (long)(int32_t)feat[4],(long)(int32_t)feat[5],
               (long)(int32_t)feat[6],(long)(int32_t)feat[7],
               (long)(int32_t)feat[8],
               (long)SCALE_1K(M),(long)SCALE_1K(s_win.eres_z_mean),
               (long)SCALE_1K(s_win.spread_z_mean),
               (long)SCALE_1K(breath_e),(long)SCALE_1K(micro_e),
               (long)SCALE_1K(s_win.ratio_z_mean));
#endif /* HD_LOG_VERBOSE */
    /* allan_D logged in PRES6_DBG; not added to ML line to preserve backward compat */

    /* Get current hour for night mode. Returns -1 if night mode is
     * disabled or system clock is not yet valid (SNTP not synced). */
    int hour_of_day = night_get_hour_of_day();

    /* ---- Warmup + calibration gate ---------------------------------- */
    /* Suppress all SPRT/P4 decisions until:
     *   (a) HD_WARMUP_PKT_COUNT packets have been processed so the
     *       background statistics are stable, AND
     *   (b) install calibration has left the initial EMPTY phase so the
     *       SPRT thresholds are based on real measured noise, not defaults.
     * Feed install calibration during warmup so cold-start empty calibration
     * can progress; use stable_occ=false here because live occupancy
     * decisions are still gated off.
     * This eliminates false positives during cold-start. */
    if (!s_warmup_done) {
        s_warmup_pkt_count++;

        /* Critical fix: allow ICAL empty-phase sampling to progress during
         * warmup. Without this, cold start deadlocks because the warmup gate
         * waits for ICAL to leave HD_ICAL_EMPTY, but ICAL only advances when
         * hd_ical_update() is called. */
        hd_ical_update(M, lr_logit, false, hour_of_day);

        /* If empty calibration finalised during this second, dispatch the
         * pending NVS save immediately. */
        if (hd_ical_save_pending()) {
            hd_ical_clear_save_pending();
            if (s_save_task_handle) {
                xTaskNotify(s_save_task_handle, HD_SAVE_BIT_CALIB, eSetBits);
            } else {
                hd_calib_save();  /* fallback: save task not yet created */
            }
        }

        bool warmup_ok  = (s_warmup_pkt_count >= HD_WARMUP_PKT_COUNT);
        bool calib_ok   = (hd_ical_get_state() != HD_ICAL_EMPTY);
        if (warmup_ok && calib_ok) {
            s_warmup_done = true;
            ets_printf("PIPELINE,WARMUP_DONE,pkts=%u\n",
                       (unsigned)s_warmup_pkt_count);
            fire_event(HD_EVENT_READY, (uint64_t)tnow);
        }
        /* Reset window and continue accumulating — do not make decisions */
        win_reset(tus); s_seq++;
#ifndef NDEBUG
        atomic_fetch_sub(&s_csi_cb_depth, 1);
#endif
        return;
    }

    /* Legacy P4 */
    uint16_t pa = p4_avg((uint16_t)lr_x1k);
    p4_step((uint64_t)rx->timestamp, lr_x1k, (int)pa);

    /* ==== SPRT decision =============================================== */
    hd_dec_state_t new_dec;
    bool changed = hd_decision_step(M, p_occ, breath_e,
                                    (uint64_t)rx->timestamp,
                                    hour_of_day, &new_dec);
    if (changed) {
        bool occ = (new_dec == HD_DEC_OCCUPIED);
        atomic_store(&s_hd_occupied, occ);
        if (s_hd_cb) s_hd_cb(occ, (uint64_t)rx->timestamp);
        fire_event(occ ? HD_EVENT_OCCUPIED : HD_EVENT_EMPTY,
                   (uint64_t)rx->timestamp);
    }

    /* ==== Install calibration feed ==================================== */
    /* Fix 1.1: pass the raw decision state directly. hd_ical_update() has its
     * own internal streak counter (s_stable_streak) that enforces the
     * HD_ICAL_OCC_STABLE_S (30 s) requirement.  Previously, hd_detect.c
     * applied a SECOND 30-second streak gate before passing the result,
     * requiring 60 s of uninterrupted occupancy (double the intended amount)
     * before any occupied calibration samples were collected.               */
    hd_ical_update(M, lr_logit, stable_occ, hour_of_day);

    /* C-1 fix: finalise_empty/occupied/night_empty set a pending flag instead
     * of calling hd_calib_save() directly (which would block the Wi-Fi RX task
     * via nvs_commit). Dispatch to the NVS save task here.               */
    if (hd_ical_save_pending()) {
        hd_ical_clear_save_pending();
        if (s_save_task_handle) {
            xTaskNotify(s_save_task_handle, HD_SAVE_BIT_CALIB, eSetBits);
        } else {
            hd_calib_save();  /* fallback: save task not yet created (unlikely) */
        }
    }

    /* ==== Maintenance ================================================= */
    if (++s_sc_cnt >= SC_RECOMPUTE_S) {
        hd_sc_recompute_mask();   /* sets s_sc_save_pending flag internally */
        s_sc_cnt = 0;
        /* C-3 fix: dispatch NVS write to save task — do NOT call nvs_commit
         * from the Wi-Fi RX task. */
        if (hd_sc_save_pending() && s_save_task_handle) {
            xTaskNotify(s_save_task_handle, HD_SAVE_BIT_MASK, eSetBits);
        }
    }
    /* C-2 fix: NVS calibration save dispatched to save task, not done here.
     * Flag the window counter; save task calls hd_calib_save() asynchronously
     * so nvs_commit() never blocks the Wi-Fi RX task. */
    bool do_save = (++s_save_cnt >= CALIB_SAVE_S);
    if (do_save) {
        s_save_cnt = 0;
        if (s_save_task_handle) {
            xTaskNotify(s_save_task_handle, HD_SAVE_BIT_CALIB, eSetBits);
        } else {
            /* Save task not yet created (should not happen after hd_start,
             * but guard against it so calibration data is not silently lost). */
            hd_calib_save();
        }
    }

    /* Perf */
    int64_t p5t1  = esp_timer_get_time();
    uint32_t lus  = (uint32_t)(p5t1-p5t0);
#if P5_ENABLE
    s_p5_last_us = lus;
    if(lus>s_p5_max_us) s_p5_max_us=lus;
    if(s_p5_ema==0.0f) s_p5_ema=(float)lus;
    else s_p5_ema+=P5_EMA_ALPHA*((float)lus-s_p5_ema);
    if(lus>P5_WARN_US) {
        int64_t pnow = esp_timer_get_time();
        if(!s_p5_warn_last || us_to_ms(pnow-s_p5_warn_last) >= P5_WARN_COOLDOWN_MS) {
            ets_printf("PERF5_WARN,%llu,%u\n",(unsigned long long)rx->timestamp,(unsigned)lus);
            s_p5_warn_last = pnow;
        }
    }
    int64_t pn=esp_timer_get_time();
    if(!s_p5_last) s_p5_last=pn;
    if(us_to_ms(pn-s_p5_last)>=P5_LOG_PERIOD_MS){p5_emit((uint64_t)rx->timestamp);s_p5_last=pn;}
#endif
    win_reset(tus);
    s_seq++;
#ifndef NDEBUG
    atomic_fetch_sub(&s_csi_cb_depth, 1);
#endif
}

/* ==========================================================================
 * NIGHT MODE PUBLIC API
 * ========================================================================== */
void hd_night_mode_enable(uint8_t start_h, uint8_t start_min,
                           uint8_t end_h,   uint8_t end_min)
{
    /* Clamp to valid range */
    if (start_h > 23) start_h = 23;
    if (start_min > 59) start_min = 59;
    if (end_h > 23) end_h = 23;
    if (end_min > 59) end_min = 59;
    uint32_t s_min = (uint32_t)(start_h * 60 + start_min);
    uint32_t e_min = (uint32_t)(end_h   * 60 + end_min);
    /* Fix 3.2: warn if start == end — this produces a zero-duration window
     * that will never match, so night mode appears enabled but never fires. */
    if (s_min == e_min) {
        ets_printf("NIGHT_MODE,WARN,start==end,window_is_zero_duration\n");
    }
    atomic_store(&s_night_start_min, s_min);
    atomic_store(&s_night_end_min,   e_min);
    atomic_store(&s_night_enabled,   true);
    ets_printf("NIGHT_MODE,enabled,start=%02u:%02u,end=%02u:%02u\n",
               (unsigned)start_h, (unsigned)start_min,
               (unsigned)end_h,   (unsigned)end_min);
}

void hd_night_mode_disable(void)
{
    atomic_store(&s_night_enabled, false);
    ets_printf("NIGHT_MODE,disabled\n");
}

hd_night_status_t hd_night_mode_status(void)
{
    if (!atomic_load(&s_night_enabled))  return HD_NIGHT_OFF;
    if (!night_clock_valid())            return HD_NIGHT_PENDING;
    return HD_NIGHT_ACTIVE;
}

/* ==========================================================================
 * LEGACY
 * ========================================================================== */
void hd_register_callback(hd_cb_t cb) { s_hd_cb = cb; }
bool hd_get_occupancy(void)            { return atomic_load(&s_hd_occupied); }

void hd_checkpoint(void)
{
    if (!atomic_load(&s_hd_running)) return;
    hd_calib_save();
    ets_printf("CALIB: checkpoint saved\n");
}

void hd_request_factory_reset(void)
{
    hd_calib_set_factory_reset_flag();
}

void hd_start(void)
{
    /* Initialise calibration mutex once — must happen before save task exists */
    hd_calib_init();

    /* C-2/C-3 fix: create the NVS save task once. Survives across reconnects
     * because it runs for the device lifetime. Re-entry after hd_stop/hd_start
     * cycles (on Wi-Fi reconnect) skips creation if handle is already valid. */
    if (s_save_task_handle == NULL) {
        if (xTaskCreate(hd_save_task, "hd_save", 3072, NULL, 3,
                        &s_save_task_handle) != pdPASS) {
            ets_printf("HD_WARN: save task create failed — NVS writes stay in RX task\n");
            /* s_save_task_handle remains NULL; wifi_csi_rx_cb has a fallback
             * that calls hd_calib_save() directly in this unlikely case.    */
        }
    }

    /* Initialise all sub-modules before reset_all which also calls
     * hd_sprt_init/hd_decision_reset internally via reset_all. */
    hd_pp_init(); hd_phase_init(); hd_sc_init();
    hd_bg_pca_init(); hd_doppler_init(); hd_csi_ratio_init();
    hd_allan_init();
    hd_decision_init();
    /* Note: reset_all() below calls hd_sprt_init() — no need to call it here */

    reset_all();   /* clear all state before enabling callbacks */
    atomic_store(&s_hd_running, true);  /* set AFTER reset so no stale state is visible */

    if (s_have_bssid && hd_calib_load(s_ap_bssid)) {
        hd_sprt_recompute_thresholds();
        hd_ical_set_idle();
        printf("CALIB: warm start, SPRT B_entry=%.2f B_exit=%.2f\n",
                   (double)hd_sprt_B_entry(), (double)hd_sprt_B_exit());
    } else {
        hd_ical_start();
        ets_printf("CALIB: cold start, install calibration running\n");
        printf("SPRT defaults: B_entry=%.2f B_exit=%.2f\n",
                   (double)hd_sprt_B_entry(), (double)hd_sprt_B_exit());
        fire_event(HD_EVENT_CALIBRATING, (uint64_t)esp_timer_get_time());
    }
}

/* M-3 fix: hd_stop now waits briefly for any in-progress CSI callback to
 * drain before returning, preventing the caller from tearing down state
 * (e.g. ping_stop, wifi_csi_disable) while the callback is mid-execution. */
void hd_stop(void)
{
    atomic_store(&s_hd_running, false);
    /* Yield to allow the Wi-Fi RX task to finish any in-flight callback.
     * The CSI callback checks s_hd_running at entry, so after this flag is
     * cleared and the current callback (if any) completes, no new processing
     * will start.
     * Fix 2.1: pdMS_TO_TICKS(2) rounds to 0 ticks when CONFIG_FREERTOS_HZ
     * is low (e.g. 100 Hz). Ensure a minimum of 2 ticks regardless of tick
     * rate, so the callback has at least 2 scheduling opportunities to drain
     * before the caller tears down ping/CSI state.                         */
    TickType_t drain = pdMS_TO_TICKS(20);
    if (drain < 2) drain = 2;
    vTaskDelay(drain);
}

void hd_set_ap_bssid(const uint8_t bssid[6])
{
    if (bssid) {
        if (s_have_bssid && memcmp(bssid, s_ap_bssid, 6) != 0) hd_calib_invalidate();
        memcpy(s_ap_bssid, bssid, 6);
        s_have_bssid = true;
        /* C-1 fix: mirror BSSID into calibration module so hd_calib_save()
         * can persist it to NVS for warm-boot detection. */
        hd_calib_set_bssid(bssid);
    } else {
        s_have_bssid = false;
    }
}

wifi_csi_cb_t hd_get_csi_callback(void) { return wifi_csi_rx_cb; }
