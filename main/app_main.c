/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * FIX (v5-patched):
 *  1. hd_start() moved OUT of Wi-Fi IP event handler into a dedicated
 *     startup task — prevents instability from heavy work in event context.
 *  2. Wi-Fi connection failure no longer hard-aborts the application.
 *  3. ets_printf replaced with printf for all %f format strings so that
 *     floating-point values actually render on ESP32-C6 RISC-V.
 *
 * Quality Review fixes applied:
 *  C-2: heater_safe_state() is now a required external symbol (linker error if missing).
 *  C-3: esp_restart() moved out of event handler into reboot_task.
 *  H-2: esp_timer_create() return value is now checked.
 *  H-3: SNTP initialization added after Wi-Fi connects.
 *  H-4: Cross-task flags use _Atomic for proper memory ordering.
 *  L-1: ESP_IF_WIFI_STA guard uses #ifndef to avoid redefinition.
 *  L-2: Proto code fully wrapped in #if PROTO_ENABLE_E1.
 *  M-4: Ping retry logic added in pipeline_task.
 */

#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdatomic.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_timer.h"
#include "esp_mac.h"
#include "esp_sntp.h"
#include "esp_netif_sntp.h"
#include "lwip/inet.h"
#include "ping/ping_sock.h"

/* Fix 3.5: example_connect() is gated behind HD_CUSTOM_WIFI.
 * For production: define HD_CUSTOM_WIFI, remove the protocol_examples_common
 * dependency from idf_component.yml, and provide your own Wi-Fi connection
 * logic (esp_wifi_set_config with credentials from provisioning/NVS/BLE).
 * For development/testing: leave HD_CUSTOM_WIFI undefined to use the ESP-IDF
 * example helper which reads SSID/password from menuconfig.                */
#ifndef HD_CUSTOM_WIFI
#include "protocol_examples_common.h"
#endif
#include "rom/ets_sys.h"

#include "hd_detect.h"

/* Ping rate = CSI frame target rate (Hz).
 * Not a Kconfig symbol — do NOT use the CONFIG_ prefix which is reserved
 * for Kconfig-generated constants. Change here if a different ping rate
 * is needed for a specific router/environment. */
#define HD_PING_RATE_HZ   100

/* L-1 fix: use #ifndef to avoid redefinition if also defined in hd_detect.c */
#ifndef ESP_IF_WIFI_STA
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
#define ESP_IF_WIFI_STA ESP_MAC_WIFI_STA
#endif
#endif

/* --- Event group bits --------------------------------------------------- */
#define WIFI_UP_BIT   BIT0
#define WIFI_DOWN_BIT BIT1

/* --- Wi-Fi reconnect backoff -------------------------------------------- */
/* Reconnect attempts before giving up and rebooting. Covers temporary AP
 * outages (router reboot, power blip) without holding the device in a
 * permanent connect-fail loop consuming power and flash endurance.        */
#define WIFI_RECONNECT_MAX_RETRIES   10
#define WIFI_RECONNECT_BASE_MS       2000   /* first retry after 2 s          */
#define WIFI_RECONNECT_MAX_MS        60000  /* cap backoff at 60 s            */

/* M-4 fix: ping retry configuration */
#define PING_RETRY_MAX        6       /* retry up to 6 times                 */
#define PING_RETRY_INTERVAL_MS 5000   /* 5 s between retries                 */

static int     s_reconnect_count = 0;
static int32_t s_reconnect_delay_ms = WIFI_RECONNECT_BASE_MS;
static esp_timer_handle_t s_reconnect_timer = NULL;

/* C-3 fix: flag for deferred reboot from task context */
static atomic_bool s_reboot_requested = false;

/* Timer callback — fires from the esp_timer task, safe to call esp_wifi_connect() */
static void reconnect_timer_cb(void *arg)
{
    (void)arg;
    ets_printf("WIFI,RECONNECT_ATTEMPT,%d\n", s_reconnect_count);
    esp_wifi_connect();
}

/* --- Heater safe-state -------------------------------------------------- */
/* C-2 fix: heater_safe_state() is a REQUIRED external symbol.
 * The integrator MUST implement this function in their BSP before deploying.
 * It must drive the heating element to a known-off state (GPIO low, relay
 * open, PWM 0%) so the heater is safe during any firmware fault or reboot.
 *
 * Example implementation (GPIO-driven relay on pin 4):
 *   void heater_safe_state(void) { gpio_set_level(4, 0); }
 *
 * If this function is not implemented the LINKER will fail with an
 * "undefined reference to heater_safe_state" error, ensuring the
 * safety requirement cannot be silently skipped.
 *
 * For development/testing without real hardware, add
 *   -DHD_DEV_STUB_HEATER_SAFE
 * to your build flags, or define it in sdkconfig.defaults. This provides
 * a logging-only stub that compiles but does not drive any GPIO.
 */
extern void heater_safe_state(void);

/* Fix 3.4: the weak default is now gated behind HD_DEV_STUB_HEATER_SAFE.
 * Without this define, a missing implementation causes a hard linker error —
 * exactly what you want before shipping a heater.  The previous weak default
 * compiled silently without a real implementation, which is dangerous.      */
#ifdef HD_DEV_STUB_HEATER_SAFE
__attribute__((weak))
void heater_safe_state(void)
{
    ets_printf("SAFETY_ERR: heater_safe_state() not implemented!\n");
    ets_printf("  >> You MUST implement this in your BSP before production. <<\n");
    ets_printf("  >> The heater relay/GPIO must be driven to SAFE (OFF) state. <<\n");
}
#endif

static EventGroupHandle_t s_wifi_events = NULL;

/* H-4 fix: use _Atomic for cross-task flags for proper memory ordering */
static atomic_bool s_wifi_ready  = false;  /* written from event task, read from multiple tasks */
static atomic_bool s_csi_enabled = false;  /* written from event task + pipeline_task */

static esp_ping_handle_t s_ping_handle = NULL;

static inline int64_t now_us(void)          { return esp_timer_get_time(); }
static inline int64_t us_to_ms(int64_t us)  { return us / 1000; }

/* =========================
 * PROTO (20-min run) Phase-3 support
 * ========================= */
#define PROTO_ENABLE_E1            0   /* H-7 fix: disabled for production.
                                        * Set to 1 only during lab data collection.
                                        * When enabled: consumes 3072 B stack, emits
                                        * CSV to UART, and keeps s_proto_running logic
                                        * active — none of which belongs in a product. */

/* L-2 fix: entire proto section wrapped in #if PROTO_ENABLE_E1 */
#if PROTO_ENABLE_E1

#define PROTO_ENV_ID               1
#define PROTO_PERIOD_MS            1000
#define PROTO_START_DELAY_MS       2000
#define PROTO_RUN_TOTAL_MS         (20 * 60 * 1000)

typedef enum {
    LABEL_EMPTY_FAN_OFF_1   = 1,
    LABEL_EMPTY_FAN_ON      = 2,
    LABEL_OCCUPIED_FAN_OFF  = 3,
    LABEL_EMPTY_FAN_OFF_2   = 4,
} proto_label_id_t;

typedef struct {
    uint32_t dur_ms;
    proto_label_id_t id;
    const char *name;
} proto_step_t;

static const proto_step_t s_e1_steps[] = {
    { 5 * 60 * 1000, LABEL_EMPTY_FAN_OFF_1,  "EMPTY_FAN_OFF"       },
    { 5 * 60 * 1000, LABEL_EMPTY_FAN_ON,     "EMPTY_FAN_ON"        },
    { 5 * 60 * 1000, LABEL_OCCUPIED_FAN_OFF, "OCCUPIED_FAN_OFF"    },
    { 5 * 60 * 1000, LABEL_EMPTY_FAN_OFF_2,  "EMPTY_FAN_OFF_FINAL" },
};
static const int s_e1_steps_count = (int)(sizeof(s_e1_steps)/sizeof(s_e1_steps[0]));
static volatile int32_t s_proto_label_id  = 0;
static volatile bool    s_proto_running   = false;  /* guard: only one instance */


static void proto_print_header_once(void)
{
    static bool done = false;
    if (done) return;
    done = true;
    ets_printf("HDR_PROTO,type,env,step,label_id,label,remain_s,ts_us\n");
}

static void proto_emit_line(int env, int step_idx, proto_label_id_t id,
                             const char *label, int remain_s, uint64_t ts_us)
{
    ets_printf("PROTO,%d,%d,%d,%s,%d,%llu\n",
               env, step_idx, (int)id, label, remain_s,
               (unsigned long long)ts_us);
}

static void proto_task_e1(void *arg)
{
    (void)arg;

    while (!atomic_load(&s_wifi_ready)) vTaskDelay(pdMS_TO_TICKS(200));
    vTaskDelay(pdMS_TO_TICKS(PROTO_START_DELAY_MS));

    proto_print_header_once();

    int64_t run_start_us  = now_us();
    int64_t step_start_us = run_start_us;
    int step = 0;

    s_proto_label_id = (int32_t)s_e1_steps[0].id;

    while (atomic_load(&s_wifi_ready)) {
        int64_t t_us = now_us();
        int64_t run_age_ms = us_to_ms(t_us - run_start_us);
        if (run_age_ms >= PROTO_RUN_TOTAL_MS) { s_proto_label_id = 0; break; }

        int64_t step_age_ms = us_to_ms(t_us - step_start_us);
        while (step < s_e1_steps_count && step_age_ms >= (int64_t)s_e1_steps[step].dur_ms) {
            step_start_us += (int64_t)s_e1_steps[step].dur_ms * 1000LL;
            step++;
            if (step >= s_e1_steps_count) { s_proto_label_id = 0; break; }
            step_age_ms = us_to_ms(t_us - step_start_us);
            s_proto_label_id = (int32_t)s_e1_steps[step].id;
        }
        if (step >= s_e1_steps_count) break;

        int remain_ms = (int)s_e1_steps[step].dur_ms - (int)step_age_ms;
        if (remain_ms < 0) remain_ms = 0;
        int remain_s = (remain_ms + 999) / 1000;

        proto_emit_line(PROTO_ENV_ID, step + 1, s_e1_steps[step].id,
                        s_e1_steps[step].name, remain_s, (uint64_t)t_us);
        vTaskDelay(pdMS_TO_TICKS(PROTO_PERIOD_MS));
    }

    s_proto_running = false;
    vTaskDelete(NULL);
}

#endif /* PROTO_ENABLE_E1 */

/* =========================
 * Ping
 * ========================= */
static void ping_stop(void)
{
    if (s_ping_handle) {
        esp_ping_stop(s_ping_handle);
        esp_ping_delete_session(s_ping_handle);
        s_ping_handle = NULL;
    }
}

static esp_err_t ping_start_gateway(void)
{
    ping_stop();

    esp_ping_config_t ping_config = ESP_PING_DEFAULT_CONFIG();
    ping_config.count             = 0;
    ping_config.interval_ms       = 1000 / HD_PING_RATE_HZ;
    ping_config.task_stack_size   = 3072;
    ping_config.data_size         = 1;

    esp_netif_ip_info_t local_ip = {0};
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (netif == NULL) {
        ets_printf("PING,err_no_netif\n");
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t ip_err = esp_netif_get_ip_info(netif, &local_ip);
    if (ip_err != ESP_OK || local_ip.gw.addr == 0) {
        ets_printf("PING,err_no_gateway,ip_err=%d,gw=%u\n",
                   (int)ip_err, (unsigned)local_ip.gw.addr);
        return ESP_ERR_INVALID_STATE;
    }

    ping_config.target_addr.u_addr.ip4.addr = ip4_addr_get_u32(&local_ip.gw);
    ping_config.target_addr.type = ESP_IPADDR_TYPE_V4;

    esp_ping_callbacks_t cbs = { 0 };
    esp_err_t err = esp_ping_new_session(&ping_config, &cbs, &s_ping_handle);
    if (err != ESP_OK) { ets_printf("PING,err_new=%d\n", (int)err); return err; }
    err = esp_ping_start(s_ping_handle);
    if (err != ESP_OK) {
        ets_printf("PING,err_start=%d\n", (int)err);
        esp_ping_delete_session(s_ping_handle);
        s_ping_handle = NULL;
        return err;
    }
    return ESP_OK;
}

/* =========================
 * CSI enable/disable
 * ========================= */
static void wifi_csi_enable(void)
{
    if (atomic_load(&s_csi_enabled)) return;

#if CONFIG_IDF_TARGET_ESP32C6
    wifi_csi_config_t csi_config = {
        .enable                 = true,
        .acquire_csi_legacy     = true,
        .acquire_csi_ht20       = true,
        .acquire_csi_ht40       = true,
        .acquire_csi_su         = false,
        .acquire_csi_mu         = false,
        .acquire_csi_dcm        = false,
        .acquire_csi_beamformed = false,
        .acquire_csi_he_stbc    = 2,
        .val_scale_cfg          = false,
        .dump_ack_en            = false,
        .reserved               = false
    };
#else
    wifi_csi_config_t csi_config = {0};
#endif

    esp_err_t csi_err;
    csi_err = esp_wifi_set_csi_config(&csi_config);
    if (csi_err != ESP_OK) { ets_printf("CSI_ERR: set_config %d\n", (int)csi_err); return; }
    csi_err = esp_wifi_set_csi_rx_cb(hd_get_csi_callback(), NULL);
    if (csi_err != ESP_OK) { ets_printf("CSI_ERR: set_cb %d\n", (int)csi_err); return; }
    csi_err = esp_wifi_set_csi(true);
    if (csi_err != ESP_OK) { ets_printf("CSI_ERR: enable %d\n", (int)csi_err); return; }
    atomic_store(&s_csi_enabled, true);
}

static void wifi_csi_disable(void)
{
    if (!atomic_load(&s_csi_enabled)) return;
    esp_wifi_set_csi(false);
    atomic_store(&s_csi_enabled, false);
    hd_stop();
}

/* =========================
 * C-3 fix: Reboot task — performs safe shutdown from task context
 * instead of calling esp_restart() from the event handler.
 * ========================= */
static void reboot_task(void *arg)
{
    (void)arg;
    ets_printf("REBOOT_TASK: initiating safe shutdown and reboot\n");
    heater_safe_state();
    vTaskDelay(pdMS_TO_TICKS(200));  /* flush UART */
    esp_restart();
    /* never reached */
    vTaskDelete(NULL);
}

/* =========================
 * Wi-Fi / IP event handling
 * IMPORTANT: These handlers run inside the system event task.
 * They must be LIGHTWEIGHT — set flags and post to the event group only.
 * Do NOT call esp_wifi_*(), esp_ping_*(), hd_stop(), or any function that
 * acquires internal Wi-Fi locks. Those calls belong in pipeline_task where
 * there is no risk of deadlock against the Wi-Fi driver's own locks.
 * ========================= */
static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                                int32_t event_id, void *event_data)
{
    (void)arg; (void)event_base; (void)event_data;

    if (event_id == WIFI_EVENT_STA_DISCONNECTED) {
        atomic_store(&s_wifi_ready, false);
        ets_printf("WIFI,DISCONNECTED,retry=%d\n", s_reconnect_count);
        xEventGroupSetBits(s_wifi_events, WIFI_DOWN_BIT);

        /* Reconnect with exponential backoff via a one-shot timer.
         * MUST NOT call vTaskDelay() or esp_wifi_connect() directly here —
         * this handler runs on the system event task and blocking it stalls
         * all subsequent Wi-Fi and IP events. */
        if (s_reconnect_count < WIFI_RECONNECT_MAX_RETRIES) {
            s_reconnect_count++;
            ets_printf("WIFI,RECONNECT_SCHEDULED,attempt=%d,delay_ms=%ld\n",
                       s_reconnect_count, (long)s_reconnect_delay_ms);

            if (s_reconnect_timer == NULL) {
                const esp_timer_create_args_t ta = {
                    .callback = reconnect_timer_cb,
                    .name     = "wifi_reconnect",
                };
                /* H-2 fix: check esp_timer_create return value */
                esp_err_t timer_err = esp_timer_create(&ta, &s_reconnect_timer);
                if (timer_err != ESP_OK) {
                    ets_printf("WIFI,TIMER_CREATE_FAILED,err=%d,rebooting\n", (int)timer_err);
                    /* Cannot schedule reconnect — trigger safe reboot */
                    atomic_store(&s_reboot_requested, true);
                    xTaskCreate(reboot_task, "reboot", 2048, NULL, 10, NULL);
                    return;
                }
            }
            /* Stop any previous pending fire before arming a new one */
            esp_timer_stop(s_reconnect_timer);
            esp_timer_start_once(s_reconnect_timer,
                                 (uint64_t)s_reconnect_delay_ms * 1000ULL);

            s_reconnect_delay_ms *= 2;
            if (s_reconnect_delay_ms > WIFI_RECONNECT_MAX_MS)
                s_reconnect_delay_ms = WIFI_RECONNECT_MAX_MS;
        } else {
            ets_printf("WIFI,RECONNECT_FAILED,max=%d,rebooting\n",
                       WIFI_RECONNECT_MAX_RETRIES);
            /* C-3 fix: do NOT call esp_restart() here in the event handler.
             * Spawn a separate task that calls heater_safe_state() and
             * esp_restart() from a safe context. */
            atomic_store(&s_reboot_requested, true);
            xTaskCreate(reboot_task, "reboot", 2048, NULL, 10, NULL);
        }
    }
}

static void ip_event_handler(void *arg, esp_event_base_t event_base,
                              int32_t event_id, void *event_data)
{
    (void)arg; (void)event_base; (void)event_data;

    if (event_id == IP_EVENT_STA_GOT_IP) {
        atomic_store(&s_wifi_ready, true);
        s_reconnect_count    = 0;
        s_reconnect_delay_ms = WIFI_RECONNECT_BASE_MS;
        ets_printf("WIFI,CONNECTED\n");
        /* Signal pipeline_task — do NOT call hd_start() here */
        xEventGroupSetBits(s_wifi_events, WIFI_UP_BIT);
    }
}

/* =========================
 * H-3 fix: SNTP initialization
 * Required for night mode to function. Initializes SNTP after Wi-Fi connects.
 * ========================= */
static bool s_sntp_initialized = false;

static void sntp_init_once(void)
{
    if (s_sntp_initialized) return;

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 3, 0)
    /* IDF 5.3+ uses esp_sntp API */
    esp_sntp_config_t config = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
    esp_netif_sntp_init(&config);
#else
    sntp_setoperatingmode(SNTP_OPMODE_POLL);
    sntp_setservername(0, "pool.ntp.org");
    sntp_init();
#endif
    s_sntp_initialized = true;
    ets_printf("SNTP,initialized\n");
}

/* =========================
 * Detection event callback
 * Replace this with your own logic — post to a queue, set flags, etc.
 * Do NOT do heavy work directly in this function.
 * ========================= */
static void on_hd_event(hd_event_t event, uint64_t ts_us)
{
    switch (event) {
        case HD_EVENT_CALIBRATING:
            ets_printf("HD,CALIBRATING\n");
            break;
        case HD_EVENT_READY:
            ets_printf("HD,READY\n");
            break;
        case HD_EVENT_OCCUPIED:
            ets_printf("HD,OCCUPIED,%llu\n", (unsigned long long)ts_us);
            /* TODO: your firmware action here — e.g. restore heating setpoint */
            break;
        case HD_EVENT_EMPTY:
            ets_printf("HD,EMPTY,%llu\n", (unsigned long long)ts_us);
            /* TODO: your firmware action here — e.g. start setback timer */
            break;
    }
}

/* =========================
 * Pipeline startup task
 * Waits for WIFI_UP_BIT, then performs heavy initialisation safely outside
 * the Wi-Fi event context.  Handles reconnects by re-initialising cleanly.
 * ========================= */
static void pipeline_task(void *arg)
{
    (void)arg;

    /* Register event callback once — persists across reconnects */
    hd_register_event_callback(on_hd_event);

    for (;;) {
        /* Block until Wi-Fi is up */
        xEventGroupWaitBits(s_wifi_events, WIFI_UP_BIT,
                            pdTRUE /*clear on exit*/, pdTRUE, portMAX_DELAY);

        /* C-3 fix: check if reboot was requested while we were waiting */
        if (atomic_load(&s_reboot_requested)) {
            vTaskDelay(portMAX_DELAY);  /* block forever — reboot_task will restart */
        }

        ets_printf("PIPELINE,STARTING\n");

        /* H-3 fix: initialize SNTP on first Wi-Fi connection (required for night mode) */
        sntp_init_once();

        /* Get AP BSSID (now safe — we're in our own task context) */
        wifi_ap_record_t ap = {0};
        if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
            hd_set_ap_bssid(ap.bssid);
        } else {
            ets_printf("PIPELINE,WARN,ap_info_failed_no_bssid_filter\n");
        }

        /* M-4 fix: Start ping with retry logic — DHCP may not be complete yet */
        esp_err_t ping_err = ESP_FAIL;
        for (int ping_retry = 0; ping_retry < PING_RETRY_MAX; ping_retry++) {
            ping_err = ping_start_gateway();
            if (ping_err == ESP_OK) break;
            ets_printf("PIPELINE,WARN,ping_start_retry=%d/%d,err=%d\n",
                       ping_retry + 1, PING_RETRY_MAX, (int)ping_err);
            /* Check if Wi-Fi dropped during retry wait */
            EventBits_t bits = xEventGroupWaitBits(s_wifi_events, WIFI_DOWN_BIT,
                                                   pdFALSE, pdFALSE,
                                                   pdMS_TO_TICKS(PING_RETRY_INTERVAL_MS));
            if (bits & WIFI_DOWN_BIT) {
                ets_printf("PIPELINE,WARN,wifi_lost_during_ping_retry\n");
                goto teardown;
            }
        }
        if (ping_err != ESP_OK) {
            ets_printf("PIPELINE,WARN,ping_start_failed_after_retries,csi_frames_may_stall\n");
            /* Continue — AP beacons may still produce some CSI frames. */
        }

        /* Enable CSI hardware */
        wifi_csi_enable();

        if (!atomic_load(&s_csi_enabled)) {
            ets_printf("PIPELINE,CSI_SETUP_FAILED,skipping hd_start\n");
        } else {
            /* Start detection pipeline */
            hd_start();
        }

        /* Start protocol labeller task */
#if PROTO_ENABLE_E1
        if (!s_proto_running) {
            s_proto_running = true;
            if (xTaskCreate(proto_task_e1, "proto_e1", 3072, NULL, 5, NULL) != pdPASS) {
                s_proto_running = false;
                ets_printf("WARN: proto_e1 task create failed — heap low\n");
            }
        } else {
            ets_printf("WARN: proto_e1 still running, skipping create\n");
        }
#endif

        /* Wait for disconnect before tearing down. */
        xEventGroupWaitBits(s_wifi_events, WIFI_DOWN_BIT,
                            pdTRUE /*clear on exit*/, pdTRUE, portMAX_DELAY);

teardown:
        /* Tear down detection and ping in task context (not event handler) */
        wifi_csi_disable();
        ping_stop();
    }
}

/* =========================
 * app_main
 * ========================= */
void app_main(void)
{
    /* NVS init with corruption recovery */
    esp_err_t nvs_ret = nvs_flash_init();
    if (nvs_ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ets_printf("NVS: corruption detected (%d), erasing and reinitialising\n",
                   (int)nvs_ret);
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_ret);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    esp_log_level_set("*", ESP_LOG_ERROR);

    s_wifi_events = xEventGroupCreate();
    if (s_wifi_events == NULL) {
        ets_printf("FATAL: event group create failed\n");
        heater_safe_state();
        vTaskDelay(pdMS_TO_TICKS(200));
        esp_restart();
    }

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                               &wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                               &ip_event_handler, NULL));

    /* pipeline_task handles heavy init — must exist before example_connect */
    if (xTaskCreate(pipeline_task, "pipeline", 4096, NULL, 6, NULL) != pdPASS) {
        ets_printf("FATAL: pipeline task create failed — heap too low\n");
        heater_safe_state();
        vTaskDelay(pdMS_TO_TICKS(200));
        esp_restart();
    }

    /* Fix 3.5: example_connect only used in development builds.
     * Production firmware defines HD_CUSTOM_WIFI and provides its own
     * Wi-Fi connection logic before this point.                          */
#ifndef HD_CUSTOM_WIFI
    esp_err_t err = example_connect();
    if (err != ESP_OK) {
        ets_printf("WIFI,CONNECT_FAILED,err=%d\n", (int)err);
    }
#endif
}
