/*
 * csi_sender_main.c
 * =================
 * ESP-NOW broadcast sender for controlled CSI packet generation.
 *
 * PURPOSE
 * -------
 * The receiver (hd_detect) collects CSI from every Wi-Fi packet it sees.
 * If the only source is router pings, packet timing is irregular and the
 * 1-second window may accumulate 2 frames one second and 15 the next —
 * making every variance feature noisy.
 *
 * This firmware runs on a SECOND ESP32-C6 (or any ESP32) placed ≥ 1 m from
 * the receiver.  It broadcasts a small ESP-NOW frame at a precise configurable
 * rate (default: 10 Hz) on a fixed channel.  The receiver's BSSID filter
 * automatically ignores these packets; the CSI is extracted regardless
 * because the Wi-Fi PHY captures CSI from all received frames.
 *
 * WIRING / PLACEMENT
 * ------------------
 *   • Place the sender at least 1 m from the receiver and ideally on the
 *     opposite side of the monitored area (maximises Fresnel zone coverage).
 *   • Both devices must be on the same Wi-Fi channel.
 *   • No association / no router needed for ESP-NOW itself.
 *   • If the receiver is connected to an AP on channel N, set
 *     CONFIG_SENDER_CHANNEL to N below.
 *
 * BUILD
 * -----
 *   idf.py -C csi_sender set-target esp32c6
 *   idf.py -C csi_sender build flash monitor
 *
 * The sender outputs "SEND,<seq>,<ts_us>" at 1 Hz to confirm it is running.
 */

#include <string.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_now.h"
#include "esp_timer.h"
#include "esp_task_wdt.h"
#include "rom/ets_sys.h"

/* ---- Configuration ------------------------------------------------------ */

/** Channel must match the AP channel the receiver is connected to.          */
#define CONFIG_SENDER_CHANNEL    6

/** Broadcast rate in Hz.  10 Hz is a good balance of SNR and CPU load.     */
#define CONFIG_SEND_RATE_HZ      10

/** Payload size in bytes.  1 byte is enough; larger improves PHY robustness. */
#define CONFIG_PAYLOAD_BYTES     32

/** Set to 1 to use an external antenna (u.FL connector).  0 = PCB trace.   */
#define CONFIG_USE_EXT_ANTENNA   0

static const char *TAG = "csi_sender";

/* ---- State -------------------------------------------------------------- */
static uint8_t  s_broadcast_mac[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};
static uint32_t s_seq = 0;
static uint8_t  s_payload[CONFIG_PAYLOAD_BYTES];

/* ---- Callbacks ---------------------------------------------------------- */
static void on_send(const uint8_t *mac, esp_now_send_status_t status)
{
    (void)mac; (void)status;
    /* No logging here — runs at CONFIG_SEND_RATE_HZ */
}

/* ---- Sender task -------------------------------------------------------- */
static void sender_task(void *arg)
{
    (void)arg;

    /* L-6 fix: subscribe this task to the task watchdog so a hang is detected */
    esp_task_wdt_add(NULL);

    const TickType_t period_ticks = pdMS_TO_TICKS(1000 / CONFIG_SEND_RATE_HZ);
    TickType_t last_wake = xTaskGetTickCount();

    uint32_t log_countdown = CONFIG_SEND_RATE_HZ;  /* log once per second */
    uint32_t send_err_cnt  = 0;

    while (1) {
        vTaskDelayUntil(&last_wake, period_ticks);

        /* L-6 fix: feed the watchdog each iteration */
        esp_task_wdt_reset();

        /* Fill payload with sequence number for identification */
        memset(s_payload, 0, sizeof(s_payload));
        memcpy(s_payload, &s_seq, sizeof(s_seq));

        /* L-6 fix: check esp_now_send return value */
        esp_err_t send_err = esp_now_send(s_broadcast_mac, s_payload, sizeof(s_payload));
        if (send_err != ESP_OK) {
            send_err_cnt++;
            /* Log at most once per second to avoid flooding */
            if (send_err_cnt == 1 || (send_err_cnt % CONFIG_SEND_RATE_HZ) == 0) {
                ets_printf("SEND_ERR,%d,cnt=%u\n", (int)send_err, (unsigned)send_err_cnt);
            }
        } else {
            send_err_cnt = 0;
        }

        if (--log_countdown == 0) {
            ets_printf("SEND,%u,%llu\n",
                       (unsigned)s_seq,
                       (unsigned long long)esp_timer_get_time());
            log_countdown = CONFIG_SEND_RATE_HZ;
        }

        s_seq++;
    }
}

/* ---- Wi-Fi + ESP-NOW init ----------------------------------------------- */
static void wifi_init(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));

    /* Set country and channel */
    wifi_country_t country = {
        .cc      = "NO",
        .schan   = 1,
        .nchan   = 13,
        .policy  = WIFI_COUNTRY_POLICY_MANUAL
    };
    ESP_ERROR_CHECK(esp_wifi_set_country(&country));

    ESP_ERROR_CHECK(esp_wifi_start());

    /* Force fixed channel — must match receiver's AP channel */
    ESP_ERROR_CHECK(esp_wifi_set_channel(CONFIG_SENDER_CHANNEL,
                                         WIFI_SECOND_CHAN_NONE));

    /* 2.4 GHz only, HT20 bandwidth for maximum CSI subcarrier count */
    /* (HT20 gives 56 usable subcarriers on C6 in LLTF mode)         */
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20));

#if CONFIG_USE_EXT_ANTENNA
    /* Switch to external antenna if fitted */
    ESP_ERROR_CHECK(esp_wifi_set_ant_gpio(&(wifi_ant_gpio_config_t){
        .gpio_cfg[0] = { .gpio_select = 1, .gpio_num = 3 }
    }));
    wifi_ant_config_t ant_cfg = {
        .rx_ant_mode   = WIFI_ANT_MODE_ANT0,
        .rx_ant_default= WIFI_ANT_ANT0,
        .tx_ant_mode   = WIFI_ANT_MODE_ANT0,
        .enabled_ant0  = 1,
        .enabled_ant1  = 0,
    };
    ESP_ERROR_CHECK(esp_wifi_set_ant(&ant_cfg));
#endif

    ESP_LOGI(TAG, "Wi-Fi ready, channel=%d rate=%d Hz payload=%d B",
             CONFIG_SENDER_CHANNEL, CONFIG_SEND_RATE_HZ, CONFIG_PAYLOAD_BYTES);
}

static void espnow_init(void)
{
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_send_cb(on_send));

    /* Register broadcast peer */
    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, s_broadcast_mac, 6);
    peer.channel = CONFIG_SENDER_CHANNEL;
    peer.ifidx   = ESP_IF_WIFI_STA;
    peer.encrypt = false;
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));

    ESP_LOGI(TAG, "ESP-NOW ready");
}

/* ---- app_main ------------------------------------------------------------- */
void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    esp_log_level_set("*", ESP_LOG_WARN);
    esp_log_level_set(TAG,  ESP_LOG_INFO);

    wifi_init();
    espnow_init();

    /* Print own MAC so receiver operator can confirm correct channel */
    uint8_t mac[6];
    esp_wifi_get_mac(ESP_IF_WIFI_STA, mac);
    ets_printf("SENDER_MAC," MACSTR ",ch=%d\n",
               MAC2STR(mac), CONFIG_SENDER_CHANNEL);

    xTaskCreate(sender_task, "csi_sender", 3072, NULL, 5, NULL);
}
