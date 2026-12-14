/* RavenScope CSI firmware.
 *
 * Turns an ESP32 into a Wi-Fi CSI sensor: it reports the Channel State
 * Information (per-subcarrier amplitude) of the frames one access point
 * transmits. Two modes, chosen by the host over the serial line:
 *
 *   Joined   Given a network name and password, it joins the network and pings
 *            the router 25 times a second. Every reply is an OFDM frame from
 *            the access point, so the CSI stream is steady. The password lives
 *            in RAM only and is never written to flash.
 *
 *   Passive  With no password it parks on an access point's channel in
 *            promiscuous mode and reports whatever that AP happens to send.
 *            This is often sparse: 2.4 GHz beacons usually use 802.11b
 *            modulation, which has no OFDM training field and so no CSI.
 *
 * Serial protocol, 115200 baud, one record per line:
 *
 *   device -> host
 *     RS,LOCK,<channel>,<rssi>,<bssid>,<ssid>   sensing this access point
 *     RS,CSI,<rssi>,<128 hex chars>             one frame: 64 subcarrier
 *                                               amplitudes, one byte each
 *     RS,MOTION,<0-100>                         motion level, ten times a
 *                                               second; the same number the
 *                                               on-board display shows
 *     RS,INFO,<text>                            status message
 *
 *   host -> device
 *     J,<ssid hex>,<password hex>   join this network (UTF-8 bytes as hex)
 *     T,<ssid>     listen passively to this network (empty ssid = strongest
 *                  AP in range)
 *     ?            report the current lock again
 */

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "lwip/ip_addr.h"
#include "nvs_flash.h"
#include "ping/ping_sock.h"

#include "display.h"
#include "motion.h"

#define SUBCARRIERS 64
#define CSI_BYTES (SUBCARRIERS * 2) /* int8 imaginary, int8 real per subcarrier */
#define MIN_FRAME_GAP_US 25000      /* cap output at 40 frames/s: fits 115200 baud */
#define PING_PERIOD_MS 40           /* joined mode: 25 pings per second */
#define SILENCE_RESCAN_MS 8000      /* passive: AP moved channel or vanished */
#define RECONNECT_DELAY_MS 2000
#define MAX_APS 20

typedef enum { MODE_PASSIVE, MODE_JOIN } sensor_mode_t;

typedef struct {
    int8_t rssi;
    uint8_t amp[SUBCARRIERS];
} frame_t;

static QueueHandle_t s_frames;
static sensor_mode_t s_mode = MODE_PASSIVE;
static uint8_t s_bssid[6];
static char s_ssid[33];          /* network being sensed */
static char s_target_ssid[33];   /* requested network; "" = strongest */
static char s_password[65];
static int s_channel;
static int s_lock_rssi;
static volatile bool s_locked;
static volatile bool s_got_ip;        /* joined: finish setup in the main loop */
static volatile bool s_reconnect;     /* joined: link dropped, try again */
static volatile uint32_t s_frames_seen;
static int64_t s_last_emit_us;
static esp_ip4_addr_t s_gateway;
static esp_ping_handle_t s_ping;
static wifi_ap_record_t s_aps[MAX_APS];

static void csi_cb(void *ctx, wifi_csi_info_t *info)
{
    if (!s_locked || !info || !info->buf || info->len != CSI_BYTES) {
        return;
    }
    if (memcmp(info->mac, s_bssid, 6) != 0) {
        return;
    }
    s_frames_seen++;
    int64_t now = esp_timer_get_time();
    if (now - s_last_emit_us < MIN_FRAME_GAP_US) {
        return;
    }
    s_last_emit_us = now;

    frame_t f;
    f.rssi = info->rx_ctrl.rssi;
    for (int i = 0; i < SUBCARRIERS; i++) {
        float im = info->buf[2 * i];
        float re = info->buf[2 * i + 1];
        f.amp[i] = (uint8_t)lroundf(sqrtf(im * im + re * re)); /* max 181 */
    }
    /* The ESP32 reports the first four CSI bytes as unreliable. */
    f.amp[0] = 0;
    f.amp[1] = 0;
    xQueueSend(s_frames, &f, 0);
    display_push_frame(f.amp, f.rssi);
    motion_push_frame(f.amp);
}

static void output_task(void *arg)
{
    static const char hex[] = "0123456789abcdef";
    frame_t f;
    char line[16 + SUBCARRIERS * 2 + 2];
    for (;;) {
        if (xQueueReceive(s_frames, &f, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        int n = snprintf(line, sizeof(line), "RS,CSI,%d,", f.rssi);
        for (int i = 0; i < SUBCARRIERS; i++) {
            line[n++] = hex[f.amp[i] >> 4];
            line[n++] = hex[f.amp[i] & 0x0f];
        }
        line[n++] = '\n';
        fwrite(line, 1, n, stdout);
        fflush(stdout);
    }
}

static void report_lock(void)
{
    if (!s_locked) {
        printf("RS,INFO,not locked\n");
        return;
    }
    printf("RS,LOCK,%d,%d,%02x:%02x:%02x:%02x:%02x:%02x,%s\n", s_channel,
           s_lock_rssi, s_bssid[0], s_bssid[1], s_bssid[2], s_bssid[3],
           s_bssid[4], s_bssid[5], s_ssid);
}

static void start_csi(void)
{
    /* Legacy long training field only: every OFDM frame carries it, so each
     * CSI record has the same 64-subcarrier layout whatever the data rate. */
    wifi_csi_config_t csi = {
        .lltf_en = true,
        .htltf_en = false,
        .stbc_htltf2_en = false,
        .ltf_merge_en = false,
        .channel_filter_en = false,
        .manu_scale = false,
    };
    esp_wifi_set_csi_config(&csi);
    esp_wifi_set_csi_rx_cb(csi_cb, NULL);
    esp_wifi_set_csi(true);
}

static void stop_sensing(void)
{
    s_locked = false;
    motion_reset();
    if (s_ping) {
        esp_ping_stop(s_ping);
        esp_ping_delete_session(s_ping);
        s_ping = NULL;
    }
    esp_wifi_set_csi(false);
    esp_wifi_set_promiscuous(false);
}

/* ---- passive mode ---------------------------------------------------- */

static bool lock_onto_ap(void)
{
    stop_sensing();
    display_set_status(DISP_SCANNING, s_target_ssid, 0);

    wifi_scan_config_t scan = {
        .ssid = s_target_ssid[0] ? (uint8_t *)s_target_ssid : NULL,
    };
    if (esp_wifi_scan_start(&scan, true) != ESP_OK) {
        printf("RS,INFO,scan failed\n");
        display_set_status(DISP_NO_NETWORK, s_target_ssid, 0);
        return false;
    }
    uint16_t count = MAX_APS;
    if (esp_wifi_scan_get_ap_records(&count, s_aps) != ESP_OK || count == 0) {
        printf("RS,INFO,no access point found%s%s\n",
               s_target_ssid[0] ? " for " : "", s_target_ssid);
        display_set_status(DISP_NO_NETWORK, s_target_ssid, 0);
        return false;
    }
    /* Records come back strongest first. */
    const wifi_ap_record_t *ap = &s_aps[0];
    memcpy(s_bssid, ap->bssid, 6);
    strlcpy(s_ssid, (const char *)ap->ssid, sizeof(s_ssid));
    s_channel = ap->primary;
    s_lock_rssi = ap->rssi;

    wifi_promiscuous_filter_t filter = {
        .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA,
    };
    esp_wifi_set_promiscuous_filter(&filter);
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(ap->primary, ap->second);
    start_csi();

    s_locked = true;
    display_set_status(DISP_LISTENING, s_ssid, s_channel);
    report_lock();
    return true;
}

/* ---- joined mode ----------------------------------------------------- */

static void on_net_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_mode != MODE_JOIN) {
            return;
        }
        const wifi_event_sta_disconnected_t *d = data;
        const char *why = "link lost";
        if (d->reason == WIFI_REASON_NO_AP_FOUND) {
            why = "network not found";
        } else if (d->reason == WIFI_REASON_AUTH_FAIL ||
                   d->reason == WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT ||
                   d->reason == WIFI_REASON_HANDSHAKE_TIMEOUT) {
            why = "wrong password?";
        }
        s_locked = false;
        display_set_status(DISP_JOINING, s_target_ssid, 0);
        printf("RS,INFO,not joined: %s (reason %d); retrying\n", why, d->reason);
        s_reconnect = true;
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = data;
        s_gateway = e->ip_info.gw;
        s_got_ip = true;
    }
}

static void join_network(void)
{
    stop_sensing();
    esp_wifi_disconnect();

    wifi_config_t conf = {0};
    strlcpy((char *)conf.sta.ssid, s_target_ssid, sizeof(conf.sta.ssid));
    strlcpy((char *)conf.sta.password, s_password, sizeof(conf.sta.password));
    esp_wifi_set_config(WIFI_IF_STA, &conf);
    s_got_ip = false;
    s_reconnect = false;
    display_set_status(DISP_JOINING, s_target_ssid, 0);
    esp_wifi_connect();
}

/* Associated and addressed: start pinging the router and reporting CSI. */
static void finish_join(void)
{
    wifi_ap_record_t ap;
    if (esp_wifi_sta_get_ap_info(&ap) != ESP_OK) {
        return;
    }
    memcpy(s_bssid, ap.bssid, 6);
    strlcpy(s_ssid, (const char *)ap.ssid, sizeof(s_ssid));
    s_channel = ap.primary;
    s_lock_rssi = ap.rssi;

    if (s_ping) {
        esp_ping_stop(s_ping);
        esp_ping_delete_session(s_ping);
        s_ping = NULL;
    }
    esp_ping_config_t ping = ESP_PING_DEFAULT_CONFIG();
    ip_addr_set_ip4_u32(&ping.target_addr, s_gateway.addr);
    ping.count = ESP_PING_COUNT_INFINITE;
    ping.interval_ms = PING_PERIOD_MS;
    ping.timeout_ms = 500;
    ping.data_size = 8;
    esp_ping_callbacks_t callbacks = {0};
    if (esp_ping_new_session(&ping, &callbacks, &s_ping) == ESP_OK) {
        esp_ping_start(s_ping);
    } else {
        printf("RS,INFO,could not start pinging the router\n");
    }

    start_csi();
    s_locked = true;
    display_set_status(DISP_JOINED, s_ssid, s_channel);
    report_lock();
}

/* ---- host commands --------------------------------------------------- */

static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* Decode `len` hex chars into a NUL-terminated string of at most cap-1 bytes. */
static bool hex_decode(const char *in, size_t len, char *out, size_t cap)
{
    if (len % 2 || len / 2 >= cap) {
        return false;
    }
    for (size_t i = 0; i < len / 2; i++) {
        int hi = hex_nibble(in[2 * i]);
        int lo = hex_nibble(in[2 * i + 1]);
        if (hi < 0 || lo < 0) {
            return false;
        }
        out[i] = (char)(hi << 4 | lo);
    }
    out[len / 2] = '\0';
    return true;
}

typedef enum { CMD_NONE, CMD_LOCK, CMD_JOIN } command_t;

static command_t handle_command(char *line)
{
    if (line[0] == '?') {
        report_lock();
        return CMD_NONE;
    }
    if (line[0] == 'T' && line[1] == ',') {
        strlcpy(s_target_ssid, line + 2, sizeof(s_target_ssid));
        s_password[0] = '\0';
        return CMD_LOCK;
    }
    if (line[0] == 'J' && line[1] == ',') {
        char ssid[33];
        char password[65];
        const char *sep = strchr(line + 2, ',');
        if (!sep || !hex_decode(line + 2, sep - (line + 2), ssid, sizeof(ssid)) ||
            !hex_decode(sep + 1, strlen(sep + 1), password, sizeof(password)) ||
            ssid[0] == '\0') {
            printf("RS,INFO,bad join command\n");
            return CMD_NONE;
        }
        /* Already on that network: nothing to redo. */
        if (s_mode == MODE_JOIN && s_locked && strcmp(ssid, s_target_ssid) == 0 &&
            strcmp(password, s_password) == 0) {
            report_lock();
            return CMD_NONE;
        }
        strlcpy(s_target_ssid, ssid, sizeof(s_target_ssid));
        strlcpy(s_password, password, sizeof(s_password));
        return CMD_JOIN;
    }
    return CMD_NONE;
}

void app_main(void)
{
    display_start();   /* first, so the screen shows the board is alive */

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_sta();
    esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, on_net_event, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_net_event, NULL);

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    esp_wifi_set_storage(WIFI_STORAGE_RAM);   /* credentials never reach flash */
    esp_wifi_set_mode(WIFI_MODE_STA);
    ESP_ERROR_CHECK(esp_wifi_start());
    /* 20 MHz keeps every CSI record at 64 subcarriers; no power save so the
     * radio is always listening. */
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW20);
    esp_wifi_set_ps(WIFI_PS_NONE);

    uart_driver_install(UART_NUM_0, 512, 0, 0, NULL, 0);

    s_frames = xQueueCreate(16, sizeof(frame_t));
    xTaskCreate(output_task, "csi_out", 4096, NULL, 5, NULL);
    motion_start();

    printf("RS,INFO,ravenscope-csi 3 ready\n");

    bool need_lock = true;   /* passive mode wants a (re)scan */
    char line[256];
    size_t line_len = 0;
    uint32_t seen_before = 0;
    int64_t seen_changed_us = esp_timer_get_time();
    int64_t reconnect_at_us = 0;

    for (;;) {
        if (s_mode == MODE_PASSIVE && need_lock) {
            if (lock_onto_ap()) {
                need_lock = false;
            } else {
                vTaskDelay(pdMS_TO_TICKS(2000));
            }
            seen_before = s_frames_seen;
            seen_changed_us = esp_timer_get_time();
        }

        uint8_t ch;
        while (uart_read_bytes(UART_NUM_0, &ch, 1, pdMS_TO_TICKS(100)) == 1) {
            if (ch != '\n' && ch != '\r') {
                if (line_len < sizeof(line) - 1) {
                    line[line_len++] = (char)ch;
                }
                continue;
            }
            line[line_len] = '\0';
            command_t cmd = line_len > 0 ? handle_command(line) : CMD_NONE;
            line_len = 0;
            if (cmd == CMD_LOCK) {
                if (s_mode == MODE_JOIN) {
                    s_mode = MODE_PASSIVE;
                    stop_sensing();
                    esp_wifi_disconnect();
                }
                need_lock = true;
            } else if (cmd == CMD_JOIN) {
                s_mode = MODE_JOIN;
                join_network();
            }
        }

        int64_t now = esp_timer_get_time();
        if (s_mode == MODE_JOIN) {
            if (s_got_ip) {
                s_got_ip = false;
                finish_join();
            }
            if (s_reconnect) {
                s_reconnect = false;
                reconnect_at_us = now + RECONNECT_DELAY_MS * 1000LL;
            }
            if (reconnect_at_us && now >= reconnect_at_us) {
                reconnect_at_us = 0;
                if (!s_locked) {
                    esp_wifi_connect();
                }
            }
        } else if (s_frames_seen != seen_before) {
            seen_before = s_frames_seen;
            seen_changed_us = now;
        } else if (s_locked && now - seen_changed_us > SILENCE_RESCAN_MS * 1000LL) {
            printf("RS,INFO,no frames from the access point; rescanning\n");
            need_lock = true;
        }
    }
}
