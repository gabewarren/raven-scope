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
 * Untethered use: the `P` command also saves the network to flash, with a
 * 16-byte key. The board then joins by itself at power-up and streams the same
 * records over UDP to a host on the network that proves it holds the key, so
 * it needs nothing from USB but power.
 *
 * Protocol, one record per line (serial at 115200 baud, or one or more lines
 * per UDP datagram):
 *
 *   device -> host
 *     RS,LOCK,<channel>,<rssi>,<bssid>,<ssid>   sensing this access point
 *     RS,CSI,<rssi>,<128 hex chars>             one frame: 64 subcarrier
 *                                               amplitudes, one byte each
 *     RS,ID,<4 hex>,<chip>,<join|passive>       which board this is and how it
 *                                               is sensing; sent just before
 *                                               every RS,LOCK
 *     RS,MOTION,<0-100>                         motion level, ten times a
 *                                               second; the same number the
 *                                               on-board display shows
 *     RS,INFO,<text>                            status message
 *
 *   host -> device
 *     J,<ssid hex>,<password hex>   join this network (UTF-8 bytes as hex);
 *                                   nothing is written to flash
 *     P,<ssid hex>,<password hex>,<key hex>
 *                                   join, and save the network and the 16-byte
 *                                   key to flash for untethered use
 *     F            forget the saved network and key
 *     T,<ssid>     listen passively to this network (empty ssid = strongest
 *                  AP in range)
 *     ?            report the current lock again
 *
 *   network host -> device, UDP port 8732
 *     RS?,<counter>,<mac>   subscribe for the next five seconds. <counter> is a
 *                           number that only ever increases; <mac> is the first
 *                           8 bytes, as hex, of HMAC-SHA256(key,
 *                           "<counter>|<sender's IP address>"). Binding the
 *                           sender's address stops another machine replaying a
 *                           captured request to redirect the stream to itself.
 */

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "esp_event.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lwip/ip_addr.h"
#include "lwip/sockets.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "ping/ping_sock.h"
#include "psa/crypto.h"

#include "board.h"
#include "console.h"
#include "display.h"
#include "emit.h"
#include "motion.h"

#define SUBCARRIERS 64
/* Records are reported to the host as bins 0..31 then -32..-1, which is how
 * the classic ESP32 delivers them. Wi-Fi 6 chips deliver -32..+31 instead. */
#if CONFIG_SOC_WIFI_HE_SUPPORT
#define CSI_FIRST_BIN 32
#else
#define CSI_FIRST_BIN 0
#endif
#define CSI_BYTES (SUBCARRIERS * 2) /* int8 imaginary, int8 real per subcarrier */
#define MIN_FRAME_GAP_US 25000      /* cap output at 40 frames/s: fits 115200 baud */
#define PING_PERIOD_MS 40           /* joined mode: 25 pings per second */
#define SILENCE_RESCAN_MS 8000      /* passive: AP moved channel or vanished */
#define RECONNECT_DELAY_MS 2000
#define UDP_PORT 8732
#define SUBSCRIBE_US (5 * 1000 * 1000)
#define KEY_BYTES 16
#define NVS_NAMESPACE "ravenscope"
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

/* Network streaming: only to a host that proves it holds the saved key. */
static uint8_t s_key[KEY_BYTES];
static bool s_have_key;
static int s_udp_sock = -1;
static SemaphoreHandle_t s_net_lock;
static struct sockaddr_in s_subscriber;
static int64_t s_subscribed_until_us;
static uint64_t s_last_counter;

void emit_line(const char *line, size_t len)
{
    fwrite(line, 1, len, stdout);
    fflush(stdout);
    if (s_udp_sock < 0) {
        return;
    }
    /* Held across the send so only one task writes to the socket at a time. */
    xSemaphoreTake(s_net_lock, portMAX_DELAY);
    if (esp_timer_get_time() < s_subscribed_until_us) {
        sendto(s_udp_sock, line, len, 0, (struct sockaddr *)&s_subscriber,
               sizeof(s_subscriber));
    }
    xSemaphoreGive(s_net_lock);
}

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
        int src = (i + CSI_FIRST_BIN) % SUBCARRIERS;
        float im = info->buf[2 * src];
        float re = info->buf[2 * src + 1];
        f.amp[i] = (uint8_t)lroundf(sqrtf(im * im + re * re)); /* max 181 */
    }
#if !CONFIG_SOC_WIFI_HE_SUPPORT
    /* The classic ESP32 reports the first four CSI bytes as unreliable. */
    f.amp[0] = 0;
    f.amp[1] = 0;
#endif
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
        emit_line(line, (size_t)n);
    }
}

static void report_lock(void)
{
    if (!s_locked) {
        printf("RS,INFO,not locked\n");
        return;
    }
    char line[96];
    /* First who this is and how it is sensing, so a host can tell several
     * boards apart and tell a join it asked for from a passive lock. */
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    int n = snprintf(line, sizeof(line), "RS,ID,%02x%02x,%s,%s\n", mac[4], mac[5],
                     BOARD_NAME, s_mode == MODE_JOIN ? "join" : "passive");
    emit_line(line, (size_t)n);
    n = snprintf(line, sizeof(line),
                 "RS,LOCK,%d,%d,%02x:%02x:%02x:%02x:%02x:%02x,%s\n", s_channel,
                 s_lock_rssi, s_bssid[0], s_bssid[1], s_bssid[2], s_bssid[3],
                 s_bssid[4], s_bssid[5], s_ssid);
    emit_line(line, (size_t)n);
}

static void start_csi(void)
{
    /* Legacy long training field only, so each CSI record has the same
     * 64-subcarrier layout whatever the data rate. */
#if CONFIG_SOC_WIFI_HE_SUPPORT
    /* Wi-Fi 6 chips report it only for 802.11g frames, which is why the
     * station is limited to 802.11g in app_main(). */
    wifi_csi_config_t csi = {
        .enable = 1,
        .acquire_csi_legacy = 1,
    };
#else
    wifi_csi_config_t csi = {
        .lltf_en = true,
        .htltf_en = false,
        .stbc_htltf2_en = false,
        .ltf_merge_en = false,
        .channel_filter_en = false,
        .manu_scale = false,
    };
#endif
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

/* ---- saved network ---------------------------------------------------- */

static void saved_network_write(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        printf("RS,INFO,could not save the network\n");
        return;
    }
    nvs_set_str(h, "ssid", s_target_ssid);
    nvs_set_str(h, "pass", s_password);
    nvs_set_blob(h, "key", s_key, KEY_BYTES);
    nvs_commit(h);
    nvs_close(h);
}

static bool saved_network_read(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    size_t ssid_len = sizeof(s_target_ssid), pass_len = sizeof(s_password);
    size_t key_len = KEY_BYTES;
    bool ok = nvs_get_str(h, "ssid", s_target_ssid, &ssid_len) == ESP_OK &&
              nvs_get_str(h, "pass", s_password, &pass_len) == ESP_OK &&
              nvs_get_blob(h, "key", s_key, &key_len) == ESP_OK &&
              key_len == KEY_BYTES && s_target_ssid[0] != '\0';
    nvs_close(h);
    if (!ok) {
        s_target_ssid[0] = '\0';
        s_password[0] = '\0';
    }
    return ok;
}

static void saved_network_erase(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_all(h);
        nvs_commit(h);
        nvs_close(h);
    }
}

/* ---- network subscribers --------------------------------------------- */

static bool hmac_sha256(const uint8_t *key, size_t key_len, const uint8_t *msg,
                        size_t msg_len, uint8_t out[32])
{
    psa_key_attributes_t attr = PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_type(&attr, PSA_KEY_TYPE_HMAC);
    psa_set_key_usage_flags(&attr, PSA_KEY_USAGE_SIGN_MESSAGE);
    psa_set_key_algorithm(&attr, PSA_ALG_HMAC(PSA_ALG_SHA_256));
    psa_key_id_t id;
    if (psa_crypto_init() != PSA_SUCCESS ||
        psa_import_key(&attr, key, key_len, &id) != PSA_SUCCESS) {
        return false;
    }
    size_t out_len = 0;
    psa_status_t st = psa_mac_compute(id, PSA_ALG_HMAC(PSA_ALG_SHA_256), msg, msg_len,
                                      out, 32, &out_len);
    psa_destroy_key(id);
    return st == PSA_SUCCESS && out_len == 32;
}

/* "RS?,<counter>,<16 hex>": true if the sender proves it holds our key. */
static bool hello_is_valid(const char *msg, const struct sockaddr_in *from)
{
    if (strncmp(msg, "RS?,", 4) != 0) {
        return false;
    }
    char *end;
    uint64_t counter = strtoull(msg + 4, &end, 10);
    if (end == msg + 4 || *end != ',' || counter <= s_last_counter) {
        return false;
    }
    const char *mac_hex = end + 1;
    uint8_t claimed[8];
    for (int i = 0; i < 8; i++) {
        int hi = hex_nibble(mac_hex[2 * i]);
        int lo = hi < 0 ? -1 : hex_nibble(mac_hex[2 * i + 1]);
        if (hi < 0 || lo < 0) {
            return false;
        }
        claimed[i] = (uint8_t)(hi << 4 | lo);
    }
    char ip[16];
    inet_ntoa_r(from->sin_addr, ip, sizeof(ip));
    char signed_text[48];
    int n = snprintf(signed_text, sizeof(signed_text), "%.*s|%s",
                     (int)(end - (msg + 4)), msg + 4, ip);
    uint8_t mac[32];
    if (!hmac_sha256(s_key, KEY_BYTES, (const uint8_t *)signed_text, (size_t)n, mac)) {
        return false;
    }
    uint8_t diff = 0;
    for (int i = 0; i < 8; i++) {
        diff |= (uint8_t)(mac[i] ^ claimed[i]);
    }
    if (diff != 0) {
        return false;
    }
    s_last_counter = counter;
    return true;
}

static void udp_task(void *arg)
{
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(UDP_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (sock < 0 || bind(sock, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
        printf("RS,INFO,network streaming unavailable\n");
        vTaskDelete(NULL);
        return;
    }
    s_udp_sock = sock;
    char msg[64];
    for (;;) {
        struct sockaddr_in from;
        socklen_t from_len = sizeof(from);
        int n = recvfrom(sock, msg, sizeof(msg) - 1, 0, (struct sockaddr *)&from, &from_len);
        if (n <= 0) {
            continue;
        }
        msg[n] = '\0';
        if (!s_have_key || !hello_is_valid(msg, &from)) {
            continue;
        }
        xSemaphoreTake(s_net_lock, portMAX_DELAY);
        s_subscriber = from;
        s_subscribed_until_us = esp_timer_get_time() + SUBSCRIBE_US;
        xSemaphoreGive(s_net_lock);
        /* Answer every request so the host learns what is being sensed. */
        if (s_locked) {
            report_lock();
        }
    }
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
    if ((line[0] == 'J' || line[0] == 'P') && line[1] == ',') {
        bool save = line[0] == 'P';
        char ssid[33];
        char password[65];
        char key[KEY_BYTES + 1];
        const char *sep = strchr(line + 2, ',');
        const char *sep2 = sep ? strchr(sep + 1, ',') : NULL;
        size_t pass_hex = !sep ? 0 : sep2 ? (size_t)(sep2 - (sep + 1)) : strlen(sep + 1);
        if (!sep || !hex_decode(line + 2, sep - (line + 2), ssid, sizeof(ssid)) ||
            !hex_decode(sep + 1, pass_hex, password, sizeof(password)) ||
            ssid[0] == '\0' || (save != (sep2 != NULL)) ||
            (save && (strlen(sep2 + 1) != KEY_BYTES * 2 ||
                      !hex_decode(sep2 + 1, KEY_BYTES * 2, key, sizeof(key))))) {
            printf("RS,INFO,bad join command\n");
            return CMD_NONE;
        }
        /* Joined, or still joining: a repeated command must not start over. */
        bool already_on = s_mode == MODE_JOIN &&
                          strcmp(ssid, s_target_ssid) == 0 &&
                          strcmp(password, s_password) == 0;
        strlcpy(s_target_ssid, ssid, sizeof(s_target_ssid));
        strlcpy(s_password, password, sizeof(s_password));
        if (save) {
            memcpy(s_key, key, KEY_BYTES);
            s_have_key = true;
            s_last_counter = 0;
            saved_network_write();
            printf("RS,INFO,network saved\n");
        }
        if (already_on) {
            if (s_locked) {
                report_lock();   /* nothing to redo */
            }
            return CMD_NONE;
        }
        return CMD_JOIN;
    }
    if (line[0] == 'F') {
        saved_network_erase();
        s_have_key = false;
        s_target_ssid[0] = '\0';
        s_password[0] = '\0';
        printf("RS,INFO,network forgotten\n");
        return CMD_LOCK;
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
    /* Refuse the 802.11b rates. On a weak link an access point falls back to
     * them, and those frames have no OFDM training field, so they carry no
     * CSI: the board stays on the network but senses nothing. Without them the
     * slowest rate left is 6 Mbit/s OFDM, which costs some range. */
    esp_wifi_config_11b_rate(WIFI_IF_STA, true);
    ESP_ERROR_CHECK(esp_wifi_start());
#if CONFIG_SOC_WIFI_HE_SUPPORT
    /* See start_csi(): only 802.11g frames yield the legacy training field. */
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G);
#endif
    /* 20 MHz keeps every CSI record at 64 subcarriers; no power save so the
     * radio is always listening. */
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW20);
    esp_wifi_set_ps(WIFI_PS_NONE);

    console_start();

    s_net_lock = xSemaphoreCreateMutex();
    s_frames = xQueueCreate(16, sizeof(frame_t));
    xTaskCreate(output_task, "csi_out", 4096, NULL, 5, NULL);
    xTaskCreate(udp_task, "udp", 4096, NULL, 4, NULL);
    motion_start();

    printf("RS,INFO,ravenscope-csi 5 ready\n");

    /* A saved network means the board may be running with no host on USB:
     * join it without being asked. */
    if (saved_network_read()) {
        s_have_key = true;
        s_mode = MODE_JOIN;
        join_network();
    }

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
        while (console_read_byte(&ch, 100)) {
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
