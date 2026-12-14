/* Status screen: what the board is doing, plus a live view of the CSI
 * spectrum so movement in the room is visible on the board itself.
 *
 * The panel, its wiring and its size come from board.h; the layout below
 * adapts to the height. */

#include "display.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "board.h"
#include "font_large.h"
#include "font_small.h"
#include "motion.h"

/* Spectrum: one bar per usable subcarrier. */
#define N_BARS 51
#define BAR_PITCH 6
#define BAR_W 5
#define SPEC_X 7
#define SPEC_W (N_BARS * BAR_PITCH)
#define STRIP_ROWS 16
#define METER_H 10

#if LCD_H >= 240
/* Title, status line, stats line, spectrum, motion meter. */
#define SHOW_TITLE 1
#define TEXT_X 10
#define DOT_X (LCD_W - 22)
#define DOT_Y 26
#define STATUS_Y 48
#define STATUS_W (LCD_W - 20)
#define STATS_Y 72
#define SPEC_Y 100
#define SPEC_H 108
#define METER_X 84
#define METER_Y 219
#else
/* Short panel with rounded corners: no title, the status dot shares the first
 * line, and text keeps clear of the corners. */
#define SHOW_TITLE 0
#define TEXT_X 20
#define DOT_X (LCD_W - 30)
#define DOT_Y 14
#define STATUS_Y 5
#define STATUS_W (LCD_W - 64)
#define STATS_Y 27
#define SPEC_Y 51
#define SPEC_H 90
#define METER_X 92
#define METER_Y 153
#endif
#define METER_W (LCD_W - METER_X - TEXT_X + 2)

#define RGB(r, g, b) ((uint16_t)((((r) & 0xf8) << 8) | (((g) & 0xfc) << 3) | ((b) >> 3)))
#define COL_BG RGB(11, 15, 26)
#define COL_PANEL RGB(20, 26, 42)
#define COL_TEXT RGB(232, 236, 244)
#define COL_DIM RGB(138, 148, 168)
#define COL_BAR RGB(138, 125, 255)
#define COL_BAR_TOP RGB(214, 208, 255)
#define COL_OK RGB(52, 211, 153)
#define COL_WAIT RGB(245, 165, 36)
#define COL_BAD RGB(239, 68, 68)

/* Subcarriers -26..-1 then +2..+26, i.e. left to right in frequency. */
static uint8_t s_bar_bin[N_BARS];

static spi_device_handle_t s_spi;
static uint16_t *s_buf;          /* DMA-capable scratch, RGB565 in wire() order */
static size_t s_buf_px;

static SemaphoreHandle_t s_status_lock;
static disp_state_t s_state = DISP_STARTING;
static char s_ssid[33];
static int s_channel;
static uint32_t s_status_version;

static uint8_t s_amp[64];
static volatile int8_t s_rssi;
static volatile uint32_t s_frame_count;

/* ---- panel ------------------------------------------------------------ */

static void IRAM_ATTR pre_transfer(spi_transaction_t *t)
{
    gpio_set_level(PIN_DC, (int)(intptr_t)t->user);
}

static void lcd_cmd(uint8_t cmd)
{
    spi_transaction_t t = {.length = 8, .flags = SPI_TRANS_USE_TXDATA, .user = (void *)0};
    t.tx_data[0] = cmd;
    spi_device_polling_transmit(s_spi, &t);
}

static void lcd_data(const void *data, size_t len)
{
    if (len == 0) {
        return;
    }
    spi_transaction_t t = {.length = len * 8, .tx_buffer = data, .user = (void *)1};
    if (len <= 4) {
        t.flags = SPI_TRANS_USE_TXDATA;   /* inline: no bounce buffer needed */
        memcpy(t.tx_data, data, len);
        spi_device_polling_transmit(s_spi, &t);
    } else if (len <= 32) {
        spi_device_polling_transmit(s_spi, &t);
    } else {
        spi_device_transmit(s_spi, &t);   /* sleeps while DMA runs */
    }
}

static void lcd_window(int x, int y, int w, int h)
{
    x += LCD_X_OFFSET;
    y += LCD_Y_OFFSET;
    uint8_t cols[4] = {x >> 8, x, (x + w - 1) >> 8, x + w - 1};
    uint8_t rows[4] = {y >> 8, y, (y + h - 1) >> 8, y + h - 1};
    lcd_cmd(0x2a);
    lcd_data(cols, 4);
    lcd_cmd(0x2b);
    lcd_data(rows, 4);
    lcd_cmd(0x2c);
}

/* A pixel in the byte order the panel reads it in. */
static inline uint16_t wire(uint16_t color)
{
#if LCD_LOW_BYTE_FIRST
    return color;
#else
    return (uint16_t)(color >> 8 | color << 8);   /* high byte first */
#endif
}

static void lcd_blit(int x, int y, int w, int h)
{
    lcd_window(x, y, w, h);
    lcd_data(s_buf, (size_t)w * h * 2);
}

static void lcd_fill(int x, int y, int w, int h, uint16_t color)
{
    if (w <= 0 || h <= 0) {
        return;
    }
    size_t total = (size_t)w * h;
    size_t chunk = total < s_buf_px ? total : s_buf_px;
    for (size_t i = 0; i < chunk; i++) {
        s_buf[i] = wire(color);
    }
    lcd_window(x, y, w, h);
    while (total) {
        size_t n = total < chunk ? total : chunk;
        lcd_data(s_buf, n * 2);
        total -= n;
    }
}

static bool lcd_init(void)
{
    gpio_config_t out = {
        .pin_bit_mask = (1ULL << PIN_DC) | (1ULL << PIN_BACKLIGHT),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&out);
    gpio_set_level(PIN_BACKLIGHT, 0);
#if PIN_RESET >= 0
    gpio_config_t rst = {
        .pin_bit_mask = 1ULL << PIN_RESET,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&rst);
    gpio_set_level(PIN_RESET, 0);
    vTaskDelay(pdMS_TO_TICKS(50));
    gpio_set_level(PIN_RESET, 1);
    vTaskDelay(pdMS_TO_TICKS(120));
#endif

    spi_bus_config_t bus = {
        .sclk_io_num = PIN_SCLK,
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = -1,   /* write-only: the panel is never read */
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = SPEC_W * STRIP_ROWS * 2,
    };
    if (spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO) != ESP_OK) {
        return false;
    }

    spi_device_interface_config_t dev = {
        .clock_speed_hz = 40 * 1000 * 1000,
        .mode = 0,
        .spics_io_num = PIN_CS,
        .queue_size = 4,
        .pre_cb = pre_transfer,
    };
    if (spi_bus_add_device(SPI2_HOST, &dev, &s_spi) != ESP_OK) {
        return false;
    }

    s_buf_px = SPEC_W * STRIP_ROWS;
    s_buf = heap_caps_malloc(s_buf_px * 2, MALLOC_CAP_DMA);
    if (!s_buf) {
        return false;
    }

    /* Each entry: command, parameter count, parameters. 0x36 selects the
     * orientation and colour order; 0x3a = 0x55 selects 16-bit pixels. */
#if BOARD_LCD_ST7789
    static const uint8_t init[] = {
        0x36, 1, 0x60,                   /* landscape, RGB */
        0x3a, 1, 0x55,
        0xb0, 2, 0x00, 0xe8,
        0xb2, 5, 0x0c, 0x0c, 0x00, 0x33, 0x33,
        0xb7, 1, 0x35,
        0xbb, 1, 0x35,
        0xc0, 1, 0x2c,
        0xc2, 1, 0x01,
        0xc3, 1, 0x13,
        0xc4, 1, 0x20,
        0xc6, 1, 0x0f,
        0xd0, 2, 0xa4, 0xa1,
        0xd6, 1, 0xa1,
        0xe0, 14, 0xf0, 0x00, 0x04, 0x04, 0x04, 0x05, 0x29, 0x33,
                  0x3e, 0x38, 0x12, 0x12, 0x28, 0x30,
        0xe1, 14, 0xf0, 0x07, 0x0a, 0x0d, 0x0b, 0x07, 0x28, 0x33,
                  0x3e, 0x36, 0x14, 0x14, 0x29, 0x32,
        0x21, 0,                         /* inversion on: this panel needs it */
    };
#else
    static const uint8_t init[] = {
        0xef, 3, 0x03, 0x80, 0x02,
        0xcf, 3, 0x00, 0xc1, 0x30,
        0xed, 4, 0x64, 0x03, 0x12, 0x81,
        0xe8, 3, 0x85, 0x00, 0x78,
        0xcb, 5, 0x39, 0x2c, 0x00, 0x34, 0x02,
        0xf7, 1, 0x20,
        0xea, 2, 0x00, 0x00,
        0xc0, 1, 0x23,
        0xc1, 1, 0x10,
        0xc5, 2, 0x3e, 0x28,
        0xc7, 1, 0x86,
        0x36, 1, 0x28,
        0x3a, 1, 0x55,
        0xb1, 2, 0x00, 0x18,
        0xb6, 3, 0x08, 0x82, 0x27,
        0xf2, 1, 0x00,
        0x26, 1, 0x01,
        0xe0, 15, 0x0f, 0x31, 0x2b, 0x0c, 0x0e, 0x08, 0x4e, 0xf1,
                  0x37, 0x07, 0x10, 0x03, 0x0e, 0x09, 0x00,
        0xe1, 15, 0x00, 0x0e, 0x14, 0x03, 0x11, 0x07, 0x31, 0xc1,
                  0x48, 0x08, 0x0f, 0x0c, 0x31, 0x36, 0x0f,
    };
#endif
    lcd_cmd(0x01);                       /* software reset */
    vTaskDelay(pdMS_TO_TICKS(150));
    lcd_cmd(0x11);                       /* sleep out: the ST7789 wants it first */
    vTaskDelay(pdMS_TO_TICKS(120));
    for (size_t i = 0; i < sizeof(init);) {
        uint8_t n = init[i + 1];
        lcd_cmd(init[i]);
        lcd_data(&init[i + 2], n);
        i += 2 + n;
    }
    lcd_cmd(0x11);                       /* sleep out */
    vTaskDelay(pdMS_TO_TICKS(120));
    lcd_fill(0, 0, LCD_W, LCD_H, COL_BG);
    lcd_cmd(0x29);                       /* display on */
    gpio_set_level(PIN_BACKLIGHT, 1);
    return true;
}

/* ---- text ------------------------------------------------------------- */

static uint16_t blend(uint16_t fg, uint16_t bg, int alpha /* 0..15 */)
{
    int r = ((bg >> 11) * (15 - alpha) + (fg >> 11) * alpha) / 15;
    int g = (((bg >> 5) & 0x3f) * (15 - alpha) + ((fg >> 5) & 0x3f) * alpha) / 15;
    int b = ((bg & 0x1f) * (15 - alpha) + (fg & 0x1f) * alpha) / 15;
    return (uint16_t)(r << 11 | g << 5 | b);
}

/* Draw `text` in a field `field_w` wide, clearing whatever was there before. */
static void draw_text(const font_t *font, int x, int y, int field_w,
                      const char *text, uint16_t fg, uint16_t bg)
{
    uint16_t shade[16];
    for (int a = 0; a < 16; a++) {
        shade[a] = wire(blend(fg, bg, a));
    }
    int end = x + field_w;
    for (const char *p = text; *p; p++) {
        uint8_t c = (uint8_t)*p;
        if (c < font->first || c > font->last) {
            c = '?';
        }
        const glyph_t *g = &font->glyphs[c - font->first];
        int cw = g->advance, ch = font->height;
        if (cw <= 0) {
            continue;
        }
        if (x + cw > end || (size_t)cw * ch > s_buf_px) {
            break;
        }
        for (int i = 0; i < cw * ch; i++) {
            s_buf[i] = shade[0];
        }
        int row_bytes = (g->w + 1) / 2;
        for (int gy = 0; gy < g->h; gy++) {
            int cy = g->yoff + gy;
            if (cy < 0 || cy >= ch) {
                continue;
            }
            const uint8_t *row = font->data + g->offset + gy * row_bytes;
            for (int gx = 0; gx < g->w; gx++) {
                int cx = g->xoff + gx;
                if (cx < 0 || cx >= cw) {
                    continue;
                }
                uint8_t pair = row[gx / 2];
                int alpha = gx % 2 ? pair & 0x0f : pair >> 4;
                if (alpha) {
                    s_buf[cy * cw + cx] = shade[alpha];
                }
            }
        }
        lcd_blit(x, y, cw, ch);
        x += cw;
    }
    lcd_fill(x, y, end - x, font->height, bg);
}

static void draw_dot(int cx, int cy, int radius, uint16_t color)
{
    int size = radius * 2 + 1;
    for (int y = 0; y < size; y++) {
        for (int x = 0; x < size; x++) {
            int dx = x - radius, dy = y - radius;
            int d2 = dx * dx + dy * dy, r2 = radius * radius;
            int alpha = d2 <= r2 - radius ? 15 : d2 <= r2 + radius ? 7 : 0;
            s_buf[y * size + x] = wire(blend(color, COL_BG, alpha));
        }
    }
    lcd_blit(cx - radius, cy - radius, size, size);
}

/* ---- screen ----------------------------------------------------------- */

static void draw_status(disp_state_t state, const char *ssid, int channel)
{
    char line[64];
    uint16_t dot = COL_WAIT;
    const char *name = ssid[0] ? ssid : "Wi-Fi";
    switch (state) {
    case DISP_STARTING:
        snprintf(line, sizeof(line), "Starting up");
        break;
    case DISP_SCANNING:
        snprintf(line, sizeof(line), "Looking for %s", name);
        break;
    case DISP_LISTENING:
        snprintf(line, sizeof(line), "Listening to %s", name);
        dot = COL_OK;
        break;
    case DISP_JOINING:
        snprintf(line, sizeof(line), "Joining %s...", name);
        break;
    case DISP_JOINED:
        snprintf(line, sizeof(line), "On Wi-Fi: %s", name);
        dot = COL_OK;
        break;
    default:
        snprintf(line, sizeof(line), "No network found");
        dot = COL_BAD;
        break;
    }
    draw_dot(DOT_X, DOT_Y, 7, dot);
    draw_text(&font_small, TEXT_X, STATUS_Y, STATUS_W, line, COL_TEXT, COL_BG);
    (void)channel;
}

static void draw_stats(bool live, int channel, int rssi, int fps)
{
    char line[64];
    if (live) {
        snprintf(line, sizeof(line), "ch %d    %d dBm    %d frames/s", channel, rssi, fps);
    } else {
        snprintf(line, sizeof(line), "no signal data yet");
    }
    draw_text(&font_small, TEXT_X, STATS_Y, LCD_W - 2 * TEXT_X, line, COL_DIM, COL_BG);
}

static void draw_spectrum(const float *level)
{
    int height[N_BARS];
    for (int i = 0; i < N_BARS; i++) {
        float v = level[i] < 0 ? 0 : level[i] > 1 ? 1 : level[i];
        height[i] = (int)(v * (SPEC_H - 2) + 0.5f);
    }
    for (int y0 = 0; y0 < SPEC_H; y0 += STRIP_ROWS) {
        int rows = SPEC_H - y0 < STRIP_ROWS ? SPEC_H - y0 : STRIP_ROWS;
        for (int r = 0; r < rows; r++) {
            int from_bottom = SPEC_H - 1 - (y0 + r);
            uint16_t *out = s_buf + r * SPEC_W;
            for (int i = 0; i < N_BARS; i++) {
                uint16_t c = COL_PANEL;
                if (from_bottom < height[i]) {
                    c = from_bottom >= height[i] - 2 ? COL_BAR_TOP : COL_BAR;
                }
                uint16_t px = wire(c), gap = wire(COL_BG);
                for (int k = 0; k < BAR_W; k++) {
                    *out++ = px;
                }
                *out++ = gap;
            }
        }
        lcd_blit(SPEC_X, SPEC_Y + y0, SPEC_W, rows);
    }
}

static void draw_meter(float value)
{
    int filled = (int)((value < 0 ? 0 : value > 1 ? 1 : value) * METER_W);
    uint16_t color = value > 0.55f ? COL_WAIT : COL_OK;
    lcd_fill(METER_X, METER_Y, filled, METER_H, color);
    lcd_fill(METER_X + filled, METER_Y, METER_W - filled, METER_H, COL_PANEL);
}

static void display_task(void *arg)
{
    if (SHOW_TITLE) {
        draw_text(&font_large, TEXT_X, 6, 250, "RavenScope", COL_TEXT, COL_BG);
    }
    draw_text(&font_small, TEXT_X, METER_Y - 7, METER_X - TEXT_X - 4, "motion", COL_DIM, COL_BG);

    float level[N_BARS] = {0};      /* drawn bar heights, 0..1 */
    float peak = 1.0f;
    uint32_t seen_version = UINT32_MAX, last_count = 0, fps_count = 0;
    int fps = 0, tick = 0;
    bool had_frames = false;
    disp_state_t state = DISP_STARTING;
    char ssid[33] = "";
    int channel = 0;

    for (;;) {
        xSemaphoreTake(s_status_lock, portMAX_DELAY);
        bool changed = seen_version != s_status_version;
        if (changed) {
            seen_version = s_status_version;
            state = s_state;
            channel = s_channel;
            strlcpy(ssid, s_ssid, sizeof(ssid));
        }
        xSemaphoreGive(s_status_lock);
        if (changed) {
            draw_status(state, ssid, channel);
        }

        uint32_t count = s_frame_count;
        bool fresh = count != last_count;
        fps_count += count - last_count;
        last_count = count;
        bool sensing = state == DISP_JOINED || state == DISP_LISTENING;

        if (fresh && sensing) {
            uint8_t amp[N_BARS];
            float top = 1;
            for (int i = 0; i < N_BARS; i++) {
                amp[i] = s_amp[s_bar_bin[i]];
                if (amp[i] > top) {
                    top = amp[i];
                }
            }
            peak += 0.15f * (top - peak);
            for (int i = 0; i < N_BARS; i++) {
                level[i] += 0.5f * (amp[i] / (peak * 1.1f) - level[i]);
            }
            had_frames = true;
        } else if (!sensing) {
            had_frames = false;
            for (int i = 0; i < N_BARS; i++) {
                level[i] *= 0.7f;
            }
        }
        draw_spectrum(level);
        /* The same number the dashboard shows: see motion.c. */
        draw_meter(sensing ? motion_level() : 0);

        if (++tick % 10 == 0 || changed) {
            if (tick % 10 == 0) {
                fps = (int)fps_count;
                fps_count = 0;
            }
            draw_stats(sensing && had_frames, channel, s_rssi, fps);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

/* ---- public ----------------------------------------------------------- */

bool display_start(void)
{
    for (int i = 0; i < 26; i++) {
        s_bar_bin[i] = (uint8_t)(38 + i);          /* -26..-1 */
    }
    for (int i = 0; i < 25; i++) {
        s_bar_bin[26 + i] = (uint8_t)(2 + i);      /* +2..+26 */
    }
    s_status_lock = xSemaphoreCreateMutex();
    if (!lcd_init()) {
        return false;
    }
    xTaskCreate(display_task, "display", 4096, NULL, 2, NULL);
    return true;
}

void display_set_status(disp_state_t state, const char *ssid, int channel)
{
    if (!s_status_lock) {
        return;
    }
    xSemaphoreTake(s_status_lock, portMAX_DELAY);
    s_state = state;
    s_channel = channel;
    strlcpy(s_ssid, ssid ? ssid : "", sizeof(s_ssid));
    s_status_version++;
    xSemaphoreGive(s_status_lock);
}

void display_push_frame(const uint8_t *amp, int8_t rssi)
{
    memcpy(s_amp, amp, sizeof(s_amp));
    s_rssi = rssi;
    s_frame_count++;
}
