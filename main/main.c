#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "esp_log.h"

/* Optional: include if you want to draw a splash/background from your earlier test */
// #include "image1_rgb565.h"

static const char *TAG = "RADAR_LCD";

/* ---------------- Radar UART1 (256k) ---------------- */
#define RADAR_UART_NUM      UART_NUM_1
#define PIN_RADAR_RX        38      // Radar TX -> ESP32-S3 RX
#define PIN_RADAR_TX        40      // ESP32-S3 TX -> Radar RX
#define RADAR_BAUD_RATE     256000
#define RADAR_FRAME_LEN     30      // AA FF 03 00 + 3*8B + 55 CC

#define TARGET_MIN_HITS             2       // Consecutive valid frames required before displaying
#define TARGET_HOLD_FRAMES          5       // Missed/invalid frames tolerated before hiding an active target

#define NEAR_FIELD_BLIND_MM         250     // Hard blind zone for RF self-coupling / housing reflections
#define NEAR_FIELD_STATIC_MM        600     // Suppress targets born stationary within this radius
#define NEAR_FIELD_STATIC_SPD_CM_S  10      // Speed threshold (cm/s) for stationary near-field ghost rejection

#define KF_MEAS_VAR                 6400.0f     // Position measurement variance (80 mm std dev)^2
#define KF_ACCEL_VAR                250000.0f   // Process acceleration variance (500 mm/s^2)^2
#define KF_RESET_JUMP_MM            1200.0f     // Re-init filter if slot swaps to a distant target
#define KF_COAST_VEL_DAMP           0.85f       // Velocity decay per missed frame during predict-only coasting

#define DISPLAY_DEADBAND_MM         60          // Ignore sub-6 cm jitter when target is stationary
#define DISPLAY_MOVE_SPD_CM_S       15          // Bypass deadband when Doppler speed indicates motion

/* ---------------- LCD SPI (verified wiring) ---------------- */
#define LCD_SPI_HOST        SPI2_HOST
#define PIN_LCD_SCLK        4       // SCL -> GPIO 4
#define PIN_LCD_MOSI        6       // SDA -> GPIO 6
#define PIN_LCD_CS          10      // CS  -> GPIO 10
#define PIN_LCD_DC          17      // DC  -> GPIO 17
#define PIN_LCD_RST         15      // RST -> GPIO 15
#define PIN_LCD_BL          11      // BL  -> GPIO 11
#define LCD_SPI_HZ          40000000
#define LCD_MAX_CHUNK_BYTES 32768

#define LCD_W               480
#define LCD_H               320

/* RGB565 (byte-swapped for big-endian SPI panel writes) */
#define SWAP16(c)           ((uint16_t)(((c) >> 8) | ((c) << 8)))
#define COL_BLACK           SWAP16(0x0000)
#define COL_WHITE           SWAP16(0xFFFF)
#define COL_RED             SWAP16(0xF800)
#define COL_GREEN           SWAP16(0x07E0)
#define COL_CYAN            SWAP16(0x07FF)
#define COL_YELLOW          SWAP16(0xFFE0)
#define COL_DARKGRAY        SWAP16(0x2104)

typedef struct {
    float pos;
    float vel;
    float p00;
    float p01;
    float p11;
} kf1d_t;

typedef struct {
    bool active;
    bool kf_initialized;
    uint8_t consecutive_valid_frames;
    uint8_t missed_frames;
    int16_t x_mm;
    int16_t y_mm;
    int16_t disp_x_mm;
    int16_t disp_y_mm;
    int16_t speed_cm_s;
    uint16_t dist_mm;
    kf1d_t kf_x;
    kf1d_t kf_y;
} radar_target_t;

static float s_sin_lut[121];
static float s_cos_lut[121];

static void init_trig_lut(void)
{
    const float deg_to_rad = 0.01745329252f;
    for (int angle = -60; angle <= 60; angle++) {
        float a = angle * deg_to_rad;
        s_sin_lut[angle + 60] = sinf(a);
        s_cos_lut[angle + 60] = cosf(a);
    }
}

static spi_device_handle_t s_lcd_spi = NULL;
static uint16_t *s_fb = NULL;

/* ---------------- Minimal 5x7 ASCII Font ---------------- */
static const uint8_t FONT5X7[][5] = {
    [' '] = {0x00,0x00,0x00,0x00,0x00}, ['-'] = {0x08,0x08,0x08,0x08,0x08},
    ['+'] = {0x08,0x08,0x3E,0x08,0x08}, ['.'] = {0x00,0x60,0x60,0x00,0x00},
    [':'] = {0x00,0x36,0x36,0x00,0x00}, ['/'] = {0x20,0x10,0x08,0x04,0x02},
    ['0'] = {0x3E,0x51,0x49,0x45,0x3E}, ['1'] = {0x00,0x42,0x7F,0x40,0x00},
    ['2'] = {0x42,0x61,0x51,0x49,0x46}, ['3'] = {0x21,0x41,0x45,0x4B,0x31},
    ['4'] = {0x18,0x14,0x12,0x7F,0x10}, ['5'] = {0x27,0x45,0x45,0x45,0x39},
    ['6'] = {0x3C,0x4A,0x49,0x49,0x30}, ['7'] = {0x01,0x71,0x09,0x05,0x03},
    ['8'] = {0x36,0x49,0x49,0x49,0x36}, ['9'] = {0x06,0x49,0x49,0x29,0x1E},
    ['A'] = {0x7E,0x11,0x11,0x11,0x7E}, ['B'] = {0x7C,0x12,0x11,0x12,0x7C},
    ['C'] = {0x3E,0x41,0x41,0x41,0x22}, ['G'] = {0x3E,0x41,0x49,0x49,0x7A},
    ['D'] = {0x7F,0x41,0x41,0x22,0x1C}, ['E'] = {0x7F,0x49,0x49,0x49,0x41},
    ['H'] = {0x7F,0x08,0x08,0x08,0x7F}, ['P'] = {0x7F,0x09,0x09,0x09,0x06},
    ['F'] = {0x7F,0x09,0x09,0x09,0x01}, ['I'] = {0x00,0x41,0x7F,0x41,0x00},
    ['L'] = {0x7F,0x40,0x40,0x40,0x40}, ['M'] = {0x7F,0x02,0x0C,0x02,0x7F},
    ['N'] = {0x7F,0x04,0x08,0x10,0x7F}, ['O'] = {0x3E,0x41,0x41,0x41,0x3E},
    ['R'] = {0x7F,0x09,0x19,0x29,0x46}, ['S'] = {0x46,0x49,0x49,0x49,0x31},
    ['T'] = {0x01,0x01,0x7F,0x01,0x01}, ['X'] = {0x63,0x14,0x08,0x14,0x63},
    ['U'] = {0x3F,0x40,0x40,0x40,0x3F}, ['V'] = {0x1F,0x20,0x40,0x20,0x1F},
    ['W'] = {0x3F,0x40,0x38,0x40,0x3F}, ['Y'] = {0x07,0x08,0x70,0x08,0x07},
    ['Z'] = {0x61,0x51,0x49,0x45,0x43}, ['m'] = {0x7C,0x04,0x78,0x04,0x78},
};

static void lcd_cmd(uint8_t cmd)
{
    spi_transaction_t t = { .length = 8, .tx_buffer = &cmd };
    gpio_set_level(PIN_LCD_DC, 0);
    gpio_set_level(PIN_LCD_CS, 0);
    ESP_ERROR_CHECK(spi_device_polling_transmit(s_lcd_spi, &t));
    gpio_set_level(PIN_LCD_CS, 1);
}

static void lcd_data(const uint8_t *data, size_t len)
{
    if (len == 0) return;

    gpio_set_level(PIN_LCD_DC, 1);
    gpio_set_level(PIN_LCD_CS, 0);

    size_t offset = 0;
    while (offset < len) {
        size_t chunk = len - offset;
        if (chunk > LCD_MAX_CHUNK_BYTES) {
            chunk = LCD_MAX_CHUNK_BYTES;
        }

        spi_transaction_t t = {
            .length = chunk * 8,
            .tx_buffer = data + offset,
        };
        esp_err_t err = spi_device_polling_transmit(s_lcd_spi, &t);
        if (err != ESP_OK) {
            gpio_set_level(PIN_LCD_CS, 1);
            ESP_ERROR_CHECK(err);
        }
        offset += chunk;
    }

    gpio_set_level(PIN_LCD_CS, 1);
}

static void lcd_init_basic(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_LCD_CS) | (1ULL << PIN_LCD_DC) |
                        (1ULL << PIN_LCD_RST) | (1ULL << PIN_LCD_BL),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    gpio_set_level(PIN_LCD_BL, 1);

    gpio_set_level(PIN_LCD_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(50));
    gpio_set_level(PIN_LCD_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(120));

    spi_bus_config_t bus = {
        .mosi_io_num = PIN_LCD_MOSI,
        .miso_io_num = -1,
        .sclk_io_num = PIN_LCD_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_MAX_CHUNK_BYTES,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_SPI_HOST, &bus, SPI_DMA_CH_AUTO));

    spi_device_interface_config_t dev = {
        .clock_speed_hz = LCD_SPI_HZ,
        .mode = 0,
        .spics_io_num = -1,
        .queue_size = 4,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(LCD_SPI_HOST, &dev, &s_lcd_spi));

    /* Generic ILI9341/ST7789-style power/MADCTL/PIXFMT bring-up */
    lcd_cmd(0x01); vTaskDelay(pdMS_TO_TICKS(120));
    lcd_cmd(0x11); vTaskDelay(pdMS_TO_TICKS(120));
    lcd_cmd(0x3A); uint8_t pf = 0x55; lcd_data(&pf, 1);
    /* MADCTL MY|MX|MV|BGR rotates landscape 180 degrees and selects BGR panel order. */
    lcd_cmd(0x36); uint8_t mad = 0xE8; lcd_data(&mad, 1);
    lcd_cmd(0x29); vTaskDelay(pdMS_TO_TICKS(20));

    s_fb = heap_caps_malloc(LCD_W * LCD_H * sizeof(uint16_t), MALLOC_CAP_DMA);
    configASSERT(s_fb != NULL);
}

static void lcd_flush_fb(void)
{
    uint8_t addr[4];
    lcd_cmd(0x2A);
    addr[0] = 0; addr[1] = 0; addr[2] = (LCD_W - 1) >> 8; addr[3] = (LCD_W - 1) & 0xFF;
    lcd_data(addr, 4);
    lcd_cmd(0x2B);
    addr[0] = 0; addr[1] = 0; addr[2] = (LCD_H - 1) >> 8; addr[3] = (LCD_H - 1) & 0xFF;
    lcd_data(addr, 4);
    lcd_cmd(0x2C);
    lcd_data((const uint8_t *)s_fb, LCD_W * LCD_H * sizeof(uint16_t));
}

static void fb_rect(int x, int y, int w, int h, uint16_t col)
{
    for (int yy = y; yy < y + h; yy++) {
        if (yy < 0 || yy >= LCD_H) continue;
        for (int xx = x; xx < x + w; xx++) {
            if (xx < 0 || xx >= LCD_W) continue;
            s_fb[yy * LCD_W + xx] = col;
        }
    }
}

static void fb_char(int x, int y, char c, uint16_t fg, uint16_t bg, int scale)
{
    const uint8_t *g = FONT5X7[(uint8_t)c];
    for (int col = 0; col < 5; col++) {
        uint8_t bits = g ? g[col] : 0;
        for (int row = 0; row < 7; row++) {
            uint16_t color = (bits & (1 << row)) ? fg : bg;
            fb_rect(x + col * scale, y + row * scale, scale, scale, color);
        }
    }
}

static void fb_text(int x, int y, const char *s, uint16_t fg, uint16_t bg, int scale)
{
    while (*s) {
        fb_char(x, y, *s++, fg, bg, scale);
        x += 6 * scale;
    }
}

static void fb_line(int x0, int y0, int x1, int y1, uint16_t col)
{
    int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    for (;;) {
        fb_rect(x0, y0, 1, 1, col);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

static void fb_fill_circle(int cx, int cy, int radius, uint16_t col)
{
    for (int dy = -radius; dy <= radius; dy++) {
        int dx = (int)sqrtf((float)(radius * radius - dy * dy));
        fb_rect(cx - dx, cy + dy, 2 * dx + 1, 1, col);
    }
}

static void fb_arc(int cx, int cy, int arc_radius, int start_deg, int end_deg, uint16_t col)
{
    if (arc_radius <= 0) return;
    if (start_deg < -60) start_deg = -60;
    if (end_deg > 60) end_deg = 60;
    if (start_deg > end_deg) return;

    int px = cx + (int)(s_sin_lut[start_deg + 60] * arc_radius);
    int py = cy - (int)(s_cos_lut[start_deg + 60] * arc_radius);

    for (int angle = start_deg + 1; angle <= end_deg; angle++) {
        int nx = cx + (int)(s_sin_lut[angle + 60] * arc_radius);
        int ny = cy - (int)(s_cos_lut[angle + 60] * arc_radius);
        fb_line(px, py, nx, ny, col);
        px = nx;
        py = ny;
    }
}

/* ---------------- LD2450 Multi-Target Configuration ---------------- */
static void radar_enable_multi_target(void)
{
    const uint8_t cmd_enable_cfg[] = {
        0xFD, 0xFC, 0xFB, 0xFA, 0x04, 0x00, 0xFF, 0x00, 0x01, 0x00,
        0x04, 0x03, 0x02, 0x01
    };
    const uint8_t cmd_multi_target[] = {
        0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0x90, 0x00,
        0x04, 0x03, 0x02, 0x01
    };
    const uint8_t cmd_end_cfg[] = {
        0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0xFE, 0x00,
        0x04, 0x03, 0x02, 0x01
    };

    uart_write_bytes(RADAR_UART_NUM, cmd_enable_cfg, sizeof(cmd_enable_cfg));
    uart_wait_tx_done(RADAR_UART_NUM, pdMS_TO_TICKS(50));
    vTaskDelay(pdMS_TO_TICKS(50));

    uart_write_bytes(RADAR_UART_NUM, cmd_multi_target, sizeof(cmd_multi_target));
    uart_wait_tx_done(RADAR_UART_NUM, pdMS_TO_TICKS(50));
    vTaskDelay(pdMS_TO_TICKS(50));

    uart_write_bytes(RADAR_UART_NUM, cmd_end_cfg, sizeof(cmd_end_cfg));
    uart_wait_tx_done(RADAR_UART_NUM, pdMS_TO_TICKS(50));
    vTaskDelay(pdMS_TO_TICKS(50));

    uart_flush_input(RADAR_UART_NUM);
    ESP_LOGI(TAG, "LD2450 multi-target tracking enabled");
}

/* ---------------- 1D Constant-Velocity Kalman Filter ---------------- */
static void kf1d_init(kf1d_t *kf, float pos)
{
    kf->pos = pos;
    kf->vel = 0.0f;
    kf->p00 = 10000.0f;
    kf->p01 = 0.0f;
    kf->p11 = 1000000.0f;
}

static void kf1d_predict(kf1d_t *kf, float dt)
{
    float dt2 = dt * dt;
    float dt3 = dt2 * dt;
    float dt4 = dt2 * dt2;

    kf->pos += kf->vel * dt;

    float p00 = kf->p00 + 2.0f * dt * kf->p01 + dt2 * kf->p11 + 0.25f * dt4 * KF_ACCEL_VAR;
    float p01 = kf->p01 + dt * kf->p11 + 0.5f * dt3 * KF_ACCEL_VAR;
    float p11 = kf->p11 + dt2 * KF_ACCEL_VAR;

    kf->p00 = p00;
    kf->p01 = p01;
    kf->p11 = p11;
}

static void kf1d_update(kf1d_t *kf, float z)
{
    float y = z - kf->pos;
    float s = kf->p00 + KF_MEAS_VAR;
    float k0 = kf->p00 / s;
    float k1 = kf->p01 / s;

    kf->pos += k0 * y;
    kf->vel += k1 * y;

    float p00 = (1.0f - k0) * kf->p00;
    float p01 = (1.0f - k0) * kf->p01;
    float p11 = kf->p11 - k1 * kf->p01;

    if (p11 < 1.0f) p11 = 1.0f;

    kf->p00 = p00;
    kf->p01 = p01;
    kf->p11 = p11;
}

/* ---------------- LD2450 Frame Parser ---------------- */
static int16_t parse_sign_mag(uint8_t lo, uint8_t hi)
{
    uint16_t raw = (uint16_t)lo | ((uint16_t)hi << 8);
    int16_t mag = (int16_t)(raw & 0x7FFF);
    return (raw & 0x8000) ? mag : -mag; // LD2450: bit15=1 -> positive, 0 -> negative
}

static void parse_targets(const uint8_t *frame, radar_target_t out[3], float dt_s)
{
    for (int i = 0; i < 3; i++) {
        const uint8_t *p = &frame[4 + i * 8];
        int16_t x = parse_sign_mag(p[0], p[1]);
        int16_t y = parse_sign_mag(p[2], p[3]);
        int16_t spd = parse_sign_mag(p[4], p[5]);
        uint16_t res = (uint16_t)p[6] | ((uint16_t)p[7] << 8);

        /* Slightly relaxed bounds (~+/-63.4 deg, 6.5 m) to avoid edge flicker. */
        int64_t x2 = (int64_t)x * x;
        int64_t y2 = (int64_t)y * y;
        int64_t r2 = x2 + y2;
        bool in_forward_cone = y > 0 && x2 <= 4 * y2;
        bool in_range = r2 <= (int64_t)6500 * 6500;
        bool in_blind_zone = r2 < (int64_t)NEAR_FIELD_BLIND_MM * NEAR_FIELD_BLIND_MM;
        bool near_static_ghost = (!out[i].active) &&
                                 (r2 < (int64_t)NEAR_FIELD_STATIC_MM * NEAR_FIELD_STATIC_MM) &&
                                 (abs(spd) <= NEAR_FIELD_STATIC_SPD_CM_S);
        bool candidate = !in_blind_zone && !near_static_ghost && in_forward_cone && in_range;

        if (!candidate) {
            if (out[i].active && out[i].missed_frames < TARGET_HOLD_FRAMES) {
                /* Predict-only coasting to ride through short dropouts smoothly. */
                out[i].missed_frames++;
                kf1d_predict(&out[i].kf_x, dt_s);
                kf1d_predict(&out[i].kf_y, dt_s);
                out[i].kf_x.vel *= KF_COAST_VEL_DAMP;
                out[i].kf_y.vel *= KF_COAST_VEL_DAMP;
                out[i].x_mm = (int16_t)lroundf(out[i].kf_x.pos);
                int16_t pred_y = (int16_t)lroundf(out[i].kf_y.pos);
                out[i].y_mm = pred_y < 1 ? 1 : pred_y;
                if (abs(out[i].speed_cm_s) > DISPLAY_MOVE_SPD_CM_S) {
                    out[i].disp_x_mm = out[i].x_mm;
                    out[i].disp_y_mm = out[i].y_mm;
                }
                continue;
            }
            /* Keep decoded values for serial diagnostics, but reject the slot visually. */
            out[i].active = false;
            out[i].kf_initialized = false;
            out[i].consecutive_valid_frames = 0;
            out[i].missed_frames = 0;
            out[i].x_mm = x;
            out[i].y_mm = y;
            out[i].disp_x_mm = x;
            out[i].disp_y_mm = y;
            out[i].speed_cm_s = spd;
            out[i].dist_mm = res;
            continue;
        }

        /* Clamp speed spikes instead of discarding the target slot. */
        if (spd > 1000) spd = 1000;
        else if (spd < -1000) spd = -1000;

        bool was_active = out[i].active;
        out[i].missed_frames = 0;
        if (!out[i].kf_initialized ||
            fabsf((float)x - out[i].kf_x.pos) > KF_RESET_JUMP_MM ||
            fabsf((float)y - out[i].kf_y.pos) > KF_RESET_JUMP_MM) {
            kf1d_init(&out[i].kf_x, (float)x);
            kf1d_init(&out[i].kf_y, (float)y);
            out[i].kf_initialized = true;
        } else {
            kf1d_predict(&out[i].kf_x, dt_s);
            kf1d_update(&out[i].kf_x, (float)x);
            kf1d_predict(&out[i].kf_y, dt_s);
            kf1d_update(&out[i].kf_y, (float)y);
            if (abs(spd) <= NEAR_FIELD_STATIC_SPD_CM_S &&
                fabsf((float)x - out[i].kf_x.pos) <= (float)DISPLAY_DEADBAND_MM &&
                fabsf((float)y - out[i].kf_y.pos) <= (float)DISPLAY_DEADBAND_MM) {
                out[i].kf_x.vel *= 0.7f;
                out[i].kf_y.vel *= 0.7f;
            }
        }

        out[i].x_mm = (int16_t)lroundf(out[i].kf_x.pos);
        out[i].y_mm = (int16_t)lroundf(out[i].kf_y.pos);
        out[i].speed_cm_s = spd;
        out[i].dist_mm = res;

        if (!was_active) {
            uint8_t hits = out[i].consecutive_valid_frames;
            out[i].consecutive_valid_frames = hits < TARGET_MIN_HITS ? hits + 1 : TARGET_MIN_HITS;
            out[i].active = out[i].consecutive_valid_frames >= TARGET_MIN_HITS;
            if (out[i].active) {
                out[i].disp_x_mm = out[i].x_mm;
                out[i].disp_y_mm = out[i].y_mm;
            }
        } else {
            int32_t dx = (int32_t)out[i].x_mm - (int32_t)out[i].disp_x_mm;
            int32_t dy = (int32_t)out[i].y_mm - (int32_t)out[i].disp_y_mm;
            if (dx * dx + dy * dy >= DISPLAY_DEADBAND_MM * DISPLAY_DEADBAND_MM ||
                abs(spd) > DISPLAY_MOVE_SPD_CM_S) {
                out[i].disp_x_mm = out[i].x_mm;
                out[i].disp_y_mm = out[i].y_mm;
            }
        }
    }
}

static void draw_radar_ui(const radar_target_t t[3], uint32_t now_ms)
{
    const uint16_t col_dim = SWAP16(0x0320);
    const uint16_t col_grid = SWAP16(0x0440);

    memset(s_fb, 0, LCD_W * LCD_H * sizeof(uint16_t));

    /* Full-screen top-down radar sector: forward is up, +/-60 degrees, range is 6 m. */
    const int cx = LCD_W / 2, cy = 296, radius = 263;
    const int range_m[] = { 2, 4, 6 };
    for (int r = 0; r < 3; r++) {
        int arc_radius = radius * range_m[r] / 6;
        fb_arc(cx, cy, arc_radius, -60, 60, col_grid);
        int label_y = cy - arc_radius - 8;
        fb_text(cx + 5, label_y, range_m[r] == 6 ? "6M" : (range_m[r] == 4 ? "4M" : "2M"),
                col_dim, COL_BLACK, 1);
    }
    for (int angle = -60; angle <= 60; angle += 30) {
        fb_line(cx, cy, cx + (int)(s_sin_lut[angle + 60] * radius),
                cy - (int)(s_cos_lut[angle + 60] * radius), col_dim);
    }

    /* Expanding pulse arc radiating from the origin to the 6M edge over 2.4 s. */
    int pulse_r = (int)((uint64_t)(now_ms % 2400) * radius / 2400);
    fb_arc(cx, cy, pulse_r - 12, -60, 60, col_dim);
    fb_arc(cx, cy, pulse_r - 6, -60, 60, col_dim);
    fb_arc(cx, cy, pulse_r - 1, -60, 60, COL_GREEN);
    fb_arc(cx, cy, pulse_r, -60, 60, COL_GREEN);
    fb_rect(cx - 1, cy - 1, 3, 3, COL_GREEN);

    for (int i = 0; i < 3; i++) {
        if (!t[i].active) continue;
        float x = (float)t[i].disp_x_mm;
        float y = (float)t[i].disp_y_mm;
        float dist_sq = x * x + y * y;
        if (dist_sq > 6000.0f * 6000.0f) {
            float clamp_scale = 6000.0f / sqrtf(dist_sq);
            x *= clamp_scale;
            y *= clamp_scale;
        }
        float scale = (float)radius / 6000.0f;
        int sx = cx + (int)(x * scale), sy = cy - (int)(y * scale);
        fb_fill_circle(sx, sy, 9, COL_RED);
    }

    lcd_flush_fb();
}

void app_main(void)
{
    init_trig_lut();
    lcd_init_basic();

    uart_config_t ucfg = {
        .baud_rate = RADAR_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_param_config(RADAR_UART_NUM, &ucfg));
    ESP_ERROR_CHECK(uart_set_pin(RADAR_UART_NUM, PIN_RADAR_TX, PIN_RADAR_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(RADAR_UART_NUM, 2048, 256, 0, NULL, 0));

    radar_enable_multi_target();

    uint8_t ring[1024];
    size_t ring_len = 0;
    radar_target_t targets[3] = {0};
    uint32_t frames = 0;
    uint32_t last_lcd_ms = 0;
    uint32_t last_log_ms = 0;
    uint32_t last_frame_ms = 0;

    while (1) {
        uint8_t tmp[128];
        int n = uart_read_bytes(RADAR_UART_NUM, tmp, sizeof(tmp), pdMS_TO_TICKS(10));
        if (n > 0) {
            if (ring_len + (size_t)n > sizeof(ring)) {
                size_t drop = (ring_len + (size_t)n) - sizeof(ring);
                memmove(ring, ring + drop, ring_len - drop);
                ring_len -= drop;
            }
            memcpy(ring + ring_len, tmp, (size_t)n);
            ring_len += (size_t)n;
        }

        size_t i = 0;
        while (i + RADAR_FRAME_LEN <= ring_len) {
            if (ring[i] == 0xAA && ring[i + 1] == 0xFF &&
                ring[i + 2] == 0x03 && ring[i + 3] == 0x00 &&
                ring[i + RADAR_FRAME_LEN - 2] == 0x55 &&
                ring[i + RADAR_FRAME_LEN - 1] == 0xCC) {
                uint32_t frame_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
                float dt_s = (last_frame_ms == 0) ? 0.1f : (float)(frame_ms - last_frame_ms) * 0.001f;
                if (dt_s < 0.02f) dt_s = 0.02f;
                else if (dt_s > 0.5f) dt_s = 0.5f;
                parse_targets(&ring[i], targets, dt_s);
                frames++;
                last_frame_ms = frame_ms;
                i += RADAR_FRAME_LEN;
            } else {
                i++;
            }
        }
        if (i > 0) {
            memmove(ring, ring + i, ring_len - i);
            ring_len -= i;
        }

        uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        /* A lost UART stream must not leave the last detected person frozen on screen. */
        if (last_frame_ms != 0 && now_ms - last_frame_ms > 500) {
            memset(targets, 0, sizeof(targets));
        }
        if (now_ms - last_lcd_ms >= 33) {
            draw_radar_ui(targets, now_ms);
            last_lcd_ms = now_ms;
        }
        if (now_ms - last_log_ms >= 250) {
            last_log_ms = now_ms;
            ESP_LOGI(TAG, "F=%lu TRACKED=%d/3 T1(%d,%d,%d,%u,%d) T2(%d,%d,%d,%u,%d) T3(%d,%d,%d,%u,%d)",
                     (unsigned long)frames,
                     (int)targets[0].active + (int)targets[1].active + (int)targets[2].active,
                     targets[0].x_mm, targets[0].y_mm, targets[0].speed_cm_s, targets[0].dist_mm, targets[0].active,
                     targets[1].x_mm, targets[1].y_mm, targets[1].speed_cm_s, targets[1].dist_mm, targets[1].active,
                     targets[2].x_mm, targets[2].y_mm, targets[2].speed_cm_s, targets[2].dist_mm, targets[2].active);
        }
    }
}
