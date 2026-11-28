#include "oled_preview.h"

#include <inttypes.h>
#include <stdio.h>

static int simulated_i2c_send(uint8_t addr, const uint8_t *data, size_t len,
                              void *context) {
    (void)addr;
    (void)data;
    (void)len;
    (void)context;
    return 0;
}

void oled_preview_init(ssd1306_t *display) {
    ssd1306_init(display, SSD1306_DEFAULT_I2C_ADDR, simulated_i2c_send, NULL);
}

void oled_preview_render(ssd1306_t *display, const display_slots_t *slots,
                         bool blink_on) {
    static const char *const labels[] = {"OIL", "ECT", "BAT", "IAT"};
    static const char *const units[] = {" C", " C", " V", " C"};
    ssd1306_clear(display);
    ssd1306_draw_string(display, 2, 0, "OCTAVIA A7", 1, SSD1306_COLOR_WHITE);
    ssd1306_draw_hline(display, 0, 16, SSD1306_WIDTH, SSD1306_COLOR_WHITE);
    ssd1306_draw_hline(display, 0, 39, SSD1306_WIDTH, SSD1306_COLOR_WHITE);
    ssd1306_draw_vline(display, 63, 17, 47, SSD1306_COLOR_WHITE);

    for (size_t i = 0; i < sizeof(labels) / sizeof(labels[0]); ++i) {
        const int x = i % 2 == 0 ? 3 : 67;
        const int y = i < 2 ? 19 : 42;
        ssd1306_draw_string(display, x, y, labels[i], 1, SSD1306_COLOR_WHITE);
        if (slots->slot_alerts[i]) {
            ssd1306_draw_string(display, x + 30, y, "!", 1, SSD1306_COLOR_WHITE);
            if (!blink_on) continue;
        }

        char value[24];
        const int32_t raw = slots->slot_values[i];
        const uint8_t decimals = slots->slot_decimals[i];
        if (!slots->slot_active[i]) {
            snprintf(value, sizeof(value), "--");
        } else if (decimals == 1 || decimals == 2) {
            const int32_t divisor = decimals == 1 ? 10 : 100;
            const uint32_t magnitude = raw < 0 ? (uint32_t)(-(int64_t)raw) : (uint32_t)raw;
            snprintf(value, sizeof(value), "%s%" PRIu32 ".%0*" PRIu32 "%s",
                     raw < 0 ? "-" : "", magnitude / (uint32_t)divisor,
                     (int)decimals, magnitude % (uint32_t)divisor, units[i]);
        } else {
            snprintf(value, sizeof(value), "%" PRId32 "%s", raw, units[i]);
        }
        ssd1306_draw_string(display, x, y + 10, value, 1, SSD1306_COLOR_WHITE);
    }
}

void oled_preview_print(const ssd1306_t *display) {
    /* Each Unicode Braille character preserves a 2x4 block of OLED pixels. */
    static const unsigned dots[4][2] = {{0, 3}, {1, 4}, {2, 5}, {6, 7}};
    for (int y = 0; y < SSD1306_HEIGHT; y += 4) {
        for (int x = 0; x < SSD1306_WIDTH; x += 2) {
            unsigned codepoint = 0x2800U;
            for (int dy = 0; dy < 4; ++dy) {
                for (int dx = 0; dx < 2; ++dx) {
                    const uint8_t byte = display->buffer[((y + dy) / 8) * SSD1306_WIDTH + x + dx];
                    if (byte & (1U << ((y + dy) % 8))) codepoint |= 1U << dots[dy][dx];
                }
            }
            putchar((int)(0xE0U | (codepoint >> 12)));
            putchar((int)(0x80U | ((codepoint >> 6) & 0x3FU)));
            putchar((int)(0x80U | (codepoint & 0x3FU)));
        }
        putchar('\n');
    }
}
