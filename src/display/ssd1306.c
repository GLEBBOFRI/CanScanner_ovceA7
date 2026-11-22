/**
 * @file ssd1306.c
 * @brief Реализация драйвера OLED-дисплея 128x64 на базе SSD1306 / SSD1315.
 */

#include "ssd1306.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/* --- Встроенный матричный шрифт 5x7 (ASCII 0x20 .. 0x7E) --- */
static const uint8_t font5x7[][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, /*   0x20 Space */
    {0x00, 0x00, 0x5F, 0x00, 0x00}, /* ! 0x21 */
    {0x00, 0x07, 0x00, 0x07, 0x00}, /* " 0x22 */
    {0x14, 0x7F, 0x14, 0x7F, 0x14}, /* # 0x23 */
    {0x24, 0x2A, 0x7F, 0x2A, 0x12}, /* $ 0x24 */
    {0x23, 0x13, 0x08, 0x64, 0x62}, /* % 0x25 */
    {0x36, 0x49, 0x55, 0x22, 0x50}, /* & 0x26 */
    {0x00, 0x05, 0x03, 0x00, 0x00}, /* ' 0x27 */
    {0x00, 0x1C, 0x22, 0x41, 0x00}, /* ( 0x28 */
    {0x00, 0x41, 0x22, 0x1C, 0x00}, /* ) 0x29 */
    {0x14, 0x08, 0x3E, 0x08, 0x14}, /* * 0x2A */
    {0x08, 0x08, 0x3E, 0x08, 0x08}, /* + 0x2B */
    {0x00, 0x50, 0x30, 0x00, 0x00}, /* , 0x2C */
    {0x08, 0x08, 0x08, 0x08, 0x08}, /* - 0x2D */
    {0x00, 0x60, 0x60, 0x00, 0x00}, /* . 0x2E */
    {0x20, 0x10, 0x08, 0x04, 0x02}, /* / 0x2F */
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, /* 0 0x30 */
    {0x00, 0x42, 0x7F, 0x40, 0x00}, /* 1 0x31 */
    {0x42, 0x61, 0x51, 0x49, 0x46}, /* 2 0x32 */
    {0x21, 0x41, 0x45, 0x4B, 0x31}, /* 3 0x33 */
    {0x18, 0x14, 0x12, 0x7F, 0x10}, /* 4 0x34 */
    {0x27, 0x45, 0x45, 0x45, 0x39}, /* 5 0x35 */
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, /* 6 0x36 */
    {0x01, 0x71, 0x09, 0x05, 0x03}, /* 7 0x37 */
    {0x36, 0x49, 0x49, 0x49, 0x36}, /* 8 0x38 */
    {0x06, 0x49, 0x49, 0x29, 0x1E}, /* 9 0x39 */
    {0x00, 0x36, 0x36, 0x00, 0x00}, /* : 0x3A */
    {0x00, 0x56, 0x36, 0x00, 0x00}, /* ; 0x3B */
    {0x08, 0x14, 0x22, 0x41, 0x00}, /* < 0x3C */
    {0x14, 0x14, 0x14, 0x14, 0x14}, /* = 0x3D */
    {0x00, 0x41, 0x22, 0x14, 0x08}, /* > 0x3E */
    {0x02, 0x01, 0x51, 0x09, 0x06}, /* ? 0x3F */
    {0x32, 0x49, 0x79, 0x41, 0x3E}, /* @ 0x40 */
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, /* A 0x41 */
    {0x7F, 0x49, 0x49, 0x49, 0x36}, /* B 0x42 */
    {0x3E, 0x41, 0x41, 0x41, 0x22}, /* C 0x43 */
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, /* D 0x44 */
    {0x7F, 0x49, 0x49, 0x49, 0x41}, /* E 0x45 */
    {0x7F, 0x09, 0x09, 0x09, 0x01}, /* F 0x46 */
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, /* G 0x47 */
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, /* H 0x48 */
    {0x00, 0x41, 0x7F, 0x41, 0x00}, /* I 0x49 */
    {0x20, 0x40, 0x41, 0x3F, 0x01}, /* J 0x4A */
    {0x7F, 0x08, 0x14, 0x22, 0x41}, /* K 0x4B */
    {0x7F, 0x40, 0x40, 0x40, 0x40}, /* L 0x4C */
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, /* M 0x4D */
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, /* N 0x4E */
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, /* O 0x4F */
    {0x7F, 0x09, 0x09, 0x09, 0x06}, /* P 0x50 */
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, /* Q 0x51 */
    {0x7F, 0x09, 0x19, 0x29, 0x46}, /* R 0x52 */
    {0x46, 0x49, 0x49, 0x49, 0x31}, /* S 0x53 */
    {0x01, 0x01, 0x7F, 0x01, 0x01}, /* T 0x54 */
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, /* U 0x55 */
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, /* V 0x56 */
    {0x3F, 0x40, 0x38, 0x40, 0x3F}, /* W 0x57 */
    {0x63, 0x14, 0x08, 0x14, 0x63}, /* X 0x58 */
    {0x07, 0x08, 0x70, 0x08, 0x07}, /* Y 0x59 */
    {0x61, 0x51, 0x49, 0x45, 0x43}, /* Z 0x5A */
    {0x00, 0x7F, 0x41, 0x41, 0x00}, /* [ 0x5B */
    {0x02, 0x04, 0x08, 0x10, 0x20}, /* \ 0x5C */
    {0x00, 0x41, 0x41, 0x7F, 0x00}, /* ] 0x5D */
    {0x04, 0x02, 0x01, 0x02, 0x04}, /* ^ 0x5E */
    {0x40, 0x40, 0x40, 0x40, 0x40}, /* _ 0x5F */
    {0x00, 0x01, 0x02, 0x04, 0x00}, /* ` 0x60 */
    {0x20, 0x54, 0x54, 0x54, 0x78}, /* a 0x61 */
    {0x7F, 0x48, 0x44, 0x44, 0x38}, /* b 0x62 */
    {0x38, 0x44, 0x44, 0x44, 0x20}, /* c 0x63 */
    {0x38, 0x44, 0x44, 0x48, 0x7F}, /* d 0x64 */
    {0x38, 0x54, 0x54, 0x54, 0x18}, /* e 0x65 */
    {0x08, 0x7E, 0x09, 0x01, 0x02}, /* f 0x66 */
    {0x08, 0x14, 0x54, 0x54, 0x3C}, /* g 0x67 */
    {0x7F, 0x08, 0x04, 0x04, 0x78}, /* h 0x68 */
    {0x00, 0x44, 0x7D, 0x40, 0x00}, /* i 0x69 */
    {0x20, 0x40, 0x44, 0x3D, 0x00}, /* j 0x6A */
    {0x7F, 0x10, 0x28, 0x44, 0x00}, /* k 0x6B */
    {0x00, 0x41, 0x7F, 0x40, 0x00}, /* l 0x6C */
    {0x7C, 0x04, 0x18, 0x04, 0x78}, /* m 0x6D */
    {0x7C, 0x08, 0x04, 0x04, 0x78}, /* n 0x6E */
    {0x38, 0x44, 0x44, 0x44, 0x38}, /* o 0x6F */
    {0x7C, 0x14, 0x14, 0x14, 0x08}, /* p 0x70 */
    {0x08, 0x14, 0x14, 0x18, 0x7C}, /* q 0x71 */
    {0x7C, 0x08, 0x04, 0x04, 0x08}, /* r 0x72 */
    {0x48, 0x54, 0x54, 0x54, 0x20}, /* s 0x73 */
    {0x04, 0x3F, 0x44, 0x40, 0x20}, /* t 0x74 */
    {0x3C, 0x40, 0x40, 0x20, 0x7C}, /* u 0x75 */
    {0x1C, 0x20, 0x40, 0x20, 0x1C}, /* v 0x76 */
    {0x3C, 0x40, 0x30, 0x40, 0x3C}, /* w 0x77 */
    {0x44, 0x28, 0x10, 0x28, 0x44}, /* x 0x78 */
    {0x0C, 0x50, 0x50, 0x50, 0x3C}, /* y 0x79 */
    {0x44, 0x64, 0x54, 0x4C, 0x44}, /* z 0x7A */
    {0x00, 0x08, 0x36, 0x41, 0x00}, /* { 0x7B */
    {0x00, 0x00, 0x7F, 0x00, 0x00}, /* | 0x7C */
    {0x00, 0x41, 0x36, 0x08, 0x00}, /* } 0x7D */
    {0x08, 0x08, 0x2A, 0x1C, 0x08}  /* ~ 0x7E */
};

/* Команды контроллера SSD1306/SSD1315 */
#define CMD_DISPLAY_OFF          0xAE
#define CMD_DISPLAY_ON           0xAF
#define CMD_SET_MUX_RATIO        0xA8
#define CMD_SET_DISPLAY_OFFSET   0xD3
#define CMD_SET_START_LINE       0x40
#define CMD_SET_SEG_REMAP_INV    0xA1
#define CMD_SET_COM_SCAN_INV     0xC8
#define CMD_SET_COM_PINS         0xDA
#define CMD_SET_CONTRAST         0x81
#define CMD_ENTIRE_DISPLAY_ON    0xA4
#define CMD_SET_NORMAL_DISPLAY   0xA6
#define CMD_SET_INVERT_DISPLAY   0xA7
#define CMD_SET_OSC_FREQ         0xD5
#define CMD_SET_PRECHARGE        0xD9
#define CMD_SET_VCOM_DESELECT    0xDB
#define CMD_SET_CHARGE_PUMP      0x8D
#define CMD_SET_MEMORY_MODE      0x20
#define CMD_SET_COLUMN_ADDR      0x21
#define CMD_SET_PAGE_ADDR        0x22

static ssd1306_err_t send_command(ssd1306_t *dev, uint8_t cmd) {
    if (!dev || !dev->send_fn) return SSD1306_ERR_INVALID_PARAM;
    uint8_t payload[2] = {0x00, cmd}; /* 0x00 = Control byte (Co=0, D/C#=0 => Command) */
    if (dev->send_fn(dev->i2c_addr, payload, 2, dev->user_data) != 0) {
        return SSD1306_ERR_COMM_FAIL;
    }
    return SSD1306_OK;
}

static ssd1306_err_t send_command2(ssd1306_t *dev, uint8_t cmd, uint8_t arg) {
    if (!dev || !dev->send_fn) return SSD1306_ERR_INVALID_PARAM;
    uint8_t payload[3] = {0x00, cmd, arg};
    if (dev->send_fn(dev->i2c_addr, payload, 3, dev->user_data) != 0) {
        return SSD1306_ERR_COMM_FAIL;
    }
    return SSD1306_OK;
}

ssd1306_err_t ssd1306_init(ssd1306_t *dev, uint8_t i2c_addr, ssd1306_i2c_send_fn send_fn, void *user_data) {
    if (!dev || !send_fn) return SSD1306_ERR_INVALID_PARAM;

    dev->i2c_addr = i2c_addr ? i2c_addr : SSD1306_DEFAULT_I2C_ADDR;
    dev->send_fn = send_fn;
    dev->user_data = user_data;
    dev->inverted = false;
    dev->display_on = false;

    memset(dev->buffer, 0, SSD1306_BUFFER_SIZE);

    /* Инициализационная последовательность для SSD1306 / SSD1315 */
    send_command(dev, CMD_DISPLAY_OFF);
    send_command2(dev, CMD_SET_OSC_FREQ, 0x80);        /* f_osc default */
    send_command2(dev, CMD_SET_MUX_RATIO, 0x3F);       /* 64 lines (0x3F = 63) */
    send_command2(dev, CMD_SET_DISPLAY_OFFSET, 0x00);  /* No offset */
    send_command(dev, (uint8_t)(CMD_SET_START_LINE | 0x00)); /* Line 0 */
    send_command2(dev, CMD_SET_CHARGE_PUMP, 0x14);     /* Включение встроенной помпы 7.5V (SSD1315 / SSD1306) */
    send_command2(dev, CMD_SET_MEMORY_MODE, 0x00);     /* Horizontal addressing mode */
    send_command(dev, CMD_SET_SEG_REMAP_INV);          /* Column 127 is mapped to SEG0 */
    send_command(dev, CMD_SET_COM_SCAN_INV);           /* Remapped mode. Scan from COM[N-1] to COM0 */
    send_command2(dev, CMD_SET_COM_PINS, 0x12);        /* Alternative COM configuration */
    send_command2(dev, CMD_SET_CONTRAST, 0xCF);        /* Яркость по умолчанию */
    send_command2(dev, CMD_SET_PRECHARGE, 0xF1);       /* Phase 1: 1 DCLK, Phase 2: 15 DCLK */
    send_command2(dev, CMD_SET_VCOM_DESELECT, 0x40);   /* ~0.83 x Vcc */
    send_command(dev, CMD_ENTIRE_DISPLAY_ON);          /* Resume to RAM content */
    send_command(dev, CMD_SET_NORMAL_DISPLAY);         /* Неинвертированный */

    /* Заливаем очищенный буфер в GDRAM ПЕРЕД включением матрицы (устраняет эффект снега/QR-кода) */
    ssd1306_update(dev);

    send_command(dev, CMD_DISPLAY_ON);                 /* Включить панель кристально чистой */

    dev->display_on = true;
    return SSD1306_OK;
}

ssd1306_err_t ssd1306_update(ssd1306_t *dev) {
    if (!dev || !dev->send_fn) return SSD1306_ERR_INVALID_PARAM;

    /* Сброс колонок и страниц для горизонтального режима */
    uint8_t col_cmd[4] = {0x00, CMD_SET_COLUMN_ADDR, 0, SSD1306_WIDTH - 1};
    dev->send_fn(dev->i2c_addr, col_cmd, 4, dev->user_data);

    uint8_t page_cmd[4] = {0x00, CMD_SET_PAGE_ADDR, 0, (SSD1306_HEIGHT / 8) - 1};
    dev->send_fn(dev->i2c_addr, page_cmd, 4, dev->user_data);

    /* Передаем буфер порциями по 64 байта данных (плюс 1 контрольный байт 0x40) */
    uint8_t chunk[65];
    chunk[0] = 0x40; /* Data mode */

    for (size_t offset = 0; offset < SSD1306_BUFFER_SIZE; offset += 64) {
        memcpy(&chunk[1], &dev->buffer[offset], 64);
        if (dev->send_fn(dev->i2c_addr, chunk, 65, dev->user_data) != 0) {
            return SSD1306_ERR_COMM_FAIL;
        }
    }

    return SSD1306_OK;
}

ssd1306_err_t ssd1306_set_display_on(ssd1306_t *dev, bool on) {
    if (!dev) return SSD1306_ERR_INVALID_PARAM;
    dev->display_on = on;
    return send_command(dev, on ? CMD_DISPLAY_ON : CMD_DISPLAY_OFF);
}

ssd1306_err_t ssd1306_set_invert(ssd1306_t *dev, bool invert) {
    if (!dev) return SSD1306_ERR_INVALID_PARAM;
    dev->inverted = invert;
    return send_command(dev, invert ? CMD_SET_INVERT_DISPLAY : CMD_SET_NORMAL_DISPLAY);
}

ssd1306_err_t ssd1306_set_contrast(ssd1306_t *dev, uint8_t contrast) {
    return send_command2(dev, CMD_SET_CONTRAST, contrast);
}

void ssd1306_clear(ssd1306_t *dev) {
    if (dev) {
        memset(dev->buffer, 0, SSD1306_BUFFER_SIZE);
    }
}

void ssd1306_fill(ssd1306_t *dev, ssd1306_color_t color) {
    if (!dev) return;
    uint8_t val = (color == SSD1306_COLOR_WHITE) ? 0xFF : 0x00;
    memset(dev->buffer, val, SSD1306_BUFFER_SIZE);
}

void ssd1306_draw_pixel(ssd1306_t *dev, int x, int y, ssd1306_color_t color) {
    if (!dev || x < 0 || x >= SSD1306_WIDTH || y < 0 || y >= SSD1306_HEIGHT) {
        return;
    }

    size_t index = (size_t)x + ((size_t)y / 8) * SSD1306_WIDTH;
    uint8_t mask = (uint8_t)(1 << ((uint8_t)y & 7));

    if (color == SSD1306_COLOR_WHITE) {
        dev->buffer[index] |= mask;
    } else if (color == SSD1306_COLOR_BLACK) {
        dev->buffer[index] &= ~mask;
    } else if (color == SSD1306_COLOR_INVERT) {
        dev->buffer[index] ^= mask;
    }
}

void ssd1306_draw_hline(ssd1306_t *dev, int x, int y, int w, ssd1306_color_t color) {
    if (!dev || y < 0 || y >= SSD1306_HEIGHT || w <= 0) return;
    int end_x = x + w;
    if (x < 0) x = 0;
    if (end_x > SSD1306_WIDTH) end_x = SSD1306_WIDTH;

    for (int curr_x = x; curr_x < end_x; curr_x++) {
        ssd1306_draw_pixel(dev, curr_x, y, color);
    }
}

void ssd1306_draw_vline(ssd1306_t *dev, int x, int y, int h, ssd1306_color_t color) {
    if (!dev || x < 0 || x >= SSD1306_WIDTH || h <= 0) return;
    int end_y = y + h;
    if (y < 0) y = 0;
    if (end_y > SSD1306_HEIGHT) end_y = SSD1306_HEIGHT;

    for (int curr_y = y; curr_y < end_y; curr_y++) {
        ssd1306_draw_pixel(dev, x, curr_y, color);
    }
}

void ssd1306_draw_line(ssd1306_t *dev, int x0, int y0, int x1, int y1, ssd1306_color_t color) {
    if (!dev) return;
    int dx = abs(x1 - x0);
    int sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0);
    int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;

    while (1) {
        ssd1306_draw_pixel(dev, x0, y0, color);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

void ssd1306_draw_rect(ssd1306_t *dev, int x, int y, int w, int h, bool fill, ssd1306_color_t color) {
    if (!dev || w <= 0 || h <= 0) return;

    if (fill) {
        for (int curr_y = y; curr_y < y + h; curr_y++) {
            ssd1306_draw_hline(dev, x, curr_y, w, color);
        }
    } else {
        ssd1306_draw_hline(dev, x, y, w, color);
        ssd1306_draw_hline(dev, x, y + h - 1, w, color);
        ssd1306_draw_vline(dev, x, y, h, color);
        ssd1306_draw_vline(dev, x + w - 1, y, h, color);
    }
}

void ssd1306_draw_char(ssd1306_t *dev, int x, int y, char c, uint8_t scale, ssd1306_color_t color) {
    if (!dev || scale == 0) return;
    if (c < 0x20 || c > 0x7E) c = '?';

    uint8_t char_idx = (uint8_t)(c - 0x20);

    for (uint8_t col = 0; col < 5; col++) {
        uint8_t line = font5x7[char_idx][col];
        for (uint8_t row = 0; row < 7; row++) {
            if (line & (1 << row)) {
                if (scale == 1) {
                    ssd1306_draw_pixel(dev, x + col, y + row, color);
                } else {
                    ssd1306_draw_rect(dev, x + col * scale, y + row * scale, scale, scale, true, color);
                }
            }
        }
    }
}

void ssd1306_draw_string(ssd1306_t *dev, int x, int y, const char *str, uint8_t scale, ssd1306_color_t color) {
    if (!dev || !str) return;

    int cur_x = x;
    while (*str) {
        ssd1306_draw_char(dev, cur_x, y, *str, scale, color);
        cur_x += (int)(6 * scale); /* 5 пикселей символ + 1 пиксель межсимвольный интервал */
        str++;
    }
}

void ssd1306_draw_tachometer_bar(ssd1306_t *dev, int x, int y, int w, int h, uint16_t rpm, uint16_t max_rpm) {
    if (!dev || w < 10 || h < 4) return;
    if (max_rpm == 0) max_rpm = 6500;
    if (rpm > max_rpm) rpm = max_rpm;

    /* Рамка шкалы */
    ssd1306_draw_rect(dev, x, y, w, h, false, SSD1306_COLOR_WHITE);

    /* Заливка прогресса */
    int fill_w = (int)(((uint32_t)rpm * (uint32_t)(w - 4)) / max_rpm);
    if (fill_w > 0) {
        ssd1306_draw_rect(dev, x + 2, y + 2, fill_w, h - 4, true, SSD1306_COLOR_WHITE);
    }

    /* Маркер редлайна (5500 RPM для EA211 CWVA) */
    int redline_x = x + 2 + (int)(((uint32_t)5500 * (uint32_t)(w - 4)) / max_rpm);
    if (redline_x < x + w - 2) {
        ssd1306_draw_vline(dev, redline_x, y, h, SSD1306_COLOR_INVERT);
    }
}

static void draw_string_centered(ssd1306_t *dev, int center_x, int y, const char *str, uint8_t scale, ssd1306_color_t color) {
    if (!dev || !str) return;
    int len = (int)strlen(str);
    int width = len * 6 * (int)scale;
    int x = center_x - width / 2;
    if (x < 0) x = 0;
    ssd1306_draw_string(dev, x, y, str, scale, color);
}

void ssd1306_render_octavia_hud(ssd1306_t *dev, const octavia_hud_data_t *hud) {
    if (!dev || !hud) return;

    ssd1306_clear(dev);

    /* 1. Верхний статус-бар (Y = 0..7) */
    ssd1306_draw_string(dev, 2, 0, "OCTAVIA A7", 1, SSD1306_COLOR_WHITE);
    const char *status_str = hud->can_status ? hud->can_status : "CAN OK";
    /* Выравнивание по правому краю (ширина строки = len * 6) */
    int status_x = 126 - (int)(strlen(status_str) * 6);
    if (status_x < 70) status_x = 70;
    ssd1306_draw_string(dev, status_x, 0, status_str, 1, SSD1306_COLOR_WHITE);

    /* 2. Шкала тахометра оборотов EA211 (Y = 9..14) */
    ssd1306_draw_tachometer_bar(dev, 2, 9, 124, 6, hud->engine_rpm, 6500);

    /* Разделительная сетка: колонка 1 (0..63, центр 31), колонка 2 (64..127, центр 95) */
    ssd1306_draw_hline(dev, 0, 16, 128, SSD1306_COLOR_WHITE);
    ssd1306_draw_vline(dev, 63, 17, 47, SSD1306_COLOR_WHITE);
    ssd1306_draw_hline(dev, 0, 39, 128, SSD1306_COLOR_WHITE);

    /* Если сработал аварийный варнинг (перегрев масла > 108°C или ОЖ) */
    if (hud->warning_active) {
        ssd1306_draw_rect(dev, 4, 20, 120, 40, true, SSD1306_COLOR_WHITE);
        ssd1306_draw_rect(dev, 6, 22, 116, 36, false, SSD1306_COLOR_BLACK);
        ssd1306_draw_string(dev, 12, 26, "! WARNING !", 1, SSD1306_COLOR_BLACK);
        if (hud->warning_msg) {
            ssd1306_draw_string(dev, 12, 42, hud->warning_msg, 1, SSD1306_COLOR_BLACK);
        } else {
            ssd1306_draw_string(dev, 12, 42, "CHECK ENGINE", 1, SSD1306_COLOR_BLACK);
        }
        return;
    }

    char buf[16];

    /* Слот 1: Масло (Top-Left, центр X = 31) */
    draw_string_centered(dev, 31, 19, "OIL", 1, SSD1306_COLOR_WHITE);
    snprintf(buf, sizeof(buf), "%d C", (int)hud->oil_temp_c);
    draw_string_centered(dev, 31, 29, buf, 1, SSD1306_COLOR_WHITE);

    /* Слот 2: ОЖ (Top-Right, центр X = 95) */
    draw_string_centered(dev, 95, 19, "ECT", 1, SSD1306_COLOR_WHITE);
    snprintf(buf, sizeof(buf), "%d C", (int)hud->coolant_temp_c);
    draw_string_centered(dev, 95, 29, buf, 1, SSD1306_COLOR_WHITE);

    /* Слот 3: Бортсеть (Bottom-Left, центр X = 31) */
    draw_string_centered(dev, 31, 42, "BAT", 1, SSD1306_COLOR_WHITE);
    snprintf(buf, sizeof(buf), "%u.%01uV", hud->battery_mv / 1000, (hud->battery_mv % 1000) / 100);
    draw_string_centered(dev, 31, 52, buf, 1, SSD1306_COLOR_WHITE);

    /* Слот 4: Скорость или Топливо (Bottom-Right, центр X = 95) */
    draw_string_centered(dev, 95, 42, "SPD", 1, SSD1306_COLOR_WHITE);
    snprintf(buf, sizeof(buf), "%ukm", hud->speed_kmh);
    draw_string_centered(dev, 95, 52, buf, 1, SSD1306_COLOR_WHITE);
}
