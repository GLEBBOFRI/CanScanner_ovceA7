/**
 * @file test_ssd1306.c
 * @brief Модульные тесты драйвера OLED-дисплея SSD1306 / SSD1315.
 */

#include "display/ssd1306.h"
#include <stdio.h>
#include <assert.h>
#include <string.h>

typedef struct {
    uint8_t last_addr;
    uint8_t last_bytes[256];
    size_t last_len;
    size_t total_transfers;
    size_t total_bytes;
    bool fail;
} mock_i2c_t;

static int mock_i2c_send(uint8_t addr, const uint8_t *data, size_t len, void *user_data) {
    mock_i2c_t *mock = (mock_i2c_t *)user_data;
    if (!mock || !data || len == 0 || mock->fail) return -1;

    mock->last_addr = addr;
    mock->last_len = len < sizeof(mock->last_bytes) ? len : sizeof(mock->last_bytes);
    memcpy(mock->last_bytes, data, mock->last_len);
    mock->total_transfers++;
    mock->total_bytes += len;
    return 0;
}

static void test_init_and_power(void) {
    printf("[TEST] Testing SSD1306/SSD1315 init and power management...\n");
    mock_i2c_t mock = {0};
    ssd1306_t dev;

    ssd1306_err_t err = ssd1306_init(&dev, 0x3C, mock_i2c_send, &mock);
    assert(err == SSD1306_OK);
    assert(dev.i2c_addr == 0x3C);
    assert(dev.display_on == true);
    assert(mock.total_transfers > 0);

    /* Проверка выключения и включения */
    err = ssd1306_set_display_on(&dev, false);
    assert(err == SSD1306_OK);
    assert(dev.display_on == false);
    assert(mock.last_bytes[1] == 0xAE); /* CMD_DISPLAY_OFF */

    err = ssd1306_set_display_on(&dev, true);
    assert(err == SSD1306_OK);
    assert(dev.display_on == true);
    assert(mock.last_bytes[1] == 0xAF); /* CMD_DISPLAY_ON */

    /* Инверсия */
    err = ssd1306_set_invert(&dev, true);
    assert(err == SSD1306_OK);
    assert(dev.inverted == true);
    assert(mock.last_bytes[1] == 0xA7); /* CMD_SET_INVERT_DISPLAY */

    err = ssd1306_set_invert(&dev, false);
    assert(err == SSD1306_OK);
    assert(dev.inverted == false);
    assert(mock.last_bytes[1] == 0xA6); /* CMD_SET_NORMAL_DISPLAY */

    mock.fail = true;
    assert(ssd1306_update(&dev) == SSD1306_ERR_COMM_FAIL);
    assert(ssd1306_set_display_on(&dev, false) == SSD1306_ERR_COMM_FAIL && dev.display_on);
    assert(ssd1306_init(&dev, 0x3C, mock_i2c_send, &mock) == SSD1306_ERR_COMM_FAIL && !dev.display_on);

    printf("  -> Init and power control PASS!\n");
}

static void test_drawing_primitives(void) {
    printf("[TEST] Testing drawing primitives and framebuffer manipulation...\n");
    mock_i2c_t mock = {0};
    ssd1306_t dev;
    ssd1306_init(&dev, 0x3C, mock_i2c_send, &mock);

    ssd1306_clear(&dev);
    for (size_t i = 0; i < SSD1306_BUFFER_SIZE; i++) {
        assert(dev.buffer[i] == 0x00);
    }

    /* Пиксель в (0,0) */
    ssd1306_draw_pixel(&dev, 0, 0, SSD1306_COLOR_WHITE);
    assert(dev.buffer[0] == 0x01);

    /* Пиксель в (0,1) */
    ssd1306_draw_pixel(&dev, 0, 1, SSD1306_COLOR_WHITE);
    assert(dev.buffer[0] == 0x03);

    /* Инвертируем пиксель (0,0) обратно в черный */
    ssd1306_draw_pixel(&dev, 0, 0, SSD1306_COLOR_INVERT);
    assert(dev.buffer[0] == 0x02);

    /* Линии и прямоугольники */
    ssd1306_clear(&dev);
    ssd1306_draw_rect(&dev, 10, 10, 20, 10, true, SSD1306_COLOR_WHITE);
    /* Проверяем, что внутри прямоугольника пиксели белые */
    assert((dev.buffer[15 + (12 / 8) * 128] & (1 << (12 % 8))) != 0);

    /* Проверка граничных условий (клиппинг вне 128x64) */
    ssd1306_draw_pixel(&dev, -5, -10, SSD1306_COLOR_WHITE);
    ssd1306_draw_pixel(&dev, 150, 80, SSD1306_COLOR_WHITE);
    /* Память не должна быть повреждена */

    printf("  -> Primitives and clipping PASS!\n");
}

static void test_octavia_hud_render(void) {
    printf("[TEST] Testing Octavia A7 Telemetry HUD layout rendering...\n");
    mock_i2c_t mock = {0};
    ssd1306_t dev;
    ssd1306_init(&dev, 0x3C, mock_i2c_send, &mock);

    octavia_hud_data_t hud = {
        .oil_temp_c = 103,
        .coolant_temp_c = 90,
        .battery_mv = 14200,
        .engine_rpm = 3200,
        .speed_kmh = 110,
        .fuel_liters = 42,
        .warning_active = false,
        .warning_msg = NULL
    };

    ssd1306_render_octavia_hud(&dev, &hud);

    /* Проверяем, что во фреймбуфере есть активные пиксели статус-бара и текста */
    size_t white_pixels = 0;
    for (size_t i = 0; i < SSD1306_BUFFER_SIZE; i++) {
        for (int b = 0; b < 8; b++) {
            if (dev.buffer[i] & (1 << b)) white_pixels++;
        }
    }
    assert(white_pixels > 200);

    /* Проверка обновления кадра */
    mock.total_bytes = 0;
    ssd1306_err_t err = ssd1306_update(&dev);
    assert(err == SSD1306_OK);
    /* Должно быть отправлено: команды адресации + 1024 байта буфера + служебные байты */
    assert(mock.total_bytes >= 1024);

    /* Проверка аварийного предупреждения */
    hud.warning_active = true;
    hud.warning_msg = "OIL OVERHEAT!";
    ssd1306_render_octavia_hud(&dev, &hud);

    err = ssd1306_update(&dev);
    assert(err == SSD1306_OK);

    printf("  -> Octavia A7 HUD layout PASS!\n");
}

int main(void) {
    printf("=====================================================\n");
    printf("   RUNNING SSD1306 / SSD1315 OLED DRIVER UNIT TESTS  \n");
    printf("=====================================================\n");

    test_init_and_power();
    test_drawing_primitives();
    test_octavia_hud_render();

    printf("\nSSD1306/SSD1315 tests passed\n");
    return 0;
}
