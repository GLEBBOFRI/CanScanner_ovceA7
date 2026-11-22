/**
 * @file ssd1306.h
 * @brief Драйвер графического OLED-дисплея 0.96" I2C на контроллерах SSD1306 / SSD1315.
 * 
 * Поддерживает чистый стандарт C17, нулевые динамические аллокации (zero malloc),
 * буферизацию 128x64 (1024 байта RAM), отрисовку примитивов, шрифтов и
 * специализированного HUD-дашборда телеметрии Škoda Octavia A7 (MQB EA211 CWVA).
 * 
 * Контроллер SSD1315 является улучшенной версией SSD1306 с пониженным энергопотреблением
 * и полностью аппаратно совместим по системе команд и I2C протоколу (адрес 0x3C).
 */

#ifndef SSD1306_H
#define SSD1306_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SSD1306_WIDTH         128
#define SSD1306_HEIGHT        64
#define SSD1306_BUFFER_SIZE   ((SSD1306_WIDTH * SSD1306_HEIGHT) / 8) /* 1024 байта */

#define SSD1306_DEFAULT_I2C_ADDR 0x3C
#define SSD1315_DEFAULT_I2C_ADDR 0x3C

/**
 * @brief Цвета пикселей для монохромного OLED.
 */
typedef enum {
    SSD1306_COLOR_BLACK = 0,
    SSD1306_COLOR_WHITE = 1,
    SSD1306_COLOR_INVERT = 2
} ssd1306_color_t;

/**
 * @brief Ошибки дисплея.
 */
typedef enum {
    SSD1306_OK = 0,
    SSD1306_ERR_INVALID_PARAM = -1,
    SSD1306_ERR_COMM_FAIL = -2
} ssd1306_err_t;

/**
 * @brief Прототип функции передачи байтов по I2C (HAL callback).
 * @param addr 7-битный адрес I2C (обычно 0x3C).
 * @param data Указатель на буфер данных/команд.
 * @param len Количество байт.
 * @param user_data Пользовательский контекст.
 * @return 0 при успехе, отрицательное число при ошибке.
 */
typedef int (*ssd1306_i2c_send_fn)(uint8_t addr, const uint8_t *data, size_t len, void *user_data);

/**
 * @brief Структура состояния дисплея SSD1306/SSD1315.
 */
typedef struct {
    uint8_t buffer[SSD1306_BUFFER_SIZE];
    uint8_t i2c_addr;
    ssd1306_i2c_send_fn send_fn;
    void *user_data;
    bool inverted;
    bool display_on;
} ssd1306_t;

/**
 * @brief Структура данных для приборной панели телеметрии Škoda Octavia A7.
 */
typedef struct {
    int16_t oil_temp_c;      /* Температура масла (DID 0x202F), °C */
    int16_t coolant_temp_c;  /* Честная температура ОЖ (DID 0xF405), °C */
    uint16_t battery_mv;     /* Напряжение бортсети (DID 0x2012), милливольты (14200 = 14.2V) */
    uint16_t engine_rpm;     /* Обороты двигателя (0..6500) */
    uint8_t speed_kmh;       /* Скорость, км/ч */
    uint8_t fuel_liters;     /* Остаток топлива, л (0..55) */
    const char *can_status;  /* Статус связи шины ("CAN OK", "NO CAN", "WAITING") */
    bool warning_active;     /* Флаг критического перегрева/аварии */
    const char *warning_msg; /* Текст аварии ("OIL OVERHEAT!", "COOLANT HOT!") */
} octavia_hud_data_t;

/* --- Управление питанием и инициализация --- */

/**
 * @brief Инициализация структуры дисплея и отправка командного пакета SSD1306/SSD1315.
 */
ssd1306_err_t ssd1306_init(ssd1306_t *dev, uint8_t i2c_addr, ssd1306_i2c_send_fn send_fn, void *user_data);

/**
 * @brief Отправка содержимого буфера кадра (1024 байта) на экран.
 */
ssd1306_err_t ssd1306_update(ssd1306_t *dev);

/**
 * @brief Включение/выключение дисплея.
 */
ssd1306_err_t ssd1306_set_display_on(ssd1306_t *dev, bool on);

/**
 * @brief Аппаратная инверсия отображения (белый фон / черные пиксели).
 */
ssd1306_err_t ssd1306_set_invert(ssd1306_t *dev, bool invert);

/**
 * @brief Регулировка яркости/контраста (0..255).
 */
ssd1306_err_t ssd1306_set_contrast(ssd1306_t *dev, uint8_t contrast);

/* --- Графические примитивы --- */

/**
 * @brief Очистка буфера кадра.
 */
void ssd1306_clear(ssd1306_t *dev);

/**
 * @brief Заливка буфера кадра выбранным цветом (черный/белый).
 */
void ssd1306_fill(ssd1306_t *dev, ssd1306_color_t color);

/**
 * @brief Отрисовка отдельного пикселя.
 */
void ssd1306_draw_pixel(ssd1306_t *dev, int x, int y, ssd1306_color_t color);

/**
 * @brief Отрисовка линии (алгоритм Брезенхема).
 */
void ssd1306_draw_line(ssd1306_t *dev, int x0, int y0, int x1, int y1, ssd1306_color_t color);

/**
 * @brief Отрисовка прямоугольника (контур или заливка).
 */
void ssd1306_draw_rect(ssd1306_t *dev, int x, int y, int w, int h, bool fill, ssd1306_color_t color);

/**
 * @brief Горизонтальная линия.
 */
void ssd1306_draw_hline(ssd1306_t *dev, int x, int y, int w, ssd1306_color_t color);

/**
 * @brief Вертикальная линия.
 */
void ssd1306_draw_vline(ssd1306_t *dev, int x, int y, int h, ssd1306_color_t color);

/* --- Текст и шрифты --- */

/**
 * @brief Отрисовка символа ASCII (матрица 5x7 или масштабированная 2x/3x).
 * @param scale Масштаб (1 = 5x7, 2 = 10x14, 3 = 15x21 для жирных цифр).
 */
void ssd1306_draw_char(ssd1306_t *dev, int x, int y, char c, uint8_t scale, ssd1306_color_t color);

/**
 * @brief Отрисовка строки.
 */
void ssd1306_draw_string(ssd1306_t *dev, int x, int y, const char *str, uint8_t scale, ssd1306_color_t color);

/* --- HUD Телеметрии Škoda Octavia A7 --- */

/**
 * @brief Отрисовка прогресс-бара тахометра/нагрузки с красной зоной.
 */
void ssd1306_draw_tachometer_bar(ssd1306_t *dev, int x, int y, int w, int h, uint16_t rpm, uint16_t max_rpm);

/**
 * @brief Полный рендер приборной панели телеметрии Октавии:
 *  - Верхний барграф оборотов EA211 CWVA;
 *  - Слот 1 (верх-лево): Температура масла (°C);
 *  - Слот 2 (верх-право): Реальная температура ОЖ (°C);
 *  - Слот 3 (низ-лево): Бортсеть (Вольты, например 14.2V);
 *  - Слот 4 (низ-право): Скорость (км/ч) / Топливо (л);
 *  - Аварийный баннер при перегреве масла > 108°C.
 */
void ssd1306_render_octavia_hud(ssd1306_t *dev, const octavia_hud_data_t *hud);

#ifdef __cplusplus
}
#endif

#endif /* SSD1306_H */
