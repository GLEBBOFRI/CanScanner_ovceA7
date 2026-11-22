/**
 * @file tm1637.h
 * @brief Pure C17 TM1637 2-Wire Serial 7-Segment Display Driver
 *
 * Supports single-device and 4-display shared-CLK architecture.
 * Provides Hardware Abstraction Layer (HAL) function-pointer interface
 * for dual execution on host (macOS/Linux) and bare-metal (ESP32-C3).
 *
 * Platform: Škoda Octavia A7 1.6 MPI CWVA (MQB Platform)
 * Standard: Pure C17 (-std=c17)
 */

#ifndef TM1637_H
#define TM1637_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "tm1637_font.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TM1637_MAX_DIGITS        6U
#define TM1637_MAX_SLOTS         4U
#define TM1637_BRIGHTNESS_MAX    7U
#define TM1637_DEFAULT_DELAY_US  3U

/* TM1637 Command Byte Definitions */
#define TM1637_CMD_DATA_AUTO_INC 0x40U /* Data write with automatic address increment */
#define TM1637_CMD_DATA_READ_KEY 0x42U /* Read key scan matrix */
#define TM1637_CMD_DATA_FIXED    0x44U /* Data write with fixed address */

#define TM1637_CMD_ADDR_BASE     0xC0U /* Base display register address (GRID 1 / Digit 0) */
#define TM1637_ADDR_GRID(idx)    ((uint8_t)(TM1637_CMD_ADDR_BASE + ((idx) & 0x07U)))

#define TM1637_CMD_DISPLAY_OFF   0x80U /* Display power OFF */
#define TM1637_CMD_DISPLAY_ON    0x88U /* Display power ON base command */
#define TM1637_DISPLAY_CTRL(on, br) \
    ((uint8_t)((on) ? (TM1637_CMD_DISPLAY_ON | ((br) & 0x07U)) : TM1637_CMD_DISPLAY_OFF))

/**
 * @brief TM1637 Hardware Abstraction Layer (HAL) interface (Context-based).
 * Matches Specification Section 5 contract.
 */
typedef struct tm1637_hal {
    void (*set_clk)(void *ctx, bool level);
    void (*set_dio)(void *ctx, bool level);
    bool (*get_dio)(void *ctx);
    void (*set_dio_mode)(void *ctx, bool is_output);
    void (*delay_us)(void *ctx, uint32_t us);
    void *ctx;
} tm1637_hal_t;

/**
 * @brief Channel-indexed HAL operations for multi-display architectures.
 * Matches explorer_survey_3 specification.
 */
typedef struct tm1637_hal_ops {
    void (*set_clk)(uint8_t dev_idx, bool level);
    void (*set_dio)(uint8_t dev_idx, bool level);
    bool (*get_dio)(uint8_t dev_idx);
    void (*set_dio_mode)(uint8_t dev_idx, bool is_output);
    void (*delay_us)(uint32_t us);
} tm1637_hal_ops_t;

/**
 * @brief Individual TM1637 Display Device Instance.
 */
typedef struct tm1637_device {
    uint8_t      dev_index;
    uint8_t      num_digits;
    uint8_t      brightness; /* 0..7 */
    bool         is_on;
    bool         last_ack;
    uint8_t      segments[TM1637_MAX_DIGITS];
    tm1637_hal_t hal;
} tm1637_device_t;

/* Alias for explorer_survey_3 compatibility */
typedef struct tm1637_device tm1637_dev_t;

/* ========================================================================= */
/* Low-Level Bit-Banging Protocol Primitives                                 */
/* ========================================================================= */

void tm1637_bitbang_start(const tm1637_hal_t *hal);
void tm1637_bitbang_stop(const tm1637_hal_t *hal);
bool tm1637_bitbang_write_byte(const tm1637_hal_t *hal, uint8_t byte);

/* ========================================================================= */
/* Device Object API                                                         */
/* ========================================================================= */

bool tm1637_device_init(tm1637_device_t *dev, uint8_t dev_index, uint8_t num_digits, tm1637_hal_t hal);
bool tm1637_device_set_brightness(tm1637_device_t *dev, uint8_t brightness, bool on);
bool tm1637_device_update_digit(tm1637_device_t *dev, uint8_t digit_idx, uint8_t segment_mask);
bool tm1637_device_update_all(tm1637_device_t *dev, const uint8_t *segment_masks, uint8_t count);
bool tm1637_device_clear(tm1637_device_t *dev);
bool tm1637_device_get_last_ack(const tm1637_device_t *dev);

/* ========================================================================= */
/* Global / Shared-CLK Subsystem API    */
/* ========================================================================= */

/**
 * @brief Initialize the global display subsystem with a single HAL (slot 0 / default).
 */
void tm1637_init(tm1637_hal_t hal);

/**
 * @brief Initialize a specific slot (0..3) with a dedicated HAL.
 */
void tm1637_init_channel(uint8_t slot_idx, tm1637_hal_t hal);

/**
 * @brief Initialize 4-display shared-CLK architecture using channel-indexed ops.
 */
void tm1637_init_shared_clk(const tm1637_hal_ops_t *ops);

/**
 * @brief Set global brightness across all display channels.
 * @param level Brightness level 0..7 (PWM duty cycle 1/16 to 14/16)
 * @param on True to enable display, false for standby/blank
 */
void tm1637_set_brightness(uint8_t level, bool on);

/**
 * @brief Set brightness for a specific slot.
 */
void tm1637_set_slot_brightness(uint8_t slot_idx, uint8_t level, bool on);

/**
 * @brief Display 2 digits on the specified slot (0..3).
 * @param slot_idx Target slot index (0..3)
 * @param seg1 Segment mask for digit 0
 * @param seg2 Segment mask for digit 1
 */
void tm1637_display_digits(uint8_t slot_idx, uint8_t seg1, uint8_t seg2);

/**
 * @brief Clear all display slots.
 * @return True if all slots succeeded
 */
bool tm1637_clear_all(void);

/**
 * @brief Check ACK status of last transmission for given slot.
 */
bool tm1637_get_channel_ack(uint8_t slot_idx);

#ifdef __cplusplus
}
#endif

#endif /* TM1637_H */
