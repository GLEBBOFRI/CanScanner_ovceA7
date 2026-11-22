/**
 * @file tm1637.c
 * @brief Implementation of Pure C17 TM1637 Display Driver Subsystem
 *
 * Platform: Škoda Octavia A7 1.6 MPI CWVA (MQB Platform)
 * Standard: Pure C17 (-std=c17)
 */

#include "tm1637.h"
#include <string.h>

/* ========================================================================= */
/* Internal HAL Helpers                                                      */
/* ========================================================================= */

static inline void hal_delay(const tm1637_hal_t *hal, uint32_t us) {
    if (hal != NULL && hal->delay_us != NULL) {
        hal->delay_us(hal->ctx, us);
    }
}

static inline void hal_clk(const tm1637_hal_t *hal, bool level) {
    if (hal != NULL && hal->set_clk != NULL) {
        hal->set_clk(hal->ctx, level);
    }
}

static inline void hal_dio(const tm1637_hal_t *hal, bool level) {
    if (hal != NULL && hal->set_dio != NULL) {
        hal->set_dio(hal->ctx, level);
    }
}

static inline bool hal_get_dio(const tm1637_hal_t *hal) {
    if (hal != NULL && hal->get_dio != NULL) {
        return hal->get_dio(hal->ctx);
    }
    return true; /* Open-drain pull-up default: unconfigured or missing DIO floats HIGH (NACK) */
}

static inline void hal_dio_mode(const tm1637_hal_t *hal, bool is_output) {
    if (hal != NULL && hal->set_dio_mode != NULL) {
        hal->set_dio_mode(hal->ctx, is_output);
    } else if (hal != NULL && hal->set_dio != NULL && !is_output) {
        /* Open-drain fallback: set HIGH to release line for slave ACK */
        hal->set_dio(hal->ctx, true);
    }
}

/* ========================================================================= */
/* Low-Level Bit-Banging Protocol Primitives                                 */
/* ========================================================================= */

void tm1637_bitbang_start(const tm1637_hal_t *hal) {
    if (hal == NULL) {
        return;
    }
    hal_dio_mode(hal, true);
    hal_dio(hal, true);
    hal_clk(hal, true);
    hal_delay(hal, TM1637_DEFAULT_DELAY_US);

    /* Falling edge on DIO while CLK is HIGH signifies START */
    hal_dio(hal, false);
    hal_delay(hal, TM1637_DEFAULT_DELAY_US);
    hal_clk(hal, false);
    hal_delay(hal, TM1637_DEFAULT_DELAY_US);
}

void tm1637_bitbang_stop(const tm1637_hal_t *hal) {
    if (hal == NULL) {
        return;
    }
    hal_dio_mode(hal, true);
    hal_clk(hal, false);
    hal_dio(hal, false);
    hal_delay(hal, TM1637_DEFAULT_DELAY_US);

    /* Rising edge on DIO while CLK is HIGH signifies STOP */
    hal_clk(hal, true);
    hal_delay(hal, TM1637_DEFAULT_DELAY_US);
    hal_dio(hal, true);
    hal_delay(hal, TM1637_DEFAULT_DELAY_US);
}

bool tm1637_bitbang_write_byte(const tm1637_hal_t *hal, uint8_t byte) {
    if (hal == NULL) {
        return false;
    }

    /* 8 Data Bits shifted out LSB-first */
    for (uint8_t i = 0; i < 8U; ++i) {
        hal_clk(hal, false);
        hal_dio(hal, (bool)((byte >> i) & 0x01U));
        hal_delay(hal, TM1637_DEFAULT_DELAY_US);

        hal_clk(hal, true);
        hal_delay(hal, TM1637_DEFAULT_DELAY_US);
        hal_clk(hal, false);
    }

    /* 9th Clock: Sample ACK bit */
    hal_dio_mode(hal, false); /* Release DIO to input mode */
    hal_delay(hal, TM1637_DEFAULT_DELAY_US);

    hal_clk(hal, true);
    hal_delay(hal, TM1637_DEFAULT_DELAY_US);
    /* TM1637 pulls DIO LOW to acknowledge receipt */
    bool ack = (hal_get_dio(hal) == false);

    hal_clk(hal, false);
    hal_delay(hal, TM1637_DEFAULT_DELAY_US);

    /* Restore DIO to output mode and keep LOW before next START or STOP */
    hal_dio_mode(hal, true);
    hal_dio(hal, false);
    hal_delay(hal, TM1637_DEFAULT_DELAY_US);

    return ack;
}

/* ========================================================================= */
/* Device Object Implementation                                              */
/* ========================================================================= */

bool tm1637_device_init(tm1637_device_t *dev, uint8_t dev_index, uint8_t num_digits, tm1637_hal_t hal) {
    if (dev == NULL) {
        return false;
    }
    if (num_digits == 0U || num_digits > TM1637_MAX_DIGITS) {
        num_digits = 2U; /* Default to 2 digits for instrument cluster stealth display */
    }

    dev->dev_index = dev_index;
    dev->num_digits = num_digits;
    dev->brightness = TM1637_BRIGHTNESS_MAX;
    dev->is_on = true;
    dev->last_ack = true;
    dev->hal = hal;
    memset(dev->segments, 0, sizeof(dev->segments));

    /* Initialize bus lines to idle HIGH state */
    hal_dio_mode(&dev->hal, true);
    hal_dio(&dev->hal, true);
    hal_clk(&dev->hal, true);
    hal_delay(&dev->hal, TM1637_DEFAULT_DELAY_US);

    return tm1637_device_clear(dev);
}

bool tm1637_device_set_brightness(tm1637_device_t *dev, uint8_t brightness, bool on) {
    if (dev == NULL) {
        return false;
    }

    dev->brightness = (uint8_t)(brightness & 0x07U);
    dev->is_on = on;

    tm1637_bitbang_start(&dev->hal);
    bool ack = tm1637_bitbang_write_byte(&dev->hal, TM1637_DISPLAY_CTRL(dev->is_on, dev->brightness));
    tm1637_bitbang_stop(&dev->hal);

    dev->last_ack = ack;
    return ack;
}

bool tm1637_device_update_digit(tm1637_device_t *dev, uint8_t digit_idx, uint8_t segment_mask) {
    if (dev == NULL || digit_idx >= dev->num_digits) {
        return false;
    }

    dev->segments[digit_idx] = segment_mask;

    /* 1. Command 1: Data write, fixed address mode */
    tm1637_bitbang_start(&dev->hal);
    bool ack1 = tm1637_bitbang_write_byte(&dev->hal, TM1637_CMD_DATA_FIXED);
    tm1637_bitbang_stop(&dev->hal);

    /* 2. Command 2: Address register selection followed by data byte */
    tm1637_bitbang_start(&dev->hal);
    bool ack2 = tm1637_bitbang_write_byte(&dev->hal, TM1637_ADDR_GRID(digit_idx));
    bool ack3 = tm1637_bitbang_write_byte(&dev->hal, segment_mask);
    tm1637_bitbang_stop(&dev->hal);

    /* 3. Command 3: Display control */
    tm1637_bitbang_start(&dev->hal);
    bool ack4 = tm1637_bitbang_write_byte(&dev->hal, TM1637_DISPLAY_CTRL(dev->is_on, dev->brightness));
    tm1637_bitbang_stop(&dev->hal);

    bool all_ack = (ack1 && ack2 && ack3 && ack4);
    dev->last_ack = all_ack;
    return all_ack;
}

bool tm1637_device_update_all(tm1637_device_t *dev, const uint8_t *segment_masks, uint8_t count) {
    if (dev == NULL || segment_masks == NULL || count == 0U) {
        return false;
    }
    if (count > dev->num_digits) {
        count = dev->num_digits;
    }

    for (uint8_t i = 0; i < count; ++i) {
        dev->segments[i] = segment_masks[i];
    }

    /* 1. Command 1: Data write, automatic address incrementing mode */
    tm1637_bitbang_start(&dev->hal);
    bool ack1 = tm1637_bitbang_write_byte(&dev->hal, TM1637_CMD_DATA_AUTO_INC);
    tm1637_bitbang_stop(&dev->hal);

    /* 2. Command 2: Base address 0xC0 followed by stream of data bytes */
    tm1637_bitbang_start(&dev->hal);
    bool ack2 = tm1637_bitbang_write_byte(&dev->hal, TM1637_CMD_ADDR_BASE);
    bool data_ack = true;
    for (uint8_t i = 0; i < count; ++i) {
        if (!tm1637_bitbang_write_byte(&dev->hal, segment_masks[i])) {
            data_ack = false;
        }
    }
    tm1637_bitbang_stop(&dev->hal);

    /* 3. Command 3: Display control (PWM duty cycle & on/off state) */
    tm1637_bitbang_start(&dev->hal);
    bool ack3 = tm1637_bitbang_write_byte(&dev->hal, TM1637_DISPLAY_CTRL(dev->is_on, dev->brightness));
    tm1637_bitbang_stop(&dev->hal);

    bool all_ack = (ack1 && ack2 && data_ack && ack3);
    dev->last_ack = all_ack;
    return all_ack;
}

bool tm1637_device_clear(tm1637_device_t *dev) {
    if (dev == NULL) {
        return false;
    }
    uint8_t blanks[TM1637_MAX_DIGITS] = {0};
    return tm1637_device_update_all(dev, blanks, dev->num_digits);
}

bool tm1637_device_get_last_ack(const tm1637_device_t *dev) {
    return (dev != NULL) ? dev->last_ack : false;
}

/* ========================================================================= */
/* Global / 4-Display Shared-CLK Subsystem Implementation                    */
/* ========================================================================= */

static tm1637_device_t g_subsystem_slots[TM1637_MAX_SLOTS];
static bool            g_subsystem_initialized[TM1637_MAX_SLOTS] = {false};

/* Shared-CLK Adapter Support */
typedef struct {
    uint8_t                  slot_idx;
    const tm1637_hal_ops_t  *ops;
} shared_clk_adapter_ctx_t;

static shared_clk_adapter_ctx_t g_adapter_ctx[TM1637_MAX_SLOTS];

static void shared_clk_set_clk(void *ctx, bool level) {
    shared_clk_adapter_ctx_t *actx = (shared_clk_adapter_ctx_t *)ctx;
    if (actx != NULL && actx->ops != NULL && actx->ops->set_clk != NULL) {
        actx->ops->set_clk(actx->slot_idx, level);
    }
}

static void shared_clk_set_dio(void *ctx, bool level) {
    shared_clk_adapter_ctx_t *actx = (shared_clk_adapter_ctx_t *)ctx;
    if (actx != NULL && actx->ops != NULL && actx->ops->set_dio != NULL) {
        actx->ops->set_dio(actx->slot_idx, level);
    }
}

static bool shared_clk_get_dio(void *ctx) {
    shared_clk_adapter_ctx_t *actx = (shared_clk_adapter_ctx_t *)ctx;
    if (actx != NULL && actx->ops != NULL && actx->ops->get_dio != NULL) {
        return actx->ops->get_dio(actx->slot_idx);
    }
    return true; /* Pull-up default: missing callback floats HIGH */
}

static void shared_clk_set_dio_mode(void *ctx, bool is_output) {
    shared_clk_adapter_ctx_t *actx = (shared_clk_adapter_ctx_t *)ctx;
    if (actx != NULL && actx->ops != NULL && actx->ops->set_dio_mode != NULL) {
        actx->ops->set_dio_mode(actx->slot_idx, is_output);
    }
}

static void shared_clk_delay_us(void *ctx, uint32_t us) {
    shared_clk_adapter_ctx_t *actx = (shared_clk_adapter_ctx_t *)ctx;
    if (actx != NULL && actx->ops != NULL && actx->ops->delay_us != NULL) {
        actx->ops->delay_us(us);
    }
}

void tm1637_init(tm1637_hal_t hal) {
    /* Initialize default slot 0 */
    tm1637_init_channel(0U, hal);
}

void tm1637_init_channel(uint8_t slot_idx, tm1637_hal_t hal) {
    if (slot_idx >= TM1637_MAX_SLOTS) {
        return;
    }
    tm1637_device_init(&g_subsystem_slots[slot_idx], slot_idx, 2U, hal);
    g_subsystem_initialized[slot_idx] = true;
}

void tm1637_init_shared_clk(const tm1637_hal_ops_t *ops) {
    if (ops == NULL) {
        return;
    }

    /* Initialize all 4 channels to idle bus state: CLK = 1, all DIOs = 1 */
    for (uint8_t i = 0; i < TM1637_MAX_SLOTS; ++i) {
        if (ops->set_dio_mode != NULL) {
            ops->set_dio_mode(i, true);
        }
        if (ops->set_dio != NULL) {
            ops->set_dio(i, true);
        }
    }
    if (ops->set_clk != NULL) {
        ops->set_clk(0U, true);
    }

    for (uint8_t i = 0; i < TM1637_MAX_SLOTS; ++i) {
        g_adapter_ctx[i].slot_idx = i;
        g_adapter_ctx[i].ops = ops;

        tm1637_hal_t hal = {
            .set_clk = shared_clk_set_clk,
            .set_dio = shared_clk_set_dio,
            .get_dio = shared_clk_get_dio,
            .set_dio_mode = shared_clk_set_dio_mode,
            .delay_us = shared_clk_delay_us,
            .ctx = &g_adapter_ctx[i]
        };

        tm1637_device_init(&g_subsystem_slots[i], i, 2U, hal);
        g_subsystem_initialized[i] = true;
    }
}

void tm1637_set_brightness(uint8_t level, bool on) {
    for (uint8_t i = 0; i < TM1637_MAX_SLOTS; ++i) {
        if (g_subsystem_initialized[i]) {
            tm1637_device_set_brightness(&g_subsystem_slots[i], level, on);
        }
    }
}

void tm1637_set_slot_brightness(uint8_t slot_idx, uint8_t level, bool on) {
    if (slot_idx < TM1637_MAX_SLOTS && g_subsystem_initialized[slot_idx]) {
        tm1637_device_set_brightness(&g_subsystem_slots[slot_idx], level, on);
    }
}

void tm1637_display_digits(uint8_t slot_idx, uint8_t seg1, uint8_t seg2) {
    if (slot_idx >= TM1637_MAX_SLOTS || !g_subsystem_initialized[slot_idx]) {
        return;
    }
    uint8_t segments[2] = {seg1, seg2};
    tm1637_device_update_all(&g_subsystem_slots[slot_idx], segments, 2U);
}

bool tm1637_clear_all(void) {
    bool ok = true;
    for (uint8_t i = 0; i < TM1637_MAX_SLOTS; ++i) {
        if (g_subsystem_initialized[i]) {
            if (!tm1637_device_clear(&g_subsystem_slots[i])) {
                ok = false;
            }
        }
    }
    return ok;
}

bool tm1637_get_channel_ack(uint8_t slot_idx) {
    if (slot_idx < TM1637_MAX_SLOTS && g_subsystem_initialized[slot_idx]) {
        return tm1637_device_get_last_ack(&g_subsystem_slots[slot_idx]);
    }
    return false;
}
