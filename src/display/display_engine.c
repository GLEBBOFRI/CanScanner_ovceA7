/**
 * @file display_engine.c
 * @brief Implementation of High-Level Display Engine & Non-Blocking Blinking Subsystem
 *
 * Platform: Škoda Octavia A7 1.6 MPI CWVA (MQB Platform)
 * Standard: Pure C17 (-std=c17)
 */

#include "display_engine.h"
#include <string.h>

/* Shared-CLK Adapter for Engine Instance */
typedef struct {
    uint8_t                 slot_idx;
    const tm1637_hal_ops_t *ops;
} engine_shared_clk_ctx_t;

static engine_shared_clk_ctx_t s_engine_ctx[DISPLAY_ENGINE_SLOTS];

static void engine_hal_set_clk(void *ctx, bool level) {
    engine_shared_clk_ctx_t *c = (engine_shared_clk_ctx_t *)ctx;
    if (c != NULL && c->ops != NULL && c->ops->set_clk != NULL) {
        c->ops->set_clk(c->slot_idx, level);
    }
}

static void engine_hal_set_dio(void *ctx, bool level) {
    engine_shared_clk_ctx_t *c = (engine_shared_clk_ctx_t *)ctx;
    if (c != NULL && c->ops != NULL && c->ops->set_dio != NULL) {
        c->ops->set_dio(c->slot_idx, level);
    }
}

static bool engine_hal_get_dio(void *ctx) {
    engine_shared_clk_ctx_t *c = (engine_shared_clk_ctx_t *)ctx;
    if (c != NULL && c->ops != NULL && c->ops->get_dio != NULL) {
        return c->ops->get_dio(c->slot_idx);
    }
    return true; /* Pull-up default: missing callback floats HIGH */
}

static void engine_hal_set_dio_mode(void *ctx, bool is_output) {
    engine_shared_clk_ctx_t *c = (engine_shared_clk_ctx_t *)ctx;
    if (c != NULL && c->ops != NULL && c->ops->set_dio_mode != NULL) {
        c->ops->set_dio_mode(c->slot_idx, is_output);
    }
}

static void engine_hal_delay_us(void *ctx, uint32_t us) {
    engine_shared_clk_ctx_t *c = (engine_shared_clk_ctx_t *)ctx;
    if (c != NULL && c->ops != NULL && c->ops->delay_us != NULL) {
        c->ops->delay_us(us);
    }
}

void display_engine_init(display_engine_t *engine, const tm1637_hal_ops_t *hal) {
    if (engine == NULL) {
        return;
    }

    memset(engine, 0, sizeof(*engine));
    engine->global_brightness = TM1637_BRIGHTNESS_MAX;
    engine->display_on = true;

    /* Initialize all 4 channels to idle bus state if ops provided */
    if (hal != NULL) {
        for (uint8_t i = 0; i < DISPLAY_ENGINE_SLOTS; ++i) {
            if (hal->set_dio_mode != NULL) {
                hal->set_dio_mode(i, true);
            }
            if (hal->set_dio != NULL) {
                hal->set_dio(i, true);
            }
        }
        if (hal->set_clk != NULL) {
            hal->set_clk(0U, true);
        }
    }

    for (uint8_t i = 0; i < DISPLAY_ENGINE_SLOTS; ++i) {
        s_engine_ctx[i].slot_idx = i;
        s_engine_ctx[i].ops = hal;

        tm1637_hal_t ch_hal = {
            .set_clk = engine_hal_set_clk,
            .set_dio = engine_hal_set_dio,
            .get_dio = engine_hal_get_dio,
            .set_dio_mode = engine_hal_set_dio_mode,
            .delay_us = engine_hal_delay_us,
            .ctx = &s_engine_ctx[i]
        };

        tm1637_device_init(&engine->displays[i], i, 2U, ch_hal);

        engine->slots[i].format = SLOT_FORMAT_INTEGER;
        engine->slots[i].decimals = 0U;
        engine->slots[i].has_data = false;
        engine->slots[i].warning_active = false;
        engine->slots[i].alert_code = 0U;
        engine->slots[i].blink_mode = BLINK_MODE_WARN_2HZ;
        engine->slots[i].is_blanked = false;

        /* Default "--" for uninitialized slots */
        engine->slots[i].rendered_segments[0] = SEG_GLYPH_MINUS;
        engine->slots[i].rendered_segments[1] = SEG_GLYPH_MINUS;

        /* Default alert glyphs */
        switch (i) {
            case 0: /* Oil Temp */
                engine->slots[i].alert_segments[0] = SEG_GLYPH_H;
                engine->slots[i].alert_segments[1] = SEG_GLYPH_I;
                break;
            case 1: /* Coolant Temp */
                engine->slots[i].alert_segments[0] = SEG_GLYPH_H;
                engine->slots[i].alert_segments[1] = SEG_GLYPH_I;
                break;
            case 2: /* Battery Voltage */
                engine->slots[i].alert_segments[0] = SEG_GLYPH_B;
                engine->slots[i].alert_segments[1] = SEG_GLYPH_A;
                break;
            default: /* Slot 3 (IAT/Fuel) */
                engine->slots[i].alert_segments[0] = SEG_GLYPH_E;
                engine->slots[i].alert_segments[1] = SEG_GLYPH_R;
                break;
        }
    }
}

void display_engine_init_channel_hals(display_engine_t *engine,
                                     const tm1637_hal_t channel_hals[DISPLAY_ENGINE_SLOTS]) {
    if (engine == NULL || channel_hals == NULL) {
        return;
    }

    memset(engine, 0, sizeof(*engine));
    engine->global_brightness = TM1637_BRIGHTNESS_MAX;
    engine->display_on = true;

    for (uint8_t i = 0; i < DISPLAY_ENGINE_SLOTS; ++i) {
        tm1637_device_init(&engine->displays[i], i, 2U, channel_hals[i]);

        engine->slots[i].format = SLOT_FORMAT_INTEGER;
        engine->slots[i].decimals = 0U;
        engine->slots[i].has_data = false;
        engine->slots[i].warning_active = false;
        engine->slots[i].alert_code = 0U;
        engine->slots[i].blink_mode = BLINK_MODE_WARN_2HZ;
        engine->slots[i].is_blanked = false;

        engine->slots[i].rendered_segments[0] = SEG_GLYPH_MINUS;
        engine->slots[i].rendered_segments[1] = SEG_GLYPH_MINUS;

        switch (i) {
            case 0:
                engine->slots[i].alert_segments[0] = SEG_GLYPH_H;
                engine->slots[i].alert_segments[1] = SEG_GLYPH_I;
                break;
            case 1:
                engine->slots[i].alert_segments[0] = SEG_GLYPH_H;
                engine->slots[i].alert_segments[1] = SEG_GLYPH_I;
                break;
            case 2:
                engine->slots[i].alert_segments[0] = SEG_GLYPH_B;
                engine->slots[i].alert_segments[1] = SEG_GLYPH_A;
                break;
            default:
                engine->slots[i].alert_segments[0] = SEG_GLYPH_E;
                engine->slots[i].alert_segments[1] = SEG_GLYPH_R;
                break;
        }
    }
}

void display_engine_render_value(int32_t val, slot_format_t fmt, uint8_t decimals,
                                 uint8_t out_segs[2]) {
    if (out_segs == NULL) {
        return;
    }

    if (fmt == SLOT_FORMAT_RAW_HEX) {
        static const char hex_chars[] = "0123456789ABCDEF";
        out_segs[0] = tm1637_font_get_ascii(hex_chars[(val >> 4) & 0x0FU]);
        out_segs[1] = tm1637_font_get_ascii(hex_chars[val & 0x0FU]);
    } else if (fmt == SLOT_FORMAT_TENTHS) {
        /* Value is in tenths of units (e.g. 124 = 12.4V) */
        if (val >= 10000 && val <= 35000) {
            val = (val + 50) / 100; /* Fallback conversion from millivolts */
        }
        if (val >= 100 && val <= 999) {
            /* Display 10.0 .. 99.9 with decimal point after the 1s digit */
            out_segs[0] = tm1637_font_get_digit((uint8_t)((val / 100) % 10));
            out_segs[1] = tm1637_font_get_digit((uint8_t)((val / 10) % 10)) | SEG_DP;
        } else if (val >= 0 && val < 100) {
            /* Display 0.0 .. 9.9 with decimal point on digit 0 */
            out_segs[0] = tm1637_font_get_digit((uint8_t)(val / 10)) | SEG_DP;
            out_segs[1] = tm1637_font_get_digit((uint8_t)(val % 10));
        } else if (val < 0 && val >= -99) {
            out_segs[0] = SEG_GLYPH_MINUS;
            out_segs[1] = tm1637_font_get_digit((uint8_t)((-val) / 10));
        } else {
            out_segs[0] = SEG_GLYPH_H;
            out_segs[1] = SEG_GLYPH_I;
        }
    } else {
        /* Standard integer representation */
        tm1637_font_encode_int(val, decimals, out_segs);
    }
}

void display_engine_set_slot_value(display_engine_t *engine, uint8_t slot_idx,
                                   int32_t val_q16, slot_format_t fmt,
                                   bool warning, uint8_t alert) {
    if (engine == NULL || slot_idx >= DISPLAY_ENGINE_SLOTS) {
        return;
    }

    display_slot_state_t *slot = &engine->slots[slot_idx];
    slot->current_value_q16 = val_q16;
    slot->format = fmt;
    slot->warning_active = warning;
    slot->alert_code = alert;
    slot->has_data = true;

    /* Detect whether value is Q16.16 fixed point or raw integer */
    int32_t effective_val = val_q16;
    if (fmt == SLOT_FORMAT_INTEGER) {
        if (val_q16 >= 1000 || val_q16 <= -1000) {
            effective_val = (int32_t)(((int64_t)val_q16 + 32768) >> 16);
        }
    } else if (fmt == SLOT_FORMAT_TENTHS) {
        if (val_q16 >= 10000 && val_q16 <= 35000) {
            /* Raw millivolts input (e.g. 11800 mV -> 118 tenths, 12400 mV -> 124 tenths) */
            effective_val = (val_q16 + 50) / 100;
        } else if (val_q16 >= 65536 || val_q16 <= -65536) {
            /* Q16.16 fixed-point representation */
            effective_val = (int32_t)((((int64_t)val_q16 * 10) + 32768) >> 16);
        }
    }

    display_engine_render_value(effective_val, fmt, slot->decimals, slot->rendered_segments);
}

void display_engine_update_slots(display_engine_t *engine, const display_slots_t *slots) {
    if (engine == NULL || slots == NULL) {
        return;
    }

    for (uint8_t i = 0; i < DISPLAY_ENGINE_SLOTS; ++i) {
        if (!slots->slot_active[i]) {
            engine->slots[i].has_data = false;
            engine->slots[i].rendered_segments[0] = SEG_GLYPH_MINUS;
            engine->slots[i].rendered_segments[1] = SEG_GLYPH_MINUS;
            continue;
        }

        slot_format_t fmt = (slots->slot_decimals[i] == 1U) ? SLOT_FORMAT_TENTHS : SLOT_FORMAT_INTEGER;
        engine->slots[i].decimals = slots->slot_decimals[i];

        display_engine_set_slot_value(engine, i, slots->slot_values[i], fmt,
                                      slots->slot_alerts[i], 0U);
    }
}

void display_engine_set_slot_alert_segments(display_engine_t *engine, uint8_t slot_idx,
                                            uint8_t seg1, uint8_t seg2) {
    if (engine == NULL || slot_idx >= DISPLAY_ENGINE_SLOTS) {
        return;
    }
    engine->slots[slot_idx].alert_segments[0] = seg1;
    engine->slots[slot_idx].alert_segments[1] = seg2;
}

void display_engine_set_slot_blink_mode(display_engine_t *engine, uint8_t slot_idx,
                                        blink_mode_t mode) {
    if (engine == NULL || slot_idx >= DISPLAY_ENGINE_SLOTS) {
        return;
    }
    engine->slots[slot_idx].blink_mode = mode;
}

void display_engine_set_brightness(display_engine_t *engine, uint8_t brightness, bool on) {
    if (engine == NULL) {
        return;
    }
    engine->global_brightness = (uint8_t)(brightness & 0x07U);
    engine->display_on = on;

    for (uint8_t i = 0; i < DISPLAY_ENGINE_SLOTS; ++i) {
        tm1637_device_set_brightness(&engine->displays[i], engine->global_brightness, engine->display_on);
    }
}

void display_engine_tick(display_engine_t *engine, uint32_t current_time_ms) {
    if (engine == NULL) {
        return;
    }

    engine->last_tick_ms = current_time_ms;

    for (uint8_t i = 0; i < DISPLAY_ENGINE_SLOTS; ++i) {
        display_slot_state_t *slot = &engine->slots[i];
        uint8_t segs_to_show[2];

        if (!slot->has_data) {
            /* Display blank or "--" */
            segs_to_show[0] = SEG_GLYPH_MINUS;
            segs_to_show[1] = SEG_GLYPH_MINUS;
            slot->is_blanked = false;
        } else if (slot->warning_active) {
            /* Non-blocking Warning Blinking FSM */
            if (slot->blink_mode == BLINK_MODE_WARN_2HZ) {
                /* 2 Hz: 250 ms ON, 250 ms OFF */
                bool is_on = ((current_time_ms % 500U) < 250U);
                slot->is_blanked = !is_on;
                if (is_on) {
                    segs_to_show[0] = slot->rendered_segments[0];
                    segs_to_show[1] = slot->rendered_segments[1];
                } else {
                    segs_to_show[0] = SEG_GLYPH_BLANK;
                    segs_to_show[1] = SEG_GLYPH_BLANK;
                }
            } else if (slot->blink_mode == BLINK_MODE_CRIT_4HZ) {
                /* 4 Hz: 125 ms ON, 125 ms OFF */
                bool is_on = ((current_time_ms % 250U) < 125U);
                slot->is_blanked = !is_on;
                if (is_on) {
                    segs_to_show[0] = slot->rendered_segments[0];
                    segs_to_show[1] = slot->rendered_segments[1];
                } else {
                    segs_to_show[0] = SEG_GLYPH_BLANK;
                    segs_to_show[1] = SEG_GLYPH_BLANK;
                }
            } else if (slot->blink_mode == BLINK_MODE_ALT_CODE) {
                /* Alternating 1 Hz: 500 ms numeric value, 500 ms alert code */
                bool show_num = ((current_time_ms % 1000U) < 500U);
                slot->is_blanked = false;
                if (show_num) {
                    segs_to_show[0] = slot->rendered_segments[0];
                    segs_to_show[1] = slot->rendered_segments[1];
                } else {
                    segs_to_show[0] = slot->alert_segments[0];
                    segs_to_show[1] = slot->alert_segments[1];
                }
            } else {
                /* Steady on fallback */
                segs_to_show[0] = slot->rendered_segments[0];
                segs_to_show[1] = slot->rendered_segments[1];
                slot->is_blanked = false;
            }
        } else {
            /* Normal steady state */
            segs_to_show[0] = slot->rendered_segments[0];
            segs_to_show[1] = slot->rendered_segments[1];
            slot->is_blanked = false;
        }

        /* Flush output to TM1637 hardware display */
        tm1637_device_update_all(&engine->displays[i], segs_to_show, 2U);
    }
}

bool display_engine_check_thresholds(int16_t oil_temp_c, int16_t coolant_temp_c,
                                     uint16_t battery_mv, bool out_alerts[DISPLAY_ENGINE_SLOTS]) {
    if (out_alerts == NULL) {
        return false;
    }

    bool any_alert = false;

    /* Slot 0: Oil Temperature alert > 108 °C */
    out_alerts[0] = (oil_temp_c > ALERT_THRESH_OIL_HIGH_C);
    if (out_alerts[0]) {
        any_alert = true;
    }

    /* Slot 1: Coolant Temperature alert > 105 °C */
    out_alerts[1] = (coolant_temp_c > ALERT_THRESH_COOLANT_HIGH_C);
    if (out_alerts[1]) {
        any_alert = true;
    }

    /* Slot 2: Battery Voltage alert < 11.9 V or > 15.0 V */
    out_alerts[2] = (battery_mv < ALERT_THRESH_BATT_LOW_MV || battery_mv > ALERT_THRESH_BATT_HIGH_MV);
    if (out_alerts[2]) {
        any_alert = true;
    }

    /* Slot 3: Intake Air Temp or fuel */
    out_alerts[3] = false;

    return any_alert;
}
