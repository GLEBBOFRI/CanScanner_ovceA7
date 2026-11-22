/**
 * @file display_engine.h
 * @brief High-Level Display Engine and Non-Blocking Warning Blinking Subsystem
 *
 * Manages 4 physical 2-digit TM1637 displays in the air vent stealth panel:
 * - Slot 0: Motor Oil Temperature (warning > 108°C)
 * - Slot 1: Coolant Temperature (warning > 105°C)
 * - Slot 2: Battery Voltage & Alternator (warning < 11.9V or > 15.0V)
 * - Slot 3: Intake Air Temp / Remaining Fuel (configurable warning)
 *
 * Platform: Škoda Octavia A7 1.6 MPI CWVA (MQB Platform)
 * Standard: Pure C17 (-std=c17)
 */

#ifndef DISPLAY_ENGINE_H
#define DISPLAY_ENGINE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "tm1637.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DISPLAY_ENGINE_SLOTS 4U

/* Threshold Defaults for Škoda Octavia A7 1.6 MPI CWVA */
#define ALERT_THRESH_OIL_HIGH_C     108  /* Oil temp > 108 °C */
#define ALERT_THRESH_COOLANT_HIGH_C 105  /* Coolant temp > 105 °C */
#define ALERT_THRESH_BATT_LOW_MV    11900U /* Battery < 11.9 V (11900 mV) */
#define ALERT_THRESH_BATT_HIGH_MV   15000U /* Battery > 15.0 V (15000 mV) */

#ifndef Q16_T_DEFINED
#define Q16_T_DEFINED
typedef int32_t q16_t; /* 16.16 fixed-point representation */
#endif

/**
 * @brief Display slots interface matching Specification Section 4 contract.
 */
#ifndef DISPLAY_SLOTS_DEFINED
#define DISPLAY_SLOTS_DEFINED
typedef struct {
    int32_t slot_values[DISPLAY_ENGINE_SLOTS];   /* Scaled integer or Q16.16 values */
    uint8_t slot_decimals[DISPLAY_ENGINE_SLOTS]; /* Decimal point position (0=none, 1=X.X, 2=X.XX) */
    bool    slot_alerts[DISPLAY_ENGINE_SLOTS];   /* Emergency blink trigger */
    bool    slot_active[DISPLAY_ENGINE_SLOTS];   /* Active slot indicator */
} display_slots_t;
#endif

/**
 * @brief Slot display number formatting mode.
 */
#ifndef SLOT_FORMAT_DEFINED
#define SLOT_FORMAT_DEFINED
typedef enum {
    SLOT_FORMAT_INTEGER = 0, /* e.g. 95 (no DP) */
    SLOT_FORMAT_TENTHS  = 1, /* e.g. 12.4 (DP on first digit: 1.2 or 12.) */
    SLOT_FORMAT_HUNDREDTHS = 2, /* e.g. 1.25 (2 decimal digits) */
    SLOT_FORMAT_RAW_HEX = 3  /* Debug hexadecimal representation */
} slot_format_t;
#endif

/**
 * @brief Emergency warning blinking modes.
 */
typedef enum {
    BLINK_MODE_OFF = 0,         /* Steady on (no blinking) */
    BLINK_MODE_WARN_2HZ,        /* Warning blinking: 2 Hz (250 ms ON, 250 ms OFF) */
    BLINK_MODE_CRIT_4HZ,        /* Critical alert: 4 Hz (125 ms ON, 125 ms OFF) */
    BLINK_MODE_ALT_CODE         /* Alternating between numeric value and alert glyphs */
} blink_mode_t;

/**
 * @brief Per-slot runtime state and FSM tracking.
 */
typedef struct {
    int32_t       current_value_q16;
    slot_format_t format;
    uint8_t       decimals;
    bool          has_data;
    bool          warning_active;
    uint8_t       alert_code;
    blink_mode_t  blink_mode;
    uint8_t       rendered_segments[2];
    uint8_t       alert_segments[2];
    bool          is_blanked; /* True when currently in dark phase of blink */
} display_slot_state_t;

/**
 * @brief Complete 4-slot Display Engine structure.
 */
typedef struct display_engine {
    display_slot_state_t slots[DISPLAY_ENGINE_SLOTS];
    tm1637_device_t      displays[DISPLAY_ENGINE_SLOTS];
    uint8_t              global_brightness;
    bool                 display_on;
    uint32_t             last_tick_ms;
    bool                 blink_phase;
} display_engine_t;

/* ========================================================================= */
/* Display Engine Public API                                                 */
/* ========================================================================= */

/**
 * @brief Initialize the display engine with shared-CLK HAL ops.
 */
void display_engine_init(display_engine_t *engine, const tm1637_hal_ops_t *hal);

/**
 * @brief Initialize the display engine with an array of dedicated HALs per channel.
 */
void display_engine_init_channel_hals(display_engine_t *engine,
                                     const tm1637_hal_t channel_hals[DISPLAY_ENGINE_SLOTS]);

/**
 * @brief Update a single slot's value, format, and alert state.
 * @param engine Pointer to display engine
 * @param slot_idx Slot index (0..3)
 * @param val_q16 Telemetry value (either Q16.16 or scaled integer)
 * @param fmt Number formatting mode
 * @param warning True to trigger warning blinking
 * @param alert Alert code (e.g. for alternating glyph display)
 */
void display_engine_set_slot_value(display_engine_t *engine, uint8_t slot_idx,
                                   int32_t val_q16, slot_format_t fmt,
                                   bool warning, uint8_t alert);

/**
 * @brief Update all 4 slots using the standard display_slots_t contract.
 */
void display_engine_update_slots(display_engine_t *engine, const display_slots_t *slots);

/**
 * @brief Configure alert glyphs for a slot (used in BLINK_MODE_ALT_CODE).
 */
void display_engine_set_slot_alert_segments(display_engine_t *engine, uint8_t slot_idx,
                                            uint8_t seg1, uint8_t seg2);

/**
 * @brief Configure blinking mode for a slot.
 */
void display_engine_set_slot_blink_mode(display_engine_t *engine, uint8_t slot_idx,
                                        blink_mode_t mode);

/**
 * @brief Set global display brightness across all 4 slots.
 * @param level 0..7
 * @param on True for ON, false for standby
 */
void display_engine_set_brightness(display_engine_t *engine, uint8_t brightness, bool on);

/**
 * @brief Execute non-blocking display engine tick and update LED displays.
 * @param engine Pointer to display engine
 * @param current_time_ms Current monotonic millisecond timestamp
 */
void display_engine_tick(display_engine_t *engine, uint32_t current_time_ms);

/**
 * @brief Convenience function to evaluate Škoda Octavia A7 telemetry alert thresholds.
 * @param oil_temp_c Motor oil temp in °C
 * @param coolant_temp_c Coolant temp in °C
 * @param battery_mv Battery voltage in mV
 * @param out_alerts Array of 4 bools updated with threshold check results
 * @return True if any alert is active
 */
bool display_engine_check_thresholds(int16_t oil_temp_c, int16_t coolant_temp_c,
                                     uint16_t battery_mv, bool out_alerts[DISPLAY_ENGINE_SLOTS]);

/**
 * @brief Convert a raw value and formatting rule into 2 7-segment bitmasks.
 */
void display_engine_render_value(int32_t val, slot_format_t fmt, uint8_t decimals,
                                 uint8_t out_segs[2]);

#ifdef __cplusplus
}
#endif

#endif /* DISPLAY_ENGINE_H */
