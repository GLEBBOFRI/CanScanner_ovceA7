/**
 * @file stress_hardware.c
 * @brief Adversarial Stress Test Suite for TM1637 Hardware & Display Engine
 *
 * Standard: Pure C17 (-std=c17 -Wall -Wextra -Wpedantic -Werror -O2)
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "display/tm1637.h"
#include "display/tm1637_font.h"
#include "display/display_engine.h"

static int g_stress_tests_run = 0;
static int g_stress_tests_passed = 0;
static int g_stress_tests_failed = 0;

#define STRESS_ASSERT(cond, desc) do { \
    g_stress_tests_run++; \
    if (cond) { \
        g_stress_tests_passed++; \
    } else { \
        g_stress_tests_failed++; \
        printf("  [FAIL] %s:%d: %s\n", __FILE__, __LINE__, desc); \
    } \
} while (0)

#define STRESS_ASSERT_EQ(actual, expected, desc) do { \
    g_stress_tests_run++; \
    if ((actual) == (expected)) { \
        g_stress_tests_passed++; \
    } else { \
        g_stress_tests_failed++; \
        printf("  [FAIL] %s:%d: %s (actual=%ld, expected=%ld)\n", \
               __FILE__, __LINE__, desc, (long)(actual), (long)(expected)); \
    } \
} while (0)

/* ========================================================================= */
/* Mock HAL Logic Analyzer for TM1637 Bit-Banging Stress                     */
/* ========================================================================= */

typedef struct {
    bool clk_state;
    bool dio_state[TM1637_MAX_SLOTS];
    bool dio_output_mode[TM1637_MAX_SLOTS];

    uint32_t clk_edges;
    uint32_t start_conditions;
    uint32_t stop_conditions;

    bool force_nack;
    bool nack_on_byte_index[32];
    uint8_t byte_counter;

    uint32_t total_delay_us;
    uint8_t rx_byte[TM1637_MAX_SLOTS];
    uint8_t rx_bit_count[TM1637_MAX_SLOTS];
    uint8_t last_brightness_cmd;
} stress_hal_t;

static stress_hal_t g_stress_hal;

static void stress_hal_reset(void) {
    memset(&g_stress_hal, 0, sizeof(g_stress_hal));
    g_stress_hal.clk_state = true;
    for (uint8_t i = 0; i < TM1637_MAX_SLOTS; ++i) {
        g_stress_hal.dio_state[i] = true;
        g_stress_hal.dio_output_mode[i] = true;
    }
}

static void stress_set_clk(uint8_t dev_idx, bool level) {
    if (dev_idx >= TM1637_MAX_SLOTS) return;
    bool prev = g_stress_hal.clk_state;
    g_stress_hal.clk_state = level;
    if (!prev && level) {
        g_stress_hal.clk_edges++;
        if (g_stress_hal.dio_output_mode[dev_idx] && g_stress_hal.rx_bit_count[dev_idx] < 8) {
            if (g_stress_hal.dio_state[dev_idx]) {
                g_stress_hal.rx_byte[dev_idx] |= (uint8_t)(1U << g_stress_hal.rx_bit_count[dev_idx]);
            }
            g_stress_hal.rx_bit_count[dev_idx]++;
            if (g_stress_hal.rx_bit_count[dev_idx] == 8) {
                uint8_t b = g_stress_hal.rx_byte[dev_idx];
                if ((b & 0xF0U) == 0x80U) {
                    g_stress_hal.last_brightness_cmd = b;
                }
            }
        }
    }
}

static void stress_set_dio(uint8_t dev_idx, bool level) {
    if (dev_idx >= TM1637_MAX_SLOTS) return;
    bool prev = g_stress_hal.dio_state[dev_idx];
    g_stress_hal.dio_state[dev_idx] = level;

    /* Check for START / STOP if CLK is HIGH */
    if (g_stress_hal.clk_state) {
        if (prev && !level) {
            g_stress_hal.start_conditions++;
            g_stress_hal.rx_bit_count[dev_idx] = 0;
            g_stress_hal.rx_byte[dev_idx] = 0;
        } else if (!prev && level) {
            g_stress_hal.stop_conditions++;
        }
    }
}

static bool stress_get_dio(uint8_t dev_idx) {
    if (dev_idx >= TM1637_MAX_SLOTS) return false;
    if (g_stress_hal.force_nack) {
        return true; /* HIGH = NACK */
    }
    if (g_stress_hal.byte_counter < 32 && g_stress_hal.nack_on_byte_index[g_stress_hal.byte_counter]) {
        return true;
    }
    return false; /* LOW = ACK */
}

static void stress_set_dio_mode(uint8_t dev_idx, bool is_output) {
    if (dev_idx >= TM1637_MAX_SLOTS) return;
    g_stress_hal.dio_output_mode[dev_idx] = is_output;
    if (!is_output) {
        g_stress_hal.byte_counter++;
    } else {
        g_stress_hal.rx_bit_count[dev_idx] = 0;
        g_stress_hal.rx_byte[dev_idx] = 0;
    }
}

static void stress_delay_us(uint32_t us) {
    g_stress_hal.total_delay_us += us;
}

static const tm1637_hal_ops_t g_stress_ops = {
    .set_clk = stress_set_clk,
    .set_dio = stress_set_dio,
    .get_dio = stress_get_dio,
    .set_dio_mode = stress_set_dio_mode,
    .delay_us = stress_delay_us
};

/* ========================================================================= */
/* SUITE 5: TM1637 BIT-BANGING PROTOCOL VIOLATIONS                           */
/* ========================================================================= */

static void suite5_tm1637_protocol_violations(void) {
    printf("[SUITE 5] Running TM1637 Bit-Banging Protocol Violations...\n");

    /* 5.1: Missing ACK from slave (NACK) */
    {
        stress_hal_reset();
        tm1637_init_shared_clk(&g_stress_ops);

        g_stress_hal.force_nack = true;

        bool ack = tm1637_clear_all();
        STRESS_ASSERT(!ack, "5.1a: tm1637_clear_all returns false on missing ACK");

        bool slot_ack = tm1637_get_channel_ack(0);
        STRESS_ASSERT(!slot_ack, "5.1b: Channel last_ack is false on missing ACK");

        STRESS_ASSERT(g_stress_hal.stop_conditions > 0, "5.1c: STOP condition generated even on NACK");
        STRESS_ASSERT(g_stress_hal.clk_state == true, "5.1d: CLK restored to idle HIGH after NACK");
    }

    /* 5.2: Selective NACK injection on specific byte */
    {
        stress_hal_reset();
        tm1637_init_shared_clk(&g_stress_ops);

        /* Reset byte counter for display_digits */
        g_stress_hal.byte_counter = 0;
        /* NACK byte index 2 (third byte of transfer) */
        g_stress_hal.nack_on_byte_index[2] = true;

        tm1637_display_digits(0, 0x3F, 0x06);
        bool slot_ack = tm1637_get_channel_ack(0);
        STRESS_ASSERT(!slot_ack, "5.2: Partial transmission with data NACK records failed ACK");
    }

    /* 5.3: Rapid Brightness Toggling (2,000 cycles) */
    {
        stress_hal_reset();
        tm1637_init_shared_clk(&g_stress_ops);
        g_stress_hal.start_conditions = 0;
        g_stress_hal.stop_conditions = 0;

        for (uint16_t iter = 0; iter < 2000; ++iter) {
            uint8_t br = (uint8_t)(iter % 8);
            bool on = ((iter % 2) == 0);
            tm1637_set_brightness(br, on);
        }
        STRESS_ASSERT_EQ(g_stress_hal.start_conditions, 2000U * 4U, "5.3a: 2,000 brightness toggles across 4 displays");
        STRESS_ASSERT_EQ(g_stress_hal.stop_conditions, 2000U * 4U, "5.3b: 2,000 matching STOP conditions");
    }

    /* 5.4: Out-of-Range Brightness Level Behavior */
    {
        stress_hal_reset();
        tm1637_init_shared_clk(&g_stress_ops);

        /* Pass level 8: 8 & 0x07 = 0 */
        tm1637_set_brightness(8, true);
        /* Pass level 255: 255 & 0x07 = 7 */
        tm1637_set_brightness(255, true);
        /* Pass level 15: 15 & 0x07 = 7 */
        tm1637_set_brightness(15, true);

        STRESS_ASSERT_EQ(g_stress_hal.last_brightness_cmd, 0x8F, "5.4: Out-of-range brightness 15 clamped to Level 7 (0x8F)");
    }

    /* 5.5: Zeroed / NULL HAL safety & Phantom ACK discovery */
    {
        tm1637_hal_t null_hal;
        memset(&null_hal, 0, sizeof(null_hal));

        /* Calling bitbang primitives with NULL hal must not crash */
        tm1637_bitbang_start(&null_hal);
        tm1637_bitbang_stop(&null_hal);

        /* Verify bitbang_write_byte behavior with NULL get_dio */
        bool ack = tm1637_bitbang_write_byte(&null_hal, 0x40);
        printf("    [VERIFY] bitbang_write_byte with NULL get_dio returned ACK: %s\n",
               ack ? "TRUE (PHANTOM-ACK VULNERABILITY: hal_get_dio returns false -> (false==false) is true!)" : "FALSE");

        /* If hal_get_dio is NULL, hal_get_dio returns false, so (hal_get_dio()==false) evaluates to TRUE! */
        bool phantom_ack_present = ack;
        STRESS_ASSERT(!phantom_ack_present, "5.5: NULL get_dio function must NOT report phantom ACK");
    }
}

/* ========================================================================= */
/* SUITE 6: EMERGENCY BLINKING STATE MACHINE STRESS                          */
/* ========================================================================= */

static void suite6_blinking_state_machine_stress(void) {
    printf("[SUITE 6] Running Emergency Blinking State Machine Stress...\n");

    display_engine_t eng;
    stress_hal_reset();
    display_engine_init(&eng, &g_stress_ops);

    /* 6.1: Rapid threshold oscillation (hysteresis stress) */
    {
        bool alerts[4] = {false};

        for (int i = 0; i < 1000; ++i) {
            int16_t oil_temp = ((i % 2) == 0) ? 107 : 109;
            bool any = display_engine_check_thresholds(oil_temp, 90, 14200, alerts);
            if ((i % 2) == 0) {
                STRESS_ASSERT(!alerts[0], "6.1a: 107 C is below threshold -> alert false");
                STRESS_ASSERT(!any, "6.1b: No alert when below threshold");
            } else {
                STRESS_ASSERT(alerts[0], "6.1c: 109 C exceeds threshold -> alert true");
                STRESS_ASSERT(any, "6.1d: Alert active when above threshold");
            }
        }
    }

    /* 6.2: Simultaneous alerts on all 4 slots */
    {
        display_slots_t slots;
        memset(&slots, 0, sizeof(slots));

        for (uint8_t i = 0; i < 4; ++i) {
            slots.slot_active[i] = true;
            slots.slot_values[i] = 99;
            slots.slot_decimals[i] = 0;
            slots.slot_alerts[i] = true;
        }

        display_engine_update_slots(&eng, &slots);

        for (uint8_t i = 0; i < 4; ++i) {
            STRESS_ASSERT(eng.slots[i].warning_active, "6.2a: All 4 slots have warning_active == true");
            STRESS_ASSERT_EQ(eng.slots[i].blink_mode, BLINK_MODE_WARN_2HZ, "6.2b: Default 2 Hz blink mode");
        }

        for (uint32_t t = 0; t < 2000; t += 50) {
            display_engine_tick(&eng, t);
            bool expected_blank = ((t % 500U) >= 250U);

            for (uint8_t ch = 0; ch < 4; ++ch) {
                STRESS_ASSERT_EQ(eng.slots[ch].is_blanked, expected_blank,
                                 "6.2c: All 4 displays blank synchronously in phase");
            }
        }
    }

    /* 6.3: Multi-rate mixed blinking modes */
    {
        display_engine_set_slot_blink_mode(&eng, 0, BLINK_MODE_WARN_2HZ); /* 250ms ON, 250ms OFF */
        display_engine_set_slot_blink_mode(&eng, 1, BLINK_MODE_CRIT_4HZ); /* 125ms ON, 125ms OFF */
        display_engine_set_slot_blink_mode(&eng, 2, BLINK_MODE_ALT_CODE); /* Alternating 500ms */
        display_engine_set_slot_blink_mode(&eng, 3, BLINK_MODE_OFF);      /* Steady */

        display_engine_tick(&eng, 100);
        STRESS_ASSERT(!eng.slots[0].is_blanked, "6.3a: Ch0 (2Hz) is ON at 100ms");
        STRESS_ASSERT(!eng.slots[1].is_blanked, "6.3b: Ch1 (4Hz) is ON at 100ms");
        STRESS_ASSERT(!eng.slots[3].is_blanked, "6.3c: Ch3 (Steady) is ON at 100ms");

        display_engine_tick(&eng, 150);
        STRESS_ASSERT(!eng.slots[0].is_blanked, "6.3d: Ch0 (2Hz) still ON at 150ms");
        STRESS_ASSERT(eng.slots[1].is_blanked, "6.3e: Ch1 (4Hz) is OFF at 150ms");
        STRESS_ASSERT(!eng.slots[3].is_blanked, "6.3f: Ch3 (Steady) still ON at 150ms");

        display_engine_tick(&eng, 300);
        STRESS_ASSERT(eng.slots[0].is_blanked, "6.3g: Ch0 (2Hz) is OFF at 300ms");
        STRESS_ASSERT(!eng.slots[1].is_blanked, "6.3h: Ch1 (4Hz) is ON at 300ms");
        STRESS_ASSERT(!eng.slots[3].is_blanked, "6.3i: Ch3 (Steady) still ON at 300ms");
    }

    /* 6.4: Test Type Confusion in display_engine_set_slot_value */
    {
        display_engine_t test_eng;
        display_engine_init(&test_eng, &g_stress_ops);

        /* Value: 0.5 in Q16.16 = 32768 */
        int32_t val_half = 32768;
        display_engine_set_slot_value(&test_eng, 0, val_half, SLOT_FORMAT_INTEGER, false, 0);

        uint8_t seg0 = test_eng.slots[0].rendered_segments[0];
        uint8_t seg1 = test_eng.slots[0].rendered_segments[1];
        printf("    [VERIFY] Slot 0 for 0.5 Q16 rendered: [0x%02X, 0x%02X] ('%c', '%c')\n",
               seg0, seg1,
               (seg0 == SEG_GLYPH_H ? 'H' : '?'),
               (seg1 == SEG_GLYPH_I ? 'I' : '?'));

        bool bug_present = (seg0 == SEG_GLYPH_H && seg1 == SEG_GLYPH_I);
        printf("    [VERIFY] Fractional Q16 heuristic bug present: %s\n",
               bug_present ? "YES (CONFIRMED DEFECT)" : "NO");
        /* Expect proper numeric encoding (0 or 1), NOT "HI" overflow */
        STRESS_ASSERT(!bug_present, "6.4: Fractional Q16 (0.5) must NOT render as 'HI'");
    }
}

/* ========================================================================= */
/* MAIN ENTRY POINT                                                          */
/* ========================================================================= */

int main(void) {
    printf("=================================================================\n");
    printf(" TM1637 & DISPLAY HARDWARE STRESS TESTS\n");
    printf(" Škoda Octavia A7 1.6 MPI CWVA | Pure C17 (-std=c17)\n");
    printf("=================================================================\n\n");

    suite5_tm1637_protocol_violations();
    suite6_blinking_state_machine_stress();

    printf("\n=================================================================\n");
    printf(" HARDWARE STRESS RESULTS SUMMARY:\n");
    printf("   Total Assertions Run: %d\n", g_stress_tests_run);
    printf("   Passed:               %d\n", g_stress_tests_passed);
    printf("   Failed:               %d\n", g_stress_tests_failed);
    printf("=================================================================\n");

    if (g_stress_tests_failed > 0) {
        printf("VERDICT: BUGS DISCOVERED EMPIRICALLY (Failures: %d)\n", g_stress_tests_failed);
        return 1;
    }

    printf("VERDICT: ALL HARDWARE ADVERSARIAL STRESS TESTS PASSED (EXIT CODE 0)\n");
    return 0;
}
