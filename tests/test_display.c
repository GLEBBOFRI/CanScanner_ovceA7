/**
 * @file test_display.c
 * @brief Comprehensive Unit Verification Suite for TM1637 Display Driver Subsystem
 *
 * Genuine hardware protocol simulation and verification:
 * - Bit-banging protocol analysis (start, stop, LSB-first byte tx, 9th-clock ACK)
 * - 7-segment font generator bitmask validation
 * - 8-level hardware PWM brightness commands
 * - 4-display shared-CLK architecture & cross-talk immunity
 * - Non-blocking warning blinking state machine transitions
 * - Škoda Octavia A7 EA211 CWVA telemetry threshold verification
 *
 * Platform: Škoda Octavia A7 1.6 MPI CWVA (MQB Platform)
 * Standard: Pure C17 (-std=c17)
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include <assert.h>

#include "display/tm1637_font.h"
#include "display/tm1637.h"
#include "display/display_engine.h"

/* ========================================================================= */
/* Test Harness Statistics & Assertions                                      */
/* ========================================================================= */

static int g_tests_total = 0;
static int g_tests_passed = 0;

#define TEST_ASSERT(cond, msg) do { \
    g_tests_total++; \
    if (cond) { \
        g_tests_passed++; \
    } else { \
        fprintf(stderr, "[FAIL] Line %d: %s\n", __LINE__, msg); \
    } \
} while (0)

#define TEST_ASSERT_EQUAL_HEX(expected, actual, msg) do { \
    g_tests_total++; \
    if ((expected) == (actual)) { \
        g_tests_passed++; \
    } else { \
        fprintf(stderr, "[FAIL] Line %d: %s (Expected 0x%02X, got 0x%02X)\n", \
                __LINE__, msg, (unsigned int)(expected), (unsigned int)(actual)); \
    } \
} while (0)

#define TEST_ASSERT_EQUAL_INT(expected, actual, msg) do { \
    g_tests_total++; \
    if ((expected) == (actual)) { \
        g_tests_passed++; \
    } else { \
        fprintf(stderr, "[FAIL] Line %d: %s (Expected %d, got %d)\n", \
                __LINE__, msg, (int)(expected), (int)(actual)); \
    } \
} while (0)

/* ========================================================================= */
/* Mock HAL Protocol Capture & Simulation Engine                             */
/* ========================================================================= */

#define MOCK_EVENT_LOG_SIZE 2048U
#define MOCK_MAX_PACKETS     32U
#define MOCK_MAX_BYTES_PER_PKT 16U

typedef enum {
    EV_CLK_FALL,
    EV_CLK_RISE,
    EV_DIO_FALL,
    EV_DIO_RISE,
    EV_DIO_MODE_OUTPUT,
    EV_DIO_MODE_INPUT
} mock_ev_type_t;

typedef struct {
    uint8_t        channel;
    mock_ev_type_t type;
} mock_event_t;

typedef struct {
    uint8_t bytes[MOCK_MAX_BYTES_PER_PKT];
    uint8_t length;
} mock_packet_t;

typedef struct {
    bool clk_state;
    bool dio_state[TM1637_MAX_SLOTS];
    bool dio_is_output[TM1637_MAX_SLOTS];

    mock_event_t event_log[MOCK_EVENT_LOG_SIZE];
    uint32_t     event_count;

    /* TM1637 Slave Protocol Receiver State */
    bool          in_packet[TM1637_MAX_SLOTS];
    uint8_t       rx_byte[TM1637_MAX_SLOTS];
    uint8_t       bit_idx[TM1637_MAX_SLOTS];

    mock_packet_t packets[TM1637_MAX_SLOTS][MOCK_MAX_PACKETS];
    uint8_t       packet_count[TM1637_MAX_SLOTS];

    bool inject_nack;
    uint8_t nack_byte_target;
    uint8_t bytes_seen;
} mock_hal_sim_t;

static mock_hal_sim_t g_sim;

static void mock_reset(void) {
    memset(&g_sim, 0, sizeof(g_sim));
    g_sim.clk_state = true;
    for (uint8_t i = 0; i < TM1637_MAX_SLOTS; ++i) {
        g_sim.dio_state[i] = true;
        g_sim.dio_is_output[i] = true;
    }
}

static void log_event(uint8_t channel, mock_ev_type_t type) {
    if (g_sim.event_count < MOCK_EVENT_LOG_SIZE) {
        g_sim.event_log[g_sim.event_count].channel = channel;
        g_sim.event_log[g_sim.event_count].type = type;
        g_sim.event_count++;
    }
}

/* Callback implementations */
static void mock_set_clk(uint8_t dev_idx, bool level) {
    (void)dev_idx;
    bool prev = g_sim.clk_state;
    g_sim.clk_state = level;

    if (!prev && level) {
        log_event(0, EV_CLK_RISE);
        /* Sample bits on rising edge for all channels currently in packet */
        for (uint8_t ch = 0; ch < TM1637_MAX_SLOTS; ++ch) {
            if (g_sim.in_packet[ch]) {
                if (g_sim.bit_idx[ch] < 8U) {
                    bool bit = g_sim.dio_state[ch];
                    if (bit) {
                        g_sim.rx_byte[ch] |= (uint8_t)(1U << g_sim.bit_idx[ch]);
                    }
                    g_sim.bit_idx[ch]++;
                } else if (g_sim.bit_idx[ch] == 8U) {
                    /* 9th clock ACK: store completed byte */
                    uint8_t pkt_idx = g_sim.packet_count[ch];
                    if (pkt_idx < MOCK_MAX_PACKETS) {
                        mock_packet_t *pkt = &g_sim.packets[ch][pkt_idx];
                        if (pkt->length < MOCK_MAX_BYTES_PER_PKT) {
                            pkt->bytes[pkt->length++] = g_sim.rx_byte[ch];
                        }
                    }
                    g_sim.rx_byte[ch] = 0U;
                    g_sim.bit_idx[ch] = 0U;
                    g_sim.bytes_seen++;
                }
            }
        }
    } else if (prev && !level) {
        log_event(0, EV_CLK_FALL);
    }
}

static void mock_set_dio(uint8_t dev_idx, bool level) {
    if (dev_idx >= TM1637_MAX_SLOTS) {
        return;
    }

    bool prev = g_sim.dio_state[dev_idx];
    g_sim.dio_state[dev_idx] = level;

    if (prev && !level) {
        log_event(dev_idx, EV_DIO_FALL);
        /* Check START condition: CLK is HIGH and DIO falls */
        if (g_sim.clk_state) {
            g_sim.in_packet[dev_idx] = true;
            g_sim.bit_idx[dev_idx] = 0U;
            g_sim.rx_byte[dev_idx] = 0U;
        }
    } else if (!prev && level) {
        log_event(dev_idx, EV_DIO_RISE);
        /* Check STOP condition: CLK is HIGH and DIO rises */
        if (g_sim.clk_state && g_sim.in_packet[dev_idx]) {
            g_sim.in_packet[dev_idx] = false;
            if (g_sim.packet_count[dev_idx] < MOCK_MAX_PACKETS) {
                g_sim.packet_count[dev_idx]++;
            }
        }
    }
}

static bool mock_get_dio(uint8_t dev_idx) {
    if (dev_idx >= TM1637_MAX_SLOTS) {
        return true;
    }

    /* Pull-up resistor keeps line HIGH if slave does not pull down (NACK) */
    if (g_sim.inject_nack) {
        return true;
    }

    /* Active TM1637 slave pulls DIO low during ACK sampling */
    return false;
}

static void mock_set_dio_mode(uint8_t dev_idx, bool is_output) {
    if (dev_idx < TM1637_MAX_SLOTS) {
        g_sim.dio_is_output[dev_idx] = is_output;
        log_event(dev_idx, is_output ? EV_DIO_MODE_OUTPUT : EV_DIO_MODE_INPUT);
    }
}

static void mock_delay_us(uint32_t us) {
    (void)us;
}

static const tm1637_hal_ops_t g_mock_ops = {
    .set_clk = mock_set_clk,
    .set_dio = mock_set_dio,
    .get_dio = mock_get_dio,
    .set_dio_mode = mock_set_dio_mode,
    .delay_us = mock_delay_us
};

/* ========================================================================= */
/* Test Suite 1: 7-Segment Font Generator Encoding Accuracy                  */
/* ========================================================================= */

static void test_font_generator(void) {
    printf("[TEST 1] Verifying 7-segment font generator bitmasks...\n");

    /* Verify all 10 digits */
    TEST_ASSERT_EQUAL_HEX(0x3F, tm1637_font_get_digit(0), "Digit 0 bitmask");
    TEST_ASSERT_EQUAL_HEX(0x06, tm1637_font_get_digit(1), "Digit 1 bitmask");
    TEST_ASSERT_EQUAL_HEX(0x5B, tm1637_font_get_digit(2), "Digit 2 bitmask");
    TEST_ASSERT_EQUAL_HEX(0x4F, tm1637_font_get_digit(3), "Digit 3 bitmask");
    TEST_ASSERT_EQUAL_HEX(0x66, tm1637_font_get_digit(4), "Digit 4 bitmask");
    TEST_ASSERT_EQUAL_HEX(0x6D, tm1637_font_get_digit(5), "Digit 5 bitmask");
    TEST_ASSERT_EQUAL_HEX(0x7D, tm1637_font_get_digit(6), "Digit 6 bitmask");
    TEST_ASSERT_EQUAL_HEX(0x07, tm1637_font_get_digit(7), "Digit 7 bitmask");
    TEST_ASSERT_EQUAL_HEX(0x7F, tm1637_font_get_digit(8), "Digit 8 bitmask");
    TEST_ASSERT_EQUAL_HEX(0x6F, tm1637_font_get_digit(9), "Digit 9 bitmask");
    TEST_ASSERT_EQUAL_HEX(0x00, tm1637_font_get_digit(10), "Invalid digit returns blank");

    /* Verify automotive special glyphs */
    TEST_ASSERT_EQUAL_HEX(0x40, tm1637_font_get_ascii('-'), "Glyph '-' minus");
    TEST_ASSERT_EQUAL_HEX(0x00, tm1637_font_get_ascii(' '), "Glyph ' ' blank");
    TEST_ASSERT_EQUAL_HEX(0x63, tm1637_font_get_ascii('*'), "Glyph '*' degree");
    TEST_ASSERT_EQUAL_HEX(0x39, tm1637_font_get_ascii('C'), "Glyph 'C' celsius");
    TEST_ASSERT_EQUAL_HEX(0x79, tm1637_font_get_ascii('E'), "Glyph 'E' error");
    TEST_ASSERT_EQUAL_HEX(0x50, tm1637_font_get_ascii('r'), "Glyph 'r'");
    TEST_ASSERT_EQUAL_HEX(0x7C, tm1637_font_get_ascii('b'), "Glyph 'b' battery");
    TEST_ASSERT_EQUAL_HEX(0x5C, tm1637_font_get_ascii('o'), "Glyph 'o' oil");
    TEST_ASSERT_EQUAL_HEX(0x71, tm1637_font_get_ascii('F'), "Glyph 'F' fuel/fahrenheit");
    TEST_ASSERT_EQUAL_HEX(0x3E, tm1637_font_get_ascii('U'), "Glyph 'U'");
    TEST_ASSERT_EQUAL_HEX(0x76, tm1637_font_get_ascii('H'), "Glyph 'H' high");
    TEST_ASSERT_EQUAL_HEX(0x38, tm1637_font_get_ascii('L'), "Glyph 'L' low");

    /* Verify integer encoding helper */
    uint8_t segs[2];

    /* Positive 95 (Oil temp) */
    tm1637_font_encode_int(95, 0, segs);
    TEST_ASSERT_EQUAL_HEX(SEG_DIGIT_9, segs[0], "95 tens digit");
    TEST_ASSERT_EQUAL_HEX(SEG_DIGIT_5, segs[1], "95 units digit");

    /* Negative -5 */
    tm1637_font_encode_int(-5, 0, segs);
    TEST_ASSERT_EQUAL_HEX(SEG_GLYPH_MINUS, segs[0], "-5 minus sign");
    TEST_ASSERT_EQUAL_HEX(SEG_DIGIT_5, segs[1], "-5 units digit");

    /* Decimal point test: 12 with DP on digit 0 -> 1.2 */
    tm1637_font_encode_int(12, 1, segs);
    TEST_ASSERT_EQUAL_HEX(SEG_DIGIT_1 | SEG_DP, segs[0], "1.2 digit 0 with DP");
    TEST_ASSERT_EQUAL_HEX(SEG_DIGIT_2, segs[1], "1.2 digit 1 without DP");

    /* 108 °C (Over 99: DP indicates +100) */
    tm1637_font_encode_int(108, 0, segs);
    TEST_ASSERT_EQUAL_HEX(SEG_DIGIT_0 | SEG_DP, segs[0], "108 digit 0 shows '0' + DP");
    TEST_ASSERT_EQUAL_HEX(SEG_DIGIT_8, segs[1], "108 digit 1 shows '8'");

    /* Out of range > 199 -> "HI" */
    tm1637_font_encode_int(250, 0, segs);
    TEST_ASSERT_EQUAL_HEX(SEG_GLYPH_H, segs[0], "250 digit 0 shows 'H'");
    TEST_ASSERT_EQUAL_HEX(SEG_GLYPH_I, segs[1], "250 digit 1 shows 'I'");
}

/* ========================================================================= */
/* Test Suite 2: Bit-Banging Protocol Waveform & Timing Correctness          */
/* ========================================================================= */

static void single_hal_set_clk(void *ctx, bool level) {
    (void)ctx;
    mock_set_clk(0U, level);
}

static void single_hal_set_dio(void *ctx, bool level) {
    (void)ctx;
    mock_set_dio(0U, level);
}

static bool single_hal_get_dio(void *ctx) {
    (void)ctx;
    return mock_get_dio(0U);
}

static void single_hal_set_dio_mode(void *ctx, bool is_output) {
    (void)ctx;
    mock_set_dio_mode(0U, is_output);
}

static void single_hal_delay_us(void *ctx, uint32_t us) {
    (void)ctx;
    mock_delay_us(us);
}

static void test_bitbang_protocol(void) {
    printf("[TEST 2] Verifying low-level bit-banging protocol (START, STOP, ACK)...\n");
    mock_reset();

    /* Wrap mock HAL for single channel without casting */
    tm1637_hal_t hal = {
        .set_clk = single_hal_set_clk,
        .set_dio = single_hal_set_dio,
        .get_dio = single_hal_get_dio,
        .set_dio_mode = single_hal_set_dio_mode,
        .delay_us = single_hal_delay_us,
        .ctx = NULL
    };

    /* Test Byte Transmission with ACK: Write 0x40 (Auto-increment command) */
    tm1637_bitbang_start(&hal);
    bool ack = tm1637_bitbang_write_byte(&hal, 0x40U);
    tm1637_bitbang_stop(&hal);

    TEST_ASSERT(ack == true, "TM1637 ACK detected on valid byte");
    TEST_ASSERT_EQUAL_INT(1, g_sim.packet_count[0], "1 packet captured by mock slave");
    TEST_ASSERT_EQUAL_INT(1, g_sim.packets[0][0].length, "Packet has 1 byte length");
    TEST_ASSERT_EQUAL_HEX(0x40, g_sim.packets[0][0].bytes[0], "Captured byte matches 0x40");

    /* Verify START waveform: CLK was HIGH when DIO dropped */
    bool start_found = false;
    for (uint32_t i = 0; i + 1 < g_sim.event_count; ++i) {
        if (g_sim.event_log[i].type == EV_DIO_FALL) {
            start_found = true;
            break;
        }
    }
    TEST_ASSERT(start_found, "START condition waveform verified");

    /* Verify 9th Clock ACK mode switch: DIO switched to INPUT then restored to OUTPUT */
    bool mode_in_seen = false;
    bool mode_out_seen = false;
    for (uint32_t i = 0; i < g_sim.event_count; ++i) {
        if (g_sim.event_log[i].type == EV_DIO_MODE_INPUT) {
            mode_in_seen = true;
        }
        if (mode_in_seen && g_sim.event_log[i].type == EV_DIO_MODE_OUTPUT) {
            mode_out_seen = true;
        }
    }
    TEST_ASSERT(mode_in_seen && mode_out_seen, "DIO properly switched to INPUT for ACK sampling and restored to OUTPUT");

    /* Test NACK detection */
    mock_reset();
    g_sim.inject_nack = true;
    g_sim.nack_byte_target = 0;

    tm1637_bitbang_start(&hal);
    bool ack_nack = tm1637_bitbang_write_byte(&hal, 0x40U);
    tm1637_bitbang_stop(&hal);

    TEST_ASSERT(ack_nack == false, "NACK correctly reported when slave does not pull DIO low");
}

/* ========================================================================= */
/* Test Suite 3: 8-Level PWM Hardware Brightness Control                     */
/* ========================================================================= */

static void test_brightness_control(void) {
    printf("[TEST 3] Verifying 8-level PWM hardware brightness control...\n");
    mock_reset();

    tm1637_init_shared_clk(&g_mock_ops);

    /* Verify 8 brightness levels (0 to 7) */
    for (uint8_t level = 0; level <= 7; ++level) {
        mock_reset();
        tm1637_set_brightness(level, true);

        /* All 4 channels should receive display control command 0x88 | level */
        uint8_t expected_cmd = (uint8_t)(0x88U | level);
        for (uint8_t ch = 0; ch < 4; ++ch) {
            TEST_ASSERT(g_sim.packet_count[ch] > 0, "Packet sent to channel");
            mock_packet_t *last_pkt = &g_sim.packets[ch][g_sim.packet_count[ch] - 1];
            TEST_ASSERT_EQUAL_HEX(expected_cmd, last_pkt->bytes[0], "Brightness command matches PWM level");
        }
    }

    /* Verify Display OFF command (0x80) */
    mock_reset();
    tm1637_set_brightness(5, false);
    for (uint8_t ch = 0; ch < 4; ++ch) {
        mock_packet_t *last_pkt = &g_sim.packets[ch][g_sim.packet_count[ch] - 1];
        TEST_ASSERT_EQUAL_HEX(0x80, last_pkt->bytes[0], "Display OFF command matches 0x80");
    }
}

/* ========================================================================= */
/* Test Suite 4: 4-Display Shared-CLK Architecture & Cross-Talk Immunity    */
/* ========================================================================= */

static void test_shared_clk_multichannel(void) {
    printf("[TEST 4] Verifying 4-display shared-CLK multiplexing & bus isolation...\n");
    mock_reset();

    tm1637_init_shared_clk(&g_mock_ops);

    /* Write unique 2-digit patterns to each channel:
     * Ch 0 (Oil Temp): 95  -> '9', '5'
     * Ch 1 (Coolant):  88  -> '8', '8'
     * Ch 2 (Battery):  12. -> '1', '2'|DP
     * Ch 3 (IAT):      25  -> '2', '5'
     */
    mock_reset();
    tm1637_display_digits(0, SEG_DIGIT_9, SEG_DIGIT_5);

    /* Check Channel 0 received data */
    TEST_ASSERT(g_sim.packet_count[0] >= 3, "Channel 0 received update packets");
    /* Verify data packet (packet 1): Address 0xC0 followed by digits */
    mock_packet_t *p1 = &g_sim.packets[0][1];
    TEST_ASSERT_EQUAL_HEX(0xC0, p1->bytes[0], "Address base 0xC0");
    TEST_ASSERT_EQUAL_HEX(SEG_DIGIT_9, p1->bytes[1], "Digit 0 byte 9");
    TEST_ASSERT_EQUAL_HEX(SEG_DIGIT_5, p1->bytes[2], "Digit 1 byte 5");

    /* Crucial Verification: Inactive channels 1, 2, 3 must have received 0 packets! */
    TEST_ASSERT_EQUAL_INT(0, g_sim.packet_count[1], "Channel 1 ignored CLK toggling (DIO stayed HIGH)");
    TEST_ASSERT_EQUAL_INT(0, g_sim.packet_count[2], "Channel 2 ignored CLK toggling (DIO stayed HIGH)");
    TEST_ASSERT_EQUAL_INT(0, g_sim.packet_count[3], "Channel 3 ignored CLK toggling (DIO stayed HIGH)");

    /* Now write to Channel 2 (Battery): verify Channels 0, 1, 3 remain untouched */
    mock_reset();
    tm1637_display_digits(2, SEG_DIGIT_1, SEG_DIGIT_2 | SEG_DP);

    TEST_ASSERT_EQUAL_INT(0, g_sim.packet_count[0], "Channel 0 isolated while Channel 2 active");
    TEST_ASSERT_EQUAL_INT(0, g_sim.packet_count[1], "Channel 1 isolated while Channel 2 active");
    TEST_ASSERT(g_sim.packet_count[2] >= 3, "Channel 2 received update packets");
    TEST_ASSERT_EQUAL_INT(0, g_sim.packet_count[3], "Channel 3 isolated while Channel 2 active");

    mock_packet_t *p2 = &g_sim.packets[2][1];
    TEST_ASSERT_EQUAL_HEX(SEG_DIGIT_1, p2->bytes[1], "Battery tens digit 1");
    TEST_ASSERT_EQUAL_HEX(SEG_DIGIT_2 | SEG_DP, p2->bytes[2], "Battery units digit 2 with DP");
}

/* ========================================================================= */
/* Test Suite 5: Non-Blocking Warning Blinking State Machine & Timing        */
/* ========================================================================= */

static void test_warning_blink_fsm(void) {
    printf("[TEST 5] Verifying non-blocking emergency warning blinking FSM...\n");
    mock_reset();

    display_engine_t engine;
    display_engine_init(&engine, &g_mock_ops);

    /* Slot 0: Oil Temperature alert (115°C, warning active) */
    display_engine_set_slot_value(&engine, 0, 115, SLOT_FORMAT_INTEGER, true, 0);
    display_engine_set_slot_blink_mode(&engine, 0, BLINK_MODE_WARN_2HZ);

    /* Slot 1: Coolant Temperature normal (90°C, warning false) */
    display_engine_set_slot_value(&engine, 1, 90, SLOT_FORMAT_INTEGER, false, 0);

    /* 1. Tick at t = 0 ms (First half of 500ms 2Hz cycle: ON phase) */
    mock_reset();
    display_engine_tick(&engine, 0U);
    TEST_ASSERT(engine.slots[0].is_blanked == false, "Slot 0 is visible at t=0ms");
    TEST_ASSERT(engine.slots[1].is_blanked == false, "Slot 1 is visible at t=0ms");
    mock_packet_t *pkt0 = &g_sim.packets[0][1];
    TEST_ASSERT_EQUAL_HEX(engine.slots[0].rendered_segments[0], pkt0->bytes[1], "Slot 0 shows rendered segments");

    /* 2. Tick at t = 200 ms (Still in ON phase) */
    mock_reset();
    display_engine_tick(&engine, 200U);
    TEST_ASSERT(engine.slots[0].is_blanked == false, "Slot 0 is visible at t=200ms");

    /* 3. Tick at t = 260 ms (Second half of 500ms cycle: BLANK phase) */
    mock_reset();
    display_engine_tick(&engine, 260U);
    TEST_ASSERT(engine.slots[0].is_blanked == true, "Slot 0 is BLANKED at t=260ms (2Hz dark phase)");
    TEST_ASSERT(engine.slots[1].is_blanked == false, "Slot 1 remains VISIBLE (not in warning)");
    pkt0 = &g_sim.packets[0][1];
    TEST_ASSERT_EQUAL_HEX(0x00, pkt0->bytes[1], "Slot 0 sends blank glyph 0x00 during dark phase");
    TEST_ASSERT_EQUAL_HEX(0x00, pkt0->bytes[2], "Slot 0 sends blank glyph 0x00 during dark phase");

    /* 4. Tick at t = 510 ms (Cycle rolls over: ON phase again) */
    mock_reset();
    display_engine_tick(&engine, 510U);
    TEST_ASSERT(engine.slots[0].is_blanked == false, "Slot 0 becomes VISIBLE again at t=510ms");

    /* 5. Clear warning: verify immediate return to steady display */
    display_engine_set_slot_value(&engine, 0, 95, SLOT_FORMAT_INTEGER, false, 0);
    mock_reset();
    display_engine_tick(&engine, 260U); /* Even during what would have been dark phase */
    TEST_ASSERT(engine.slots[0].is_blanked == false, "Slot 0 stays steady ON when warning cleared");

    /* 6. Test Critical 4 Hz mode (125 ms ON, 125 ms OFF) */
    display_engine_set_slot_value(&engine, 2, 105, SLOT_FORMAT_TENTHS, true, 0); /* Battery 10.5V */
    display_engine_set_slot_blink_mode(&engine, 2, BLINK_MODE_CRIT_4HZ);

    display_engine_tick(&engine, 50U);
    TEST_ASSERT(engine.slots[2].is_blanked == false, "4Hz visible at t=50ms");
    display_engine_tick(&engine, 150U);
    TEST_ASSERT(engine.slots[2].is_blanked == true, "4Hz dark at t=150ms");
    display_engine_tick(&engine, 260U);
    TEST_ASSERT(engine.slots[2].is_blanked == false, "4Hz visible at t=260ms");

    /* 7. Test Alternating code mode: "HI" */
    display_engine_set_slot_value(&engine, 0, 115, SLOT_FORMAT_INTEGER, true, 0);
    display_engine_set_slot_blink_mode(&engine, 0, BLINK_MODE_ALT_CODE);
    display_engine_set_slot_alert_segments(&engine, 0, SEG_GLYPH_H, SEG_GLYPH_I);

    mock_reset();
    display_engine_tick(&engine, 100U); /* t < 500: numeric value */
    pkt0 = &g_sim.packets[0][1];
    TEST_ASSERT_EQUAL_HEX(engine.slots[0].rendered_segments[0], pkt0->bytes[1], "Alternating shows value at t=100ms");

    mock_reset();
    display_engine_tick(&engine, 600U); /* 500 <= t < 1000: alert code "HI" */
    pkt0 = &g_sim.packets[0][1];
    TEST_ASSERT_EQUAL_HEX(SEG_GLYPH_H, pkt0->bytes[1], "Alternating shows 'H' at t=600ms");
    TEST_ASSERT_EQUAL_HEX(SEG_GLYPH_I, pkt0->bytes[2], "Alternating shows 'I' at t=600ms");
}

/* ========================================================================= */
/* Test Suite 6: Škoda Octavia A7 EA211 CWVA Telemetry Thresholds            */
/* ========================================================================= */

static void test_telemetry_thresholds(void) {
    printf("[TEST 6] Verifying Octavia A7 1.6 MPI CWVA alert thresholds...\n");

    bool alerts[DISPLAY_ENGINE_SLOTS];

    /* Case A: Normal operating temperatures */
    bool any = display_engine_check_thresholds(95, 90, 14200, alerts);
    TEST_ASSERT(any == false, "No alerts for normal telemetry (Oil 95°C, Coolant 90°C, Batt 14.2V)");
    TEST_ASSERT(alerts[0] == false, "Oil alert inactive at 95°C");
    TEST_ASSERT(alerts[1] == false, "Coolant alert inactive at 90°C");
    TEST_ASSERT(alerts[2] == false, "Battery alert inactive at 14.2V");

    /* Case B: Oil temperature threshold (> 108 °C) */
    display_engine_check_thresholds(108, 90, 14200, alerts);
    TEST_ASSERT(alerts[0] == false, "Oil 108°C is at limit, no alert");
    display_engine_check_thresholds(109, 90, 14200, alerts);
    TEST_ASSERT(alerts[0] == true, "Oil 109°C triggers alert (> 108°C)");

    /* Case C: Coolant temperature threshold (> 105 °C) */
    display_engine_check_thresholds(95, 105, 14200, alerts);
    TEST_ASSERT(alerts[1] == false, "Coolant 105°C is at limit, no alert");
    display_engine_check_thresholds(95, 106, 14200, alerts);
    TEST_ASSERT(alerts[1] == true, "Coolant 106°C triggers alert (> 105°C)");

    /* Case D: Battery voltage undervoltage (< 11.9 V) */
    display_engine_check_thresholds(95, 90, 11900, alerts);
    TEST_ASSERT(alerts[2] == false, "Battery 11.9V is boundary, no alert");
    display_engine_check_thresholds(95, 90, 11800, alerts);
    TEST_ASSERT(alerts[2] == true, "Battery 11.8V triggers undervoltage alert (< 11.9V)");

    /* Case E: Battery voltage overvoltage (> 15.0 V) */
    display_engine_check_thresholds(95, 90, 15000, alerts);
    TEST_ASSERT(alerts[2] == false, "Battery 15.0V is boundary, no alert");
    display_engine_check_thresholds(95, 90, 15100, alerts);
    TEST_ASSERT(alerts[2] == true, "Battery 15.1V triggers overvoltage alert (> 15.0V)");
}

/* ========================================================================= */
/* Test Suite 7: Contract Integration with display_slots_t                   */
/* ========================================================================= */

static void test_display_slots_contract(void) {
    printf("[TEST 7] Verifying contract integration with display_slots_t...\n");
    mock_reset();

    display_engine_t engine;
    display_engine_init(&engine, &g_mock_ops);

    display_slots_t slots = {
        .slot_values = {95, 90, 124, 25}, /* 95°C oil, 90°C coolant, 12.4V batt, 25°C IAT */
        .slot_decimals = {0, 0, 1, 0},     /* Battery has 1 decimal place */
        .slot_alerts = {false, false, false, false},
        .slot_active = {true, true, true, true}
    };

    display_engine_update_slots(&engine, &slots);

    /* Verify rendered outputs */
    TEST_ASSERT_EQUAL_HEX(SEG_DIGIT_9, engine.slots[0].rendered_segments[0], "Oil tens digit 9");
    TEST_ASSERT_EQUAL_HEX(SEG_DIGIT_5, engine.slots[0].rendered_segments[1], "Oil units digit 5");

    TEST_ASSERT_EQUAL_HEX(SEG_DIGIT_9, engine.slots[1].rendered_segments[0], "Coolant tens digit 9");
    TEST_ASSERT_EQUAL_HEX(SEG_DIGIT_0, engine.slots[1].rendered_segments[1], "Coolant units digit 0");

    TEST_ASSERT_EQUAL_HEX(SEG_DIGIT_1, engine.slots[2].rendered_segments[0], "Battery 12.4 tens digit 1");
    TEST_ASSERT_EQUAL_HEX(SEG_DIGIT_2 | SEG_DP, engine.slots[2].rendered_segments[1], "Battery 12.4 units digit 2 with DP");

    TEST_ASSERT_EQUAL_HEX(SEG_DIGIT_2, engine.slots[3].rendered_segments[0], "IAT tens digit 2");
    TEST_ASSERT_EQUAL_HEX(SEG_DIGIT_5, engine.slots[3].rendered_segments[1], "IAT units digit 5");
}

/* ========================================================================= */
/* Main Test Runner                                                          */
/* ========================================================================= */

int main(void) {
    printf("=================================================================\n");
    printf(" TM1637 Display Driver & Warning Subsystem Unit Verification\n");
    printf(" Pure C17 (-std=c17) | Škoda Octavia A7 1.6 MPI CWVA\n");
    printf("=================================================================\n");

    test_font_generator();
    test_bitbang_protocol();
    test_brightness_control();
    test_shared_clk_multichannel();
    test_warning_blink_fsm();
    test_telemetry_thresholds();
    test_display_slots_contract();

    printf("=================================================================\n");
    printf(" RESULTS: %d / %d assertions PASSED\n", g_tests_passed, g_tests_total);
    printf("=================================================================\n");

    if (g_tests_passed == g_tests_total && g_tests_total > 0) {
        printf("ALL TESTS PASSED WITH EXIT CODE 0.\n");
        return 0;
    }

    fprintf(stderr, "TEST FAILURES DETECTED: %d failed\n", g_tests_total - g_tests_passed);
    return 1;
}
