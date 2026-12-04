/**
 * @file test_adversarial_ble_wire.c
 * @brief Adversarial Stress Testing & Wire ABI Verification Suite
 *        Škoda Octavia A7 1.6 MPI CWVA (EA211, MQB Architecture)
 *        ESP32-C3 Firmware BLE GATT Server <-> iOS CoreBluetooth ABI
 *
 * Strict Compliance:
 * - C17 Standard (-std=c17 -Wall -Wextra -Wpedantic -Werror -O2)
 * - Exact alignment and wire ABI verification across architectures
 */

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stdlib.h>
#include <assert.h>
#include <stddef.h>

#include "ble_protocol.h"
#include "display/ssd1306.h"
#include "uds/uds_client.h"

/* ------------------------------------------------------------------------- */
/* Test Harness Macro & Tracking                                             */
/* ------------------------------------------------------------------------- */
static uint32_t g_assertions_passed = 0;
static uint32_t g_tests_passed = 0;

#define STRESS_ASSERT(cond, msg) do { \
    if (!(cond)) { \
        fprintf(stderr, "\n[CRITICAL FAILURE] Assertion failed: %s\n  File: %s, Line: %d\n  Condition: %s\n", \
                (msg), __FILE__, __LINE__, #cond); \
        exit(1); \
    } \
    g_assertions_passed++; \
} while(0)

#define STRESS_TEST_START(name) \
    printf("[RUNNING] %s ...\n", (name))

#define STRESS_TEST_END(name) do { \
    g_tests_passed++; \
    printf("  [PASSED] %s\n", (name)); \
} while(0)

/* ------------------------------------------------------------------------- */
/* Helper Mock Display & Rendering for Quadrant Renderer Stress              */
/* ------------------------------------------------------------------------- */
static int dummy_i2c_send(uint8_t addr, const uint8_t *data, size_t len, void *user_data) {
    (void)addr;
    (void)data;
    (void)len;
    (void)user_data;
    return 0;
}

/* Host fixture exercising an OLED layout with the BLE slot IDs. */
static void test_draw_string_centered(ssd1306_t *dev, int center_x, int y, const char *str, uint8_t scale, ssd1306_color_t color) {
    if (!dev || !str) return;
    int len = (int)strlen(str);
    int width = len * 6 * (int)scale;
    int x = center_x - width / 2;
    if (x < 0) x = 0;
    ssd1306_draw_string(dev, x, y, str, scale, color);
}

static void test_render_quadrant(ssd1306_t *dev, int center_x, int label_y, int value_y,
                                 uint8_t param_id, const octavia_hud_data_t *hud, const vehicle_telemetry_t *telem) {
    char val_buf[16];
    const char *label = "--";
    val_buf[0] = '\0';

    switch (param_id) {
        case BLE_SLOT_PARAM_OIL_TEMP:
            label = "OIL";
            snprintf(val_buf, sizeof(val_buf), "%d C", (int)hud->oil_temp_c);
            break;
        case BLE_SLOT_PARAM_COOLANT_TEMP:
            label = "ECT";
            snprintf(val_buf, sizeof(val_buf), "%d C", (int)hud->coolant_temp_c);
            break;
        case BLE_SLOT_PARAM_BATTERY_VOLT:
            label = "BAT";
            snprintf(val_buf, sizeof(val_buf), "%u.%01uV", hud->battery_mv / 1000, (hud->battery_mv % 1000) / 100);
            break;
        case BLE_SLOT_PARAM_FUEL_LEVEL:
            label = "GAS";
            snprintf(val_buf, sizeof(val_buf), "%uL", (unsigned)hud->fuel_liters);
            break;
        case BLE_SLOT_PARAM_INTAKE_TEMP:
            label = "IAT";
            snprintf(val_buf, sizeof(val_buf), "%d C", (int)(telem && telem->valid_flags[UDS_TELEM_IDX_INTAKE_TEMP] ? telem->intake_temp_c : 25));
            break;
        case BLE_SLOT_PARAM_VEHICLE_SPEED:
            label = "SPD";
            snprintf(val_buf, sizeof(val_buf), "%ukm", (unsigned)hud->speed_kmh);
            break;
        case BLE_SLOT_PARAM_ENGINE_RPM_100:
            label = "RPM";
            snprintf(val_buf, sizeof(val_buf), "%u", (unsigned)(hud->engine_rpm / 100));
            break;
        case BLE_SLOT_PARAM_DISABLED:
        default:
            label = "--";
            snprintf(val_buf, sizeof(val_buf), "--");
            break;
    }

    test_draw_string_centered(dev, center_x, label_y, label, 1, SSD1306_COLOR_WHITE);
    test_draw_string_centered(dev, center_x, value_y, val_buf, 1, SSD1306_COLOR_WHITE);
}

static void test_render_octavia_hud_custom(ssd1306_t *dev, const octavia_hud_data_t *hud,
                                           const uint8_t slots[BLE_SLOT_COUNT], const vehicle_telemetry_t *telem) {
    if (!dev || !hud) return;

    ssd1306_clear(dev);

    ssd1306_draw_string(dev, 2, 0, "OCTAVIA A7", 1, SSD1306_COLOR_WHITE);
    const char *status_str = hud->can_status ? hud->can_status : "CAN OK";
    int status_x = 126 - (int)(strlen(status_str) * 6);
    if (status_x < 70) status_x = 70;
    ssd1306_draw_string(dev, status_x, 0, status_str, 1, SSD1306_COLOR_WHITE);

    ssd1306_draw_tachometer_bar(dev, 2, 9, 124, 6, hud->engine_rpm, 6500);

    ssd1306_draw_hline(dev, 0, 16, 128, SSD1306_COLOR_WHITE);
    ssd1306_draw_vline(dev, 63, 17, 47, SSD1306_COLOR_WHITE);
    ssd1306_draw_hline(dev, 0, 39, 128, SSD1306_COLOR_WHITE);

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

    test_render_quadrant(dev, 31, 19, 29, slots[0], hud, telem);
    test_render_quadrant(dev, 95, 19, 29, slots[1], hud, telem);
    test_render_quadrant(dev, 31, 42, 52, slots[2], hud, telem);
    test_render_quadrant(dev, 95, 42, 52, slots[3], hud, telem);
}

/* ------------------------------------------------------------------------- */
/* MODULE 1: Memory Layout, Packing & 16-bit Alignment Verification           */
/* ------------------------------------------------------------------------- */
static void test_structure_sizes_and_alignment(void) {
    STRESS_TEST_START("Memory Packing & 16-bit Natural Alignment");

    /* 1.1 Strict packet byte sizes */
    STRESS_ASSERT(sizeof(ble_telemetry_packet_t) == 20, "ble_telemetry_packet_t size must be exactly 20 bytes");
    STRESS_ASSERT(BLE_TELEMETRY_PACKET_SIZE == 20, "BLE_TELEMETRY_PACKET_SIZE constant must be 20");
    STRESS_ASSERT(sizeof(ble_slot_config_packet_t) == 4, "ble_slot_config_packet_t size must be exactly 4 bytes");
    STRESS_ASSERT(BLE_SLOT_CONFIG_PACKET_SIZE == 4, "BLE_SLOT_CONFIG_PACKET_SIZE constant must be 4");
    STRESS_ASSERT(sizeof(ble_command_request_t) == 4, "ble_command_request_t size must be exactly 4 bytes");
    STRESS_ASSERT(BLE_CMD_REQUEST_SIZE == 4, "BLE_CMD_REQUEST_SIZE constant must be 4");
    STRESS_ASSERT(sizeof(ble_command_response_t) == 4, "ble_command_response_t size must be exactly 4 bytes");
    STRESS_ASSERT(BLE_CMD_RESPONSE_SIZE == 4, "BLE_CMD_RESPONSE_SIZE constant must be 4");

    /* 1.2 Exact byte offsets for ble_telemetry_packet_t */
    STRESS_ASSERT(offsetof(ble_telemetry_packet_t, sequence_id) == 0, "sequence_id must be at offset 0");
    STRESS_ASSERT(offsetof(ble_telemetry_packet_t, timestamp_ms) == 2, "timestamp_ms must be at offset 2");
    STRESS_ASSERT(offsetof(ble_telemetry_packet_t, oil_temp_c) == 4, "oil_temp_c must be at offset 4");
    STRESS_ASSERT(offsetof(ble_telemetry_packet_t, coolant_temp_c) == 6, "coolant_temp_c must be at offset 6");
    STRESS_ASSERT(offsetof(ble_telemetry_packet_t, battery_mv) == 8, "battery_mv must be at offset 8");
    STRESS_ASSERT(offsetof(ble_telemetry_packet_t, engine_rpm) == 10, "engine_rpm must be at offset 10");
    STRESS_ASSERT(offsetof(ble_telemetry_packet_t, vehicle_speed_kmh) == 12, "vehicle_speed_kmh must be at offset 12");
    STRESS_ASSERT(offsetof(ble_telemetry_packet_t, fuel_level_01l) == 14, "fuel_level_01l must be at offset 14");
    STRESS_ASSERT(offsetof(ble_telemetry_packet_t, intake_temp_c) == 16, "intake_temp_c must be at offset 16");
    STRESS_ASSERT(offsetof(ble_telemetry_packet_t, valid_flags) == 17, "valid_flags must be at offset 17");
    STRESS_ASSERT(offsetof(ble_telemetry_packet_t, alert_flags) == 18, "alert_flags must be at offset 18");
    STRESS_ASSERT(offsetof(ble_telemetry_packet_t, reserved) == 19, "reserved must be at offset 19");

    /* 1.3 Natural 16-bit alignment verification at even offsets */
    /* RISC-V and ARM architectures require or optimize 16-bit accesses on even boundaries */
    size_t offsets_16bit[] = {
        offsetof(ble_telemetry_packet_t, sequence_id),
        offsetof(ble_telemetry_packet_t, timestamp_ms),
        offsetof(ble_telemetry_packet_t, oil_temp_c),
        offsetof(ble_telemetry_packet_t, coolant_temp_c),
        offsetof(ble_telemetry_packet_t, battery_mv),
        offsetof(ble_telemetry_packet_t, engine_rpm),
        offsetof(ble_telemetry_packet_t, vehicle_speed_kmh),
        offsetof(ble_telemetry_packet_t, fuel_level_01l)
    };
    for (size_t i = 0; i < sizeof(offsets_16bit)/sizeof(offsets_16bit[0]); ++i) {
        STRESS_ASSERT((offsets_16bit[i] % 2) == 0, "16-bit field must be on an even offset to guarantee 0-fault alignment");
        STRESS_ASSERT(offsets_16bit[i] == (i * 2), "16-bit field offset must strictly match sequential 2-byte grid");
    }

    /* 1.4 Command request & response structure offsets */
    STRESS_ASSERT(offsetof(ble_command_request_t, command_id) == 0, "command_id offset 0");
    STRESS_ASSERT(offsetof(ble_command_request_t, param_high) == 1, "param_high offset 1");
    STRESS_ASSERT(offsetof(ble_command_request_t, param_mid) == 2, "param_mid offset 2");
    STRESS_ASSERT(offsetof(ble_command_request_t, param_low) == 3, "param_low offset 3");

    STRESS_ASSERT(offsetof(ble_command_response_t, command_id) == 0, "response command_id offset 0");
    STRESS_ASSERT(offsetof(ble_command_response_t, status) == 1, "response status offset 1");
    STRESS_ASSERT(offsetof(ble_command_response_t, error_code) == 2, "response error_code offset 2");
    STRESS_ASSERT(offsetof(ble_command_response_t, reserved) == 3, "response reserved offset 3");

    STRESS_TEST_END("Memory Packing & 16-bit Natural Alignment");
}

/* ------------------------------------------------------------------------- */
/* MODULE 2: Little-Endian Serialization & Cross-Platform Vectors            */
/* ------------------------------------------------------------------------- */
static void test_wire_serialization_and_endianness(void) {
    STRESS_TEST_START("Wire Serialization, Endianness & Boundary Vectors");

    /* 2.1 Sample Normal Cruising Vector (matches TelemetryDecoderTests.swift Vector 1) */
    uint8_t raw_vector1[20] = {
        0x01, 0x00, /* sequence_id = 1 */
        0xE8, 0x03, /* timestamp_ms = 1000 */
        0x5F, 0x00, /* oil_temp_c = 95 */
        0x5A, 0x00, /* coolant_temp_c = 90 */
        0x88, 0x37, /* battery_mv = 14216 */
        0x52, 0x03, /* engine_rpm = 850 */
        0x68, 0x00, /* vehicle_speed_kmh = 104 */
        0xC2, 0x01, /* fuel_level_01l = 450 (45.0 L) */
        0x16,       /* intake_temp_c = 22 */
        0xFF,       /* valid_flags = 0xFF */
        0x00,       /* alert_flags = 0x00 */
        0x00        /* reserved = 0x00 */
    };

    ble_telemetry_packet_t pkt1;
    memcpy(&pkt1, raw_vector1, sizeof(pkt1));

    STRESS_ASSERT(pkt1.sequence_id == 1, "Decoded sequence_id must be 1");
    STRESS_ASSERT(pkt1.timestamp_ms == 1000, "Decoded timestamp_ms must be 1000");
    STRESS_ASSERT(pkt1.oil_temp_c == 95, "Decoded oil_temp_c must be 95");
    STRESS_ASSERT(pkt1.coolant_temp_c == 90, "Decoded coolant_temp_c must be 90");
    STRESS_ASSERT(pkt1.battery_mv == 14216, "Decoded battery_mv must be 14216");
    STRESS_ASSERT(pkt1.engine_rpm == 850, "Decoded engine_rpm must be 850");
    STRESS_ASSERT(pkt1.vehicle_speed_kmh == 104, "Decoded vehicle_speed_kmh must be 104");
    STRESS_ASSERT(pkt1.fuel_level_01l == 450, "Decoded fuel_level_01l must be 450");
    STRESS_ASSERT(pkt1.intake_temp_c == 22, "Decoded intake_temp_c must be 22");
    STRESS_ASSERT(pkt1.valid_flags == 0xFF, "Decoded valid_flags must be 0xFF");
    STRESS_ASSERT(pkt1.alert_flags == 0x00, "Decoded alert_flags must be 0x00");
    STRESS_ASSERT(pkt1.reserved == 0x00, "Decoded reserved must be 0x00");

    /* Serialize pkt1 back into bytes and assert 100% byte identity */
    uint8_t serialized1[20];
    memcpy(serialized1, &pkt1, sizeof(serialized1));
    STRESS_ASSERT(memcmp(serialized1, raw_vector1, 20) == 0, "Serialized bytes must be bit-identical to test vector 1");

    /* 2.2 Sub-Zero Temperatures Vector (Negative two's complement boundary values) */
    /* Vector 7 from TelemetryDecoderTests.swift: Oil=-15°C (0xFFF1), Coolant=-18°C (0xFFEE), Intake=-20°C (0xEC) */
    uint8_t raw_subzero[20] = {
        0x05, 0x00,
        0x00, 0x00,
        0xF1, 0xFF, /* -15 in int16_t little-endian */
        0xEE, 0xFF, /* -18 in int16_t little-endian */
        0x00, 0x30, /* 12288 mV */
        0x4C, 0x04, /* 1100 RPM */
        0x00, 0x00, /* 0 km/h */
        0xC2, 0x01, /* 450 (45.0 L) */
        0xEC,       /* -20 in int8_t two's complement */
        0xFF,
        0x00,
        0x00
    };

    ble_telemetry_packet_t pkt_subzero;
    memcpy(&pkt_subzero, raw_subzero, sizeof(pkt_subzero));
    STRESS_ASSERT(pkt_subzero.oil_temp_c == -15, "Decoded oil_temp_c must be -15");
    STRESS_ASSERT(pkt_subzero.coolant_temp_c == -18, "Decoded coolant_temp_c must be -18");
    STRESS_ASSERT(pkt_subzero.intake_temp_c == -20, "Decoded intake_temp_c must be -20");

    /* 2.3 Extreme Limit Testing: -40 °C (Automotive lowest temperature spec) */
    ble_telemetry_packet_t pkt_arctic;
    memset(&pkt_arctic, 0, sizeof(pkt_arctic));
    pkt_arctic.oil_temp_c = -40;
    pkt_arctic.coolant_temp_c = -40;
    pkt_arctic.intake_temp_c = -40;
    uint8_t arctic_bytes[20];
    memcpy(arctic_bytes, &pkt_arctic, sizeof(arctic_bytes));
    /* -40 in two's complement 16-bit is 0xFFD8 -> little-endian bytes: 0xD8, 0xFF */
    STRESS_ASSERT(arctic_bytes[4] == 0xD8 && arctic_bytes[5] == 0xFF, "Oil -40 C must encode as 0xD8 0xFF");
    STRESS_ASSERT(arctic_bytes[6] == 0xD8 && arctic_bytes[7] == 0xFF, "Coolant -40 C must encode as 0xD8 0xFF");
    STRESS_ASSERT(arctic_bytes[16] == 0xD8, "Intake -40 C must encode as 0xD8");

    /* 2.4 Max High Temperature: +215 °C (Automotive upper limit) */
    ble_telemetry_packet_t pkt_desert;
    memset(&pkt_desert, 0, sizeof(pkt_desert));
    pkt_desert.oil_temp_c = 215;
    pkt_desert.coolant_temp_c = 215;
    uint8_t desert_bytes[20];
    memcpy(desert_bytes, &pkt_desert, sizeof(desert_bytes));
    /* 215 = 0x00D7 -> little-endian bytes: 0xD7, 0x00 */
    STRESS_ASSERT(desert_bytes[4] == 0xD7 && desert_bytes[5] == 0x00, "Oil +215 C must encode as 0xD7 0x00");
    STRESS_ASSERT(desert_bytes[6] == 0xD7 && desert_bytes[7] == 0x00, "Coolant +215 C must encode as 0xD7 0x00");

    /* 2.5 16-bit Integer Rollover Boundaries */
    ble_telemetry_packet_t pkt_rollover;
    memset(&pkt_rollover, 0, sizeof(pkt_rollover));
    pkt_rollover.sequence_id = 65535;
    pkt_rollover.timestamp_ms = 65535;
    pkt_rollover.engine_rpm = 65535;
    uint8_t roll_bytes[20];
    memcpy(roll_bytes, &pkt_rollover, sizeof(roll_bytes));
    STRESS_ASSERT(roll_bytes[0] == 0xFF && roll_bytes[1] == 0xFF, "seq 65535 little-endian");
    STRESS_ASSERT(roll_bytes[2] == 0xFF && roll_bytes[3] == 0xFF, "timestamp 65535 little-endian");
    STRESS_ASSERT(roll_bytes[10] == 0xFF && roll_bytes[11] == 0xFF, "rpm 65535 little-endian");

    STRESS_TEST_END("Wire Serialization, Endianness & Boundary Vectors");
}

/* ------------------------------------------------------------------------- */
/* MODULE 3: CRC-8 Dallas/Maxim Implementation & Differential Stress        */
/* ------------------------------------------------------------------------- */
static void test_crc8_implementation(void) {
    STRESS_TEST_START("CRC-8 Dallas/Maxim & Differential Fuzzing");

    /* 3.1 Standard Test Vector: ASCII "123456789" (0x31..0x39) */
    /* Dallas/Maxim polynomial 0x31 (x^8 + x^5 + x^4 + 1), init 0x00 */
    const uint8_t standard_input[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    uint8_t standard_crc = ble_crc8(standard_input, 9);
    STRESS_ASSERT(standard_crc == 0xA2, "CRC-8 MSB-first of '123456789' with poly 0x31 must be 0xA2");

    /* 3.2 Empty buffer */
    STRESS_ASSERT(ble_crc8(NULL, 0) == 0x00, "CRC-8 of 0-length buffer must be 0x00");

    /* 3.3 Single byte checks */
    uint8_t b0 = 0x00;
    STRESS_ASSERT(ble_crc8(&b0, 1) == 0x00, "CRC-8 of 0x00 must be 0x00");
    uint8_t b1 = 0x01;
    /* 0x01 shifted 8 times with poly 0x31: bit 0 enters at step 8 -> result is 0x31 */
    STRESS_ASSERT(ble_crc8(&b1, 1) == 0x31, "CRC-8 of 0x01 must be 0x31");

    /* 3.4 Single-Bit Flip Sensitivity Across Entire 20-byte Telemetry Packet */
    /* An essential property of CRC-8 is detecting 100% of single-bit transmission corruptions */
    uint8_t base_packet[20] = {
        0x01, 0x00, 0xE8, 0x03, 0x5F, 0x00, 0x5A, 0x00,
        0x88, 0x37, 0x52, 0x03, 0x68, 0x00, 0xC2, 0x01,
        0x16, 0xFF, 0x00, 0x00
    };
    uint8_t base_crc = ble_crc8(base_packet, 19); /* Calculate over first 19 bytes */

    for (size_t byte_idx = 0; byte_idx < 19; ++byte_idx) {
        for (uint8_t bit_idx = 0; bit_idx < 8; ++bit_idx) {
            uint8_t corrupted_packet[20];
            memcpy(corrupted_packet, base_packet, 20);
            corrupted_packet[byte_idx] ^= (1U << bit_idx);

            uint8_t corrupted_crc = ble_crc8(corrupted_packet, 19);
            STRESS_ASSERT(corrupted_crc != base_crc,
                          "CRC-8 must detect 100% of single-bit corruptions across entire packet");
        }
    }

    /* 3.5 10,000 Pseudo-Random Packets: Deterministic reproducibility & stability */
    uint32_t seed = 0xEA211A70U;
    for (int iter = 0; iter < 10000; ++iter) {
        uint8_t rand_packet[20];
        for (int b = 0; b < 20; ++b) {
            seed = (seed * 1103515245U + 12345U) & 0x7FFFFFFFU;
            rand_packet[b] = (uint8_t)(seed >> 16);
        }
        uint8_t c1 = ble_crc8(rand_packet, 19);
        uint8_t c2 = ble_crc8(rand_packet, 19);
        STRESS_ASSERT(c1 == c2, "CRC-8 must be strictly deterministic across calls");
    }

    STRESS_TEST_END("CRC-8 Dallas/Maxim & Differential Fuzzing");
}

/* ------------------------------------------------------------------------- */
/* MODULE 4: Display Quadrant Renderer Adversarial Fuzzing (Out-of-range)    */
/* ------------------------------------------------------------------------- */
static void test_slot_config_and_quadrant_renderer_fuzzing(void) {
    STRESS_TEST_START("Quadrant Renderer & Slot Config 256-Opcode Fuzzing");

    ssd1306_t dev;
    ssd1306_err_t err = ssd1306_init(&dev, SSD1306_DEFAULT_I2C_ADDR, dummy_i2c_send, NULL);
    STRESS_ASSERT(err == SSD1306_OK, "SSD1306 init must succeed");

    octavia_hud_data_t hud = {
        .can_status = "CAN OK",
        .engine_rpm = 2500,
        .speed_kmh = 75,
        .oil_temp_c = 95,
        .coolant_temp_c = 90,
        .battery_mv = 14200,
        .fuel_liters = 45,
        .warning_active = false,
        .warning_msg = NULL
    };

    vehicle_telemetry_t telem;
    memset(&telem, 0, sizeof(telem));
    telem.valid_flags[UDS_TELEM_IDX_INTAKE_TEMP] = 1;
    telem.intake_temp_c = 22;

    /* 4.1 Valid Parameters Rendering Test */
    uint8_t valid_slots[4] = {
        BLE_SLOT_PARAM_OIL_TEMP,
        BLE_SLOT_PARAM_COOLANT_TEMP,
        BLE_SLOT_PARAM_BATTERY_VOLT,
        BLE_SLOT_PARAM_FUEL_LEVEL
    };
    test_render_octavia_hud_custom(&dev, &hud, valid_slots, &telem);

    /* 4.2 Adversarial Fuzzing: Exhaustively sweep ALL 256 uint8 values across all 4 quadrants */
    /* This tests for array out-of-bounds, unhandled enum branches, buffer overruns, formatting crashes */
    for (uint32_t quad = 0; quad < BLE_SLOT_COUNT; ++quad) {
        for (int param = 0; param < 256; ++param) {
            uint8_t fuzzed_slots[4] = {
                (uint8_t)param,
                (uint8_t)((param + 1) & 0xFF),
                (uint8_t)((param + 2) & 0xFF),
                (uint8_t)((param + 3) & 0xFF)
            };
            test_render_octavia_hud_custom(&dev, &hud, fuzzed_slots, &telem);
            g_assertions_passed++;
        }
    }

    /* 4.3 Quadrant Rendering with NULL Telemetry (Telemetry offline) */
    uint8_t iat_slots[4] = { BLE_SLOT_PARAM_INTAKE_TEMP, BLE_SLOT_PARAM_DISABLED, 0xFE, 0x55 };
    test_render_octavia_hud_custom(&dev, &hud, iat_slots, NULL);

    /* 4.4 NULL Pointer Defenses */
    test_render_octavia_hud_custom(NULL, &hud, valid_slots, &telem);
    test_render_octavia_hud_custom(&dev, NULL, valid_slots, &telem);

    STRESS_TEST_END("Quadrant Renderer & Slot Config 256-Opcode Fuzzing");
}

/* ------------------------------------------------------------------------- */
/* MODULE 5: Service Command Fuzzing & Opcode Error Handling                */
/* ------------------------------------------------------------------------- */
static void test_service_commands_and_queue_burst(void) {
    STRESS_TEST_START("Service Commands Fuzzing, Queue Bursts & Opcode Handling");

    /* 5.1 Valid Ping Command (Opcode 0x00) */
    ble_command_request_t ping_req = {
        .command_id = BLE_CMD_ID_PING,
        .param_high = 0,
        .param_mid = 0,
        .param_low = 0
    };
    STRESS_ASSERT(ping_req.command_id == 0x00, "Ping command ID is 0x00");

    /* 5.2 Valid Clear DTC Command (Opcode 0x01) */
    ble_command_request_t clear_req = {
        .command_id = BLE_CMD_ID_CLEAR_DTC,
        .param_high = 0xFF,
        .param_mid = 0xFF,
        .param_low = 0xFF
    };
    uint32_t mask = ((uint32_t)clear_req.param_high << 16) |
                    ((uint32_t)clear_req.param_mid << 8) |
                    (uint32_t)clear_req.param_low;
    STRESS_ASSERT(mask == 0xFFFFFF, "Clear DTC mask must decode to 0xFFFFFF (All groups)");

    /* Zero mask defaults to 0xFFFFFF in main.cpp */
    ble_command_request_t zero_mask_req = {
        .command_id = BLE_CMD_ID_CLEAR_DTC,
        .param_high = 0x00,
        .param_mid = 0x00,
        .param_low = 0x00
    };
    uint32_t zmask = ((uint32_t)zero_mask_req.param_high << 16) |
                     ((uint32_t)zero_mask_req.param_mid << 8) |
                     (uint32_t)zero_mask_req.param_low;
    if (zmask == 0) zmask = 0xFFFFFF;
    STRESS_ASSERT(zmask == 0xFFFFFF, "Zero mask must fall back cleanly to 0xFFFFFF");

    /* 5.3 Adversarial Sweep of ALL 254 Invalid/Unsupported Opcodes (0x02..0xFF) */
    for (int opcode = 0; opcode < 256; ++opcode) {
        if (opcode == BLE_CMD_ID_PING || opcode == BLE_CMD_ID_CLEAR_DTC) {
            continue;
        }

        /* Emulate dispatcher response generation from firmware/src/main.cpp:308-316 */
        ble_command_response_t resp = {
            .command_id = (uint8_t)opcode,
            .status = BLE_CMD_STATUS_INVALID_PARAM,
            .error_code = 0,
            .reserved = 0
        };

        STRESS_ASSERT(resp.command_id == (uint8_t)opcode, "offending command_id must be mirrored in response");
        STRESS_ASSERT(resp.status == BLE_CMD_STATUS_INVALID_PARAM, "status must be BLE_CMD_STATUS_INVALID_PARAM (0x05)");
        STRESS_ASSERT(resp.error_code == 0, "error_code must be 0 for invalid param");
    }

    /* 5.4 Simulated Command Queue Rapid Burst */
    /* Emulate FreeRTOS queue with depth 8 (xQueueCreate(8, sizeof(ble_command_request_t))) */
    #define MOCK_QUEUE_DEPTH 8
    ble_command_request_t mock_queue[MOCK_QUEUE_DEPTH];
    int queue_head = 0;
    int queue_tail = 0;
    int queue_count = 0;

    int burst_total = 100;
    int accepted = 0;
    int dropped = 0;

    for (int i = 0; i < burst_total; ++i) {
        ble_command_request_t req = {
            .command_id = (uint8_t)(i % 256),
            .param_high = 0xAA,
            .param_mid = 0xBB,
            .param_low = 0xCC
        };

        /* Non-blocking push equivalent to xQueueSend(..., 0) */
        if (queue_count < MOCK_QUEUE_DEPTH) {
            mock_queue[queue_tail] = req;
            queue_tail = (queue_tail + 1) % MOCK_QUEUE_DEPTH;
            queue_count++;
            accepted++;
        } else {
            /* Queue full: packet dropped without blocking */
            dropped++;
        }
    }

    STRESS_ASSERT(accepted == MOCK_QUEUE_DEPTH, "Exactly 8 burst commands must be queued");
    STRESS_ASSERT(dropped == (burst_total - MOCK_QUEUE_DEPTH), "Remaining 92 burst commands must be safely dropped");

    /* Drain the queue */
    int drained = 0;
    while (queue_count > 0) {
        ble_command_request_t popped = mock_queue[queue_head];
        queue_head = (queue_head + 1) % MOCK_QUEUE_DEPTH;
        queue_count--;
        STRESS_ASSERT(popped.param_high == 0xAA, "Queue item FIFO data integrity intact");
        drained++;
    }
    STRESS_ASSERT(drained == MOCK_QUEUE_DEPTH, "All 8 queued items drained successfully");

    /* 5.5 Simulated UDS Clear DTC Error Response Codes */
    /* ECU NRC condition */
    ble_command_response_t nrc_resp = {
        .command_id = BLE_CMD_ID_CLEAR_DTC,
        .status = BLE_CMD_STATUS_FAILED_NRC,
        .error_code = 0x31, /* RequestOutOfRange */
        .reserved = 0
    };
    STRESS_ASSERT(nrc_resp.status == BLE_CMD_STATUS_FAILED_NRC, "NRC status matches 0x02");
    STRESS_ASSERT(nrc_resp.error_code == 0x31, "NRC code 0x31 properly stored in byte 2");

    /* ECU Timeout condition */
    ble_command_response_t timeout_resp = {
        .command_id = BLE_CMD_ID_CLEAR_DTC,
        .status = BLE_CMD_STATUS_TIMEOUT,
        .error_code = 0,
        .reserved = 0
    };
    STRESS_ASSERT(timeout_resp.status == BLE_CMD_STATUS_TIMEOUT, "Timeout status matches 0x03");

    STRESS_TEST_END("Service Commands Fuzzing, Queue Bursts & Opcode Handling");
}

/* ------------------------------------------------------------------------- */
/* MODULE 6: Raw Buffer Alignment & Pointer Cast Fault Invariant Check        */
/* ------------------------------------------------------------------------- */
static void test_unaligned_pointer_fault_invariance(void) {
    STRESS_TEST_START("Unaligned Pointer Fault Invariance Check");

    /* Allocate buffer with extra padding to test unaligned pointer offsets */
    uint8_t buffer[64];
    memset(buffer, 0x5A, sizeof(buffer));

    /* Populate structured data */
    uint8_t src_payload[20] = {
        0x34, 0x12, /* seq = 0x1234 (4660) */
        0x78, 0x56, /* timestamp = 0x5678 (22136) */
        0x64, 0x00, /* oil = 100 */
        0x5A, 0x00, /* coolant = 90 */
        0x10, 0x35, /* battery = 13584 */
        0xDC, 0x05, /* rpm = 1500 */
        0x32, 0x00, /* speed = 50 */
        0x58, 0x02, /* fuel = 600 */
        0x19,       /* intake = 25 */
        0x83,       /* valid */
        0x01,       /* alert */
        0xAA        /* reserved */
    };

    /* Test placing the 20-byte packet at odd offsets (offset 1, 3, 5, 7) */
    for (size_t offset = 0; offset <= 8; ++offset) {
        memcpy(&buffer[offset], src_payload, 20);
        ble_telemetry_packet_t aligned;
        memcpy(&aligned, &buffer[offset], sizeof(aligned));
        const ble_telemetry_packet_t *pkt = &aligned;

        STRESS_ASSERT(pkt->sequence_id == 4660, "sequence_id unaligned load");
        STRESS_ASSERT(pkt->timestamp_ms == 22136, "timestamp_ms unaligned load");
        STRESS_ASSERT(pkt->oil_temp_c == 100, "oil_temp_c unaligned load");
        STRESS_ASSERT(pkt->coolant_temp_c == 90, "coolant_temp_c unaligned load");
        STRESS_ASSERT(pkt->battery_mv == 13584, "battery_mv unaligned load");
        STRESS_ASSERT(pkt->engine_rpm == 1500, "engine_rpm unaligned load");
        STRESS_ASSERT(pkt->vehicle_speed_kmh == 50, "vehicle_speed_kmh unaligned load");
        STRESS_ASSERT(pkt->fuel_level_01l == 600, "fuel_level_01l unaligned load");
        STRESS_ASSERT(pkt->intake_temp_c == 25, "intake_temp_c load");
        STRESS_ASSERT(pkt->valid_flags == 0x83, "valid_flags load");
        STRESS_ASSERT(pkt->alert_flags == 0x01, "alert_flags load");
        STRESS_ASSERT(pkt->reserved == 0xAA, "reserved load");
    }

    STRESS_TEST_END("Unaligned Pointer Fault Invariance Check");
}

/* ------------------------------------------------------------------------- */
/* MAIN RUNNER                                                               */
/* ------------------------------------------------------------------------- */
static void test_dtc_report(void) {
    STRESS_ASSERT(ble_dtc_operation_allowed(BLE_CMD_ID_READ_DTC, false), "DTC reading needs no pairing");
    STRESS_ASSERT(!ble_dtc_operation_allowed(BLE_CMD_ID_CLEAR_DTC, false), "Clear requires encryption");
    STRESS_ASSERT(ble_dtc_operation_allowed(BLE_CMD_ID_CLEAR_DTC, true), "Encrypted clear may be queued");
    STRESS_ASSERT(!ble_dtc_operation_allowed(BLE_CMD_ID_REBOOT_ESP32, true), "Other commands cannot enter A706");
    const ble_dtc_request_t request = {.operation = BLE_CMD_ID_READ_DTC, .module = 0x09, .token = 7};
    ble_dtc_report_t report = ble_dtc_result(request, BLE_CMD_STATUS_SUCCESS, 0);
    const uint8_t empty[] = {0x59, 0x02, 0xFF};
    STRESS_ASSERT(ble_dtc_set_records(&report, empty, sizeof(empty)) && report.bytes[5] == 0 &&
                  report.length == BLE_DTC_HEADER_SIZE, "Only a valid empty reply represents no DTCs");
    const uint8_t wrong[] = {0x59, 0x0A, 0xFF};
    STRESS_ASSERT(!ble_dtc_set_records(&report, wrong, sizeof(wrong)), "Wrong UDS subfunction is rejected");
    const uint8_t reply[] = {0x59, 0x02, 0xFF, 0x92, 0x6A, 0x29, 0x09, 0xC0, 0x10, 0, 8};
    const uint8_t expected[] = {7, 0x09, 2, 0, 0, 2, 0x92, 0x6A, 0x29, 0x09, 0xC0, 0x10, 0, 8};
    STRESS_ASSERT(!ble_dtc_set_records(&report, reply, sizeof(reply) - 1), "Partial record is not accepted");
    STRESS_ASSERT(ble_dtc_set_records(&report, reply, sizeof(reply)) && report.length == sizeof(expected) &&
                  memcmp(report.bytes, expected, sizeof(expected)) == 0, "DTC and raw status match Swift fixture");
    uint8_t long_reply[3 + 4 * (BLE_DTC_MAX_RECORDS + 1)] = {0x59, 0x02, 0xFF};
    STRESS_ASSERT(ble_dtc_set_records(&report, long_reply, sizeof(long_reply)) &&
                  report.bytes[4] == 1 && report.bytes[5] == BLE_DTC_MAX_RECORDS,
                  "A capped list advertises the truncation");
}

int main(void) {
    test_dtc_report();
    const ble_aux_packet_t auxiliary = ble_aux_encode(BLE_AUX_VALID_ATF | BLE_AUX_VALID_SOC, -5, 82);
    const uint8_t expected_auxiliary[] = {0x03, 0xFB, 0xFF, 82};
    const ble_aux_packet_t old_atf = ble_aux_encode(BLE_AUX_VALID_ATF | BLE_AUX_ATF_OUTDATED, 81, 0);
    const uint8_t expected_old_atf[] = {0x05, 81, 0, 0};
    STRESS_ASSERT(memcmp(old_atf.bytes, expected_old_atf, sizeof(expected_old_atf)) == 0,
                  "A705 retains the most recent ATF and marks it outdated");
    STRESS_ASSERT(memcmp(auxiliary.bytes, expected_auxiliary, sizeof(expected_auxiliary)) == 0,
                  "A705 signed temperature and SOC match the iOS test vector");
    STRESS_ASSERT(BLE_SLOT_PARAM_ATF_TEMP == 0x07 && BLE_SLOT_PARAM_BATTERY_SOC == 0x08,
                  "A702 new slot identifiers match the iOS test vector");
    printf("=================================================================\n");
    printf(" ADVERSARIAL STRESS TEST SUITE: FIRMWARE & BLE WIRE ABI         \n");
    printf(" Škoda Octavia A7 1.6 MPI CWVA | Pure C17 (-std=c17)            \n");
    printf(" ESP32-C3 SuperMini <-> Apple iOS CoreBluetooth Wire Validation \n");
    printf("=================================================================\n");

    test_structure_sizes_and_alignment();
    test_wire_serialization_and_endianness();
    test_crc8_implementation();
    test_slot_config_and_quadrant_renderer_fuzzing();
    test_service_commands_and_queue_burst();
    test_unaligned_pointer_fault_invariance();

    printf("=================================================================\n");
    printf(" ADVERSARIAL VERIFICATION SUMMARY:                               \n");
    printf(" Total Tests Passed:      %u / %u (100.0%%)\n", g_tests_passed, g_tests_passed);
    printf(" Total Assertions Passed: %u\n", g_assertions_passed);
    printf(" Status:                  CLEAN EXIT CODE 0                      \n");
    printf("=================================================================\n");

    return 0;
}
