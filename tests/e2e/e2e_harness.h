/**
 * @file e2e_harness.h
 * @brief Opaque-box E2E Test Harness & Production Interface Contracts for Škoda Octavia A7 Telemetry Complex
 * Standard: C17 (-std=c17 -Wall -Wextra -Wpedantic -Werror -O2)
 */

#ifndef E2E_HARNESS_H
#define E2E_HARNESS_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bus/can_frame.h"
#include "sim/can_bus_sim.h"
#include "sim/can_dump_parser.h"
#include "isotp/isotp.h"
#include "isotp/isotp_fsm.h"
#include "uds/uds_client.h"
#include "uds/uds_dtc.h"
#include "uds/uds_dids.h"
#include "uds/uds_nrc.h"
#include "vm/vm.h"
#include "vm/vm_types.h"
#include "vm/vm_fixed.h"
#include "vm/vm_opcodes.h"
#include "display/tm1637.h"
#include "display/display_engine.h"
#include "display/tm1637_font.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================= */
/* 1. TEST HARNESS MACROS & CONTEXT                                          */
/* ========================================================================= */

typedef struct {
    uint32_t tests_run;
    uint32_t tests_passed;
    uint32_t tests_failed;
    const char *current_suite;
    const char *current_test;
} e2e_test_context_t;

extern e2e_test_context_t g_e2e_ctx;

#define E2E_ASSERT(cond, msg) do { \
    g_e2e_ctx.tests_run++; \
    if (!(cond)) { \
        g_e2e_ctx.tests_failed++; \
        printf("  [FAIL] %s:%d: %s (%s)\n", __FILE__, __LINE__, (msg), #cond); \
    } else { \
        g_e2e_ctx.tests_passed++; \
        printf("  [PASS] %s\n", (msg)); \
    } \
} while (0)

#define E2E_ASSERT_EQ(act, exp, fmt, msg) do { \
    g_e2e_ctx.tests_run++; \
    if ((act) != (exp)) { \
        g_e2e_ctx.tests_failed++; \
        printf("  [FAIL] %s:%d: %s (expected " fmt ", got " fmt ")\n", __FILE__, __LINE__, (msg), (exp), (act)); \
    } else { \
        g_e2e_ctx.tests_passed++; \
        printf("  [PASS] %s\n", (msg)); \
    } \
} while (0)

#define E2E_ASSERT_STR_EQ(act, exp, msg) do { \
    g_e2e_ctx.tests_run++; \
    if (strcmp((act), (exp)) != 0) { \
        g_e2e_ctx.tests_failed++; \
        printf("  [FAIL] %s:%d: %s (expected \"%s\", got \"%s\")\n", __FILE__, __LINE__, (msg), (exp), (act)); \
    } else { \
        g_e2e_ctx.tests_passed++; \
        printf("  [PASS] %s\n", (msg)); \
    } \
} while (0)

#define E2E_ASSERT_BUF_EQ(act, exp, len, msg) do { \
    g_e2e_ctx.tests_run++; \
    bool _match = (memcmp((act), (exp), (len)) == 0); \
    if (!_match) { \
        g_e2e_ctx.tests_failed++; \
        printf("  [FAIL] %s:%d: %s (buffer mismatch, len=%zu)\n", __FILE__, __LINE__, (msg), (size_t)(len)); \
    } else { \
        g_e2e_ctx.tests_passed++; \
        printf("  [PASS] %s\n", (msg)); \
    } \
} while (0)

/* Compatibility aliases for Flow Control status */
#define ISOTP_FC_CTS   ((uint8_t)ISOTP_FS_CTS)
#define ISOTP_FC_WAIT  ((uint8_t)ISOTP_FS_WAIT)
#define ISOTP_FC_OVFLW ((uint8_t)ISOTP_FS_OVFLW)

#define ISOTP_SF_MAX_LEN 7U

#define CAN_ID_FUNC_REQ CAN_ID_FUNCTIONAL_REQ

/* Q16 helper functions */
static inline q16_t q16_from_int(int32_t v) { return Q16_FROM_INT(v); }
static inline int32_t q16_to_int(q16_t v) { return Q16_TO_INT(v); }
static inline q16_t q16_from_float(double v) { return (q16_t)(v * (double)Q16_ONE + (v >= 0 ? 0.5 : -0.5)); }
static inline double q16_to_float(q16_t v) { return (double)v / (double)Q16_ONE; }



/* Compatibility aliases for VM */
#define VM_MAGIC_0 VM_BYTECODE_MAGIC_0
#define VM_MAGIC_1 VM_BYTECODE_MAGIC_1
typedef vm_bytecode_header_t vm_container_header_t;

static inline bool vm_validate_container(const uint8_t *container, uint16_t len) {
    if (!container || len < VM_BYTECODE_HEADER_SIZE) return false;
    return (container[0] == VM_BYTECODE_MAGIC_0 && container[1] == VM_BYTECODE_MAGIC_1);
}

/* Compatibility helpers for TM1637 font mapping */
static inline uint8_t tm1637_get_digit_segments(uint8_t digit, bool dot) {
    uint8_t seg = tm1637_font_get_digit(digit);
    if (dot) seg |= SEG_DP;
    return seg;
}

static inline uint8_t tm1637_get_char_segments(char c) {
    return tm1637_font_get_ascii(c);
}

/* ========================================================================= */
/* 2. TEST UTILITIES: IN-MEMORY TM1637 LOGIC ANALYZER                        */
/* ========================================================================= */

#define TM1637_MAX_EVENTS 2048

typedef enum {
    TM1637_EV_CLK_LOW,
    TM1637_EV_CLK_HIGH,
    TM1637_EV_DIO_LOW,
    TM1637_EV_DIO_HIGH,
    TM1637_EV_START,
    TM1637_EV_STOP,
    TM1637_EV_BYTE
} tm1637_event_type_t;

typedef struct {
    tm1637_event_type_t type;
    uint8_t byte_val;
    uint32_t timestamp_us;
} tm1637_event_t;

typedef struct {
    bool clk;
    bool dio;
    bool dio_output;
    uint32_t time_us;

    tm1637_event_t events[TM1637_MAX_EVENTS];
    size_t event_count;

    uint8_t display_ram[4][2];
    uint8_t brightness_level;
    bool display_on;
    uint8_t current_slot_target;
    uint8_t current_addr;
} tm1637_analyzer_t;

void tm1637_analyzer_init(tm1637_analyzer_t *an);
tm1637_hal_t tm1637_analyzer_get_hal(tm1637_analyzer_t *an);

/* ========================================================================= */
/* 3. IN-MEMORY CAN BUS & VIRTUAL ECU FOR E2E RUNNER                         */
/* ========================================================================= */

#define E2E_CAN_QUEUE_SIZE 128

typedef struct {
    can_frame_t queue[E2E_CAN_QUEUE_SIZE];
    size_t head;
    size_t tail;
    size_t count;
} e2e_can_bus_t;

void e2e_can_bus_init(e2e_can_bus_t *bus);
bool e2e_can_bus_push(e2e_can_bus_t *bus, const can_frame_t *frame);
bool e2e_can_bus_pop(e2e_can_bus_t *bus, can_frame_t *frame);

typedef struct {
    int16_t oil_temp_c;
    int16_t coolant_temp_c;
    uint16_t battery_mv;
    int16_t battery_current_01a;
    int16_t intake_temp_c;
    uint16_t fuel_liters_01l;
    uint16_t rpm;
    uint8_t speed_kmh;
    uint32_t active_dtcs[8];
    uint8_t dtc_statuses[8];
    uint8_t dtc_count;
} e2e_ecu_model_t;

void e2e_ecu_model_init_default(e2e_ecu_model_t *ecu);
void e2e_ecu_process_frame(e2e_ecu_model_t *ecu, const can_frame_t *rx, e2e_can_bus_t *tx_bus);

#ifdef __cplusplus
}
#endif

#endif /* E2E_HARNESS_H */
