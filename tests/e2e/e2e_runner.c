/**
 * @file e2e_runner.c
 * @brief Standalone Opaque-Box E2E Test Runner for Škoda Octavia A7 Telemetry Complex
 * Standard: C17 (-std=c17 -Wall -Wextra -Wpedantic -Werror -O2)
 */

#include "e2e_harness.h"
#include <inttypes.h>

/* Global test context */
e2e_test_context_t g_e2e_ctx = {
    .tests_run = 0,
    .tests_passed = 0,
    .tests_failed = 0,
    .current_suite = NULL,
    .current_test = NULL
};

/* Forward declarations for tier suites */
extern void run_tier1_features(void);
extern void run_tier2_boundaries(void);
extern void run_tier3_cross(void);
extern void run_tier4_workloads(void);

/* ========================================================================= */
/* IN-MEMORY CAN BUS IMPLEMENTATION                                          */
/* ========================================================================= */

void e2e_can_bus_init(e2e_can_bus_t *bus) {
    if (!bus) return;
    memset(bus, 0, sizeof(*bus));
}

bool e2e_can_bus_push(e2e_can_bus_t *bus, const can_frame_t *frame) {
    if (!bus || !frame) return false;
    if (bus->count >= E2E_CAN_QUEUE_SIZE) return false;
    bus->queue[bus->head] = *frame;
    bus->head = (bus->head + 1) % E2E_CAN_QUEUE_SIZE;
    bus->count++;
    return true;
}

bool e2e_can_bus_pop(e2e_can_bus_t *bus, can_frame_t *frame) {
    if (!bus || !frame || bus->count == 0) return false;
    *frame = bus->queue[bus->tail];
    bus->tail = (bus->tail + 1) % E2E_CAN_QUEUE_SIZE;
    bus->count--;
    return true;
}

/* ========================================================================= */
/* TM1637 IN-MEMORY LOGIC ANALYZER IMPLEMENTATION                            */
/* ========================================================================= */

static void analyzer_record_event(tm1637_analyzer_t *an, tm1637_event_type_t type, uint8_t val) {
    if (an->event_count < TM1637_MAX_EVENTS) {
        an->events[an->event_count].type = type;
        an->events[an->event_count].byte_val = val;
        an->events[an->event_count].timestamp_us = an->time_us;
        an->event_count++;
    }
}

static void analyzer_set_clk(void *ctx, bool level) {
    tm1637_analyzer_t *an = (tm1637_analyzer_t *)ctx;
    an->clk = level;
    analyzer_record_event(an, level ? TM1637_EV_CLK_HIGH : TM1637_EV_CLK_LOW, 0);
}

static void analyzer_set_dio(void *ctx, bool level) {
    tm1637_analyzer_t *an = (tm1637_analyzer_t *)ctx;
    bool prev = an->dio;
    an->dio = level;

    /* Detect START: DIO falling while CLK is HIGH */
    if (an->clk && prev && !level) {
        analyzer_record_event(an, TM1637_EV_START, 0);
    }
    /* Detect STOP: DIO rising while CLK is HIGH */
    else if (an->clk && !prev && level) {
        analyzer_record_event(an, TM1637_EV_STOP, 0);
    } else {
        analyzer_record_event(an, level ? TM1637_EV_DIO_HIGH : TM1637_EV_DIO_LOW, 0);
    }
}

static bool analyzer_get_dio(void *ctx) {
    (void)ctx;
    /* Simulate TM1637 pulling DIO LOW for ACK */
    return false;
}

static void analyzer_set_dio_mode(void *ctx, bool is_output) {
    tm1637_analyzer_t *an = (tm1637_analyzer_t *)ctx;
    an->dio_output = is_output;
}

static void analyzer_delay_us(void *ctx, uint32_t us) {
    tm1637_analyzer_t *an = (tm1637_analyzer_t *)ctx;
    an->time_us += us;
}

void tm1637_analyzer_init(tm1637_analyzer_t *an) {
    if (!an) return;
    memset(an, 0, sizeof(*an));
    an->clk = true;
    an->dio = true;
    an->dio_output = true;
    an->display_on = true;
    an->brightness_level = 7;
}

tm1637_hal_t tm1637_analyzer_get_hal(tm1637_analyzer_t *an) {
    tm1637_hal_t hal = {
        .set_clk = analyzer_set_clk,
        .set_dio = analyzer_set_dio,
        .get_dio = analyzer_get_dio,
        .set_dio_mode = analyzer_set_dio_mode,
        .delay_us = analyzer_delay_us,
        .ctx = an
    };
    return hal;
}

/* ========================================================================= */
/* VIRTUAL ECU MODEL IMPLEMENTATION                                          */
/* ========================================================================= */

void e2e_ecu_model_init_default(e2e_ecu_model_t *ecu) {
    if (!ecu) return;
    memset(ecu, 0, sizeof(*ecu));
    ecu->oil_temp_c = 75;
    ecu->coolant_temp_c = 90;
    ecu->battery_mv = 12400;
    ecu->battery_current_01a = 15;
    ecu->intake_temp_c = 25;
    ecu->fuel_liters_01l = 350; /* 35.0 L */
    ecu->rpm = 1750;
    ecu->speed_kmh = 60;
    ecu->dtc_count = 1;
    ecu->active_dtcs[0] = 0x030000; /* P0300 */
    ecu->dtc_statuses[0] = 0x2F;
}

void e2e_ecu_process_frame(e2e_ecu_model_t *ecu, const can_frame_t *rx, e2e_can_bus_t *tx_bus) {
    if (!ecu || !rx || !tx_bus) return;
    if (rx->can_id != CAN_ID_TESTER_REQ && rx->can_id != CAN_ID_FUNC_REQ) return;

    can_frame_t resp;
    memset(&resp, 0, sizeof(resp));
    resp.can_id = CAN_ID_ECU_RESP;
    resp.can_dlc = 8;
    resp.timestamp_us = rx->timestamp_us + 1000;

    uint8_t pci = (rx->data[0] >> 4) & 0x0FU;
    if (pci == ISOTP_PCI_SF) {
        uint8_t sid = rx->data[1];

        /* Service 0x22 ReadDataByIdentifier */
        if (sid == UDS_SID_READ_DATA_BY_ID) {
            uint16_t did = ((uint16_t)rx->data[2] << 8) | rx->data[3];
            if (did == UDS_DID_OIL_TEMP) {
                resp.data[0] = 0x05;
                resp.data[1] = 0x62;
                resp.data[2] = 0x20;
                resp.data[3] = 0x2F;
                uint16_t raw_oil = (uint16_t)(ecu->oil_temp_c + 40);
                resp.data[4] = (uint8_t)(raw_oil >> 8);
                resp.data[5] = (uint8_t)(raw_oil & 0xFF);
                e2e_can_bus_push(tx_bus, &resp);
            } else if (did == UDS_DID_COOLANT_TEMP) {
                resp.data[0] = 0x04;
                resp.data[1] = 0x62;
                resp.data[2] = 0xF4;
                resp.data[3] = 0x05;
                resp.data[4] = (uint8_t)(ecu->coolant_temp_c + 40);
                e2e_can_bus_push(tx_bus, &resp);
            } else if (did == UDS_DID_BATTERY_VI) {
                resp.data[0] = 0x07;
                resp.data[1] = 0x62;
                resp.data[2] = 0x20;
                resp.data[3] = 0x12;
                resp.data[4] = (uint8_t)(ecu->battery_mv >> 8);
                resp.data[5] = (uint8_t)(ecu->battery_mv & 0xFF);
                resp.data[6] = (uint8_t)((uint16_t)ecu->battery_current_01a >> 8);
                resp.data[7] = (uint8_t)((uint16_t)ecu->battery_current_01a & 0xFF);
                e2e_can_bus_push(tx_bus, &resp);
            } else if (did == UDS_DID_INTAKE_TEMP) {
                resp.data[0] = 0x04;
                resp.data[1] = 0x62;
                resp.data[2] = 0xF4;
                resp.data[3] = 0x0F;
                resp.data[4] = (uint8_t)(ecu->intake_temp_c + 40);
                e2e_can_bus_push(tx_bus, &resp);
            } else if (did == UDS_DID_FUEL_LEVEL_PRI || did == UDS_DID_FUEL_LEVEL_SEC) {
                resp.data[0] = 0x05;
                resp.data[1] = 0x62;
                resp.data[2] = (uint8_t)(did >> 8);
                resp.data[3] = (uint8_t)(did & 0xFF);
                resp.data[4] = (uint8_t)(ecu->fuel_liters_01l >> 8);
                resp.data[5] = (uint8_t)(ecu->fuel_liters_01l & 0xFF);
                e2e_can_bus_push(tx_bus, &resp);
            } else {
                /* Negative response: Request Out of Range */
                resp.data[0] = 0x03;
                resp.data[1] = 0x7F;
                resp.data[2] = 0x22;
                resp.data[3] = UDS_NRC_REQUEST_OUT_OF_RANGE;
                e2e_can_bus_push(tx_bus, &resp);
            }
        }
        /* Service 0x14 ClearDiagnosticInformation */
        else if (sid == UDS_SID_CLEAR_DIAG_INFO) {
            ecu->dtc_count = 0;
            resp.data[0] = 0x01;
            resp.data[1] = 0x54;
            e2e_can_bus_push(tx_bus, &resp);
        }
        /* Service 0x19 ReadDTCInformation */
        else if (sid == UDS_SID_READ_DTC_INFO) {
            if (rx->data[2] == 0x02) { /* reportDTCByStatusMask */
                if (ecu->dtc_count == 0) {
                    resp.data[0] = 0x03;
                    resp.data[1] = 0x59;
                    resp.data[2] = 0x02;
                    resp.data[3] = 0x00; /* status availability mask */
                    e2e_can_bus_push(tx_bus, &resp);
                } else {
                    resp.data[0] = 0x07;
                    resp.data[1] = 0x59;
                    resp.data[2] = 0x02;
                    resp.data[3] = 0x08;
                    resp.data[4] = (uint8_t)(ecu->active_dtcs[0] >> 16);
                    resp.data[5] = (uint8_t)(ecu->active_dtcs[0] >> 8);
                    resp.data[6] = (uint8_t)(ecu->active_dtcs[0] & 0xFF);
                    resp.data[7] = ecu->dtc_statuses[0];
                    e2e_can_bus_push(tx_bus, &resp);
                }
            }
        }
        /* OBD-II Mode 01 */
        else if (sid == 0x01) {
            uint8_t pid = rx->data[2];
            if (pid == 0x0C) { /* RPM */
                resp.data[0] = 0x04;
                resp.data[1] = 0x41;
                resp.data[2] = 0x0C;
                uint16_t raw_rpm = ecu->rpm * 4;
                resp.data[3] = (uint8_t)(raw_rpm >> 8);
                resp.data[4] = (uint8_t)(raw_rpm & 0xFF);
                e2e_can_bus_push(tx_bus, &resp);
            } else if (pid == 0x0D) { /* Speed */
                resp.data[0] = 0x03;
                resp.data[1] = 0x41;
                resp.data[2] = 0x0D;
                resp.data[3] = ecu->speed_kmh;
                e2e_can_bus_push(tx_bus, &resp);
            } else if (pid == 0x05) { /* Coolant */
                resp.data[0] = 0x03;
                resp.data[1] = 0x41;
                resp.data[2] = 0x05;
                resp.data[3] = (uint8_t)(ecu->coolant_temp_c + 40);
                e2e_can_bus_push(tx_bus, &resp);
            }
        }
    }
}


/* ========================================================================= */
/* MAIN TEST RUNNER ENTRY POINT                                              */
/* ========================================================================= */

int main(void) {
    printf("====================================================================\n");
    printf("   ŠKODA OCTAVIA A7 CWVA 1.6 MPI TELEMETRY COMPLEX: E2E TEST SUITE  \n");
    printf("   Standard: Pure C17 (-std=c17 -Wall -Wextra -Wpedantic -Werror -O2)\n");
    printf("    (УАК СА) Articles 2, 2.3, 10 Compliant        \n");
    printf("====================================================================\n\n");

    printf(">>> RUNNING TIER 1: FEATURE COVERAGE (PROJECT.MD INVENTORY) <<<\n");
    g_e2e_ctx.current_suite = "Tier 1: Feature Coverage";
    run_tier1_features();
    printf("Tier 1 Complete. Cumulative Passed: %u, Failed: %u\n\n",
           g_e2e_ctx.tests_passed, g_e2e_ctx.tests_failed);

    printf(">>> RUNNING TIER 2: BOUNDARY & CORNER CASES <<<\n");
    g_e2e_ctx.current_suite = "Tier 2: Boundary & Corner Cases";
    run_tier2_boundaries();
    printf("Tier 2 Complete. Cumulative Passed: %u, Failed: %u\n\n",
           g_e2e_ctx.tests_passed, g_e2e_ctx.tests_failed);

    printf(">>> RUNNING TIER 3: CROSS-FEATURE COMBINATIONS <<<\n");
    g_e2e_ctx.current_suite = "Tier 3: Cross-Feature Combinations";
    run_tier3_cross();
    printf("Tier 3 Complete. Cumulative Passed: %u, Failed: %u\n\n",
           g_e2e_ctx.tests_passed, g_e2e_ctx.tests_failed);

    printf(">>> RUNNING TIER 4: REAL-WORLD APPLICATION WORKLOADS <<<\n");
    g_e2e_ctx.current_suite = "Tier 4: Real-World Workloads";
    run_tier4_workloads();
    printf("Tier 4 Complete. Cumulative Passed: %u, Failed: %u\n\n",
           g_e2e_ctx.tests_passed, g_e2e_ctx.tests_failed);

    printf("====================================================================\n");
    printf("FINAL E2E EXECUTION REPORT:\n");
    printf("  Total Assertions Run: %u\n", g_e2e_ctx.tests_run);
    printf("  Total Passed:         %u\n", g_e2e_ctx.tests_passed);
    printf("  Total Failed:         %u\n", g_e2e_ctx.tests_failed);
    printf("====================================================================\n");

    if (g_e2e_ctx.tests_failed == 0) {
        printf("All end-to-end tests passed\n");
        return 0;
    } else {
        printf("VERDICT: FAILED %u TEST ASSERTIONS\n", g_e2e_ctx.tests_failed);
        return 1;
    }
}
