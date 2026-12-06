/**
 * @file test_tier4_workloads.c
 * @brief Tier 4: Telemetry and diagnostic response sequences
 * Standard: C17 (-std=c17 -Wall -Wextra -Wpedantic -Werror -O2)
 */

#include "e2e_harness.h"

/* Forward declaration for tier 4 entry */
void run_tier4_workloads(void);

/* ========================================================================= */
/* SCENARIO 2: ECU COLD START SEQUENCE (-15 °C -> 90 °C)                     */
/* ========================================================================= */
static void test_scenario_cold_start(void) {
    display_slots_t slots;
    uint8_t raw_step1[8] = { 0x05, 0x62, 0x20, 0x2F, 0x00, 25, 0, 0 };
    vm_execute_tick(raw_step1, sizeof(raw_step1), &slots);
    E2E_ASSERT_EQ(slots.slot_values[0], -15, "%d", "Workload 2.1: Cold soak oil is -15 C");

    uint8_t raw_step2[8] = { 0x05, 0x62, 0x20, 0x2F, 0x00, 50, 0, 0 }; /* 50 - 40 = 10 C */
    vm_execute_tick(raw_step2, sizeof(raw_step2), &slots);
    E2E_ASSERT_EQ(slots.slot_values[0], 10, "%d", "Workload 2.2: Warmup step 2 oil temp is 10 C");
    E2E_ASSERT(!slots.slot_alerts[0], "Workload 2.3: No warning during normal warmup");

    /* Step 3: Thermostat opens at 87 °C, reaching operating temp 90 °C */
    uint8_t raw_step3[8] = { 0x05, 0x62, 0x20, 0x2F, 0x00, 135, 0, 0 }; /* 135 - 40 = 95 C */
    vm_execute_tick(raw_step3, sizeof(raw_step3), &slots);
    E2E_ASSERT_EQ(slots.slot_values[0], 95, "%d", "Workload 2.4: Operating temperature oil is 95 C");
    E2E_ASSERT(!slots.slot_alerts[0], "Workload 2.5: Operating temperature is alert-free");
}

/* ========================================================================= */
/* SCENARIO 3: OVERHEAT WARNING SEQUENCE (> 105 °C COOLANT / > 108 °C OIL)   */
/* ========================================================================= */
static void test_scenario_overheat_warning(void) {
    display_slots_t slots;

    /* Step 1: Normal spirited drive (Oil = 102 °C, Coolant = 98 °C) */
    uint8_t raw_normal[8] = { 0x05, 0x62, 0x20, 0x2F, 0x00, 142, 0, 0 }; /* 142 - 40 = 102 C */
    vm_execute_tick(raw_normal, sizeof(raw_normal), &slots);
    E2E_ASSERT(!slots.slot_alerts[0], "Workload 3.1: 102 C oil is below warning threshold");

    /* Step 2: Severe hill climb: Oil reaches 112 °C (> 108 °C alert threshold) */
    uint8_t raw_overheat[8] = { 0x05, 0x62, 0x20, 0x2F, 0x00, 152, 0, 0 }; /* 152 - 40 = 112 C */
    vm_execute_tick(raw_overheat, sizeof(raw_overheat), &slots);
    E2E_ASSERT(slots.slot_alerts[0], "Workload 3.2: 112 C oil triggered emergency warning blinker");

    /* Step 3: Coolant also overheats to 108 °C (> 105 °C alert threshold) */
    uint8_t raw_coolant_overheat[8] = { 0x04, 0x62, 0xF4, 0x05, 148, 0, 0, 0 }; /* 148 - 40 = 108 C */
    vm_execute_tick(raw_coolant_overheat, sizeof(raw_coolant_overheat), &slots);
    E2E_ASSERT(slots.slot_alerts[1], "Workload 3.3: 108 C coolant triggered emergency warning blinker");

    /* Step 4: Cooldown recovery: Oil drops back to 98 °C */
    uint8_t raw_cooldown[8] = { 0x05, 0x62, 0x20, 0x2F, 0x00, 138, 0, 0 }; /* 138 - 40 = 98 C */
    vm_execute_tick(raw_cooldown, sizeof(raw_cooldown), &slots);
    E2E_ASSERT(!slots.slot_alerts[0], "Workload 3.4: Oil alert automatically cleared on cooldown to 98 C");
}

/* ========================================================================= */
/* SCENARIO 4: BATTERY DRAIN ALERT & ALTERNATOR SURGE                        */
/* ========================================================================= */
static void test_scenario_battery_drain_and_surge(void) {
    display_slots_t slots;

    /* Step 1: Normal resting battery (12.4 V -> 12400 mV = 0x3070) */
    uint8_t raw_norm[8] = { 0x07, 0x62, 0x20, 0x12, 0x30, 0x70, 0x00, 0x0F };
    vm_execute_tick(raw_norm, sizeof(raw_norm), &slots);
    E2E_ASSERT(!slots.slot_alerts[2], "Workload 4.1: Normal resting battery 12.4 V has no alert");

    /* Step 2: Severe discharge: voltage drops to 11.6 V (< 11.9 V threshold, 11600 mV = 0x2D50) */
    uint8_t raw_drain[8] = { 0x07, 0x62, 0x20, 0x12, 0x2D, 0x50, 0xFF, 0xCE };
    vm_execute_tick(raw_drain, sizeof(raw_drain), &slots);
    E2E_ASSERT(slots.slot_alerts[2], "Workload 4.2: Low battery 11.6 V triggers undervoltage alarm");

    /* Step 3: Engine starts, alternator charging normally at 14.2 V (14200 mV = 0x3778) */
    uint8_t raw_charge[8] = { 0x07, 0x62, 0x20, 0x12, 0x37, 0x78, 0x01, 0x90 };
    vm_execute_tick(raw_charge, sizeof(raw_charge), &slots);
    E2E_ASSERT(!slots.slot_alerts[2], "Workload 4.3: Alternator charging 14.2 V clears alarm");

    /* Step 4: Voltage regulator surge: voltage spikes to 15.3 V (> 15.0 V threshold, 15300 mV = 0x3BC4) */
    uint8_t raw_surge[8] = { 0x07, 0x62, 0x20, 0x12, 0x3B, 0xC4, 0x02, 0x58 };
    vm_execute_tick(raw_surge, sizeof(raw_surge), &slots);
    E2E_ASSERT(slots.slot_alerts[2], "Workload 4.4: Voltage surge 15.3 V triggers overvoltage alarm");
}

/* ========================================================================= */
/* SCENARIO 5: COMPLETE DTC SCAN AND CLEAR WORKFLOW                          */
/* ========================================================================= */
static void test_scenario_dtc_scan_and_clear(void) {
    const uint8_t scan_response[] = { 0x59, 0x02, 0xFF, 0x03, 0x00, 0x00, 0x2F };
    uint32_t dtc_list[2] = { 0 };
    uint8_t statuses[2] = { 0 };
    uint16_t count = uds_parse_read_dtc_response(scan_response, sizeof(scan_response), dtc_list, statuses, 2);
    E2E_ASSERT_EQ(count, 1, "%u", "Workload 5.1: Found one stored fault");
    char dtc_code[6];
    uds_format_dtc(dtc_list[0], dtc_code);
    E2E_ASSERT_STR_EQ(dtc_code, "P0300", "Workload 5.2: Stored fault is P0300");
    E2E_ASSERT_EQ(statuses[0], 0x2F, "%02X", "Workload 5.3: Fault status is preserved");

    const uint8_t clear_response[] = { 0x54 };
    E2E_ASSERT(uds_parse_clear_dtc_response(clear_response, sizeof(clear_response)),
               "Workload 5.4: Positive clear response accepted");

    const uint8_t rescan_response[] = { 0x59, 0x02, 0xFF };
    count = uds_parse_read_dtc_response(rescan_response, sizeof(rescan_response), dtc_list, statuses, 2);
    E2E_ASSERT_EQ(count, 0, "%u", "Workload 5.5: The rescan response contains no faults");
}

/* ========================================================================= */
/* TIER 4 ORCHESTRATION                                                      */
/* ========================================================================= */
void run_tier4_workloads(void) {
    test_scenario_cold_start();
    test_scenario_overheat_warning();
    test_scenario_battery_drain_and_surge();
    test_scenario_dtc_scan_and_clear();
}
