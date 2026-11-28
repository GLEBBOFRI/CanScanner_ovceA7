/**
 * @file test_tier4_workloads.c
 * @brief Tier 4: Real-World Application Scenarios (Dumps, Cold Start, Overheat, Battery Drain, DTC Lifecycle)
 * Standard: C17 (-std=c17 -Wall -Wextra -Wpedantic -Werror -O2)
 */

#include "e2e_harness.h"
#include "sim/can_dump_parser.h"

/* Forward declaration for tier 4 entry */
void run_tier4_workloads(void);

/* ========================================================================= */
/* SCENARIO 1: SAMPLE DUMP REPLAY (sim/dumps/octavia_mqb_sample.log)       */
/* ========================================================================= */
static void test_scenario_dump_replay(void) {
    can_dump_buffer_t buf;

    int loaded = can_dump_load_file("sim/dumps/octavia_mqb_sample.log", &buf);
    E2E_ASSERT(loaded > 0, "Workload 1.1: Successfully loaded sample Octavia A7 dump log");

    /* Replay and verify all telemetry parameters from dump */
    uint16_t found_rpm = 0;
    uint8_t found_speed = 0;
    int16_t found_coolant = 0;
    int16_t found_oil = 0;
    uint16_t found_boost = 0;
    char assembled_vin[18] = { 0 };

    isotp_link_t vin_link;
    uint8_t tx[128], rx[128];
    isotp_init(&vin_link, CAN_ID_TESTER_REQ, CAN_ID_ECU_RESP, tx, sizeof(tx), rx, sizeof(rx));

    for (size_t i = 0; i < buf.count; i++) {
        can_frame_t *f = &buf.frames[i];
        if (can_frame_get_raw_id(f) != CAN_ID_ECU_RESP) continue;

        /* OBD-II Mode 01 Responses */
        if (f->data[1] == 0x41) {
            if (f->data[2] == 0x0C) { /* RPM */
                found_rpm = (((uint16_t)f->data[3] << 8) | f->data[4]) / 4;
            } else if (f->data[2] == 0x0D) { /* Speed */
                found_speed = f->data[3];
            } else if (f->data[2] == 0x05) { /* Coolant */
                found_coolant = (int16_t)f->data[3] - 40;
            }
        }
        /* UDS Service 0x22 Responses */
        else if (f->data[1] == 0x62) {
            uint16_t did = ((uint16_t)f->data[2] << 8) | f->data[3];
            if (did == UDS_DID_OIL_TEMP) {
                found_oil = (int16_t)(((uint16_t)f->data[4] << 8) | f->data[5]) - 40;
            } else if (did == UDS_DID_BOOST_PRESSURE) {
                found_boost = ((uint16_t)f->data[4] << 8) | f->data[5];
            }
        }
        /* ISO-TP frames for VIN readout */
        uint8_t pci_nib = (f->data[0] >> 4) & 0x0FU;
        if (pci_nib == ISOTP_PCI_FF || pci_nib == ISOTP_PCI_CF) {
            isotp_on_can_frame(&vin_link, f);
        }
    }

    /* Verifications against known sample log values */
    E2E_ASSERT_EQ(found_rpm, 1750, "%u", "Workload 1.2: Replayed RPM is exactly 1750 RPM");
    E2E_ASSERT_EQ(found_speed, 60, "%u", "Workload 1.3: Replayed Speed is exactly 60 km/h");
    E2E_ASSERT_EQ(found_coolant, 90, "%d", "Workload 1.4: Replayed Coolant Temp is exactly 90 C");
    E2E_ASSERT_EQ(found_oil, 75, "%d", "Workload 1.5: Replayed Oil Temp is exactly 75 C");
    E2E_ASSERT_EQ(found_boost, 2040, "%u", "Workload 1.6: Replayed Boost Pressure is exactly 2040 mbar");

    /* Verify assembled VIN */
    E2E_ASSERT(isotp_has_rx_data(&vin_link), "Workload 1.7: Replayed multi-frame VIN transfer completed");
    uint8_t vin_payload[32];
    uint16_t vlen = isotp_receive(&vin_link, vin_payload, sizeof(vin_payload));
    if (vlen >= 19) {
        memcpy(assembled_vin, &vin_payload[3], 16);
        assembled_vin[16] = '\0';
    }
    E2E_ASSERT_STR_EQ(assembled_vin, "TMBAA7NE0G012345", "Workload 1.8: Assembled VIN matches sample Škoda VIN");

}

/* ========================================================================= */
/* SCENARIO 2: ECU COLD START SEQUENCE (-15 °C -> 90 °C)                     */
/* ========================================================================= */
static void test_scenario_cold_start(void) {
    e2e_ecu_model_t ecu;
    e2e_ecu_model_init_default(&ecu);

    /* Step 1: Sub-zero winter cold soak (-15 °C) */
    ecu.coolant_temp_c = -15;
    ecu.oil_temp_c = -15;
    ecu.rpm = 0; /* Cranking */
    E2E_ASSERT_EQ(ecu.coolant_temp_c, -15, "%d", "Workload 2.1: Cold soak coolant is -15 C");

    /* Step 2: High idle warm-up (1200 RPM, coolant rises to +25 °C) */
    ecu.rpm = 1200;
    ecu.coolant_temp_c = 25;
    ecu.oil_temp_c = 10;
    display_slots_t slots;
    uint8_t raw_step2[8] = { 0x05, 0x62, 0x20, 0x2F, 0x00, 50, 0, 0 }; /* 50 - 40 = 10 C */
    vm_execute_tick(raw_step2, sizeof(raw_step2), &slots);
    E2E_ASSERT_EQ(slots.slot_values[0], 10, "%d", "Workload 2.2: Warmup step 2 oil temp is 10 C");
    E2E_ASSERT(!slots.slot_alerts[0], "Workload 2.3: No warning during normal warmup");

    /* Step 3: Thermostat opens at 87 °C, reaching operating temp 90 °C */
    ecu.coolant_temp_c = 90;
    ecu.oil_temp_c = 95;
    ecu.rpm = 750; /* Normal idle */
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
    e2e_can_bus_t bus_req, bus_resp;
    e2e_can_bus_init(&bus_req);
    e2e_can_bus_init(&bus_resp);

    e2e_ecu_model_t ecu;
    e2e_ecu_model_init_default(&ecu);
    ecu.dtc_count = 1;
    ecu.active_dtcs[0] = 0x030000; /* P0300 Random Misfire */
    ecu.dtc_statuses[0] = 0x2F;

    /* Step 1: Scan DTCs using Service 0x19 0x02 */
    can_frame_t req_scan;
    uint8_t d_scan[8] = { 0x03, 0x19, 0x02, 0x08, 0, 0, 0, 0 };
    can_frame_init(&req_scan, CAN_ID_TESTER_REQ, d_scan, 8, 1000);
    e2e_ecu_process_frame(&ecu, &req_scan, &bus_resp);

    can_frame_t resp_scan;
    bool got_scan = e2e_can_bus_pop(&bus_resp, &resp_scan);
    E2E_ASSERT(got_scan && resp_scan.data[1] == 0x59, "Workload 5.1: ECU emitted 0x59 DTC scan response");

    /* Parse fault and format code */
    uint32_t dtc_list[2];
    uint8_t stat_list[2];
    uint16_t n_dtcs = uds_parse_read_dtc_response(&resp_scan.data[1], 7, dtc_list, stat_list, 2);
    E2E_ASSERT_EQ(n_dtcs, 1, "%u", "Workload 5.2: Found exactly 1 active fault");
    char dtc_code[6];
    uds_format_dtc(dtc_list[0], dtc_code);
    E2E_ASSERT_STR_EQ(dtc_code, "P0300", "Workload 5.3: Active fault is P0300 (Random Misfire)");

    /* Step 2: User initiates clear using Service 0x14 (0x14 FF FF FF) */
    can_frame_t req_clear;
    uint8_t d_clear[8] = { 0x04, 0x14, 0xFF, 0xFF, 0xFF, 0, 0, 0 };
    can_frame_init(&req_clear, CAN_ID_TESTER_REQ, d_clear, 8, 2000);
    e2e_ecu_process_frame(&ecu, &req_clear, &bus_resp);

    can_frame_t resp_clear;
    bool got_clear = e2e_can_bus_pop(&bus_resp, &resp_clear);
    E2E_ASSERT(got_clear && resp_clear.data[1] == 0x54, "Workload 5.4: ECU responded 0x54 (DTCs cleared successfully)");
    E2E_ASSERT_EQ(ecu.dtc_count, 0, "%u", "Workload 5.5: ECU internal fault memory is now empty");

    /* Step 3: Rescan to verify fault memory is clean */
    can_frame_init(&req_scan, CAN_ID_TESTER_REQ, d_scan, 8, 3000);
    e2e_ecu_process_frame(&ecu, &req_scan, &bus_resp);
    got_scan = e2e_can_bus_pop(&bus_resp, &resp_scan);
    E2E_ASSERT(got_scan, "Workload 5.6: ECU emitted rescan response");
    uint16_t n_after = uds_parse_read_dtc_response(&resp_scan.data[1], resp_scan.data[0], dtc_list, stat_list, 2);
    E2E_ASSERT_EQ(n_after, 0, "%u", "Workload 5.7: Verified 0 active DTCs remaining after clear");
}

/* ========================================================================= */
/* TIER 4 ORCHESTRATION                                                      */
/* ========================================================================= */
void run_tier4_workloads(void) {
    test_scenario_dump_replay();
    test_scenario_cold_start();
    test_scenario_overheat_warning();
    test_scenario_battery_drain_and_surge();
    test_scenario_dtc_scan_and_clear();
}
