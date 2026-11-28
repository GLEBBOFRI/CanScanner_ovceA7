/**
 * @file test_tier3_cross.c
 * @brief Tier 3: Cross-Feature Combinations (Pairwise & End-to-End Integration)
 * Pairs: ISO-TP with UDS, UDS with VM, VM with TM1637, and Full E2E Telemetry Loop
 * Standard: C17 (-std=c17 -Wall -Wextra -Wpedantic -Werror -O2)
 */

#include "e2e_harness.h"

/* Forward declaration for tier 3 entry */
void run_tier3_cross(void);

/* ========================================================================= */
/* CROSS 1: ISO-TP TRANSPORT <-> UDS SERVICE 0x22 (OIL & COOLANT)            */
/* ========================================================================= */
static void test_cross_isotp_uds_service22(void) {
    e2e_can_bus_t bus_req, bus_resp;
    e2e_can_bus_init(&bus_req);
    e2e_can_bus_init(&bus_resp);

    e2e_ecu_model_t ecu;
    e2e_ecu_model_init_default(&ecu);
    ecu.oil_temp_c = 88;
    ecu.coolant_temp_c = 92;

    isotp_link_t tester_link;
    uint8_t tx_buf[128], rx_buf[128];
    isotp_init(&tester_link, CAN_ID_TESTER_REQ, CAN_ID_ECU_RESP, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));

    /* 1. UDS Client creates request for Oil Temp (DID 0x202F) */
    uint8_t uds_req[8];
    uint16_t req_len = uds_build_read_did_request(UDS_DID_OIL_TEMP, uds_req, sizeof(uds_req));
    E2E_ASSERT_EQ(req_len, 3, "%u", "Cross 1.1: UDS built 3-byte request for DID 0x202F");

    /* 2. ISO-TP layer packages into Single Frame and sends on CAN bus */
    can_frame_t can_tx;
    memset(&can_tx, 0, sizeof(can_tx));
    can_tx.can_id = CAN_ID_TESTER_REQ;
    can_tx.can_dlc = 8;
    can_tx.data[0] = (uint8_t)req_len;
    memcpy(&can_tx.data[1], uds_req, req_len);
    e2e_can_bus_push(&bus_req, &can_tx);

    /* 3. Simulated ECU processes CAN request and emits response on 0x7E8 */
    can_frame_t can_rx_req;
    bool got_req = e2e_can_bus_pop(&bus_req, &can_rx_req);
    E2E_ASSERT(got_req, "Cross 1.2: Virtual CAN bus popped request frame");
    e2e_ecu_process_frame(&ecu, &can_rx_req, &bus_resp);

    /* 4. Tester ISO-TP receives CAN response frame */
    can_frame_t can_resp_frame;
    bool got_resp = e2e_can_bus_pop(&bus_resp, &can_resp_frame);
    E2E_ASSERT(got_resp && can_resp_frame.can_id == CAN_ID_ECU_RESP, "Cross 1.3: ECU emitted response on 0x7E8");
    isotp_on_can_frame(&tester_link, &can_resp_frame);
    E2E_ASSERT(isotp_has_rx_data(&tester_link), "Cross 1.4: Tester ISO-TP completed reception of diagnostic response");

    /* 5. UDS client unpacks payload and decodes oil temperature */
    uint8_t diag_payload[32];
    uint16_t plen = isotp_receive(&tester_link, diag_payload, sizeof(diag_payload));
    uint16_t resp_did = 0;
    const uint8_t *resp_data = NULL;
    uint16_t data_len = 0;
    bool ok_parse = uds_parse_read_did_response(diag_payload, plen, &resp_did, &resp_data, &data_len);
    E2E_ASSERT(ok_parse && resp_did == UDS_DID_OIL_TEMP, "Cross 1.5: UDS parsed positive response 0x62 DID 0x202F");

    int16_t decoded_oil = 0;
    uds_parse_oil_temp(resp_data, data_len, &decoded_oil);
    E2E_ASSERT_EQ(decoded_oil, 88, "%d", "Cross 1.6: Decoded oil temperature matches simulated 88 C");
}

/* ========================================================================= */
/* CROSS 2: ISO-TP MULTI-FRAME <-> UDS SERVICE 0x19 READ DTC & FORMAT        */
/* ========================================================================= */
static void test_cross_isotp_uds_service19_dtc(void) {
    isotp_link_t tester_link;
    uint8_t tx_buf[256], rx_buf[256];
    isotp_init(&tester_link, CAN_ID_TESTER_REQ, CAN_ID_ECU_RESP, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));

    /* Simulate multi-frame DTC response with 2 faults: P0300 and C0031
     * Total payload = 11 bytes (FF: 0x10 0x0B, SID 0x59, Sub 0x02, Mask 0x08, DTC1[3], Stat1, DTC2[0..1])
     * CF1: 0x21 DTC2[2], Stat2, zero padding */
    can_frame_t ff;
    uint8_t d_ff[8] = {
        0x10, 0x0B, 0x59, 0x02, 0x08, 0x03, 0x00, 0x00 /* P0300 prefix */
    };
    can_frame_init(&ff, CAN_ID_ECU_RESP, d_ff, 8, 1000);
    isotp_on_can_frame(&tester_link, &ff);
    E2E_ASSERT_EQ(tester_link.rx.expected_len, 11, "%u", "Cross 2.1: ISO-TP FF parsed total length 11 bytes");

    can_frame_t cf1;
    uint8_t d_cf1[8] = {
        0x21, 0x2F, 0x40, 0x31, 0x00, 0x24, 0x00, 0x00 /* Status1 0x2F, DTC2 C0031, Status2 0x24 */
    };
    can_frame_init(&cf1, CAN_ID_ECU_RESP, d_cf1, 8, 2000);
    isotp_on_can_frame(&tester_link, &cf1);
    E2E_ASSERT(isotp_has_rx_data(&tester_link), "Cross 2.2: ISO-TP successfully assembled 11-byte DTC response");

    /* Extract assembled buffer */
    uint8_t assembled[32];
    uint16_t len = isotp_receive(&tester_link, assembled, sizeof(assembled));
    E2E_ASSERT_EQ(len, 11, "%u", "Cross 2.3: Extracted payload length is exactly 11");

    /* UDS DTC parser decodes both DTCs */
    uint32_t dtc_list[4];
    uint8_t status_list[4];
    uint16_t count = uds_parse_read_dtc_response(assembled, len, dtc_list, status_list, 4);
    E2E_ASSERT_EQ(count, 2, "%u", "Cross 2.4: Decoded exactly 2 active DTCs");

    /* Verify alphanumeric formatting */
    char dtc1_str[6], dtc2_str[6];
    uds_format_dtc(dtc_list[0], dtc1_str);
    uds_format_dtc(dtc_list[1], dtc2_str);
    E2E_ASSERT_STR_EQ(dtc1_str, "P0300", "Cross 2.5: First fault formatted to P0300");
    E2E_ASSERT_STR_EQ(dtc2_str, "C0031", "Cross 2.6: Second fault formatted to C0031");
}

/* ========================================================================= */
/* CROSS 3: UDS TELEMETRY BUFFER <-> STACK VM EXECUTION ENGINE               */
/* ========================================================================= */
static void test_cross_uds_vm_execution(void) {
    /* Create realistic raw UDS response buffer for Oil Temp (102 °C -> raw 142 = 0x008E) */
    uint8_t raw_uds[8] = {
        0x05, 0x62, 0x20, 0x2F, 0x00, 0x8E, 0x00, 0x00
    };

    display_slots_t slots;
    vm_execute_tick(raw_uds, sizeof(raw_uds), &slots);

    /* Verify VM calculated Slot 0 (Oil Temp = 102 C) */
    E2E_ASSERT(slots.slot_active[0], "Cross 3.1: Slot 0 active after VM tick");
    E2E_ASSERT_EQ(slots.slot_values[0], 102, "%d", "Cross 3.2: VM converted raw UDS bytes to 102 C");
    E2E_ASSERT(!slots.slot_alerts[0], "Cross 3.3: 102 C is below 108 C threshold, alert is FALSE");

    /* Now simulate oil temp rising to 112 °C (raw 152 = 0x0098) */
    uint8_t raw_uds_hot[8] = {
        0x05, 0x62, 0x20, 0x2F, 0x00, 0x98, 0x00, 0x00
    };
    vm_execute_tick(raw_uds_hot, sizeof(raw_uds_hot), &slots);
    E2E_ASSERT_EQ(slots.slot_values[0], 112, "%d", "Cross 3.4: VM converted raw UDS bytes to 112 C");
    E2E_ASSERT(slots.slot_alerts[0], "Cross 3.5: 112 C exceeds 108 C threshold, alert is TRUE");
}

/* ========================================================================= */
/* CROSS 4: VM FIXED-POINT OUTPUT <-> TM1637 7-SEGMENT FONT ENCODING         */
/* ========================================================================= */
static void test_cross_vm_tm1637_font(void) {
    /* Value 95 (Coolant or Oil temp) to be displayed on 2-digit 7-segment display */
    int32_t val = 95;
    uint8_t tens = (uint8_t)(val / 10);
    uint8_t units = (uint8_t)(val % 10);
    E2E_ASSERT_EQ(tens, 9, "%u", "Cross 4.1: Tens digit is 9");
    E2E_ASSERT_EQ(units, 5, "%u", "Cross 4.2: Units digit is 5");

    uint8_t seg_tens = tm1637_get_digit_segments(tens, false);
    uint8_t seg_units = tm1637_get_digit_segments(units, false);
    E2E_ASSERT_EQ(seg_tens, 0x6F, "%02X", "Cross 4.3: Segment mask for 9 is 0x6F");
    E2E_ASSERT_EQ(seg_units, 0x6D, "%02X", "Cross 4.4: Segment mask for 5 is 0x6D");

    /* Battery voltage 14.2V with decimal point on first digit */
    int32_t batt_tenth = 142; /* 14.2 V */
    uint8_t b_tens = (uint8_t)((batt_tenth / 10) % 10); /* 4 */
    uint8_t b_units = (uint8_t)(batt_tenth % 10);       /* 2 */
    uint8_t seg_b_tens_dp = tm1637_get_digit_segments(b_tens, true); /* with dot */
    uint8_t seg_b_units = tm1637_get_digit_segments(b_units, false);
    E2E_ASSERT_EQ(seg_b_tens_dp, 0x66 | 0x80, "%02X", "Cross 4.5: Digit 4 with decimal point is 0xE6");
    E2E_ASSERT_EQ(seg_b_units, 0x5B, "%02X", "Cross 4.6: Digit 2 is 0x5B");
}

/* ========================================================================= */
/* CROSS 5: COMPLETE END-TO-END TELEMETRY PIPELINE                           */
/* Virtual CAN -> ISO-TP -> UDS -> VM -> TM1637 Logic Analyzer              */
/* ========================================================================= */
static void test_cross_full_pipeline(void) {
    /* 1. Setup Virtual Hardware & Software Components */
    e2e_can_bus_t bus_in, bus_out;
    e2e_can_bus_init(&bus_in);
    e2e_can_bus_init(&bus_out);

    e2e_ecu_model_t ecu;
    e2e_ecu_model_init_default(&ecu);
    ecu.oil_temp_c = 90;

    isotp_link_t tester_link;
    uint8_t tx_buf[64], rx_buf[64];
    isotp_init(&tester_link, CAN_ID_TESTER_REQ, CAN_ID_ECU_RESP, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));

    tm1637_analyzer_t analyzer;
    tm1637_analyzer_init(&analyzer);
    tm1637_hal_t hal = tm1637_analyzer_get_hal(&analyzer);
    tm1637_init(hal);

    /* 2. Step 1: Query ECU for Oil Temp (0x202F) via ISO-TP */
    can_frame_t req_frame;
    uint8_t req_payload[8] = { 0x03, 0x22, 0x20, 0x2F, 0, 0, 0, 0 };
    can_frame_init(&req_frame, CAN_ID_TESTER_REQ, req_payload, 8, 1000);
    e2e_can_bus_push(&bus_in, &req_frame);

    /* 3. Step 2: ECU processes frame and produces response */
    can_frame_t popped_req;
    e2e_can_bus_pop(&bus_in, &popped_req);
    e2e_ecu_process_frame(&ecu, &popped_req, &bus_out);

    /* 4. Step 3: Tester ISO-TP receives ECU response */
    can_frame_t resp_frame;
    bool has_resp = e2e_can_bus_pop(&bus_out, &resp_frame);
    E2E_ASSERT(has_resp, "Cross 5.1: Pipeline CAN response delivered");
    isotp_on_can_frame(&tester_link, &resp_frame);
    E2E_ASSERT(isotp_has_rx_data(&tester_link), "Cross 5.2: Pipeline ISO-TP reception completed");

    /* 5. Step 4: UDS client extracts raw telemetry buffer */
    uint8_t rx_telemetry[16];
    uint16_t rx_len = isotp_receive(&tester_link, rx_telemetry, sizeof(rx_telemetry));
    E2E_ASSERT_EQ(rx_len, 5, "%u", "Cross 5.3: Pipeline UDS payload extracted (5 bytes)");

    /* 6. Step 5: Stack VM executes tick and assigns Slot 0 */
    display_slots_t slots;
    vm_execute_tick(rx_telemetry, rx_len, &slots);
    E2E_ASSERT(slots.slot_active[0], "Cross 5.4: Pipeline VM activated Slot 0");
    E2E_ASSERT_EQ(slots.slot_values[0], 90, "%d", "Cross 5.5: Pipeline VM output is exactly 90 C");

    /* 7. Step 6: Display Engine encodes digits and transmits to TM1637 */
    uint8_t d_tens = tm1637_get_digit_segments((uint8_t)(slots.slot_values[0] / 10), false);
    uint8_t d_units = tm1637_get_digit_segments((uint8_t)(slots.slot_values[0] % 10), false);
    tm1637_display_digits(0, d_tens, d_units);

    /* 8. Step 7: Verify bit-banging waveforms captured in logic analyzer */
    E2E_ASSERT(analyzer.event_count > 0, "Cross 5.6: TM1637 bit-banging waveforms verified in Logic Analyzer");
}

/* ========================================================================= */
/* TIER 3 ORCHESTRATION                                                      */
/* ========================================================================= */
void run_tier3_cross(void) {
    test_cross_isotp_uds_service22();
    test_cross_isotp_uds_service19_dtc();
    test_cross_uds_vm_execution();
    test_cross_vm_tm1637_font();
    test_cross_full_pipeline();
}
