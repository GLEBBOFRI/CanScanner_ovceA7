/**
 * @file test_uds.c
 * @brief Unit & Integration Test Suite for Pure C17 UDS & OBD-II Client Subsystem
 *        Škoda Octavia A7 1.6 MPI CWVA (EA211, MQB Architecture)
 *        Compliance: ISO 14229-1 (UDS), SAE J1979 (OBD-II),
 */

#include "../src/uds/uds_client.h"
#include "../src/uds/uds_dids.h"
#include "../src/uds/uds_nrc.h"
#include "../src/uds/uds_dtc.h"
#include "../src/isotp/isotp.h"
#include "../src/sim/can_bus_sim.h"
#include "../src/sim/can_dump_parser.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>

static int g_tests_run = 0;
static int g_tests_passed = 0;

#define UDS_TEST_ASSERT(cond, msg) do { \
    g_tests_run++; \
    if (cond) { \
        g_tests_passed++; \
        printf("  [OK]   %s\n", (msg)); \
    } else { \
        printf("  [FAIL] %s (line %d: %s)\n", (msg), __LINE__, #cond); \
    } \
} while(0)

/* Simple virtual CAN bus FIFO for testing ISO-TP client <-> server */
typedef struct {
    can_frame_t queue[64];
    size_t count;
    size_t head;
    size_t tail;
} test_bus_t;

static void test_bus_init(test_bus_t *bus) {
    memset(bus, 0, sizeof(*bus));
}

static void test_bus_send_cb(const can_frame_t *frame, void *user_data) {
    test_bus_t *bus = (test_bus_t *)user_data;
    if (bus->count < 64) {
        bus->queue[bus->tail] = *frame;
        bus->tail = (bus->tail + 1) % 64;
        bus->count++;
    }
}

static bool test_bus_pop(test_bus_t *bus, can_frame_t *out_frame) {
    if (bus->count == 0) return false;
    *out_frame = bus->queue[bus->head];
    bus->head = (bus->head + 1) % 64;
    bus->count--;
    return true;
}

/* ========================================================================= */
/* Test Suite 1: Service 0x22 DID Request & Response Encoding / Decoding     */
/* ========================================================================= */

static void test_suite_service_22_dids(void) {
    printf("--- Running test_suite_service_22_dids ---\n");

    /* 1. Motor Oil Temp (DID 0x202F) */
    uint8_t req[8];
    uint16_t rlen = uds_build_read_did_request(UDS_DID_OIL_TEMP, req, sizeof(req));
    UDS_TEST_ASSERT(rlen == 3, "Service 22: Read DID 0x202F request length is 3");
    UDS_TEST_ASSERT(req[0] == 0x22 && req[1] == 0x20 && req[2] == 0x2F,
                    "Service 22: Oil Temp request bytes match 0x22 0x20 0x2F");

    /* Sample response from dump line 18: 0x62 0x20 0x2F 0x00 0x73 */
    uint8_t resp_oil_log[5] = { 0x62, 0x20, 0x2F, 0x00, 0x73 };
    uint16_t parsed_did = 0;
    const uint8_t *payload_ptr = NULL;
    uint16_t payload_len = 0;
    bool ok = uds_parse_read_did_response(resp_oil_log, sizeof(resp_oil_log),
                                         &parsed_did, &payload_ptr, &payload_len);
    UDS_TEST_ASSERT(ok && parsed_did == 0x202F && payload_len == 2,
                    "Service 22: Parsed 0x62 response for DID 0x202F with 2-byte payload");

    int16_t oil_temp = 0;
    ok = uds_parse_oil_temp(payload_ptr, payload_len, &oil_temp);
    UDS_TEST_ASSERT(ok && oil_temp == 75,
                    "Service 22: Decoded sample oil temp 75 °C (115 - 40) from dump line 18");

    /* Various temperature scenarios */
    uint8_t d_oil_norm[2] = { 0x00, 0x87 }; /* 135 -> 95 °C */
    ok = uds_parse_oil_temp(d_oil_norm, 2, &oil_temp);
    UDS_TEST_ASSERT(ok && oil_temp == 95, "Service 22: Decoded normal operating oil temp 95 °C");

    uint8_t d_oil_alert[2] = { 0x00, 0x95 }; /* 149 -> 109 °C */
    ok = uds_parse_oil_temp(d_oil_alert, 2, &oil_temp);
    UDS_TEST_ASSERT(ok && oil_temp == 109, "Service 22: Decoded alert oil temp 109 °C (> 108 °C threshold)");

    uint8_t d_oil_freeze[2] = { 0x00, 0x14 }; /* 20 -> -20 °C */
    ok = uds_parse_oil_temp(d_oil_freeze, 2, &oil_temp);
    UDS_TEST_ASSERT(ok && oil_temp == -20, "Service 22: Decoded freezing oil temp -20 °C");

    uint8_t d_oil_min[2] = { 0x00, 0x00 }; /* 0 -> -40 °C */
    ok = uds_parse_oil_temp(d_oil_min, 2, &oil_temp);
    UDS_TEST_ASSERT(ok && oil_temp == -40, "Service 22: Decoded absolute minimum oil temp -40 °C");

    /* 2. Coolant Temp (DID 0xF405 / OBD-II PID 0x05) */
    rlen = uds_build_read_did_request(UDS_DID_COOLANT_TEMP, req, sizeof(req));
    UDS_TEST_ASSERT(rlen == 3 && req[1] == 0xF4 && req[2] == 0x05,
                    "Service 22: Read Coolant Temp DID 0xF405 request bytes match 0x22 0xF4 0x05");

    uint8_t resp_coolant[4] = { 0x62, 0xF4, 0x05, 0x82 };
    ok = uds_parse_read_did_response(resp_coolant, sizeof(resp_coolant),
                                     &parsed_did, &payload_ptr, &payload_len);
    UDS_TEST_ASSERT(ok && parsed_did == 0xF405 && payload_len == 1,
                    "Service 22: Parsed Coolant response DID 0xF405 with 1-byte payload");

    int16_t coolant_temp = 0;
    ok = uds_parse_coolant_temp(payload_ptr, payload_len, &coolant_temp);
    UDS_TEST_ASSERT(ok && coolant_temp == 90,
                    "Service 22: Decoded sample coolant temp 90 °C (130 - 40)");

    uint8_t d_coolant_warn[1] = { 0x92 }; /* 146 -> 106 °C */
    ok = uds_parse_coolant_temp(d_coolant_warn, 1, &coolant_temp);
    UDS_TEST_ASSERT(ok && coolant_temp == 106,
                    "Service 22: Decoded warning coolant temp 106 °C (> 105 °C alert threshold)");

    /* 3. Battery Voltage and Current (DID 0x2012) */
    rlen = uds_build_read_did_request(UDS_DID_BATTERY_VI, req, sizeof(req));
    UDS_TEST_ASSERT(rlen == 3 && req[1] == 0x20 && req[2] == 0x12,
                    "Service 22: Battery V&I DID 0x2012 request matches 0x22 0x20 0x12");

    uint8_t resp_bat_charging[7] = { 0x62, 0x20, 0x12, 0x37, 0x78, 0x00, 0x9B };
    ok = uds_parse_read_did_response(resp_bat_charging, sizeof(resp_bat_charging),
                                     &parsed_did, &payload_ptr, &payload_len);
    UDS_TEST_ASSERT(ok && parsed_did == 0x2012 && payload_len == 4,
                    "Service 22: Parsed Battery V&I response with 4-byte payload");

    uint16_t batt_mv = 0;
    int16_t batt_curr = 0;
    ok = uds_parse_battery_vi(payload_ptr, payload_len, &batt_mv, &batt_curr);
    UDS_TEST_ASSERT(ok && batt_mv == 14200 && batt_curr == 155,
                    "Service 22: Decoded alternator charging 14200 mV (14.2V) and +15.5A");

    /* Discharging drain alert < 11.9V */
    uint8_t d_bat_drain[4] = { 0x2C, 0xEC, 0xFF, 0x88 }; /* 11500 mV, -120 = -12.0A */
    ok = uds_parse_battery_vi(d_bat_drain, 4, &batt_mv, &batt_curr);
    UDS_TEST_ASSERT(ok && batt_mv == 11500 && batt_curr == -120,
                    "Service 22: Decoded battery drain 11500 mV (< 11.9V alert) and -12.0A");

    /* Missing LIN sensor J367: current 0x7FFF */
    uint8_t d_bat_no_j367[4] = { 0x31, 0x38, 0x7F, 0xFF }; /* 12600 mV, 0x7FFF NA */
    ok = uds_parse_battery_vi(d_bat_no_j367, 4, &batt_mv, &batt_curr);
    UDS_TEST_ASSERT(ok && batt_mv == 12600 && batt_curr == UDS_BATTERY_CURRENT_NA,
                    "Service 22: Decoded resting voltage 12600 mV with J367 sensor absent (0x7FFF)");

    /* 4. Intake Air Temp (DID 0xF40F / PID 0x0F) */
    rlen = uds_build_read_did_request(UDS_DID_INTAKE_AIR_TEMP, req, sizeof(req));
    UDS_TEST_ASSERT(rlen == 3 && req[1] == 0xF4 && req[2] == 0x0F,
                    "Service 22: Intake Air Temp DID 0xF40F request matches 0x22 0xF4 0x0F");

    uint8_t resp_iat[4] = { 0x62, 0xF4, 0x0F, 0x41 }; /* 65 - 40 = 25 °C */
    ok = uds_parse_read_did_response(resp_iat, sizeof(resp_iat),
                                     &parsed_did, &payload_ptr, &payload_len);
    int16_t iat = 0;
    ok = ok && uds_parse_intake_temp(payload_ptr, payload_len, &iat);
    UDS_TEST_ASSERT(ok && iat == 25, "Service 22: Decoded ambient intake air temp 25 °C");

    /* 5. Fuel Tank Level in Liters (DID 0x229B / DID 0x028C) */
    rlen = uds_build_read_did_request(UDS_DID_FUEL_LEVEL_PRI, req, sizeof(req));
    UDS_TEST_ASSERT(rlen == 3 && req[1] == 0x22 && req[2] == 0x9B,
                    "Service 22: Fuel Level DID 0x229B request matches 0x22 0x22 0x9B");

    uint8_t resp_fuel_full[5] = { 0x62, 0x22, 0x9B, 0x01, 0xF4 }; /* 500 = 50.0 L */
    ok = uds_parse_read_did_response(resp_fuel_full, sizeof(resp_fuel_full),
                                     &parsed_did, &payload_ptr, &payload_len);
    uint16_t fuel_liters = 0;
    ok = ok && uds_parse_fuel_level(payload_ptr, payload_len, &fuel_liters);
    UDS_TEST_ASSERT(ok && fuel_liters == 500, "Service 22: Decoded full tank 500 (50.0 L)");

    uint8_t d_fuel_reserve[2] = { 0x00, 0x32 }; /* 50 = 5.0 L */
    ok = uds_parse_fuel_level(d_fuel_reserve, 2, &fuel_liters);
    UDS_TEST_ASSERT(ok && fuel_liters == 50, "Service 22: Decoded fuel reserve 50 (5.0 L)");

    /* 6. Edge cases: truncated responses */
    uint8_t trunc_resp[2] = { 0x62, 0x20 };
    ok = uds_parse_read_did_response(trunc_resp, 2, &parsed_did, &payload_ptr, &payload_len);
    UDS_TEST_ASSERT(!ok, "Service 22: Truncated response (< 3 bytes) rejected");

    uint8_t bad_sid_resp[5] = { 0x7F, 0x22, 0x31, 0x00, 0x00 };
    ok = uds_parse_read_did_response(bad_sid_resp, 5, &parsed_did, &payload_ptr, &payload_len);
    UDS_TEST_ASSERT(!ok, "Service 22: Non-0x62 response rejected by DID response parser");
}

/* ========================================================================= */
/* Test Suite 2: Negative Response (0x7F) & Complete NRC Table Validation    */
/* ========================================================================= */

static void test_suite_negative_response_and_nrcs(void) {
    printf("--- Running test_suite_negative_response_and_nrcs ---\n");

    /* 1. Standard NRC 0x31 RequestOutOfRange */
    uint8_t nr_oor[3] = { 0x7F, 0x22, 0x31 };
    uint8_t rej_sid = 0, nrc = 0;
    bool ok = uds_parse_negative_response(nr_oor, sizeof(nr_oor), &rej_sid, &nrc);
    UDS_TEST_ASSERT(ok && rej_sid == 0x22 && nrc == UDS_NRC_REQUEST_OUT_OF_RANGE,
                    "NRC Table: Parsed 0x7F 0x22 0x31 (RequestOutOfRange)");

    /* 2. NRC 0x22 ConditionsNotCorrect */
    uint8_t nr_cnc[3] = { 0x7F, 0x14, 0x22 };
    ok = uds_parse_negative_response(nr_cnc, sizeof(nr_cnc), &rej_sid, &nrc);
    UDS_TEST_ASSERT(ok && rej_sid == 0x14 && nrc == UDS_NRC_CONDITIONS_NOT_CORRECT,
                    "NRC Table: Parsed 0x7F 0x14 0x22 (ConditionsNotCorrect for Clear DTC)");

    /* 3. NRC 0x78 ResponsePending */
    uint8_t nr_rp[3] = { 0x7F, 0x22, 0x78 };
    ok = uds_parse_negative_response(nr_rp, sizeof(nr_rp), &rej_sid, &nrc);
    UDS_TEST_ASSERT(ok && rej_sid == 0x22 && nrc == UDS_NRC_RESPONSE_PENDING,
                    "NRC Table: Parsed 0x7F 0x22 0x78 (ResponsePending)");

    /* 4. Complete NRC Table validation (0x10..0x93) */
    const uint8_t all_nrcs[] = {
        UDS_NRC_GENERAL_REJECT,
        UDS_NRC_SERVICE_NOT_SUPPORTED,
        UDS_NRC_SUBFUNCTION_NOT_SUPPORTED,
        UDS_NRC_INCORRECT_MESSAGE_LENGTH,
        UDS_NRC_RESPONSE_TOO_LONG,
        UDS_NRC_BUSY_REPEAT_REQUEST,
        UDS_NRC_CONDITIONS_NOT_CORRECT,
        UDS_NRC_REQUEST_SEQUENCE_ERROR,
        UDS_NRC_NO_RESPONSE_FROM_SUBNET_COMPONENT,
        UDS_NRC_FAILURE_PREVENTS_EXECUTION,
        UDS_NRC_REQUEST_OUT_OF_RANGE,
        UDS_NRC_SECURITY_ACCESS_DENIED,
        UDS_NRC_INVALID_KEY,
        UDS_NRC_EXCEED_NUMBER_OF_ATTEMPTS,
        UDS_NRC_REQUIRED_TIME_DELAY_NOT_EXPIRED,
        UDS_NRC_UPLOAD_DOWNLOAD_NOT_ACCEPTED,
        UDS_NRC_TRANSFER_DATA_SUSPENDED,
        UDS_NRC_GENERAL_PROGRAMMING_FAILURE,
        UDS_NRC_WRONG_BLOCK_SEQUENCE_COUNTER,
        UDS_NRC_RESPONSE_PENDING,
        UDS_NRC_SUBFUNCTION_NOT_SUPPORTED_IN_SESSION,
        UDS_NRC_SERVICE_NOT_SUPPORTED_IN_SESSION,
        UDS_NRC_RPM_TOO_HIGH,
        UDS_NRC_RPM_TOO_LOW,
        UDS_NRC_ENGINE_IS_RUNNING,
        UDS_NRC_ENGINE_IS_NOT_RUNNING,
        UDS_NRC_ENGINE_RUN_TIME_TOO_LOW,
        UDS_NRC_TEMPERATURE_TOO_HIGH,
        UDS_NRC_TEMPERATURE_TOO_LOW,
        UDS_NRC_VEHICLE_SPEED_TOO_HIGH,
        UDS_NRC_VEHICLE_SPEED_TOO_LOW,
        UDS_NRC_THROTTLE_PEDAL_TOO_HIGH,
        UDS_NRC_THROTTLE_PEDAL_TOO_LOW,
        UDS_NRC_TRANSMISSION_RANGE_NOT_IN_NEUTRAL,
        UDS_NRC_TRANSMISSION_RANGE_NOT_IN_GEAR,
        UDS_NRC_BRAKE_SWITCH_NOT_CLOSED,
        UDS_NRC_SHIFTER_LEVER_NOT_IN_PARK,
        UDS_NRC_VOLTAGE_TOO_HIGH,
        UDS_NRC_VOLTAGE_TOO_LOW
    };
    size_t nrc_count = sizeof(all_nrcs) / sizeof(all_nrcs[0]);
    bool all_strings_valid = true;
    for (size_t i = 0; i < nrc_count; i++) {
        const char *mnemonic = uds_nrc_to_string(all_nrcs[i]);
        const char *desc = uds_nrc_get_description(all_nrcs[i]);
        if (!mnemonic || strcmp(mnemonic, "UnknownNRC") == 0 || !desc) {
            all_strings_valid = false;
            break;
        }
    }
    UDS_TEST_ASSERT(all_strings_valid && nrc_count == 39,
                    "NRC Table: All 39 ISO 14229-1 NRC codes have valid strings and descriptions");

    /* Truncated negative response (< 3 bytes) rejected */
    uint8_t nr_trunc[2] = { 0x7F, 0x22 };
    ok = uds_parse_negative_response(nr_trunc, 2, &rej_sid, &nrc);
    UDS_TEST_ASSERT(!ok, "NRC Table: Truncated negative response frame (< 3 bytes) rejected");
}

/* ========================================================================= */
/* Test Suite 3: NRC 0x78 (ResponsePending) Client FSM Timer Extension       */
/* ========================================================================= */

static void test_suite_nrc_0x78_timer_extension(void) {
    printf("--- Running test_suite_nrc_0x78_timer_extension ---\n");

    uds_client_t client;
    uds_client_config_t cfg = {
        .request_can_id     = 0x7E0,
        .response_can_id    = 0x7E8,
        .p2_timeout_us      = 150000ULL,   /* 150 ms standard P2 */
        .p2_star_timeout_us = 2000000ULL   /* 2000 ms extended P2* */
    };

    /* Case A: Standard P2 timeout without NRC 0x78 */
    uds_status_t st = uds_client_init(&client, &cfg, NULL);
    UDS_TEST_ASSERT(st == UDS_STATUS_OK, "Client FSM: Initialized successfully");

    uint64_t t0 = 1000000ULL;
    st = uds_client_request_did(&client, 0x202F, t0);
    UDS_TEST_ASSERT(st == UDS_STATUS_OK && client.state == UDS_CLIENT_STATE_AWAITING_RESP,
                    "Client FSM: Initiated request for DID 0x202F, state is AWAITING_RESP");

    /* Poll at t0 + 100 ms (< 150 ms): should still be waiting */
    st = uds_client_poll(&client, t0 + 100000ULL);
    UDS_TEST_ASSERT(st == UDS_STATUS_BUSY && client.state == UDS_CLIENT_STATE_AWAITING_RESP,
                    "Client FSM: At 100 ms (< P2), client is still waiting (BUSY)");

    /* Poll at t0 + 160 ms (> 150 ms P2 timeout): should timeout */
    st = uds_client_poll(&client, t0 + 160000ULL);
    UDS_TEST_ASSERT(st == UDS_STATUS_TIMEOUT && client.state == UDS_CLIENT_STATE_ERROR,
                    "Client FSM: At 160 ms (> P2), client correctly timed out with UDS_STATUS_TIMEOUT");

    /* Case B: NRC 0x78 (ResponsePending) received at 80 ms */
    uds_client_reset(&client);
    t0 = 2000000ULL;
    st = uds_client_request_did(&client, 0x202F, t0);
    UDS_TEST_ASSERT(client.state == UDS_CLIENT_STATE_AWAITING_RESP,
                    "Client FSM: Restarted request for DID 0x202F");

    /* Feed NRC 0x78 frame at 80 ms */
    uint8_t nr_78[3] = { 0x7F, 0x22, 0x78 };
    st = uds_client_process_response(&client, nr_78, sizeof(nr_78), t0 + 80000ULL);
    UDS_TEST_ASSERT(st == UDS_STATUS_BUSY && client.state == UDS_CLIENT_STATE_RESP_PENDING,
                    "Client FSM: NRC 0x78 received, state changed to RESP_PENDING");
    UDS_TEST_ASSERT(client.current_timeout_us == 2000000ULL && client.p2_star_count == 1,
                    "Client FSM: Timeout extended to P2* (2000 ms), p2_star_count is 1");

    /* Poll at t0 + 300 ms (> standard 150 ms, but well within 2000 ms P2*) */
    st = uds_client_poll(&client, t0 + 300000ULL);
    UDS_TEST_ASSERT(st == UDS_STATUS_BUSY && client.state == UDS_CLIENT_STATE_RESP_PENDING,
                    "Client FSM: At 300 ms (> standard P2), client did NOT timeout due to P2* extension");

    /* Poll at t0 + 1000 ms (1.0 s) */
    st = uds_client_poll(&client, t0 + 1000000ULL);
    UDS_TEST_ASSERT(st == UDS_STATUS_BUSY && client.state == UDS_CLIENT_STATE_RESP_PENDING,
                    "Client FSM: At 1000 ms, client still actively waiting for slow ECU");

    /* ECU delivers final positive response at t0 + 1200 ms */
    uint8_t final_resp[5] = { 0x62, 0x20, 0x2F, 0x00, 0x73 }; /* 75 °C */
    st = uds_client_process_response(&client, final_resp, sizeof(final_resp), t0 + 1200000ULL);
    UDS_TEST_ASSERT(st == UDS_STATUS_OK && client.state == UDS_CLIENT_STATE_RESP_RECEIVED,
                    "Client FSM: Final 0x62 response processed cleanly after NRC 0x78 wait");
    UDS_TEST_ASSERT(client.telemetry.oil_temp_c == 75 && client.telemetry.valid_flags[0] == true,
                    "Client FSM: Decoded oil temp 75 °C updated in telemetry");

    /* Case C: P2* timeout expiration */
    uds_client_reset(&client);
    t0 = 5000000ULL;
    uds_client_request_did(&client, 0x202F, t0);
    uds_client_process_response(&client, nr_78, sizeof(nr_78), t0 + 50000ULL);
    /* Poll at t0 + 50ms + 2050ms (> P2* 2000 ms) */
    st = uds_client_poll(&client, t0 + 50000ULL + 2050000ULL);
    UDS_TEST_ASSERT(st == UDS_STATUS_TIMEOUT && client.state == UDS_CLIENT_STATE_ERROR,
                    "Client FSM: P2* timeout correctly triggered when slow ECU never responded");
}

/* ========================================================================= */
/* Test Suite 4: Service 0x19 ReadDTCInformation & 5-Char DTC Formatter      */
/* ========================================================================= */

static void test_suite_service_19_dtc(void) {
    printf("--- Running test_suite_service_19_dtc ---\n");

    /* 1. Request building */
    uint8_t req[8];
    uint16_t rlen = uds_build_read_dtc_request(UDS_DTC_STATUS_MASK_CONFIRMED, req, sizeof(req));
    UDS_TEST_ASSERT(rlen == 3 && req[0] == 0x19 && req[1] == 0x02 && req[2] == 0x08,
                    "Service 19: Request built: SID 0x19, Subfunction 0x02, Mask 0x08");

    /* 2. Response parsing: empty response */
    uint8_t resp_empty[3] = { 0x59, 0x02, 0x2F };
    uint32_t dtcs[8];
    uint8_t statuses[8];
    uint16_t count = uds_parse_read_dtc_response(resp_empty, sizeof(resp_empty), dtcs, statuses, 8);
    UDS_TEST_ASSERT(count == 0, "Service 19: Empty fault memory parsed as 0 DTCs");

    /* 3. Response parsing: multi-fault memory (P0300, P0118, C0031) */
    uint8_t resp_faults[15] = {
        0x59, 0x02, 0x2F,                     /* Header: SID, Subfunc, AvailMask */
        0x03, 0x00, 0x00, 0x2F,               /* Fault 1: P0300, status 0x2F */
        0x01, 0x18, 0x16, 0x27,               /* Fault 2: P0118-16, status 0x27 */
        0x40, 0x31, 0x29, 0x08                /* Fault 3: C0031-29, status 0x08 */
    };
    count = uds_parse_read_dtc_response(resp_faults, sizeof(resp_faults), dtcs, statuses, 8);
    UDS_TEST_ASSERT(count == 3, "Service 19: Successfully parsed 3 DTC records");
    UDS_TEST_ASSERT(dtcs[0] == 0x030000 && statuses[0] == 0x2F, "Service 19: DTC 1 raw is 0x030000, status 0x2F");
    UDS_TEST_ASSERT(dtcs[1] == 0x011816 && statuses[1] == 0x27, "Service 19: DTC 2 raw is 0x011816, status 0x27");
    UDS_TEST_ASSERT(dtcs[2] == 0x403129 && statuses[2] == 0x08, "Service 19: DTC 3 raw is 0x403129, status 0x08");

    /* 4. Structured entry parser */
    uds_dtc_entry_t entries[4];
    uint8_t avail_mask = 0;
    count = uds_parse_dtc_entries(resp_faults, sizeof(resp_faults), entries, 4, &avail_mask);
    UDS_TEST_ASSERT(count == 3 && avail_mask == 0x2F, "Service 19: Structured parser parsed 3 entries with avail_mask 0x2F");
    UDS_TEST_ASSERT(strcmp(entries[0].obd_code, "P0300") == 0, "Service 19: Entry 0 formatted code is 'P0300'");
    UDS_TEST_ASSERT(strcmp(entries[1].obd_code, "P0118") == 0 && entries[1].failure_type == 0x16,
                    "Service 19: Entry 1 formatted code is 'P0118', FTB is 0x16");
    UDS_TEST_ASSERT(strcmp(entries[2].obd_code, "C0031") == 0 && entries[2].failure_type == 0x29,
                    "Service 19: Entry 2 formatted code is 'C0031', FTB is 0x29");

    /* 5. 5-character Alphanumeric DTC code formatter exhaustive verification */
    char s[6];

    /* Powertrain P0300 (Random/Multiple Cylinder Misfire Detected) */
    uds_format_dtc(0x030000, s);
    UDS_TEST_ASSERT(strcmp(s, "P0300") == 0, "DTC Formatter: 0x030000 -> 'P0300'");

    /* Powertrain P0118 (Engine Coolant Temperature Circuit High) */
    uds_format_dtc(0x011800, s);
    UDS_TEST_ASSERT(strcmp(s, "P0118") == 0, "DTC Formatter: 0x011800 -> 'P0118'");

    /* Chassis C0031 (Left Front Wheel Speed Sensor) */
    uds_format_dtc(0x403100, s);
    UDS_TEST_ASSERT(strcmp(s, "C0031") == 0, "DTC Formatter: 0x403100 -> 'C0031'");

    /* Body B0100 (Electronic Frontal Sensor) */
    uds_format_dtc(0x810000, s);
    UDS_TEST_ASSERT(strcmp(s, "B0100") == 0, "DTC Formatter: 0x810000 -> 'B0100'");

    /* Network U0100 (Lost Communication with ECM/PCM) */
    uds_format_dtc(0xC10000, s);
    UDS_TEST_ASSERT(strcmp(s, "U0100") == 0, "DTC Formatter: 0xC10000 -> 'U0100'");

    /* Powertrain P2015 (Intake Manifold Runner Position Sensor Range/Performance) */
    uds_format_dtc(0x201500, s);
    UDS_TEST_ASSERT(strcmp(s, "P2015") == 0, "DTC Formatter: 0x201500 -> 'P2015'");

    /* Powertrain P1234 (Manufacturer specific) */
    uds_format_dtc(0x123400, s);
    UDS_TEST_ASSERT(strcmp(s, "P1234") == 0, "DTC Formatter: 0x123400 -> 'P1234'");

    /* Chassis C2001 */
    uds_format_dtc(0x600100, s);
    UDS_TEST_ASSERT(strcmp(s, "C2001") == 0, "DTC Formatter: 0x600100 -> 'C2001'");

    /* Formatter with FTB (e.g. P0118-16) */
    char s_ftb[9];
    bool ok_ftb = uds_dtc_format_with_ftb(0x011816, s_ftb);
    UDS_TEST_ASSERT(ok_ftb && strcmp(s_ftb, "P0118-16") == 0, "DTC Formatter: 0x011816 -> 'P0118-16'");
}

/* ========================================================================= */
/* Test Suite 5: Service 0x14 ClearDiagnosticInformation                     */
/* ========================================================================= */

static void test_suite_service_14_clear(void) {
    printf("--- Running test_suite_service_14_clear ---\n");

    /* 1. Build AllGroups request (0xFFFFFF) */
    uint8_t req[8];
    uint16_t rlen = uds_build_clear_dtc_request(UDS_CLEAR_DTC_ALL_GROUPS, req, sizeof(req));
    UDS_TEST_ASSERT(rlen == 4 && req[0] == 0x14 && req[1] == 0xFF && req[2] == 0xFF && req[3] == 0xFF,
                    "Service 14: Clear AllGroups request is 0x14 0xFF 0xFF 0xFF");

    /* 2. Build Powertrain request (0xFFFF33) */
    rlen = uds_build_clear_dtc_request(UDS_CLEAR_DTC_POWERTRAIN, req, sizeof(req));
    UDS_TEST_ASSERT(rlen == 4 && req[0] == 0x14 && req[3] == 0x33,
                    "Service 14: Clear Powertrain group request ends with 0x33");

    /* 3. Positive response 0x54 */
    uint8_t resp_pos[1] = { 0x54 };
    bool ok = uds_parse_clear_dtc_response(resp_pos, sizeof(resp_pos));
    UDS_TEST_ASSERT(ok, "Service 14: Positive response 0x54 verified");

    /* 4. Negative response NRC 0x22 (ConditionsNotCorrect, e.g. RPM > 0) */
    uint8_t resp_nrc[3] = { 0x7F, 0x14, 0x22 };
    uint8_t rej_sid = 0, nrc = 0;
    ok = uds_parse_negative_response(resp_nrc, sizeof(resp_nrc), &rej_sid, &nrc);
    UDS_TEST_ASSERT(ok && rej_sid == 0x14 && nrc == UDS_NRC_CONDITIONS_NOT_CORRECT,
                    "Service 14: Engine running rejection (NRC 0x22 ConditionsNotCorrect) parsed");

    /* 5. Reject invalid responses */
    uint8_t resp_invalid[1] = { 0x62 };
    ok = uds_parse_clear_dtc_response(resp_invalid, 1);
    UDS_TEST_ASSERT(!ok, "Service 14: Non-0x54 response rejected");
}

/* ========================================================================= */
/* Test Suite 6: Telemetry Integration & Validity Mapping                    */
/* ========================================================================= */

static void test_suite_telemetry_integration(void) {
    printf("--- Running test_suite_telemetry_integration ---\n");

    vehicle_telemetry_t telem;
    uds_telemetry_init(&telem);

    for (int i = 0; i < 6; i++) {
        UDS_TEST_ASSERT(!telem.valid_flags[i], "Telemetry: Initial valid_flags are false");
    }

    uint32_t ts_ms = 123456;

    /* Update Oil Temp (0x202F) */
    uint8_t d_oil[2] = { 0x00, 0x73 }; /* 75 °C */
    bool ok = uds_telemetry_update_from_did(&telem, UDS_DID_OIL_TEMP, d_oil, 2, ts_ms);
    UDS_TEST_ASSERT(ok && telem.oil_temp_c == 75 && telem.valid_flags[0] && telem.last_update_ms[0] == ts_ms,
                    "Telemetry: Oil Temp 75 °C updated with valid flag and timestamp");

    /* Update Coolant Temp (0xF405) */
    uint8_t d_coolant[1] = { 0x82 }; /* 90 °C */
    ok = uds_telemetry_update_from_did(&telem, UDS_DID_COOLANT_TEMP, d_coolant, 1, ts_ms + 10);
    UDS_TEST_ASSERT(ok && telem.coolant_temp_c == 90 && telem.valid_flags[1],
                    "Telemetry: Coolant Temp 90 °C updated with valid flag");

    /* Update Battery Status (0x2012) */
    uint8_t d_bat[4] = { 0x37, 0x78, 0x00, 0x9B }; /* 14.2V, +15.5A */
    ok = uds_telemetry_update_from_did(&telem, UDS_DID_BATTERY_VI, d_bat, 4, ts_ms + 20);
    UDS_TEST_ASSERT(ok && telem.battery_mv == 14200 && telem.battery_current_01a == 155,
                    "Telemetry: Battery V&I updated with 14200 mV and +15.5 A");
    UDS_TEST_ASSERT(telem.valid_flags[2] && telem.valid_flags[3],
                    "Telemetry: Both battery voltage and current validity flags set");

    /* Update Intake Air Temp (0xF40F) */
    uint8_t d_iat[1] = { 0x41 }; /* 25 °C */
    ok = uds_telemetry_update_from_did(&telem, UDS_DID_INTAKE_AIR_TEMP, d_iat, 1, ts_ms + 30);
    UDS_TEST_ASSERT(ok && telem.intake_temp_c == 25 && telem.valid_flags[4],
                    "Telemetry: Intake Air Temp 25 °C updated with valid flag");

    /* Update Fuel Level (0x229B) */
    uint8_t d_fuel[2] = { 0x01, 0xF4 }; /* 50.0 L */
    ok = uds_telemetry_update_from_did(&telem, UDS_DID_FUEL_LEVEL_PRI, d_fuel, 2, ts_ms + 40);
    UDS_TEST_ASSERT(ok && telem.fuel_liters_01l == 500 && telem.valid_flags[5],
                    "Telemetry: Fuel Level 50.0 L updated with valid flag");
}

/* ========================================================================= */
/* Test Suite 7: Full Stack CAN -> ISO-TP -> UDS Client Pipeline             */
/* ========================================================================= */

static void test_suite_full_stack_pipeline(void) {
    printf("--- Running test_suite_full_stack_pipeline ---\n");

    test_bus_t bus;
    test_bus_init(&bus);

    /* 1. Setup ISO-TP Link for tester client */
    isotp_link_t tester_link;
    uint8_t tester_tx_buf[512];
    uint8_t tester_rx_buf[512];
    isotp_status_t ist = isotp_init(&tester_link, UDS_CAN_ID_TESTER_REQ, UDS_CAN_ID_ECU_RESP,
                                    tester_tx_buf, sizeof(tester_tx_buf),
                                    tester_rx_buf, sizeof(tester_rx_buf));
    UDS_TEST_ASSERT(ist == ISOTP_OK, "Full Stack: Tester ISO-TP link initialized");

    /* 2. Setup UDS client */
    uds_client_t client;
    uds_status_t ust = uds_client_init(&client, NULL, &tester_link);
    UDS_TEST_ASSERT(ust == UDS_STATUS_OK, "Full Stack: UDS client initialized with ISO-TP link");

    /* 3. Send UDS request for Oil Temp (DID 0x202F) */
    uint64_t now_us = 10000000ULL;
    ust = uds_client_request_did(&client, UDS_DID_OIL_TEMP, now_us);
    UDS_TEST_ASSERT(ust == UDS_STATUS_OK, "Full Stack: UDS request for DID 0x202F enqueued in ISO-TP");

    /* 4. Drive ISO-TP polling to transmit CAN frame */
    isotp_poll(&tester_link, now_us, test_bus_send_cb, &bus);

    /* Verify frame was placed on virtual CAN bus */
    can_frame_t tx_frame;
    bool has_frame = test_bus_pop(&bus, &tx_frame);
    UDS_TEST_ASSERT(has_frame && can_frame_get_raw_id(&tx_frame) == UDS_CAN_ID_TESTER_REQ,
                    "Full Stack: Tester transmitted CAN frame on ID 0x7E0");
    UDS_TEST_ASSERT(tx_frame.data[0] == 0x03 && tx_frame.data[1] == 0x22 &&
                    tx_frame.data[2] == 0x20 && tx_frame.data[3] == 0x2F,
                    "Full Stack: Transmitted payload is Single Frame 0x22 0x20 0x2F");

    /* 5. Simulate ECU responding with 0x7E8 Single Frame: 0x05 0x62 0x20 0x2F 0x00 0x73 */
    can_frame_t ecu_resp_frame;
    uint8_t ecu_data[8] = { 0x05, 0x62, 0x20, 0x2F, 0x00, 0x73, 0x00, 0x00 };
    can_frame_init(&ecu_resp_frame, UDS_CAN_ID_ECU_RESP, ecu_data, 8, now_us + 12000ULL);

    /* 6. Feed ECU response into tester ISO-TP link */
    isotp_on_can_frame(&tester_link, &ecu_resp_frame);

    /* 7. Poll UDS client at turnaround time (12 ms later) */
    now_us += 12000ULL;
    ust = uds_client_poll(&client, now_us);
    UDS_TEST_ASSERT(ust == UDS_STATUS_OK && client.state == UDS_CLIENT_STATE_RESP_RECEIVED,
                    "Full Stack: Client received and completed response, state is RESP_RECEIVED");
    UDS_TEST_ASSERT(client.telemetry.oil_temp_c == 75,
                    "Full Stack: Telemetry oil temp verified at 75 °C via ISO-TP transport");
}

/* ========================================================================= */
/* Test Suite 8: Sample MQB Dump Replay Verification                      */
/* ========================================================================= */

static void test_suite_real_dump_replay(void) {
    printf("--- Running test_suite_real_dump_replay ---\n");

    can_dump_buffer_t dump;

    const char *dump_path = "sim/dumps/octavia_mqb_sample.log";
    int loaded = can_dump_load_file(dump_path, &dump);
    UDS_TEST_ASSERT(loaded > 0, "Dump Replay: Loaded octavia_mqb_sample.log");

    uds_client_t client;
    uds_client_init(&client, NULL, NULL);

    bool verified_coolant = false;
    bool verified_oil = false;
    bool verified_boost = false;

    for (size_t i = 0; i < dump.count; i++) {
        can_frame_t *f = &dump.frames[i];
        uint32_t id = can_frame_get_raw_id(f);

        if (id == UDS_CAN_ID_ECU_RESP) {
            uint8_t pci = f->data[0];

            /* Single Frame ISO-TP reception */
            if ((pci & 0xF0) == 0x00) {
                uint8_t pci_len = pci & 0x0F;
                const uint8_t *payload = &f->data[1];

                /* Line 15: OBD Coolant Temp response 0x41 0x05 0x82 */
                if (payload[0] == OBD_SID_CURRENT_DATA_RESP && payload[1] == OBD_PID_COOLANT_TEMP) {
                    int16_t c_temp = 0;
                    if (uds_parse_coolant_temp(&payload[2], pci_len - 2, &c_temp)) {
                        UDS_TEST_ASSERT(c_temp == 90, "Dump Replay: Replayed Coolant Temp 90 °C (dump line 15)");
                        client.telemetry.coolant_temp_c = c_temp;
                        client.telemetry.valid_flags[1] = true;
                        verified_coolant = true;
                    }
                }

                /* Line 18: UDS Oil Temp response 0x62 0x20 0x2F 0x00 0x73 */
                if (payload[0] == UDS_SID_READ_DID_RESP) {
                    uint16_t did = 0;
                    const uint8_t *did_data = NULL;
                    uint16_t did_len = 0;
                    if (uds_parse_read_did_response(payload, pci_len, &did, &did_data, &did_len)) {
                        if (did == UDS_DID_OIL_TEMP) {
                            int16_t o_temp = 0;
                            if (uds_parse_oil_temp(did_data, did_len, &o_temp)) {
                                UDS_TEST_ASSERT(o_temp == 75, "Dump Replay: Replayed Oil Temp 75 °C (dump line 18)");
                                client.telemetry.oil_temp_c = o_temp;
                                client.telemetry.valid_flags[0] = true;
                                verified_oil = true;
                            }
                        } else if (did == UDS_DID_BOOST_PRESSURE) {
                            uint16_t boost = ((uint16_t)did_data[0] << 8) | did_data[1];
                            UDS_TEST_ASSERT(boost == 2040, "Dump Replay: Replayed Boost Pressure 2040 mbar (dump line 21)");
                            verified_boost = true;
                        }
                    }
                }
            }
        }
    }

    UDS_TEST_ASSERT(verified_coolant && verified_oil && verified_boost,
                    "Dump Replay: Successfully verified all diagnostic frames from sample log dump");
}

/* ========================================================================= */
/* Main Entry Point                                                          */
/* ========================================================================= */

int main(void) {
    printf("=================================================================\n");
    printf("   ŠKODA OCTAVIA A7 1.6 MPI CWVA UDS & OBD-II CLIENT UNIT TESTS   \n");
    printf("   Pure C17 Standard | ISO 14229 / SAE J1979 | Zero Malloc       \n");
    printf("=================================================================\n");

    test_suite_service_22_dids();
    test_suite_negative_response_and_nrcs();
    test_suite_nrc_0x78_timer_extension();
    test_suite_service_19_dtc();
    test_suite_service_14_clear();
    test_suite_telemetry_integration();
    test_suite_full_stack_pipeline();
    test_suite_real_dump_replay();

    printf("\n=================================================================\n");
    printf(" TEST RESULTS: %d / %d PASSED\n", g_tests_passed, g_tests_run);
    printf("=================================================================\n");

    if (g_tests_passed == g_tests_run && g_tests_run > 0) {
        printf("ALL UDS TESTS PASSED CLEANLY WITH EXIT CODE 0.\n");
        return 0;
    } else {
        printf("TEST FAILURES DETECTED!\n");
        return 1;
    }
}
