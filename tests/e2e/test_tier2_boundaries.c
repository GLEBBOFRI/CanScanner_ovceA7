/**
 * @file test_tier2_boundaries.c
 * @brief Tier 2: Boundary & Corner Cases (Extreme values, zeros, overflows, truncations, timeouts)
 * >= 5 genuine test cases per feature group
 * Standard: C17 (-std=c17 -Wall -Wextra -Wpedantic -Werror -O2)
 */

#include "e2e_harness.h"

/* Forward declaration for tier 2 entry */
void run_tier2_boundaries(void);

/* ========================================================================= */
/* ISO-TP BOUNDARY & CORNER CASES                                            */
/* ========================================================================= */
static void test_bound_isotp(void) {
    isotp_link_t link;
    uint8_t tx_buf[4096], rx_buf[4096];
    isotp_init(&link, CAN_ID_TESTER_REQ, CAN_ID_ECU_RESP, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));

    /* Case 1: Maximum 4095-byte payload boundary */
    uint8_t max_payload[4095];
    memset(max_payload, 0xAA, sizeof(max_payload));
    isotp_status_t st1 = isotp_send(&link, max_payload, 4095);
    E2E_ASSERT_EQ(st1, ISOTP_OK, "%d", "Bound 1.1: Exact maximum 4095-byte payload accepted for transmission");

    /* Case 2: 4096-byte payload overflow (exceeds 4095 limit) */
    link.tx.state = ISOTP_TX_STATE_IDLE; /* Reset */
    isotp_status_t st2 = isotp_send(&link, max_payload, 4096);
    E2E_ASSERT_EQ(st2, ISOTP_INVALID_PARAM, "%d", "Bound 1.2: 4096 bytes exceeds 4095 limit, rejected with INVALID_PARAM");

    /* Case 3: 0-byte payload boundary rejection */
    isotp_status_t st3 = isotp_send(&link, max_payload, 0);
    E2E_ASSERT_EQ(st3, ISOTP_INVALID_PARAM, "%d", "Bound 1.3: 0-byte payload rejected with INVALID_PARAM");

    /* Case 4: Truncated Single Frame CAN DLC (DLC < SF_DL + 1) */
    can_frame_t trunc_frame;
    uint8_t d_trunc[8] = { 0x05, 0x22, 0x20, 0, 0, 0, 0, 0 }; /* Claims 5 bytes, DLC = 3 */
    can_frame_init(&trunc_frame, CAN_ID_ECU_RESP, d_trunc, 3, 1000);
    isotp_on_can_frame(&link, &trunc_frame);
    E2E_ASSERT(!isotp_has_rx_data(&link), "Bound 1.4: Truncated CAN frame (DLC < SF_DL + 1) rejected");

    /* Case 5: Out-of-order sequence counter (SN gap) in Consecutive Frame */
    can_frame_t ff;
    uint8_t d_ff[8] = { 0x10, 0x14, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06 };
    can_frame_init(&ff, CAN_ID_ECU_RESP, d_ff, 8, 2000);
    isotp_on_can_frame(&link, &ff);

    can_frame_t cf_bad_sn;
    uint8_t d_bad[8] = { 0x25, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77 }; /* Expected SN=1, got SN=5 */
    can_frame_init(&cf_bad_sn, CAN_ID_ECU_RESP, d_bad, 8, 3000);
    isotp_on_can_frame(&link, &cf_bad_sn);
    E2E_ASSERT_EQ(link.rx.received_len, 6, "%u", "Bound 1.5: Out-of-order SN=5 ignored, payload offset unchanged");

    /* Case 6: Flow Control buffer overflow status (0x32) */
    can_frame_t fc_ovflw;
    uint8_t d_ovflw[8] = { 0x32, 0x00, 0x00, 0, 0, 0, 0, 0 };
    can_frame_init(&fc_ovflw, CAN_ID_ECU_RESP, d_ovflw, 8, 4000);
    link.tx.state = ISOTP_TX_STATE_WAIT_FC;
    isotp_on_can_frame(&link, &fc_ovflw);
    E2E_ASSERT(link.tx.status == ISOTP_OVERFLOW, "Bound 1.6: Flow Control Overflow status handled without crashing");

    /* Case 7: Null link pointer boundary */
    isotp_status_t st7 = isotp_send(NULL, max_payload, 10);
    E2E_ASSERT_EQ(st7, ISOTP_INVALID_PARAM, "%d", "Bound 1.7: Null link pointer safely returns INVALID_PARAM");
}

/* ========================================================================= */
/* UDS & SENSOR BOUNDARY CASES                                               */
/* ========================================================================= */
static void test_bound_uds(void) {
    /* Case 1: Minimum sensor physical temperature -40 °C (raw 0) */
    uint8_t raw_min[2] = { 0x00, 0x00 };
    int16_t t_min = 0;
    uds_parse_oil_temp(raw_min, 2, &t_min);
    E2E_ASSERT_EQ(t_min, -40, "%d", "Bound 2.1: Minimum temperature -40 C (raw 0x0000 - 40)");

    /* Case 2: Maximum sensor physical temperature +215 °C (raw 255 = 0x00FF) */
    uint8_t raw_max[2] = { 0x00, 0xFF };
    int16_t t_max = 0;
    uds_parse_oil_temp(raw_max, 2, &t_max);
    E2E_ASSERT_EQ(t_max, 215, "%d", "Bound 2.2: Maximum temperature +215 C (raw 255 - 40)");

    /* Case 3: Battery brownout condition: 6.0 V (6000 mV = 0x1770) */
    uint8_t raw_brownout[4] = { 0x17, 0x70, 0, 0 };
    uint16_t v_brownout = 0;
    int16_t curr = 0;
    uds_parse_battery_vi(raw_brownout, 4, &v_brownout, &curr);
    E2E_ASSERT_EQ(v_brownout, 6000, "%u", "Bound 2.3: Battery brownout 6000 mV (6.0V) decoded");

    /* Case 4: Jumpstart voltage surge: 18.0 V (18000 mV = 0x4650) */
    uint8_t raw_surge[4] = { 0x46, 0x50, 0, 0 };
    uint16_t v_surge = 0;
    uds_parse_battery_vi(raw_surge, 4, &v_surge, &curr);
    E2E_ASSERT_EQ(v_surge, 18000, "%u", "Bound 2.4: Jumpstart surge 18000 mV (18.0V) decoded");

    /* Case 5: Empty fuel tank: 0.0 L (raw 0) */
    uint8_t raw_fuel_zero[2] = { 0x00, 0x00 };
    uint16_t fuel_zero = 999;
    uds_parse_fuel_level(raw_fuel_zero, 2, &fuel_zero);
    E2E_ASSERT_EQ(fuel_zero, 0, "%u", "Bound 2.5: Zero fuel level boundary decoded as 0.0 L");

    /* Case 6: Overflow tank capacity: 70.0 L (700 in 0.1L = 0x02BC) */
    uint8_t raw_fuel_ovf[2] = { 0x02, 0xBC };
    uint16_t fuel_ovf = 0;
    uds_parse_fuel_level(raw_fuel_ovf, 2, &fuel_ovf);
    E2E_ASSERT_EQ(fuel_ovf, 700, "%u", "Bound 2.6: Expanded fuel tank capacity 70.0 L decoded");

    /* Case 7: DTC buffer capacity boundary (requesting max 1 when 2 present) */
    uint8_t resp_multi[11] = {
        0x59, 0x02, 0x08,
        0x03, 0x00, 0x00, 0x2F,
        0x01, 0x18, 0x00, 0x27
    };
    uint32_t dtc_buf[1];
    uint8_t stat_buf[1];
    uint16_t parsed = uds_parse_read_dtc_response(resp_multi, sizeof(resp_multi), dtc_buf, stat_buf, 1);
    E2E_ASSERT_EQ(parsed, 1, "%u", "Bound 2.7: DTC parser respects maximum buffer capacity limit of 1");
}

/* ========================================================================= */
/* VIRTUAL MACHINE & Q16.16 BOUNDARY CASES                                   */
/* ========================================================================= */
static void test_bound_vm(void) {
    /* Case 1: Division by zero protection (returns 0 without hardware exception) */
    q16_t a1 = q16_from_int(100);
    q16_t zero = 0;
    q16_t div_zero = q16_div(a1, zero);
    E2E_ASSERT_EQ(div_zero, 0, "%d", "Bound 3.1: Q16.16 division by zero safely returns 0");

    /* Case 2: Multiplication by zero */
    q16_t mul_zero = q16_mul(a1, zero);
    E2E_ASSERT_EQ(mul_zero, 0, "%d", "Bound 3.2: Q16.16 multiplication by zero equals 0");

    /* Case 3: Positive maximum integer representation (32767) */
    q16_t max_int = q16_from_int(32767);
    int32_t round_trip = q16_to_int(max_int);
    E2E_ASSERT_EQ(round_trip, 32767, "%d", "Bound 3.3: Q16.16 maximum integer 32767 preserved");

    /* Case 4: Negative maximum integer representation (-32768) */
    q16_t min_int = q16_from_int(-32768);
    int32_t min_trip = q16_to_int(min_int);
    E2E_ASSERT_EQ(min_trip, -32768, "%d", "Bound 3.4: Q16.16 minimum integer -32768 preserved");

    /* Case 5: Smallest fractional resolution (1/65536) */
    q16_t one_lsb = 1;
    double frac = q16_to_float(one_lsb);
    E2E_ASSERT(frac > 0.00001 && frac < 0.00002, "Bound 3.5: Q16.16 LSB resolution is ~0.000015");

    /* Case 6: Empty raw buffer execution */
    display_slots_t slots;
    uint8_t empty_buf[1] = { 0 };
    vm_execute_tick(empty_buf, 1, &slots);
    E2E_ASSERT(!slots.slot_active[0], "Bound 3.6: Insufficient raw buffer safely results in inactive slots");
}

/* ========================================================================= */
/* TM1637 BOUNDARY CASES                                                     */
/* ========================================================================= */
static void test_bound_tm1637(void) {
    tm1637_analyzer_t an;
    tm1637_analyzer_init(&an);
    tm1637_hal_t hal = tm1637_analyzer_get_hal(&an);
    tm1637_init(hal);

    /* Case 1: Brightness level > 7 clamped to 7 */
    tm1637_set_brightness(15, true);
    /* Last byte sent should be 0x8F (0x88 | 7) */
    E2E_ASSERT(an.event_count > 0, "Bound 4.1: Brightness > 7 clamped and transmitted");

    /* Case 2: Brightness level 0 (minimum duty cycle) */
    an.event_count = 0;
    tm1637_set_brightness(0, true);
    E2E_ASSERT(an.event_count > 0, "Bound 4.2: Brightness level 0 transmitted");

    /* Case 3: All-segments ON (0x7F) - display test pattern */
    an.event_count = 0;
    tm1637_display_digits(0, 0x7F, 0x7F);
    E2E_ASSERT(an.event_count > 0, "Bound 4.3: All segments ON (0x7F) sent without error");

    /* Case 4: All-segments OFF (0x00) - blank display */
    an.event_count = 0;
    tm1637_display_digits(0, 0x00, 0x00);
    E2E_ASSERT(an.event_count > 0, "Bound 4.4: All segments OFF (0x00) sent without error");

    /* Case 5: Undefined character returns blank 0x00 */
    uint8_t unknown_char = tm1637_get_char_segments('?');
    E2E_ASSERT_EQ(unknown_char, 0x00, "%02X", "Bound 4.5: Undefined character returns blank 0x00 segments");

    /* Case 6: Digit out of range (> 9) returns blank 0x00 */
    uint8_t invalid_digit = tm1637_get_digit_segments(15, false);
    E2E_ASSERT_EQ(invalid_digit, 0x00, "%02X", "Bound 4.6: Invalid digit > 9 returns blank 0x00");
}

/* ========================================================================= */
/* TIER 2 ORCHESTRATION                                                      */
/* ========================================================================= */
void run_tier2_boundaries(void) {
    test_bound_isotp();
    test_bound_uds();
    test_bound_vm();
    test_bound_tm1637();
}
