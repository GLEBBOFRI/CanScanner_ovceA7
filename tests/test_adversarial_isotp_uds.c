/**
 * @file test_adversarial_isotp_uds.c
 * @brief Adversarial Stress Test Suite for ISO-TP (ISO 15765-2) and UDS (ISO 14229)
 *        Škoda Octavia A7 1.6 MPI CWVA Telemetry Complex
 *        Standard: Pure C17 (-std=c17 -Wall -Wextra -Wpedantic -Werror -O2)
  */

#include "../src/isotp/isotp.h"
#include "../src/isotp/isotp_fsm.h"
#include "../src/uds/uds_client.h"
#include "../src/uds/uds_dids.h"
#include "../src/uds/uds_nrc.h"
#include "../src/uds/uds_dtc.h"
#include "../src/bus/can_frame.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>

static int g_tests_run = 0;
static int g_tests_passed = 0;
static int g_tests_failed = 0;

#define ADV_TEST_ASSERT(cond, msg) do { \
    g_tests_run++; \
    if (cond) { \
        g_tests_passed++; \
        printf("  [PASS] %s\n", (msg)); \
    } else { \
        g_tests_failed++; \
        printf("  [FAIL] %s (line %d: %s)\n", (msg), __LINE__, #cond); \
    } \
} while(0)

/* Virtual CAN Bus Fifo for connecting links */
typedef struct {
    can_frame_t queue[128];
    size_t count;
    size_t head;
    size_t tail;
} adv_bus_t;

static void adv_bus_init(adv_bus_t *bus) {
    memset(bus, 0, sizeof(*bus));
}

static void adv_bus_send_cb(const can_frame_t *frame, void *user_data) {
    adv_bus_t *bus = (adv_bus_t *)user_data;
    if (bus->count < 128) {
        bus->queue[bus->tail] = *frame;
        bus->tail = (bus->tail + 1) % 128;
        bus->count++;
    }
}

static bool adv_bus_pop(adv_bus_t *bus, can_frame_t *out_frame) {
    if (bus->count == 0) return false;
    *out_frame = bus->queue[bus->head];
    bus->head = (bus->head + 1) % 128;
    bus->count--;
    return true;
}

/* ========================================================================= */
/* Test Suite 1: Sequence Number (SN) Tampering & Corruption in CF Frames    */
/* ========================================================================= */
static void test_adversarial_sn_tampering(void) {
    printf("\n=== [SUITE 1] Adversarial SN Tampering in Consecutive Frames ===\n");

    isotp_link_t rx_link;
    uint8_t rx_buf[256];
    uint8_t tx_buf[256];
    can_frame_t frame;

    /* Scenario 1.1: SN Jump Ahead (Expected SN=1, Received SN=3) */
    isotp_init(&rx_link, 0x7E0, 0x7E8, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));
    uint8_t ff_data[8] = { 0x10, 0x1E, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF }; /* total_len = 30 */
    frame.can_id = 0x7E8;
    frame.can_dlc = 8;
    frame.timestamp_us = 1000;
    memcpy(frame.data, ff_data, 8);
    isotp_on_can_frame(&rx_link, &frame);

    ADV_TEST_ASSERT(rx_link.rx.state == ISOTP_RX_STATE_RECV_CF, "RX in RECV_CF after First Frame");
    ADV_TEST_ASSERT(rx_link.rx.expected_sn == 1, "Expected SN initialized to 1");

    /* Send CF with SN=3 instead of SN=1 */
    uint8_t cf_jump[8] = { 0x23, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77 };
    frame.timestamp_us = 2000;
    memcpy(frame.data, cf_jump, 8);
    isotp_on_can_frame(&rx_link, &frame);

    ADV_TEST_ASSERT(rx_link.rx.state == ISOTP_RX_STATE_IDLE, "RX aborted to IDLE on SN jump");
    ADV_TEST_ASSERT(rx_link.rx.status == ISOTP_WRONG_SN, "RX status set to ISOTP_WRONG_SN on SN jump");
    ADV_TEST_ASSERT(!isotp_has_rx_data(&rx_link), "No partial data marked available after SN jump");

    /* Scenario 1.2: SN Duplicate / Repeat (Expected SN=2, Received duplicate SN=1) */
    isotp_init(&rx_link, 0x7E0, 0x7E8, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));
    frame.timestamp_us = 3000;
    memcpy(frame.data, ff_data, 8);
    isotp_on_can_frame(&rx_link, &frame);

    /* Valid CF SN=1 */
    uint8_t cf_valid1[8] = { 0x21, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07 };
    frame.timestamp_us = 4000;
    memcpy(frame.data, cf_valid1, 8);
    isotp_on_can_frame(&rx_link, &frame);
    ADV_TEST_ASSERT(rx_link.rx.expected_sn == 2, "Expected SN advanced to 2 after valid CF1");

    /* Duplicate CF SN=1 sent again */
    frame.timestamp_us = 5000;
    memcpy(frame.data, cf_valid1, 8);
    isotp_on_can_frame(&rx_link, &frame);
    ADV_TEST_ASSERT(rx_link.rx.state == ISOTP_RX_STATE_IDLE, "RX aborted to IDLE on duplicate SN=1");
    ADV_TEST_ASSERT(rx_link.rx.status == ISOTP_WRONG_SN, "RX status set to ISOTP_WRONG_SN on duplicate");

    /* Scenario 1.3: SN Rollover Tampering (15 -> 0 rollover tampered to 15 -> 1) */
    isotp_init(&rx_link, 0x7E0, 0x7E8, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));
    /* Need payload > 6 + 15*7 = 111 bytes. Say 130 bytes. */
    uint8_t ff_long[8] = { 0x10, 0x82, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06 }; /* 130 bytes */
    frame.timestamp_us = 6000;
    memcpy(frame.data, ff_long, 8);
    isotp_on_can_frame(&rx_link, &frame);

    /* Send valid CF 1..15 */
    for (uint8_t s = 1; s <= 15; s++) {
        uint8_t cf[8];
        cf[0] = 0x20U | s;
        memset(&cf[1], s, 7);
        frame.timestamp_us += 100;
        memcpy(frame.data, cf, 8);
        isotp_on_can_frame(&rx_link, &frame);
    }
    ADV_TEST_ASSERT(rx_link.rx.expected_sn == 0, "After SN=15, expected SN must rollover to 0");

    /* Tamper: send SN=1 instead of expected rollover SN=0 */
    uint8_t cf_tampered_rollover[8] = { 0x21, 0xEE, 0xEE, 0xEE, 0xEE, 0xEE, 0xEE, 0xEE };
    frame.timestamp_us += 100;
    memcpy(frame.data, cf_tampered_rollover, 8);
    isotp_on_can_frame(&rx_link, &frame);
    ADV_TEST_ASSERT(rx_link.rx.state == ISOTP_RX_STATE_IDLE, "RX aborted on tampered rollover (SN=1 instead of 0)");
    ADV_TEST_ASSERT(rx_link.rx.status == ISOTP_WRONG_SN, "RX status set to ISOTP_WRONG_SN on rollover error");

    /* Scenario 1.4: Unsolicited CF Frame when in IDLE state */
    isotp_init(&rx_link, 0x7E0, 0x7E8, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));
    frame.timestamp_us = 10000;
    memcpy(frame.data, cf_valid1, 8);
    isotp_on_can_frame(&rx_link, &frame);
    ADV_TEST_ASSERT(rx_link.rx.state == ISOTP_RX_STATE_IDLE, "Unsolicited CF in IDLE ignored, state remains IDLE");
    ADV_TEST_ASSERT(!isotp_has_rx_data(&rx_link), "Unsolicited CF does not produce RX data");

    /* Scenario 1.5: FSM Recovery after SN Abort */
    /* Immediately after abort, receive a valid Single Frame */
    uint8_t sf_data[8] = { 0x03, 0x22, 0xF4, 0x05, 0x00, 0x00, 0x00, 0x00 };
    frame.timestamp_us = 11000;
    memcpy(frame.data, sf_data, 8);
    isotp_on_can_frame(&rx_link, &frame);

    ADV_TEST_ASSERT(rx_link.rx.state == ISOTP_RX_STATE_COMPLETE, "RX successfully recovered and completed valid SF");
    ADV_TEST_ASSERT(rx_link.rx.status == ISOTP_OK, "RX status restored to ISOTP_OK");
    ADV_TEST_ASSERT(isotp_has_rx_data(&rx_link), "RX data flagged available for recovery SF");

    uint8_t out[16];
    uint16_t copied = isotp_receive(&rx_link, out, sizeof(out));
    ADV_TEST_ASSERT(copied == 3 && memcmp(out, &sf_data[1], 3) == 0, "Recovery SF payload read accurately");
}

/* ========================================================================= */
/* Test Suite 2: Corrupted Flow Control Frames (Invalid FS, STmin, DLC)      */
/* ========================================================================= */
static void test_adversarial_corrupted_flow_control(void) {
    printf("\n=== [SUITE 2] Adversarial Corrupted Flow Control Handling ===\n");

    isotp_link_t tx_link;
    uint8_t tx_buf[256];
    uint8_t rx_buf[256];
    uint8_t payload[30];
    can_frame_t frame;
    adv_bus_t bus;

    for (size_t i = 0; i < sizeof(payload); i++) payload[i] = (uint8_t)(i + 0x10);

    /* Scenario 2.1: Invalid FlowStatus values 0x03..0x0F */
    for (uint8_t fs = 0x03; fs <= 0x0F; fs++) {
        adv_bus_init(&bus);
        isotp_init(&tx_link, 0x7E0, 0x7E8, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));

        /* Queue multi-frame transmission */
        isotp_status_t st = isotp_send(&tx_link, payload, sizeof(payload));
        ADV_TEST_ASSERT(st == ISOTP_OK, "isotp_send accepted multi-frame message");

        /* Poll to transmit FF */
        isotp_poll(&tx_link, 1000, adv_bus_send_cb, &bus);
        ADV_TEST_ASSERT(tx_link.tx.state == ISOTP_TX_STATE_WAIT_FC, "TX entered WAIT_FC after sending FF");

        /* Inject corrupted FC with invalid FlowStatus */
        frame.can_id = 0x7E8;
        frame.can_dlc = 8;
        frame.timestamp_us = 2000;
        frame.data[0] = 0x30U | fs; /* PCI=FC, FS=0x03..0x0F */
        frame.data[1] = 0x00;        /* BlockSize = 0 */
        frame.data[2] = 0x00;        /* STmin = 0 */
        memset(&frame.data[3], 0x00, 5);

        isotp_on_can_frame(&tx_link, &frame);

        ADV_TEST_ASSERT(tx_link.tx.state == ISOTP_TX_STATE_IDLE,
                        "TX FSM transitioned to IDLE upon corrupted FlowStatus");
        ADV_TEST_ASSERT(tx_link.tx.status == ISOTP_INVALID_PARAM,
                        "TX status set to ISOTP_INVALID_PARAM on corrupted FlowStatus");

        /* Poll again: ensure NO Consecutive Frames are transmitted after abort */
        size_t bus_count_before = bus.count;
        isotp_poll(&tx_link, 3000, adv_bus_send_cb, &bus);
        ADV_TEST_ASSERT(bus.count == bus_count_before, "No CF transmitted after FC corruption abort");
    }

    /* Scenario 2.2: Truncated Flow Control Frame (DLC < 3) */
    {
        adv_bus_init(&bus);
        isotp_init(&tx_link, 0x7E0, 0x7E8, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));
        isotp_send(&tx_link, payload, sizeof(payload));
        isotp_poll(&tx_link, 1000, adv_bus_send_cb, &bus);
        ADV_TEST_ASSERT(tx_link.tx.state == ISOTP_TX_STATE_WAIT_FC, "TX in WAIT_FC");

        /* DLC = 2 (missing STmin byte) */
        frame.can_id = 0x7E8;
        frame.can_dlc = 2;
        frame.timestamp_us = 2000;
        frame.data[0] = 0x30; /* FC CTS */
        frame.data[1] = 0x00; /* BS */
        isotp_on_can_frame(&tx_link, &frame);

        ADV_TEST_ASSERT(tx_link.tx.state == ISOTP_TX_STATE_IDLE, "Truncated FC (DLC=2) resets TX to IDLE");
        ADV_TEST_ASSERT(tx_link.tx.status == ISOTP_INVALID_PARAM, "Truncated FC sets ISOTP_INVALID_PARAM");
    }

    /* Scenario 2.3: STmin Out-of-Range / Reserved Decoding & Pacing */
    {
        /* Reserved values: 0x80..0xF0, 0xFA..0xFF must decode to 127000 us (127 ms per ISO 15765-2) */
        uint8_t reserved_stmins[] = { 0x80, 0x90, 0xAA, 0xEE, 0xF0, 0xFA, 0xFC, 0xFF };
        for (size_t i = 0; i < sizeof(reserved_stmins); i++) {
            uint64_t decoded = isotp_decode_stmin_us(reserved_stmins[i]);
            ADV_TEST_ASSERT(decoded == 127000ULL, "Reserved STmin raw byte decodes to 127 ms (127000 us)");
        }

        /* Valid STmin ranges */
        ADV_TEST_ASSERT(isotp_decode_stmin_us(0x00) == 0ULL, "STmin 0x00 decodes to 0 us");
        ADV_TEST_ASSERT(isotp_decode_stmin_us(0x14) == 20000ULL, "STmin 0x14 decodes to 20 ms");
        ADV_TEST_ASSERT(isotp_decode_stmin_us(0x7F) == 127000ULL, "STmin 0x7F decodes to 127 ms");
        ADV_TEST_ASSERT(isotp_decode_stmin_us(0xF1) == 100ULL, "STmin 0xF1 decodes to 100 us");
        ADV_TEST_ASSERT(isotp_decode_stmin_us(0xF5) == 500ULL, "STmin 0xF5 decodes to 500 us");
        ADV_TEST_ASSERT(isotp_decode_stmin_us(0xF9) == 900ULL, "STmin 0xF9 decodes to 900 us");

        /* Pacing check: verify TX enforces 127 ms delay on reserved STmin = 0xAA */
        adv_bus_init(&bus);
        isotp_init(&tx_link, 0x7E0, 0x7E8, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));
        isotp_send(&tx_link, payload, sizeof(payload));
        isotp_poll(&tx_link, 1000, adv_bus_send_cb, &bus);

        /* Send FC with reserved STmin 0xAA */
        frame.can_id = 0x7E8;
        frame.can_dlc = 8;
        frame.timestamp_us = 2000;
        frame.data[0] = 0x30; /* CTS */
        frame.data[1] = 0x00; /* BS=0 */
        frame.data[2] = 0xAA; /* Reserved STmin -> 127 ms */
        memset(&frame.data[3], 0x00, 5);
        isotp_on_can_frame(&tx_link, &frame);

        ADV_TEST_ASSERT(tx_link.tx.state == ISOTP_TX_STATE_SEND_CF, "TX ready to send CF");
        ADV_TEST_ASSERT(tx_link.tx.st_min_us == 127000ULL, "TX configured with 127 ms STmin pacing");

        /* Poll at t = 2000 us: First CF transmitted immediately */
        isotp_poll(&tx_link, 2000, adv_bus_send_cb, &bus);
        ADV_TEST_ASSERT(bus.count == 2, "First CF transmitted (FF + CF1 in bus)");

        /* Poll at t = 2000 + 50,000 us (50 ms elapsed, less than 127 ms) */
        isotp_poll(&tx_link, 52000, adv_bus_send_cb, &bus);
        ADV_TEST_ASSERT(bus.count == 2, "Second CF blocked because STmin 127 ms has not elapsed");

        /* Poll at t = 2000 + 126,999 us (still under 127 ms) */
        isotp_poll(&tx_link, 128999, adv_bus_send_cb, &bus);
        ADV_TEST_ASSERT(bus.count == 2, "Second CF still blocked at 126.999 ms");

        /* Poll at t = 2000 + 127,001 us (127 ms elapsed) */
        isotp_poll(&tx_link, 129001, adv_bus_send_cb, &bus);
        ADV_TEST_ASSERT(bus.count == 3, "Second CF emitted exactly after STmin 127 ms elapsed");
    }

    /* Scenario 2.4: Flow Control WAIT flood exceeding WFT_MAX (Default 16) */
    {
        adv_bus_init(&bus);
        isotp_init(&tx_link, 0x7E0, 0x7E8, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));
        isotp_send(&tx_link, payload, sizeof(payload));
        isotp_poll(&tx_link, 1000, adv_bus_send_cb, &bus);
        ADV_TEST_ASSERT(tx_link.tx.state == ISOTP_TX_STATE_WAIT_FC, "TX in WAIT_FC");

        frame.can_id = 0x7E8;
        frame.can_dlc = 8;
        frame.data[0] = 0x31; /* FS = WAIT */
        frame.data[1] = 0x00;
        frame.data[2] = 0x00;
        memset(&frame.data[3], 0x00, 5);

        uint64_t t = 10000;
        /* Inject 16 WAIT frames: must be accepted */
        for (uint8_t w = 1; w <= 16; w++) {
            t += 10000;
            frame.timestamp_us = t;
            isotp_on_can_frame(&tx_link, &frame);
            ADV_TEST_ASSERT(tx_link.tx.state == ISOTP_TX_STATE_WAIT_FC, "TX stays in WAIT_FC on valid WAIT frame");
            ADV_TEST_ASSERT(tx_link.tx.wft_count == w, "WFT count incremented accurately");
        }

        /* 17th consecutive WAIT frame exceeds wft_max=16 -> must abort */
        t += 10000;
        frame.timestamp_us = t;
        isotp_on_can_frame(&tx_link, &frame);
        ADV_TEST_ASSERT(tx_link.tx.state == ISOTP_TX_STATE_IDLE, "TX aborted to IDLE after exceeding WFT_MAX");
        ADV_TEST_ASSERT(tx_link.tx.status == ISOTP_TIMEOUT, "TX status set to ISOTP_TIMEOUT on WFT_MAX exceeded");
    }
}

/* ========================================================================= */
/* Test Suite 3: Timeout N_Cr Triggers & FSM Recovery Verification           */
/* ========================================================================= */
static void test_adversarial_n_cr_timeout_and_recovery(void) {
    printf("\n=== [SUITE 3] N_Cr Timeout Triggers and FSM Recovery ===\n");

    isotp_link_t rx_link;
    uint8_t rx_buf[256];
    uint8_t tx_buf[256];
    can_frame_t frame;
    adv_bus_t bus;

    adv_bus_init(&bus);
    isotp_init(&rx_link, 0x7E0, 0x7E8, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));

    /* 1. Receive First Frame (50 bytes total) */
    uint8_t ff_data[8] = { 0x10, 0x32, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06 };
    frame.can_id = 0x7E8;
    frame.can_dlc = 8;
    frame.timestamp_us = 100000ULL; /* 100 ms */
    memcpy(frame.data, ff_data, 8);
    isotp_on_can_frame(&rx_link, &frame);

    ADV_TEST_ASSERT(rx_link.rx.state == ISOTP_RX_STATE_RECV_CF, "RX in RECV_CF waiting for CFs");
    ADV_TEST_ASSERT(rx_link.rx.timer_start_us == 100000ULL, "N_Cr timer started at FF timestamp");

    /* Send CF 1 at t = 110 ms */
    uint8_t cf1[8] = { 0x21, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D };
    frame.timestamp_us = 110000ULL;
    memcpy(frame.data, cf1, 8);
    isotp_on_can_frame(&rx_link, &frame);
    ADV_TEST_ASSERT(rx_link.rx.timer_start_us == 110000ULL, "N_Cr timer reset to 110 ms on CF1");

    /* 2. Advance time past N_Cr timeout (Default N_Cr = 150 ms) */
    /* t = 110 ms + 149 ms = 259 ms: still within timeout */
    isotp_poll(&rx_link, 259000ULL, adv_bus_send_cb, &bus);
    ADV_TEST_ASSERT(rx_link.rx.state == ISOTP_RX_STATE_RECV_CF, "RX still in RECV_CF at 149 ms (under N_Cr limit)");

    /* t = 110 ms + 150.001 ms = 260.001 ms: N_Cr expired! */
    isotp_poll(&rx_link, 260001ULL, adv_bus_send_cb, &bus);
    ADV_TEST_ASSERT(rx_link.rx.state == ISOTP_RX_STATE_IDLE, "RX FSM transitioned to IDLE on N_Cr timeout");
    ADV_TEST_ASSERT(rx_link.rx.status == ISOTP_TIMEOUT, "RX status set to ISOTP_TIMEOUT");
    ADV_TEST_ASSERT(!isotp_has_rx_data(&rx_link), "No incomplete data released to upper layer on timeout");

    /* 3. FSM Recovery Verification: Immediately receive valid Single Frame */
    uint8_t sf_recovery[8] = { 0x04, 0x62, 0xF4, 0x05, 0x82, 0x00, 0x00, 0x00 };
    frame.timestamp_us = 265000ULL;
    memcpy(frame.data, sf_recovery, 8);
    isotp_on_can_frame(&rx_link, &frame);

    ADV_TEST_ASSERT(rx_link.rx.state == ISOTP_RX_STATE_COMPLETE, "RX successfully recovered and completed SF");
    ADV_TEST_ASSERT(rx_link.rx.status == ISOTP_OK, "RX status restored to ISOTP_OK");
    ADV_TEST_ASSERT(isotp_has_rx_data(&rx_link), "RX has data after recovery");

    uint8_t out_buf[16];
    uint16_t copied = isotp_receive(&rx_link, out_buf, sizeof(out_buf));
    ADV_TEST_ASSERT(copied == 4 && out_buf[0] == 0x62 && out_buf[1] == 0xF4,
                    "Payload verified identical to recovery Single Frame");

    /* 4. Second FSM Recovery Verification: Immediately initiate and complete a new Multi-Frame */
    uint8_t ff_new[8] = { 0x10, 0x0A, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF }; /* 10 bytes */
    frame.timestamp_us = 270000ULL;
    memcpy(frame.data, ff_new, 8);
    isotp_on_can_frame(&rx_link, &frame);
    ADV_TEST_ASSERT(rx_link.rx.state == ISOTP_RX_STATE_RECV_CF, "RX cleanly started new multi-frame session");

    uint8_t cf_new[8] = { 0x21, 0x11, 0x22, 0x33, 0x44, 0x00, 0x00, 0x00 }; /* 4 bytes to complete 10 */
    frame.timestamp_us = 271000ULL;
    memcpy(frame.data, cf_new, 8);
    isotp_on_can_frame(&rx_link, &frame);

    ADV_TEST_ASSERT(rx_link.rx.state == ISOTP_RX_STATE_COMPLETE, "RX completed new multi-frame session");
    ADV_TEST_ASSERT(rx_link.rx.status == ISOTP_OK, "RX status is ISOTP_OK");
    copied = isotp_receive(&rx_link, out_buf, sizeof(out_buf));
    ADV_TEST_ASSERT(copied == 10 && out_buf[0] == 0xAA && out_buf[9] == 0x44,
                    "New multi-frame completely reassembled without contamination from timed-out session");
}

/* ========================================================================= */
/* Test Suite 4: Payload Boundaries (4095-Byte Max, 4096-Byte, 0-Byte)       */
/* ========================================================================= */
static void test_adversarial_payload_boundaries(void) {
    printf("\n=== [SUITE 4] Payload Boundaries (Exact 4095B, 4096B, 0B) ===\n");

    static uint8_t big_tx_buf[4096];
    static uint8_t big_rx_buf[4096];
    static uint8_t big_payload[4096];
    static uint8_t received_payload[4096];

    isotp_link_t tx_link;
    isotp_link_t rx_link;
    adv_bus_t bus_tx_to_rx;
    adv_bus_t bus_rx_to_tx;

    adv_bus_init(&bus_tx_to_rx);
    adv_bus_init(&bus_rx_to_tx);

    static uint8_t dummy_rx[64];
    static uint8_t dummy_tx[64];

    isotp_init(&tx_link, 0x7E0, 0x7E8, big_tx_buf, sizeof(big_tx_buf), dummy_rx, sizeof(dummy_rx));
    isotp_init(&rx_link, 0x7E8, 0x7E0, dummy_tx, sizeof(dummy_tx), big_rx_buf, sizeof(big_rx_buf));

    /* Scenario 4.1: Rejection of 0-byte payload */
    isotp_status_t st = isotp_send(&tx_link, big_payload, 0);
    ADV_TEST_ASSERT(st == ISOTP_INVALID_PARAM, "isotp_send rejects 0-byte payload with ISOTP_INVALID_PARAM");
    ADV_TEST_ASSERT(tx_link.tx.state == ISOTP_TX_STATE_IDLE, "TX state remains IDLE on 0-byte send");

    /* Scenario 4.2: Rejection of 4096-byte payload (Exceeds Classical CAN 12-bit DL limit) */
    st = isotp_send(&tx_link, big_payload, 4096);
    ADV_TEST_ASSERT(st == ISOTP_INVALID_PARAM, "isotp_send rejects 4096-byte payload with ISOTP_INVALID_PARAM");
    ADV_TEST_ASSERT(tx_link.tx.state == ISOTP_TX_STATE_IDLE, "TX state remains IDLE on 4096-byte send");

    /* Scenario 4.3: Rejection of 0xFFFF payload */
    st = isotp_send(&tx_link, big_payload, 0xFFFFU);
    ADV_TEST_ASSERT(st == ISOTP_INVALID_PARAM, "isotp_send rejects 0xFFFF length with ISOTP_INVALID_PARAM");

    /* Scenario 4.4: Exact Maximum 4095-Byte Transmission & Full Reassembly */
    for (size_t i = 0; i < 4095; i++) {
        big_payload[i] = (uint8_t)((i * 17U + 3U) & 0xFFU);
    }

    st = isotp_send(&tx_link, big_payload, 4095);
    ADV_TEST_ASSERT(st == ISOTP_OK, "isotp_send accepts exact 4095-byte payload");
    ADV_TEST_ASSERT(tx_link.tx.state == ISOTP_TX_STATE_SEND_FF, "TX transitions to SEND_FF");

    uint64_t current_time = 1000ULL;
    /* 1. TX emits First Frame */
    isotp_poll(&tx_link, current_time, adv_bus_send_cb, &bus_tx_to_rx);
    ADV_TEST_ASSERT(bus_tx_to_rx.count == 1, "TX emitted First Frame to bus");

    /* 2. RX receives First Frame */
    can_frame_t f;
    bool pop_ok = adv_bus_pop(&bus_tx_to_rx, &f);
    ADV_TEST_ASSERT(pop_ok, "Popped FF from bus");
    isotp_on_can_frame(&rx_link, &f);
    ADV_TEST_ASSERT(rx_link.rx.state == ISOTP_RX_STATE_RECV_CF, "RX in RECV_CF after receiving FF");
    ADV_TEST_ASSERT(rx_link.rx.expected_len == 4095, "RX expected_len is exactly 4095");
    ADV_TEST_ASSERT(rx_link.rx.has_pending_fc, "RX has pending Flow Control");

    /* 3. RX emits Flow Control (CTS, BS=0, STmin=0) */
    current_time += 100;
    isotp_poll(&rx_link, current_time, adv_bus_send_cb, &bus_rx_to_tx);
    ADV_TEST_ASSERT(bus_rx_to_tx.count == 1, "RX emitted Flow Control CTS to bus");

    /* 4. TX receives Flow Control */
    pop_ok = adv_bus_pop(&bus_rx_to_tx, &f);
    ADV_TEST_ASSERT(pop_ok, "Popped FC from bus");
    isotp_on_can_frame(&tx_link, &f);
    ADV_TEST_ASSERT(tx_link.tx.state == ISOTP_TX_STATE_SEND_CF, "TX entered SEND_CF upon FC CTS");

    /* 5. Stream all Consecutive Frames (4095 - 6 = 4089 bytes -> 585 CF frames: 584*7 + 1) */
    size_t cf_count = 0;
    while (tx_link.tx.state == ISOTP_TX_STATE_SEND_CF) {
        current_time += 10;
        isotp_poll(&tx_link, current_time, adv_bus_send_cb, &bus_tx_to_rx);
        while (adv_bus_pop(&bus_tx_to_rx, &f)) {
            cf_count++;
            isotp_on_can_frame(&rx_link, &f);
        }
    }

    ADV_TEST_ASSERT(cf_count == 585, "Exactly 585 Consecutive Frames transmitted and received");
    ADV_TEST_ASSERT(tx_link.tx.state == ISOTP_TX_STATE_IDLE, "TX completed all CFs and returned to IDLE");
    ADV_TEST_ASSERT(tx_link.tx.status == ISOTP_OK, "TX status is ISOTP_OK");
    ADV_TEST_ASSERT(rx_link.rx.state == ISOTP_RX_STATE_COMPLETE, "RX completed reassembly");
    ADV_TEST_ASSERT(rx_link.rx.status == ISOTP_OK, "RX status is ISOTP_OK");
    ADV_TEST_ASSERT(isotp_has_rx_data(&rx_link), "RX has data flag set");

    /* 6. Verify full 4095-byte payload integrity byte-for-byte */
    uint16_t copied = isotp_receive(&rx_link, received_payload, sizeof(received_payload));
    ADV_TEST_ASSERT(copied == 4095, "isotp_receive returned exact 4095 bytes");
    ADV_TEST_ASSERT(memcmp(big_payload, received_payload, 4095) == 0,
                    "All 4095 payload bytes match");

    /* Scenario 4.5: Malformed FF length boundaries (< 8 bytes) */
    {
        can_frame_t bad_ff;
        bad_ff.can_id = 0x7E0;
        bad_ff.can_dlc = 8;
        bad_ff.timestamp_us = current_time;

        /* DL = 0 */
        bad_ff.data[0] = 0x10;
        bad_ff.data[1] = 0x00;
        isotp_on_can_frame(&rx_link, &bad_ff);
        ADV_TEST_ASSERT(rx_link.rx.status == ISOTP_INVALID_PARAM, "FF with DL=0 rejected with ISOTP_INVALID_PARAM");

        /* DL = 7 (Must be at least 8) */
        bad_ff.data[0] = 0x10;
        bad_ff.data[1] = 0x07;
        isotp_on_can_frame(&rx_link, &bad_ff);
        ADV_TEST_ASSERT(rx_link.rx.status == ISOTP_INVALID_PARAM, "FF with DL=7 rejected with ISOTP_INVALID_PARAM");
    }

    /* Scenario 4.6: Receiver Buffer Overflow (Payload > rx_buf_size) */
    {
        uint8_t small_rx[32];
        isotp_link_t small_link;
        isotp_init(&small_link, 0x7E0, 0x7E8, big_tx_buf, sizeof(big_tx_buf), small_rx, sizeof(small_rx));

        /* Incoming FF declares 100 bytes (exceeds small_rx 32 bytes) */
        can_frame_t ovf_ff;
        ovf_ff.can_id = 0x7E8;
        ovf_ff.can_dlc = 8;
        ovf_ff.timestamp_us = current_time;
        ovf_ff.data[0] = 0x10;
        ovf_ff.data[1] = 0x64; /* 100 bytes */
        memset(&ovf_ff.data[2], 0xAA, 6);

        isotp_on_can_frame(&small_link, &ovf_ff);
        ADV_TEST_ASSERT(small_link.rx.state == ISOTP_RX_STATE_IDLE, "RX stays in IDLE on buffer overflow");
        ADV_TEST_ASSERT(small_link.rx.status == ISOTP_OVERFLOW, "RX status set to ISOTP_OVERFLOW");
        ADV_TEST_ASSERT(small_link.rx.has_pending_fc, "RX queues Flow Control OVFLW frame");
        ADV_TEST_ASSERT(small_link.rx.pending_fc_fs == (uint8_t)ISOTP_FS_OVFLW, "Pending FC status is OVFLW (0x02)");
    }
}

/* ========================================================================= */
/* Test Suite 5: Rapid-Fire Unsolicited Single Frames Preemption             */
/* ========================================================================= */
static void test_adversarial_rapid_single_frame_preemption(void) {
    printf("\n=== [SUITE 5] Rapid-Fire Unsolicited Single Frames Preemption ===\n");

    isotp_link_t rx_link;
    uint8_t rx_buf[256];
    uint8_t tx_buf[256];
    can_frame_t frame;

    isotp_init(&rx_link, 0x7E0, 0x7E8, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));

    /* 1. Start active multi-frame reception */
    uint8_t ff_data[8] = { 0x10, 0x50, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF }; /* 80 bytes */
    frame.can_id = 0x7E8;
    frame.can_dlc = 8;
    frame.timestamp_us = 1000;
    memcpy(frame.data, ff_data, 8);
    isotp_on_can_frame(&rx_link, &frame);
    ADV_TEST_ASSERT(rx_link.rx.state == ISOTP_RX_STATE_RECV_CF, "RX started multi-frame in RECV_CF");

    /* Send CF 1 and CF 2 */
    uint8_t cf1[8] = { 0x21, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07 };
    frame.timestamp_us = 2000;
    memcpy(frame.data, cf1, 8);
    isotp_on_can_frame(&rx_link, &frame);

    uint8_t cf2[8] = { 0x22, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E };
    frame.timestamp_us = 3000;
    memcpy(frame.data, cf2, 8);
    isotp_on_can_frame(&rx_link, &frame);
    ADV_TEST_ASSERT(rx_link.rx.received_len == 20, "20 bytes received in active multi-frame");

    /* 2. Rapid-fire barrage of 20 unsolicited Single Frames during active multi-frame */
    for (uint8_t i = 1; i <= 20; i++) {
        uint8_t sf[8];
        sf[0] = 0x04; /* DL = 4 */
        sf[1] = 0x62;
        sf[2] = 0x20;
        sf[3] = i;    /* sequence marker */
        sf[4] = (uint8_t)(0xFF - i);
        sf[5] = 0x00;
        sf[6] = 0x00;
        sf[7] = 0x00;

        frame.timestamp_us += 100;
        memcpy(frame.data, sf, 8);
        isotp_on_can_frame(&rx_link, &frame);

        ADV_TEST_ASSERT(rx_link.rx.state == ISOTP_RX_STATE_COMPLETE,
                        "Preempting SF immediately completes RX session");
        ADV_TEST_ASSERT(rx_link.rx.status == ISOTP_OK, "RX status is ISOTP_OK");
        ADV_TEST_ASSERT(rx_link.rx.has_data, "RX has data flag set");

        uint8_t out[16];
        uint16_t copied = isotp_receive(&rx_link, out, sizeof(out));
        ADV_TEST_ASSERT(copied == 4, "Read exactly 4 bytes from preempting SF");
        ADV_TEST_ASSERT(out[2] == i && out[3] == (uint8_t)(0xFF - i), "Payload correctly matches latest SF");
    }

    /* 3. Verify clean post-preemption operation: start and finish new multi-frame */
    uint8_t ff_fresh[8] = { 0x10, 0x0E, 0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE }; /* 14 bytes */
    frame.timestamp_us += 500;
    memcpy(frame.data, ff_fresh, 8);
    isotp_on_can_frame(&rx_link, &frame);
    ADV_TEST_ASSERT(rx_link.rx.state == ISOTP_RX_STATE_RECV_CF, "Cleanly resumed new multi-frame after 20 preemption SFs");

    uint8_t cf_fresh[8] = { 0x21, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07 };
    frame.timestamp_us += 100;
    memcpy(frame.data, cf_fresh, 8);
    isotp_on_can_frame(&rx_link, &frame);

    uint8_t cf_fresh2[8] = { 0x22, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 };
    frame.timestamp_us += 100;
    memcpy(frame.data, cf_fresh2, 8);
    isotp_on_can_frame(&rx_link, &frame);

    ADV_TEST_ASSERT(rx_link.rx.state == ISOTP_RX_STATE_COMPLETE, "Post-preemption multi-frame reassembly complete");
    uint8_t out[32];
    uint16_t copied = isotp_receive(&rx_link, out, sizeof(out));
    ADV_TEST_ASSERT(copied == 14 && out[0] == 0xDE && out[13] == 0x08,
                    "Multi-frame payload intact without data corruption from preemption");
}

/* ========================================================================= */
/* Test Suite 6: UDS NRC 0x78 (ResponsePending) Flood & P2* Timeout           */
/* ========================================================================= */
static void test_adversarial_uds_nrc78_flood(void) {
    printf("\n=== [SUITE 6] UDS NRC 0x78 (ResponsePending) Flood & P2* Timeout ===\n");

    uds_client_t client;
    uds_client_config_t cfg;
    cfg.request_can_id = 0x7E0;
    cfg.response_can_id = 0x7E8;
    cfg.p2_timeout_us = 150000ULL;       /* 150 ms standard P2 */
    cfg.p2_star_timeout_us = 2000000ULL; /* 2000 ms P2* extended */

    uds_client_init(&client, &cfg, NULL);

    /* Scenario 6.1: Client initiates DID request */
    uint64_t current_time = 1000000ULL; /* t = 1.0 s */
    uds_status_t st = uds_client_request_did(&client, UDS_DID_OIL_TEMP, current_time);
    ADV_TEST_ASSERT(st == UDS_STATUS_OK, "Client initiated request for Oil Temp DID 0x202F");
    ADV_TEST_ASSERT(client.state == UDS_CLIENT_STATE_AWAITING_RESP, "Client in AWAITING_RESP");
    ADV_TEST_ASSERT(client.current_timeout_us == 150000ULL, "Initial timeout is P2 (150 ms)");

    /* First NRC 0x78 arrives at t = 1.05 s */
    current_time = 1050000ULL;
    uint8_t nrc78_payload[3] = { UDS_SID_NEGATIVE_RESPONSE, UDS_SID_READ_DATA_BY_ID, UDS_NRC_RESPONSE_PENDING };
    st = uds_client_process_response(&client, nrc78_payload, sizeof(nrc78_payload), current_time);

    ADV_TEST_ASSERT(st == UDS_STATUS_BUSY, "uds_client_process_response returns UDS_STATUS_BUSY on NRC 0x78");
    ADV_TEST_ASSERT(client.state == UDS_CLIENT_STATE_RESP_PENDING, "Client transitions to RESP_PENDING");
    ADV_TEST_ASSERT(client.current_timeout_us == 2000000ULL, "Timeout window extended to P2* (2000 ms)");
    ADV_TEST_ASSERT(client.p2_star_count == 1, "P2* count is 1");

    /* Scenario 6.2: Flood of 50 consecutive NRC 0x78 frames spaced 100 ms apart */
    for (int i = 2; i <= 51; i++) {
        current_time += 100000ULL; /* +100 ms */
        /* Poll before frame arrival */
        uds_client_poll(&client, current_time);
        ADV_TEST_ASSERT(client.state == UDS_CLIENT_STATE_RESP_PENDING, "Client remains in RESP_PENDING during poll");

        st = uds_client_process_response(&client, nrc78_payload, sizeof(nrc78_payload), current_time);
        ADV_TEST_ASSERT(st == UDS_STATUS_BUSY, "Process response remains BUSY on repeated NRC 0x78");
        ADV_TEST_ASSERT(client.p2_star_count == (uint16_t)i, "P2* count tracks every response pending frame");
        ADV_TEST_ASSERT(client.timer_start_us == current_time, "Timer anchor refreshed on each NRC 0x78");
    }

    /* Scenario 6.3: Post-flood positive response delivery */
    current_time += 50000ULL; /* +50 ms */
    uint8_t pos_resp[5] = { 0x62, 0x20, 0x2F, 0x00, 0x73 }; /* Oil temp: 115 - 40 = 75 °C */
    st = uds_client_process_response(&client, pos_resp, sizeof(pos_resp), current_time);

    ADV_TEST_ASSERT(st == UDS_STATUS_OK, "Positive response accepted after 51 NRC 0x78 frames");
    ADV_TEST_ASSERT(client.state == UDS_CLIENT_STATE_RESP_RECEIVED, "State is RESP_RECEIVED");
    const vehicle_telemetry_t *telem = uds_client_get_telemetry(&client);
    ADV_TEST_ASSERT(telem != NULL && telem->valid_flags[UDS_TELEM_IDX_OIL_TEMP], "Telemetry oil valid flag set");
    ADV_TEST_ASSERT(telem->oil_temp_c == 75, "Telemetry oil temp accurately decoded as 75 °C");

    /* Scenario 6.4: Silence after NRC 0x78 -> Strict P2* Timeout Enforcement */
    uds_client_reset(&client);
    current_time = 5000000ULL; /* t = 5.0 s */
    uds_client_request_did(&client, UDS_DID_COOLANT_TEMP, current_time);

    /* Server sends NRC 0x78 at t = 5.05 s */
    current_time = 5050000ULL;
    uds_client_process_response(&client, nrc78_payload, sizeof(nrc78_payload), current_time);
    ADV_TEST_ASSERT(client.state == UDS_CLIENT_STATE_RESP_PENDING, "Client in RESP_PENDING");

    /* Server goes dead silent. Step time forward by 1.99 s (still within 2.0 s P2*) */
    current_time += 1990000ULL;
    st = uds_client_poll(&client, current_time);
    ADV_TEST_ASSERT(client.state == UDS_CLIENT_STATE_RESP_PENDING, "At 1.99s, P2* has not expired, still pending");

    /* Step time forward past 2.0 s limit (t = 5.05s + 2.000001s) */
    current_time += 10001ULL;
    st = uds_client_poll(&client, current_time);

    ADV_TEST_ASSERT(st == UDS_STATUS_TIMEOUT, "Client poll returns UDS_STATUS_TIMEOUT when P2* expires");
    ADV_TEST_ASSERT(client.state == UDS_CLIENT_STATE_ERROR, "Client transitions to ERROR state (no infinite hang)");
    ADV_TEST_ASSERT(client.status == UDS_STATUS_TIMEOUT, "Client status recorded as UDS_STATUS_TIMEOUT");
}

/* ========================================================================= */
/* Test Suite 7: Malformed UDS Responses (Truncated, NRCs, Unexpected SIDs)  */
/* ========================================================================= */
static void test_adversarial_malformed_uds_responses(void) {
    printf("\n=== [SUITE 7] Malformed UDS Responses Handling ===\n");

    uds_client_t client;
    uds_client_init(&client, NULL, NULL);

    /* Scenario 7.1: Truncated Negative Response frames (0x7F with len < 3) */
    uint64_t t = 1000;
    uds_client_request_did(&client, UDS_DID_OIL_TEMP, t);

    uint8_t nrc_trunc1[1] = { 0x7F };
    uds_status_t st = uds_client_process_response(&client, nrc_trunc1, sizeof(nrc_trunc1), t + 100);
    ADV_TEST_ASSERT(st == UDS_STATUS_ERR_FORMAT, "1-byte 0x7F rejected with UDS_STATUS_ERR_FORMAT");
    ADV_TEST_ASSERT(client.state == UDS_CLIENT_STATE_ERROR, "Client state is ERROR on 1-byte 0x7F");

    uds_client_reset(&client);
    uds_client_request_did(&client, UDS_DID_OIL_TEMP, t);
    uint8_t nrc_trunc2[2] = { 0x7F, 0x22 };
    st = uds_client_process_response(&client, nrc_trunc2, sizeof(nrc_trunc2), t + 100);
    ADV_TEST_ASSERT(st == UDS_STATUS_ERR_FORMAT, "2-byte 0x7F rejected with UDS_STATUS_ERR_FORMAT");
    ADV_TEST_ASSERT(client.state == UDS_CLIENT_STATE_ERROR, "Client state is ERROR on 2-byte 0x7F");

    /* Scenario 7.2: Standard Negative Responses for Service 0x22 */
    struct {
        uint8_t nrc;
        uds_status_t expected_status;
        const char *desc;
    } nrc_cases[] = {
        { UDS_NRC_GENERAL_REJECT,                     UDS_STATUS_ERR_NRC,        "0x10 GeneralReject" },
        { UDS_NRC_SERVICE_NOT_SUPPORTED,              UDS_STATUS_ERR_NRC,        "0x11 ServiceNotSupported" },
        { UDS_NRC_SUBFUNCTION_NOT_SUPPORTED,          UDS_STATUS_ERR_NRC,        "0x12 SubFunctionNotSupported" },
        { UDS_NRC_INCORRECT_MESSAGE_LENGTH_OR_FORMAT, UDS_STATUS_ERR_NRC,        "0x13 InvalidFormat" },
        { UDS_NRC_CONDITIONS_NOT_CORRECT,             UDS_STATUS_ERR_CONDITIONS, "0x22 ConditionsNotCorrect" },
        { UDS_NRC_REQUEST_OUT_OF_RANGE,               UDS_STATUS_ERR_NRC,        "0x31 RequestOutOfRange" },
        { UDS_NRC_SECURITY_ACCESS_DENIED,             UDS_STATUS_ERR_NRC,        "0x33 SecurityAccessDenied" }
    };

    for (size_t i = 0; i < sizeof(nrc_cases)/sizeof(nrc_cases[0]); i++) {
        uds_client_reset(&client);
        uds_client_request_did(&client, UDS_DID_OIL_TEMP, t);

        uint8_t nrc_resp[3] = { UDS_SID_NEGATIVE_RESPONSE, UDS_SID_READ_DATA_BY_ID, nrc_cases[i].nrc };
        st = uds_client_process_response(&client, nrc_resp, sizeof(nrc_resp), t + 200);

        ADV_TEST_ASSERT(st == nrc_cases[i].expected_status, nrc_cases[i].desc);
        ADV_TEST_ASSERT(client.state == UDS_CLIENT_STATE_ERROR, "Client state is ERROR");
        ADV_TEST_ASSERT(uds_client_get_last_nrc(&client) == nrc_cases[i].nrc, "Last NRC matches exactly");
        ADV_TEST_ASSERT(uds_client_get_last_rejected_sid(&client) == UDS_SID_READ_DATA_BY_ID, "Rejected SID is 0x22");
    }

    /* Scenario 7.3: Unexpected SIDs (Client asked 0x22, received different SIDs) */
    uint8_t unexpected_sids[] = { 0x50, 0x51, 0x67, 0x7E, 0xAA, 0xFF, 0x00 };
    for (size_t i = 0; i < sizeof(unexpected_sids); i++) {
        uds_client_reset(&client);
        uds_client_request_did(&client, UDS_DID_OIL_TEMP, t);

        uint8_t unexp_resp[4] = { unexpected_sids[i], 0x01, 0x02, 0x03 };
        st = uds_client_process_response(&client, unexp_resp, sizeof(unexp_resp), t + 300);

        ADV_TEST_ASSERT(st == UDS_STATUS_ERR_FORMAT, "Unexpected SID rejected with UDS_STATUS_ERR_FORMAT");
        ADV_TEST_ASSERT(client.state == UDS_CLIENT_STATE_ERROR, "Client state transitioned to ERROR");
    }

    /* Scenario 7.4: Null pointers and 0-length safety across all APIs */
    ADV_TEST_ASSERT(uds_client_process_response(NULL, nrc_trunc1, 1, 0) == UDS_STATUS_ERR_PARAM,
                    "Null client rejected in process_response");
    ADV_TEST_ASSERT(uds_client_process_response(&client, NULL, 5, 0) == UDS_STATUS_ERR_PARAM,
                    "Null payload rejected in process_response");
    ADV_TEST_ASSERT(uds_client_process_response(&client, nrc_trunc1, 0, 0) == UDS_STATUS_ERR_PARAM,
                    "0-length payload rejected in process_response");
    ADV_TEST_ASSERT(uds_client_request_did(NULL, 0x202F, 0) == UDS_STATUS_ERR_PARAM,
                    "Null client rejected in request_did");
    ADV_TEST_ASSERT(uds_client_poll(NULL, 0) == UDS_STATUS_ERR_PARAM,
                    "Null client rejected in poll");

    /* Scenario 7.5: Malformed / Truncated DID Data Buffers in Telemetry Decoder */
    vehicle_telemetry_t telem;
    uds_telemetry_init(&telem);

    /* Oil Temp (0x202F): 0 bytes data */
    ADV_TEST_ASSERT(!uds_telemetry_update_from_did(&telem, UDS_DID_OIL_TEMP, NULL, 0, 1000),
                    "Oil Temp DID rejected with 0-byte buffer");
    ADV_TEST_ASSERT(!telem.valid_flags[UDS_TELEM_IDX_OIL_TEMP], "Oil Temp validity flag remains false");

    /* Coolant Temp (0xF405): 0 bytes data */
    ADV_TEST_ASSERT(!uds_telemetry_update_from_did(&telem, UDS_DID_COOLANT_TEMP, NULL, 0, 1000),
                    "Coolant Temp DID rejected with 0-byte buffer");

    /* Battery V/I (0x2012): Requires 4 bytes (2 voltage + 2 current) */
    uint8_t short_batt[3] = { 0x30, 0x39, 0x00 }; /* only 3 bytes */
    ADV_TEST_ASSERT(!uds_telemetry_update_from_did(&telem, UDS_DID_BATTERY_VI, short_batt, sizeof(short_batt), 1000),
                    "Battery V/I DID rejected when length is 3 bytes (< 4)");
    ADV_TEST_ASSERT(!telem.valid_flags[UDS_TELEM_IDX_BATTERY_VOLT], "Battery V validity remains false");
    ADV_TEST_ASSERT(!telem.valid_flags[UDS_TELEM_IDX_BATTERY_CURR], "Battery I validity remains false");

    /* Fuel Level (0x229B): Requires 2 bytes */
    uint8_t short_fuel[1] = { 0x10 }; /* only 1 byte */
    ADV_TEST_ASSERT(!uds_telemetry_update_from_did(&telem, UDS_DID_FUEL_LEVEL_PRI, short_fuel, sizeof(short_fuel), 1000),
                    "Fuel Level DID rejected when length is 1 byte (< 2)");
    ADV_TEST_ASSERT(!telem.valid_flags[UDS_TELEM_IDX_FUEL_LEVEL], "Fuel Level validity remains false");

    /* Intake Temp (0xF40F): 0 bytes */
    ADV_TEST_ASSERT(!uds_telemetry_update_from_did(&telem, UDS_DID_INTAKE_AIR_TEMP, NULL, 0, 1000),
                    "Intake Temp DID rejected with 0-byte buffer");
    /* Scenario 7.6: Unsolicited truncated 0x62 response (len=1 and len=2) */
    uds_client_reset(&client);
    uint8_t trunc_62_1[1] = { 0x62 };
    st = uds_client_process_response(&client, trunc_62_1, sizeof(trunc_62_1), t + 400);
    ADV_TEST_ASSERT(st == UDS_STATUS_ERR_FORMAT, "Unsolicited 1-byte 0x62 rejected with UDS_STATUS_ERR_FORMAT");

    uint8_t trunc_62_2[2] = { 0x62, 0x20 };
    st = uds_client_process_response(&client, trunc_62_2, sizeof(trunc_62_2), t + 500);
    ADV_TEST_ASSERT(st == UDS_STATUS_ERR_FORMAT, "Unsolicited 2-byte 0x62 rejected with UDS_STATUS_ERR_FORMAT");
}

/* ========================================================================= */
/* Test Suite 8: Extended Protocol Edge Cases (N_Bs, BlockSize, Truncated CF)*/
/* ========================================================================= */
static void test_adversarial_extended_edge_cases(void) {
    printf("\n=== [SUITE 8] Extended Edge Cases (N_Bs Timeout, BlockSize, Truncated CF) ===\n");

    isotp_link_t tx_link;
    isotp_link_t rx_link;
    uint8_t tx_buf[256];
    uint8_t rx_buf[256];
    adv_bus_t bus;
    can_frame_t frame;

    /* Scenario 8.1: Transmitter N_Bs Timeout (Waiting for Flow Control) */
    adv_bus_init(&bus);
    isotp_init(&tx_link, 0x7E0, 0x7E8, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));
    uint8_t payload[25] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25 };
    isotp_send(&tx_link, payload, sizeof(payload));

    /* Poll at t = 1000 us -> Emits First Frame */
    isotp_poll(&tx_link, 1000ULL, adv_bus_send_cb, &bus);
    ADV_TEST_ASSERT(tx_link.tx.state == ISOTP_TX_STATE_WAIT_FC, "TX enters WAIT_FC after sending First Frame");
    ADV_TEST_ASSERT(tx_link.tx.timer_start_us == 1000ULL, "N_Bs timer started at 1000 us");

    /* Peer is dead silent. Default N_Bs is 150 ms (150,000 us).
     * Poll at t = 1000 + 149,000 us (still under N_Bs limit) */
    isotp_poll(&tx_link, 150000ULL, adv_bus_send_cb, &bus);
    ADV_TEST_ASSERT(tx_link.tx.state == ISOTP_TX_STATE_WAIT_FC, "TX still in WAIT_FC at 149 ms");

    /* Poll at t = 1000 + 150,001 us (N_Bs expired) */
    isotp_poll(&tx_link, 151001ULL, adv_bus_send_cb, &bus);
    ADV_TEST_ASSERT(tx_link.tx.state == ISOTP_TX_STATE_IDLE, "TX FSM transitioned to IDLE on N_Bs timeout");
    ADV_TEST_ASSERT(tx_link.tx.status == ISOTP_TIMEOUT, "TX status recorded as ISOTP_TIMEOUT");

    /* Scenario 8.2: BlockSize Pacing (BS = 2) */
    adv_bus_init(&bus);
    isotp_init(&tx_link, 0x7E0, 0x7E8, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));
    isotp_send(&tx_link, payload, sizeof(payload));
    isotp_poll(&tx_link, 1000ULL, adv_bus_send_cb, &bus);

    /* Receive FC with BlockSize = 2, STmin = 0 */
    frame.can_id = 0x7E8;
    frame.can_dlc = 8;
    frame.timestamp_us = 2000ULL;
    frame.data[0] = 0x30; /* CTS */
    frame.data[1] = 0x02; /* BlockSize = 2 */
    frame.data[2] = 0x00; /* STmin = 0 */
    memset(&frame.data[3], 0x00, 5);
    isotp_on_can_frame(&tx_link, &frame);

    ADV_TEST_ASSERT(tx_link.tx.state == ISOTP_TX_STATE_SEND_CF, "TX entered SEND_CF upon FC CTS");
    ADV_TEST_ASSERT(tx_link.tx.bs_remaining == 2, "Block size remaining is 2");

    /* Poll 1: transmits CF 1 (bs_remaining -> 1) */
    isotp_poll(&tx_link, 2100ULL, adv_bus_send_cb, &bus);
    ADV_TEST_ASSERT(tx_link.tx.bs_remaining == 1, "After CF1, bs_remaining is 1");
    ADV_TEST_ASSERT(tx_link.tx.state == ISOTP_TX_STATE_SEND_CF, "TX still in SEND_CF");

    /* Poll 2: transmits CF 2 (bs_remaining -> 0 -> block complete -> WAIT_FC!) */
    isotp_poll(&tx_link, 2200ULL, adv_bus_send_cb, &bus);
    ADV_TEST_ASSERT(tx_link.tx.state == ISOTP_TX_STATE_WAIT_FC, "TX re-enters WAIT_FC after transmitting block of 2 CFs");

    /* Poll 3: while waiting for second FC, no more CFs emitted */
    size_t count_saved = bus.count;
    isotp_poll(&tx_link, 2300ULL, adv_bus_send_cb, &bus);
    ADV_TEST_ASSERT(bus.count == count_saved, "No CF emitted while waiting for subsequent FC");

    /* Send second FC CTS (BS=2) */
    frame.timestamp_us = 2400ULL;
    isotp_on_can_frame(&tx_link, &frame);
    ADV_TEST_ASSERT(tx_link.tx.state == ISOTP_TX_STATE_SEND_CF, "TX resumed SEND_CF upon second FC CTS");

    /* Poll 4: transmits CF 3 (remaining 5 bytes -> payload fully transmitted -> IDLE!) */
    isotp_poll(&tx_link, 2500ULL, adv_bus_send_cb, &bus);
    ADV_TEST_ASSERT(tx_link.tx.state == ISOTP_TX_STATE_IDLE, "TX completed entire message and returned to IDLE");
    ADV_TEST_ASSERT(tx_link.tx.status == ISOTP_OK, "TX status is ISOTP_OK");

    /* Scenario 8.3: Truncated CF Frame (DLC < Remaining Bytes) */
    isotp_init(&rx_link, 0x7E0, 0x7E8, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));
    /* Receive FF declaring 11 bytes: 6 in FF, 5 remaining */
    uint8_t ff_11[8] = { 0x10, 0x0B, 1, 2, 3, 4, 5, 6 };
    frame.can_id = 0x7E8;
    frame.can_dlc = 8;
    frame.timestamp_us = 5000ULL;
    memcpy(frame.data, ff_11, 8);
    isotp_on_can_frame(&rx_link, &frame);
    ADV_TEST_ASSERT(rx_link.rx.state == ISOTP_RX_STATE_RECV_CF, "RX in RECV_CF waiting for 5 remaining bytes");

    /* Attacker sends CF with DLC=3 (Byte 0=SN, only 2 data bytes < 5 remaining) */
    frame.can_dlc = 3;
    frame.data[0] = 0x21;
    frame.data[1] = 0xAA;
    frame.data[2] = 0xBB;
    isotp_on_can_frame(&rx_link, &frame);

    ADV_TEST_ASSERT(rx_link.rx.state == ISOTP_RX_STATE_IDLE, "RX aborted to IDLE on truncated CF frame");
    ADV_TEST_ASSERT(rx_link.rx.status == ISOTP_ERR_TRUNCATED, "RX status set to ISOTP_ERR_TRUNCATED");
    ADV_TEST_ASSERT(!isotp_has_rx_data(&rx_link), "No partial data available from truncated CF");

    /* Scenario 8.4: Truncated Single Frame with DLC < SF_DL + 1 */
    can_frame_t trunc_sf;
    trunc_sf.can_id = 0x7E8;
    trunc_sf.can_dlc = 3;       /* DLC is 3 */
    trunc_sf.data[0] = 0x04;    /* Declared DL is 4 (requires DLC >= 5) */
    trunc_sf.data[1] = 0x11;
    trunc_sf.data[2] = 0x22;
    trunc_sf.timestamp_us = 6000ULL;

    isotp_on_can_frame(&rx_link, &trunc_sf);
    ADV_TEST_ASSERT(rx_link.rx.status == ISOTP_ERR_TRUNCATED, "Truncated SF (DLC < DL+1) sets ISOTP_ERR_TRUNCATED");
    ADV_TEST_ASSERT(!isotp_has_rx_data(&rx_link), "Truncated SF produces no RX data");
}

/* ========================================================================= */
/* Test Suite 9: ISO-TP Malicious CAN Stream & Fuzzing Stress Harness        */
/* ========================================================================= */
static void test_adversarial_isotp_fuzzing_stream(void) {
    printf("\n=== [SUITE 9] ISO-TP Malicious CAN Stream & Fuzzing Stress ===\n");

    isotp_link_t link;
    uint8_t tx_buf[512];
    uint8_t rx_buf[512];
    isotp_init(&link, 0x7E0, 0x7E8, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));

    /* Simple deterministic LCG random generator */
    uint32_t rng_state = 0x157652UL;
    #define ADV_RNG_NEXT() (rng_state = rng_state * 1664525UL + 1013904223UL)

    int fuzz_count = 0;
    /* Stream 10,000 completely randomized and corrupted CAN frames */
    for (int i = 0; i < 10000; i++) {
        fuzz_count++;
        can_frame_t bad_frame;
        uint32_t r = ADV_RNG_NEXT();

        /* Mix of IDs: targeted (0x7E8), functional (0x7DF), foreign (0x123), edge (0x000, 0x7FF) */
        uint32_t id_choice = r % 5;
        if (id_choice == 0) bad_frame.can_id = 0x7E8;
        else if (id_choice == 1) bad_frame.can_id = 0x7DF;
        else if (id_choice == 2) bad_frame.can_id = 0x123;
        else if (id_choice == 3) bad_frame.can_id = 0x000;
        else bad_frame.can_id = 0x7FF;

        bad_frame.can_dlc = (uint8_t)(ADV_RNG_NEXT() % 9); /* 0..8 */
        bad_frame.timestamp_us = 10000ULL + (uint64_t)i * 10ULL;

        for (int b = 0; b < 8; b++) {
            bad_frame.data[b] = (uint8_t)(ADV_RNG_NEXT() & 0xFF);
        }

        /* Must never crash, segfault, or hang */
        isotp_on_can_frame(&link, &bad_frame);

        /* Periodically poll with null callback to exercise timer transitions under fuzzing */
        if ((i % 100) == 0) {
            isotp_poll(&link, bad_frame.timestamp_us, NULL, NULL);
        }
    }

    ADV_TEST_ASSERT(fuzz_count == 10000 && link.rx.buf != NULL, "10,000 fuzzed CAN frames survived without crash or memory corruption");

    /* Verify complete FSM recovery after fuzzing stream */
    isotp_reset(&link);
    ADV_TEST_ASSERT(link.rx.state == ISOTP_RX_STATE_IDLE, "RX state restored to IDLE after reset");
    ADV_TEST_ASSERT(link.tx.state == ISOTP_TX_STATE_IDLE, "TX state restored to IDLE after reset");

    /* Deliver sample Single Frame */
    can_frame_t valid_sf;
    valid_sf.can_id = 0x7E8;
    valid_sf.can_dlc = 8;
    valid_sf.timestamp_us = 200000ULL;
    valid_sf.data[0] = 0x03;
    valid_sf.data[1] = 0x22;
    valid_sf.data[2] = 0xF4;
    valid_sf.data[3] = 0x05;
    memset(&valid_sf.data[4], 0x00, 4);

    isotp_on_can_frame(&link, &valid_sf);
    ADV_TEST_ASSERT(isotp_has_rx_data(&link), "RX accepts sample Single Frame immediately after fuzzing");

    uint8_t out[8];
    uint16_t copied = isotp_receive(&link, out, sizeof(out));
    ADV_TEST_ASSERT(copied == 3 && out[0] == 0x22 && out[1] == 0xF4 && out[2] == 0x05,
                    "Payload extracted post-fuzzing matches original diagnostic frame");
}

/* ========================================================================= */
/* Test Suite 10: UDS Client Fuzzing & Malicious Response Stream             */
/* ========================================================================= */
static void test_adversarial_uds_fuzzing_stream(void) {
    printf("\n=== [SUITE 10] UDS Client Fuzzing & Malicious Response Stream ===\n");

    uds_client_t client;
    uds_client_init(&client, NULL, NULL);

    uint32_t rng_state = 0x14229UL;

    int fuzz_count = 0;
    /* Feed 10,000 randomized UDS payloads into process_response */
    uint8_t fuzz_buf[256];
    for (int i = 0; i < 10000; i++) {
        fuzz_count++;
        uint16_t len = (uint16_t)((ADV_RNG_NEXT() % sizeof(fuzz_buf)) + 1);
        for (uint16_t b = 0; b < len; b++) {
            fuzz_buf[b] = (uint8_t)(ADV_RNG_NEXT() & 0xFF);
        }

        uint64_t ts = 1000000ULL + (uint64_t)i * 100ULL;
        /* Execute process_response - must handle any byte combination safely */
        (void)uds_client_process_response(&client, fuzz_buf, len, ts);

        /* Exercise poll */
        if ((i % 100) == 0) {
            (void)uds_client_poll(&client, ts);
        }
    }

    ADV_TEST_ASSERT(fuzz_count == 10000 && client.rx_buf != NULL, "10,000 fuzzed UDS response payloads processed safely");

    /* Verify full client recovery and sample telemetry parsing */
    uds_client_reset(&client);
    ADV_TEST_ASSERT(client.state == UDS_CLIENT_STATE_IDLE, "Client reset to IDLE post-fuzzing");

    uint64_t clean_ts = 5000000ULL;
    uds_status_t st = uds_client_request_did(&client, UDS_DID_OIL_TEMP, clean_ts);
    ADV_TEST_ASSERT(st == UDS_STATUS_OK, "Client successfully started DID request post-fuzzing");

    /* Deliver sample 75 °C oil temp response (0x62 0x20 0x2F 0x00 0x73) */
    uint8_t authentic_resp[5] = { 0x62, 0x20, 0x2F, 0x00, 0x73 };
    st = uds_client_process_response(&client, authentic_resp, sizeof(authentic_resp), clean_ts + 20000ULL);
    ADV_TEST_ASSERT(st == UDS_STATUS_OK, "Sample response accepted");

    const vehicle_telemetry_t *telem = uds_client_get_telemetry(&client);
    ADV_TEST_ASSERT(telem != NULL && telem->valid_flags[UDS_TELEM_IDX_OIL_TEMP], "Oil telemetry valid flag active");
    ADV_TEST_ASSERT(telem->oil_temp_c == 75, "Sample 75 °C decoded correctly");
}

/* ========================================================================= */
/* Test Suite 11: Comprehensive Payload Sweep (1 to 4095 Bytes Reassembly)   */
/* ========================================================================= */
static void test_adversarial_payload_sweep(void) {
    printf("\n=== [SUITE 11] Comprehensive Payload Sweep (1..4095 Bytes) ===\n");

    static uint8_t s_tx_buf[4096];
    static uint8_t s_rx_buf[4096];
    static uint8_t s_in_payload[4096];
    static uint8_t s_out_payload[4096];

    const uint16_t sweep_sizes[] = {
        1, 2, 3, 4, 5, 6, 7,        /* Single Frames */
        8, 9, 10, 11, 14, 15, 16,    /* First Frame + 1..2 CFs */
        21, 50, 100, 255, 256, 500,  /* Multi-frame medium */
        1024, 2048, 4094, 4095       /* Large and maximum multi-frame */
    };

    size_t num_sizes = sizeof(sweep_sizes) / sizeof(sweep_sizes[0]);

    for (size_t idx = 0; idx < num_sizes; idx++) {
        uint16_t len = sweep_sizes[idx];

        /* Populate payload with deterministic pattern */
        for (uint16_t b = 0; b < len; b++) {
            s_in_payload[b] = (uint8_t)((b * 31U + idx + 7U) & 0xFFU);
        }

        isotp_link_t tx_link;
        isotp_link_t rx_link;
        adv_bus_t bus_tx_rx;
        adv_bus_t bus_rx_tx;

        adv_bus_init(&bus_tx_rx);
        adv_bus_init(&bus_rx_tx);

        static uint8_t dummy_tx[64];
        static uint8_t dummy_rx[64];

        isotp_init(&tx_link, 0x7E0, 0x7E8, s_tx_buf, sizeof(s_tx_buf), dummy_rx, sizeof(dummy_rx));
        isotp_init(&rx_link, 0x7E8, 0x7E0, dummy_tx, sizeof(dummy_tx), s_rx_buf, sizeof(s_rx_buf));

        isotp_status_t st = isotp_send(&tx_link, s_in_payload, len);
        ADV_TEST_ASSERT(st == ISOTP_OK, "isotp_send accepted payload in sweep");

        uint64_t current_time = 1000ULL;
        can_frame_t frame;

        if (len <= 7) {
            /* Single Frame transfer */
            isotp_poll(&tx_link, current_time, adv_bus_send_cb, &bus_tx_rx);
            bool pop_ok = adv_bus_pop(&bus_tx_rx, &frame);
            ADV_TEST_ASSERT(pop_ok, "Popped SF from bus");
            isotp_on_can_frame(&rx_link, &frame);
        } else {
            /* Multi-Frame transfer */
            /* 1. TX emits First Frame */
            isotp_poll(&tx_link, current_time, adv_bus_send_cb, &bus_tx_rx);
            bool pop_ok = adv_bus_pop(&bus_tx_rx, &frame);
            ADV_TEST_ASSERT(pop_ok, "Popped FF from bus");
            isotp_on_can_frame(&rx_link, &frame);

            /* 2. RX emits Flow Control */
            current_time += 100;
            isotp_poll(&rx_link, current_time, adv_bus_send_cb, &bus_rx_tx);
            pop_ok = adv_bus_pop(&bus_rx_tx, &frame);
            ADV_TEST_ASSERT(pop_ok, "Popped FC from bus");
            isotp_on_can_frame(&tx_link, &frame);

            /* 3. Stream CFs */
            while (tx_link.tx.state == ISOTP_TX_STATE_SEND_CF) {
                current_time += 10;
                isotp_poll(&tx_link, current_time, adv_bus_send_cb, &bus_tx_rx);
                while (adv_bus_pop(&bus_tx_rx, &frame)) {
                    isotp_on_can_frame(&rx_link, &frame);
                }
            }
        }

        ADV_TEST_ASSERT(tx_link.tx.state == ISOTP_TX_STATE_IDLE, "TX returned to IDLE");
        ADV_TEST_ASSERT(rx_link.rx.state == ISOTP_RX_STATE_COMPLETE, "RX completed transfer");
        ADV_TEST_ASSERT(isotp_has_rx_data(&rx_link), "RX data flagged available");

        memset(s_out_payload, 0, sizeof(s_out_payload));
        uint16_t copied = isotp_receive(&rx_link, s_out_payload, sizeof(s_out_payload));
        ADV_TEST_ASSERT(copied == len, "Received length matches transmitted length exactly");
        ADV_TEST_ASSERT(memcmp(s_in_payload, s_out_payload, len) == 0,
                        "Payload bytes match");
    }
}

/* ========================================================================= */
/* Main Execution Entry Point                                                */
/* ========================================================================= */
static void test_body_controller_dtc_transport(void) {
    uint8_t tx[4], rx[32], request[4];
    isotp_link_t link;
    adv_bus_t bus;
    can_frame_t frame;
    adv_bus_init(&bus);
    isotp_init(&link, 0x70E, 0x778, tx, sizeof(tx), rx, sizeof(rx));
    const uint16_t request_len = uds_build_read_dtc_request(0xFF, request, sizeof(request));
    ADV_TEST_ASSERT(isotp_send(&link, request, request_len) == ISOTP_OK, "BCM DTC read queued");
    isotp_poll(&link, 1000, adv_bus_send_cb, &bus);
    const uint8_t wire_request[] = {3, 0x19, 0x02, 0xFF};
    ADV_TEST_ASSERT(adv_bus_pop(&bus, &frame) && frame.can_id == 0x70E &&
                    memcmp(frame.data, wire_request, sizeof(wire_request)) == 0,
                    "Read request is addressed to J519");

    const uint8_t first[] = {0x10, 11, 0x59, 0x02, 0xFF, 0x92, 0x6A, 0x29};
    can_frame_init(&frame, 0x7E8, first, sizeof(first), 2000);
    isotp_on_can_frame(&link, &frame);
    ADV_TEST_ASSERT(link.rx.state == ISOTP_RX_STATE_IDLE, "Engine response cannot satisfy a BCM read");

    frame.can_id = 0x778;
    isotp_on_can_frame(&link, &frame);
    isotp_poll(&link, 2100, adv_bus_send_cb, &bus);
    ADV_TEST_ASSERT(adv_bus_pop(&bus, &frame) && frame.can_id == 0x70E && frame.data[0] == 0x30,
                    "Flow control goes to the BCM");

    const uint8_t rest[] = {0x21, 0x09, 0xC0, 0x10, 0, 0x08, 0, 0};
    const uint8_t expected[] = {0x59, 0x02, 0xFF, 0x92, 0x6A, 0x29, 0x09, 0xC0, 0x10, 0, 0x08};
    can_frame_init(&frame, 0x778, rest, sizeof(rest), 3000);
    isotp_on_can_frame(&link, &frame);
    uint8_t payload[sizeof(expected)];
    ADV_TEST_ASSERT(isotp_receive(&link, payload, sizeof(payload)) == sizeof(expected) &&
                    memcmp(payload, expected, sizeof(payload)) == 0, "Both BCM fault records reassembled");
}

int main(void) {
    test_body_controller_dtc_transport();
    printf("====================================================================\n");
    printf("ISO-TP & UDS ADVERSARIAL STRESS TEST SUITE\n");
    printf("Škoda Octavia A7 1.6 MPI CWVA (C17 / Zero-Allocation)\n");
    printf("====================================================================\n");

    test_adversarial_sn_tampering();
    test_adversarial_corrupted_flow_control();
    test_adversarial_n_cr_timeout_and_recovery();
    test_adversarial_payload_boundaries();
    test_adversarial_rapid_single_frame_preemption();
    test_adversarial_uds_nrc78_flood();
    test_adversarial_malformed_uds_responses();
    test_adversarial_extended_edge_cases();
    test_adversarial_isotp_fuzzing_stream();
    test_adversarial_uds_fuzzing_stream();
    test_adversarial_payload_sweep();

    printf("\n====================================================================\n");
    printf("ADVERSARIAL STRESS VERIFICATION SUMMARY:\n");
    printf("  Total Invocations: %d\n", g_tests_run);
    printf("  Total Passed:      %d\n", g_tests_passed);
    printf("  Total Failed:      %d\n", g_tests_failed);
    printf("====================================================================\n");

    if (g_tests_failed > 0) {
        printf("VERDICT: REQUEST_CHANGES (Failures detected)\n");
        return 1;
    }

    printf("All ISO-TP and UDS stress tests passed\n");
    return 0;
}


