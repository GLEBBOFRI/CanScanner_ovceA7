#include "../src/isotp/isotp.h"
#include "../src/sim/can_bus_sim.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>

static int tests_run = 0;
static int tests_passed = 0;

#define TEST_ASSERT(cond, msg) do { \
    tests_run++; \
    if (cond) { \
        tests_passed++; \
        printf("  [OK]   %s\n", (msg)); \
    } else { \
        printf("  [FAIL] %s (line %d: %s)\n", (msg), __LINE__, #cond); \
    } \
} while(0)

/* Virtual bus context for interconnecting two ISO-TP links in tests */
typedef struct {
    can_frame_t queue[64];
    size_t count;
    size_t head;
    size_t tail;
} test_virtual_bus_t;

static void test_bus_init(test_virtual_bus_t *bus) {
    memset(bus, 0, sizeof(*bus));
}

static void test_bus_send_cb(const can_frame_t *frame, void *user_data) {
    test_virtual_bus_t *bus = (test_virtual_bus_t *)user_data;
    if (bus->count < 64) {
        bus->queue[bus->tail] = *frame;
        bus->tail = (bus->tail + 1) % 64;
        bus->count++;
    }
}

static bool test_bus_pop(test_virtual_bus_t *bus, can_frame_t *out_frame) {
    if (bus->count == 0) return false;
    *out_frame = bus->queue[bus->head];
    bus->head = (bus->head + 1) % 64;
    bus->count--;
    return true;
}

/* ========================================================================= */
/* Test Suite 1: Single Frame Packing, Unpacking, and Validation             */
/* ========================================================================= */
static void test_sf_pack_unpack(void) {
    printf("--- Running test_sf_pack_unpack ---\n");

    can_frame_t frame;
    uint8_t payload[7] = { 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07 };
    uint8_t out_buf[8];
    uint8_t out_len = 0;

    /* Verify SF packing for all valid lengths 1..7 */
    for (uint8_t len = 1; len <= 7; len++) {
        memset(&frame, 0xFF, sizeof(frame));
        bool ok = isotp_pack_sf(0x7E0, payload, len, &frame);
        TEST_ASSERT(ok, "isotp_pack_sf returns true for valid length 1..7");
        TEST_ASSERT(frame.can_id == 0x7E0, "Frame CAN ID matches 0x7E0");
        TEST_ASSERT(frame.can_dlc == 8, "Frame DLC is 8 (zero-padded)");
        TEST_ASSERT(frame.data[0] == len, "Byte 0 PCI=0x0 and DL=len");
        TEST_ASSERT(memcmp(&frame.data[1], payload, len) == 0, "Payload bytes copied accurately");

        /* Verify zero-padding for remaining bytes */
        for (int i = 1 + len; i < 8; i++) {
            TEST_ASSERT(frame.data[i] == 0x00, "Unused trailing byte zero padded");
        }

        /* Unpack and verify */
        memset(out_buf, 0, sizeof(out_buf));
        out_len = 0;
        bool unpack_ok = isotp_unpack_sf(&frame, out_buf, &out_len);
        TEST_ASSERT(unpack_ok, "isotp_unpack_sf successfully unpacks valid SF");
        TEST_ASSERT(out_len == len, "Unpacked length matches original length");
        TEST_ASSERT(memcmp(out_buf, payload, len) == 0, "Unpacked data matches original payload");
    }

    /* Edge case: len == 0 rejected */
    bool ok_zero = isotp_pack_sf(0x7E0, payload, 0, &frame);
    TEST_ASSERT(!ok_zero, "Packing SF with len 0 is rejected");

    /* Edge case: len > 7 rejected */
    bool ok_large = isotp_pack_sf(0x7E0, payload, 8, &frame);
    TEST_ASSERT(!ok_large, "Packing SF with len > 7 is rejected");

    /* Truncated CAN DLC rejected */
    frame.can_dlc = 3;
    frame.data[0] = 0x05; /* Declares 5 bytes payload, but DLC is only 3 */
    bool unpack_trunc = isotp_unpack_sf(&frame, out_buf, &out_len);
    TEST_ASSERT(!unpack_trunc, "Unpacking truncated SF frame is rejected");

    /* SF with SF_DL == 0 rejected */
    frame.can_dlc = 8;
    frame.data[0] = 0x00;
    bool unpack_zero_dl = isotp_unpack_sf(&frame, out_buf, &out_len);
    TEST_ASSERT(!unpack_zero_dl, "Unpacking SF with SF_DL == 0 is rejected");
}

/* ========================================================================= */
/* Test Suite 2: First Frame and Consecutive Frame Pack/Unpack               */
/* ========================================================================= */
static void test_ff_cf_pack_unpack(void) {
    printf("--- Running test_ff_cf_pack_unpack ---\n");

    can_frame_t frame;
    uint8_t payload[20] = {
        'A', 'B', 'C', 'D', 'E', 'F', 'G', 'H', 'I', 'J',
        'K', 'L', 'M', 'N', 'O', 'P', 'Q', 'R', 'S', 'T'
    };

    /* First Frame packing */
    bool ff_ok = isotp_pack_ff(0x7E8, payload, 20, &frame);
    TEST_ASSERT(ff_ok, "isotp_pack_ff returns true for 20 bytes");
    TEST_ASSERT(frame.can_id == 0x7E8, "FF CAN ID matches 0x7E8");
    TEST_ASSERT(frame.can_dlc == 8, "FF CAN DLC is 8");
    TEST_ASSERT(frame.data[0] == 0x10, "FF Byte 0 is 0x10 (high 4 bits of 20 = 0)");
    TEST_ASSERT(frame.data[1] == 0x14, "FF Byte 1 is 0x14 (low 8 bits of 20 = 0x14)");
    TEST_ASSERT(memcmp(&frame.data[2], payload, 6) == 0, "First 6 payload bytes present in FF");

    /* First Frame unpacking */
    uint16_t unpacked_total_len = 0;
    uint8_t first_6[6];
    bool unpack_ff_ok = isotp_unpack_ff(&frame, &unpacked_total_len, first_6);
    TEST_ASSERT(unpack_ff_ok, "isotp_unpack_ff succeeds");
    TEST_ASSERT(unpacked_total_len == 20, "Unpacked total length is 20");
    TEST_ASSERT(memcmp(first_6, payload, 6) == 0, "First 6 bytes match payload");

    /* Consecutive Frame packing */
    bool cf_ok = isotp_pack_cf(0x7E8, &payload[6], 7, 1, &frame);
    TEST_ASSERT(cf_ok, "isotp_pack_cf returns true for SN=1, 7 bytes");
    TEST_ASSERT(frame.data[0] == 0x21, "CF Byte 0 is 0x21 (PCI=0x2, SN=1)");
    TEST_ASSERT(memcmp(&frame.data[1], &payload[6], 7) == 0, "CF payload matches slice");

    /* Consecutive Frame unpacking */
    uint8_t out_sn = 0;
    const uint8_t *out_payload = NULL;
    uint8_t out_chunk_len = 0;
    bool unpack_cf_ok = isotp_unpack_cf(&frame, &out_sn, &out_payload, &out_chunk_len);
    TEST_ASSERT(unpack_cf_ok, "isotp_unpack_cf succeeds");
    TEST_ASSERT(out_sn == 1, "Unpacked SN is 1");
    TEST_ASSERT(out_chunk_len == 7, "Unpacked chunk length is 7");
    TEST_ASSERT(memcmp(out_payload, &payload[6], 7) == 0, "Unpacked CF payload matches");

    /* Packing FF < 8 bytes must be rejected */
    bool ff_invalid_small = isotp_pack_ff(0x7E8, payload, 7, &frame);
    TEST_ASSERT(!ff_invalid_small, "Packing FF with length < 8 rejected per ISO 15765-2");

    /* Packing FF > 4095 bytes must be rejected */
    bool ff_invalid_large = isotp_pack_ff(0x7E8, payload, 4096, &frame);
    TEST_ASSERT(!ff_invalid_large, "Packing FF with length > 4095 rejected");
}

/* ========================================================================= */
/* Test Suite 3: Flow Control Pack/Unpack and STmin Decoding                 */
/* ========================================================================= */
static void test_fc_and_stmin(void) {
    printf("--- Running test_fc_and_stmin ---\n");

    can_frame_t frame;
    uint8_t fs = 0, bs = 0, st_min = 0;

    /* Flow Control CTS */
    bool fc_cts_ok = isotp_pack_fc(0x7E0, ISOTP_FS_CTS, 10, 0x14, &frame);
    TEST_ASSERT(fc_cts_ok, "Pack FC CTS succeeds");
    TEST_ASSERT(frame.data[0] == 0x30, "FC Byte 0 is 0x30 (CTS)");
    TEST_ASSERT(frame.data[1] == 10, "FC Byte 1 BS is 10");
    TEST_ASSERT(frame.data[2] == 0x14, "FC Byte 2 STmin is 0x14 (20 ms)");
    for (int i = 3; i < 8; i++) {
        TEST_ASSERT(frame.data[i] == 0x00, "FC trailing bytes zero-padded");
    }

    bool unpack_cts = isotp_unpack_fc(&frame, &fs, &bs, &st_min);
    TEST_ASSERT(unpack_cts && fs == 0 && bs == 10 && st_min == 0x14, "Unpack FC CTS matches");

    /* Flow Control WAIT */
    bool fc_wait_ok = isotp_pack_fc(0x7E0, ISOTP_FS_WAIT, 0, 0, &frame);
    TEST_ASSERT(fc_wait_ok && frame.data[0] == 0x31, "Pack FC WAIT has Byte 0 0x31");

    /* Flow Control OVFLW */
    bool fc_ovflw_ok = isotp_pack_fc(0x7E0, ISOTP_FS_OVFLW, 0, 0, &frame);
    TEST_ASSERT(fc_ovflw_ok && frame.data[0] == 0x32, "Pack FC OVFLW has Byte 0 0x32");

    /* STmin decoding: milliseconds (0x00..0x7F) */
    TEST_ASSERT(isotp_decode_stmin_us(0x00) == 0ULL, "STmin 0x00 decodes to 0 us");
    TEST_ASSERT(isotp_decode_stmin_us(0x05) == 5000ULL, "STmin 0x05 decodes to 5000 us (5 ms)");
    TEST_ASSERT(isotp_decode_stmin_us(0x7F) == 127000ULL, "STmin 0x7F decodes to 127000 us (127 ms)");

    /* STmin decoding: microseconds (0xF1..0xF9) */
    TEST_ASSERT(isotp_decode_stmin_us(0xF1) == 100ULL, "STmin 0xF1 decodes to 100 us");
    TEST_ASSERT(isotp_decode_stmin_us(0xF5) == 500ULL, "STmin 0xF5 decodes to 500 us");
    TEST_ASSERT(isotp_decode_stmin_us(0xF9) == 900ULL, "STmin 0xF9 decodes to 900 us");

    /* STmin reserved values fall back to 127 ms per ISO standard */
    TEST_ASSERT(isotp_decode_stmin_us(0x80) == 127000ULL, "STmin 0x80 reserved falls back to 127 ms");
    TEST_ASSERT(isotp_decode_stmin_us(0xFF) == 127000ULL, "STmin 0xFF reserved falls back to 127 ms");
}

/* ========================================================================= */
/* Test Suite 4: End-to-End Single Frame Transfer                            */
/* ========================================================================= */
static void test_sf_e2e_transfer(void) {
    printf("--- Running test_sf_e2e_transfer ---\n");

    test_virtual_bus_t bus;
    test_bus_init(&bus);

    isotp_link_t tester_link;
    isotp_link_t ecu_link;
    uint8_t tester_tx_buf[128], tester_rx_buf[128];
    uint8_t ecu_tx_buf[128], ecu_rx_buf[128];

    isotp_init(&tester_link, 0x7E0, 0x7E8, tester_tx_buf, sizeof(tester_tx_buf), tester_rx_buf, sizeof(tester_rx_buf));
    isotp_init(&ecu_link, 0x7E8, 0x7E0, ecu_tx_buf, sizeof(ecu_tx_buf), ecu_rx_buf, sizeof(ecu_rx_buf));

    /* 1. Tester sends 3-byte diagnostic request: 0x22 0x20 0x2F (Read Oil Temp) */
    uint8_t req_data[3] = { 0x22, 0x20, 0x2F };
    isotp_status_t st = isotp_send(&tester_link, req_data, sizeof(req_data));
    TEST_ASSERT(st == ISOTP_OK, "Tester enqueued SF request");
    TEST_ASSERT(!isotp_is_tx_idle(&tester_link), "Tester TX is busy");

    /* Poll tester to emit frame onto bus */
    isotp_poll(&tester_link, 1000, test_bus_send_cb, &bus);
    TEST_ASSERT(isotp_is_tx_idle(&tester_link), "Tester TX is idle after sending SF");

    /* Deliver frame to ECU */
    can_frame_t f;
    bool got_bus_frame = test_bus_pop(&bus, &f);
    TEST_ASSERT(got_bus_frame, "Bus popped frame from tester");
    TEST_ASSERT(f.can_id == 0x7E0, "Frame CAN ID is 0x7E0");
    TEST_ASSERT(f.data[0] == 0x03, "Frame PCI is SF with length 3");

    isotp_on_can_frame(&ecu_link, &f);
    TEST_ASSERT(isotp_has_rx_data(&ecu_link), "ECU has received full request");

    uint8_t received_req[16];
    uint16_t rx_len = isotp_receive(&ecu_link, received_req, sizeof(received_req));
    TEST_ASSERT(rx_len == 3, "ECU received exactly 3 bytes");
    TEST_ASSERT(memcmp(received_req, req_data, 3) == 0, "ECU received request bytes match exactly");
    TEST_ASSERT(!isotp_has_rx_data(&ecu_link), "ECU rx_data cleared after receive");

    /* 2. ECU sends 5-byte positive response: 0x62 0x20 0x2F 0x00 0x87 */
    uint8_t resp_data[5] = { 0x62, 0x20, 0x2F, 0x00, 0x87 };
    st = isotp_send(&ecu_link, resp_data, sizeof(resp_data));
    TEST_ASSERT(st == ISOTP_OK, "ECU enqueued SF response");

    isotp_poll(&ecu_link, 2000, test_bus_send_cb, &bus);
    got_bus_frame = test_bus_pop(&bus, &f);
    TEST_ASSERT(got_bus_frame && f.can_id == 0x7E8, "Bus popped response from ECU on 0x7E8");

    isotp_on_can_frame(&tester_link, &f);
    TEST_ASSERT(isotp_has_rx_data(&tester_link), "Tester has received full response");

    uint8_t received_resp[16];
    rx_len = isotp_receive(&tester_link, received_resp, sizeof(received_resp));
    TEST_ASSERT(rx_len == 5, "Tester received exactly 5 bytes");
    TEST_ASSERT(memcmp(received_resp, resp_data, 5) == 0, "Tester received response bytes match");
}

/* ========================================================================= */
/* Test Suite 5: Multi-Frame Transmission with Sequence Number Rollover      */
/* ========================================================================= */
static void test_multi_frame_sn_rollover(void) {
    printf("--- Running test_multi_frame_sn_rollover ---\n");

    test_virtual_bus_t bus;
    test_bus_init(&bus);

    isotp_link_t sender;
    isotp_link_t receiver;
    uint8_t sender_tx_buf[512], sender_rx_buf[64];
    uint8_t receiver_tx_buf[64], receiver_rx_buf[512];

    isotp_init(&sender, 0x7E0, 0x7E8, sender_tx_buf, sizeof(sender_tx_buf), sender_rx_buf, sizeof(sender_rx_buf));
    isotp_init(&receiver, 0x7E8, 0x7E0, receiver_tx_buf, sizeof(receiver_tx_buf), receiver_rx_buf, sizeof(receiver_rx_buf));

    /* 150-byte payload: requires 1 FF (6 bytes) + 21 CFs (7*20 + 4 = 144 bytes).
     * Sequence Numbers will cycle: 1..15, then roll over to 0..5. */
    uint8_t payload[150];
    for (size_t i = 0; i < sizeof(payload); i++) {
        payload[i] = (uint8_t)((i * 17 + 5) & 0xFF);
    }

    isotp_status_t st = isotp_send(&sender, payload, sizeof(payload));
    TEST_ASSERT(st == ISOTP_OK, "Sender enqueued 150-byte multi-frame payload");

    /* Step 1: Sender emits First Frame */
    uint64_t current_time = 1000;
    isotp_poll(&sender, current_time, test_bus_send_cb, &bus);

    can_frame_t f;
    bool got = test_bus_pop(&bus, &f);
    TEST_ASSERT(got && f.can_id == 0x7E0, "Popped First Frame from sender");
    TEST_ASSERT((f.data[0] >> 4) == ISOTP_PCI_FF, "Frame is First Frame (0x10)");

    /* Receiver processes First Frame */
    isotp_on_can_frame(&receiver, &f);
    TEST_ASSERT(!isotp_has_rx_data(&receiver), "Receiver is not complete after First Frame");

    /* Receiver poll generates Flow Control CTS */
    current_time += 1000;
    isotp_poll(&receiver, current_time, test_bus_send_cb, &bus);
    got = test_bus_pop(&bus, &f);
    TEST_ASSERT(got && f.can_id == 0x7E8, "Popped Flow Control from receiver");
    TEST_ASSERT(f.data[0] == 0x30, "Flow Control is CTS (0x30)");

    /* Sender receives Flow Control CTS */
    isotp_on_can_frame(&sender, &f);

    /* Step 2: Sender transmits all Consecutive Frames (BS=0 unlimited) */
    uint8_t expected_cf_sn = 1;
    int cf_count = 0;

    while (!isotp_is_tx_idle(&sender)) {
        current_time += 2000;
        isotp_poll(&sender, current_time, test_bus_send_cb, &bus);

        while (test_bus_pop(&bus, &f)) {
            cf_count++;
            uint8_t pci = f.data[0] >> 4;
            uint8_t sn = f.data[0] & 0x0F;
            TEST_ASSERT(pci == ISOTP_PCI_CF, "Frame is Consecutive Frame");
            TEST_ASSERT(sn == expected_cf_sn, "CF sequence number matches expected");

            /* Deliver to receiver */
            isotp_on_can_frame(&receiver, &f);

            /* Increment expected SN with modulo 16 rollover */
            expected_cf_sn = (expected_cf_sn + 1) & 0x0F;
        }
    }

    TEST_ASSERT(cf_count == 21, "Exactly 21 Consecutive Frames transmitted");
    TEST_ASSERT(isotp_has_rx_data(&receiver), "Receiver completed reassembly");

    uint8_t reassembled[256];
    uint16_t rx_len = isotp_receive(&receiver, reassembled, sizeof(reassembled));
    TEST_ASSERT(rx_len == 150, "Reassembled length is exactly 150 bytes");
    TEST_ASSERT(memcmp(reassembled, payload, 150) == 0, "150-byte payload verified bit-for-bit after SN rollover");
}

/* ========================================================================= */
/* Test Suite 6: Flow Control Pacing (BlockSize, WAIT, OVFLW)                */
/* ========================================================================= */
static void test_flow_control_features(void) {
    printf("--- Running test_flow_control_features ---\n");

    test_virtual_bus_t bus;
    test_bus_init(&bus);

    isotp_link_t sender;
    uint8_t sender_tx_buf[256], sender_rx_buf[64];
    isotp_init(&sender, 0x7E0, 0x7E8, sender_tx_buf, sizeof(sender_tx_buf), sender_rx_buf, sizeof(sender_rx_buf));

    uint8_t payload[30] = {0};
    memset(payload, 0x55, sizeof(payload));

    /* 1. Test FC OVFLW causes sender to abort with ISOTP_OVERFLOW */
    isotp_send(&sender, payload, sizeof(payload));
    uint64_t now = 1000;
    isotp_poll(&sender, now, test_bus_send_cb, &bus); /* Emits FF */
    can_frame_t ff_frame;
    test_bus_pop(&bus, &ff_frame);

    /* Inject FC OVFLW (0x32) */
    can_frame_t fc_ovflw;
    isotp_pack_fc(0x7E8, ISOTP_FS_OVFLW, 0, 0, &fc_ovflw);
    fc_ovflw.timestamp_us = now + 1000;
    isotp_on_can_frame(&sender, &fc_ovflw);

    TEST_ASSERT(isotp_is_tx_idle(&sender), "Sender aborted to IDLE on FC OVFLW");
    TEST_ASSERT(isotp_get_tx_status(&sender) == ISOTP_OVERFLOW, "Sender status is ISOTP_OVERFLOW");

    /* 2. Test FC WAIT resets N_Bs timer; exceeding WFTmax triggers timeout */
    isotp_reset(&sender);
    isotp_set_wft_max(&sender, 2); /* Limit to 2 WAIT frames */

    isotp_send(&sender, payload, sizeof(payload));
    now += 5000;
    isotp_poll(&sender, now, test_bus_send_cb, &bus); /* Emits FF */
    test_bus_pop(&bus, &ff_frame);

    can_frame_t fc_wait;
    isotp_pack_fc(0x7E8, ISOTP_FS_WAIT, 0, 0, &fc_wait);

    /* 1st WAIT */
    fc_wait.timestamp_us = now + 1000;
    isotp_on_can_frame(&sender, &fc_wait);
    TEST_ASSERT(!isotp_is_tx_idle(&sender), "Sender stays waiting after 1st FC WAIT");

    /* 2nd WAIT */
    fc_wait.timestamp_us = now + 2000;
    isotp_on_can_frame(&sender, &fc_wait);
    TEST_ASSERT(!isotp_is_tx_idle(&sender), "Sender stays waiting after 2nd FC WAIT (at WFTmax)");

    /* 3rd WAIT (exceeds WFTmax=2) */
    fc_wait.timestamp_us = now + 3000;
    isotp_on_can_frame(&sender, &fc_wait);
    TEST_ASSERT(isotp_is_tx_idle(&sender), "Sender aborted after exceeding WFTmax");
    TEST_ASSERT(isotp_get_tx_status(&sender) == ISOTP_TIMEOUT, "Sender status is ISOTP_TIMEOUT");

    /* 3. Test BlockSize Pacing: pause after BS frames and wait for intermediate FC */
    isotp_reset(&sender);
    isotp_send(&sender, payload, sizeof(payload));
    now += 10000;
    isotp_poll(&sender, now, test_bus_send_cb, &bus);
    test_bus_pop(&bus, &ff_frame);

    /* Peer sends FC CTS with BlockSize = 2 */
    can_frame_t fc_bs2;
    isotp_pack_fc(0x7E8, ISOTP_FS_CTS, 2, 0, &fc_bs2);
    fc_bs2.timestamp_us = now + 1000;
    isotp_on_can_frame(&sender, &fc_bs2);

    /* Sender emits CF1 and CF2 */
    now += 2000;
    isotp_poll(&sender, now, test_bus_send_cb, &bus);
    can_frame_t cf1;
    bool got_cf1 = test_bus_pop(&bus, &cf1);
    TEST_ASSERT(got_cf1 && cf1.data[0] == 0x21, "Sender emitted CF1");

    now += 2000;
    isotp_poll(&sender, now, test_bus_send_cb, &bus);
    can_frame_t cf2;
    bool got_cf2 = test_bus_pop(&bus, &cf2);
    TEST_ASSERT(got_cf2 && cf2.data[0] == 0x22, "Sender emitted CF2");

    /* After 2 frames, sender must pause and not emit CF3 until next FC */
    now += 2000;
    isotp_poll(&sender, now, test_bus_send_cb, &bus);
    can_frame_t cf3;
    bool got_cf3 = test_bus_pop(&bus, &cf3);
    TEST_ASSERT(!got_cf3, "Sender properly paused after BlockSize=2 frames");

    /* Send second FC CTS */
    fc_bs2.timestamp_us = now + 1000;
    isotp_on_can_frame(&sender, &fc_bs2);

    /* Now sender should resume and emit CF3 */
    now += 2000;
    isotp_poll(&sender, now, test_bus_send_cb, &bus);
    got_cf3 = test_bus_pop(&bus, &cf3);
    TEST_ASSERT(got_cf3 && cf3.data[0] == 0x23, "Sender resumed and emitted CF3 after second FC");
}

/* ========================================================================= */
/* Test Suite 7: Maximum 4095-Byte Payload Full Transfer                     */
/* ========================================================================= */
static void test_max_4095_byte_transfer(void) {
    printf("--- Running test_max_4095_byte_transfer ---\n");

    test_virtual_bus_t bus;
    test_bus_init(&bus);

    isotp_link_t sender;
    isotp_link_t receiver;
    static uint8_t sender_tx_buf[4096];
    static uint8_t sender_rx_buf[64];
    static uint8_t receiver_tx_buf[64];
    static uint8_t receiver_rx_buf[4096];

    isotp_init(&sender, 0x7E0, 0x7E8, sender_tx_buf, sizeof(sender_tx_buf), sender_rx_buf, sizeof(sender_rx_buf));
    isotp_init(&receiver, 0x7E8, 0x7E0, receiver_tx_buf, sizeof(receiver_tx_buf), receiver_rx_buf, sizeof(receiver_rx_buf));

    /* Populate 4095-byte payload with algorithmic pattern */
    static uint8_t payload[4095];
    for (size_t i = 0; i < 4095; i++) {
        payload[i] = (uint8_t)((i * 37 + 13) ^ (i >> 3));
    }

    isotp_status_t st = isotp_send(&sender, payload, 4095);
    TEST_ASSERT(st == ISOTP_OK, "Enqueued maximum 4095-byte payload");

    /* 1. Send First Frame */
    uint64_t now = 100000;
    isotp_poll(&sender, now, test_bus_send_cb, &bus);

    can_frame_t f;
    bool got = test_bus_pop(&bus, &f);
    TEST_ASSERT(got, "First Frame popped from bus");
    TEST_ASSERT(f.data[0] == 0x1F && f.data[1] == 0xFF, "FF length bytes encode 4095 (0x0FFF)");

    isotp_on_can_frame(&receiver, &f);

    /* 2. Receiver responds with Flow Control CTS (BS=0, STmin=0) */
    now += 1000;
    isotp_poll(&receiver, now, test_bus_send_cb, &bus);
    got = test_bus_pop(&bus, &f);
    TEST_ASSERT(got && f.data[0] == 0x30, "Receiver sent FC CTS");

    isotp_on_can_frame(&sender, &f);

    /* 3. Stream all 585 Consecutive Frames (6 in FF, remaining 4089 in 584*7 + 1 = 585 CFs) */
    int cf_count = 0;
    uint8_t expected_sn = 1;

    while (!isotp_is_tx_idle(&sender)) {
        now += 100;
        isotp_poll(&sender, now, test_bus_send_cb, &bus);

        while (test_bus_pop(&bus, &f)) {
            cf_count++;
            uint8_t pci = f.data[0] >> 4;
            uint8_t sn = f.data[0] & 0x0F;
            if (pci != ISOTP_PCI_CF || sn != expected_sn) {
                printf("Error at CF #%d: expected SN %d, got %d\n", cf_count, expected_sn, sn);
            }
            isotp_on_can_frame(&receiver, &f);
            expected_sn = (expected_sn + 1) & 0x0F;
        }
    }

    TEST_ASSERT(cf_count == 585, "Transmitted exactly 585 Consecutive Frames");
    TEST_ASSERT(isotp_has_rx_data(&receiver), "Receiver completed 4095-byte payload reassembly");

    static uint8_t rx_dest[4096];
    uint16_t copied = isotp_receive(&receiver, rx_dest, sizeof(rx_dest));
    TEST_ASSERT(copied == 4095, "Received exactly 4095 bytes");
    TEST_ASSERT(memcmp(rx_dest, payload, 4095) == 0, "4095-byte payload verified bit-for-bit with 36 SN rollovers");
}

/* ========================================================================= */
/* Test Suite 8: Protocol Timeouts (N_Bs, N_Cr) and Clean Reset              */
/* ========================================================================= */
static void test_protocol_timeouts(void) {
    printf("--- Running test_protocol_timeouts ---\n");

    test_virtual_bus_t bus;
    test_bus_init(&bus);

    isotp_link_t link;
    uint8_t tx_buf[256], rx_buf[256];
    isotp_init(&link, 0x7E0, 0x7E8, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));
    /* Set custom short timeouts: N_Bs = 50ms, N_Cr = 50ms */
    isotp_set_timeouts(&link, 50000, 50000, 50000, 50000, 50000);

    /* 1. N_Bs Timeout: Transmitter waits for Flow Control which never arrives */
    uint8_t payload[20] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20};
    isotp_send(&link, payload, sizeof(payload));

    uint64_t now = 100000;
    isotp_poll(&link, now, test_bus_send_cb, &bus); /* Emits FF, enters WAIT_FC */

    /* Poll at 20ms: no timeout yet */
    now += 20000;
    isotp_poll(&link, now, test_bus_send_cb, &bus);
    TEST_ASSERT(!isotp_is_tx_idle(&link), "Transmitter still waiting at 20 ms");

    /* Poll at 60ms (> 50ms N_Bs): timeout triggers */
    now += 40000;
    isotp_poll(&link, now, test_bus_send_cb, &bus);
    TEST_ASSERT(isotp_is_tx_idle(&link), "Transmitter reset to IDLE on N_Bs timeout");
    TEST_ASSERT(isotp_get_tx_status(&link) == ISOTP_TIMEOUT, "Transmitter status is ISOTP_TIMEOUT");

    /* 2. N_Cr Timeout: Receiver waits for CF which never arrives */
    can_frame_t ff_frame;
    isotp_pack_ff(0x7E8, payload, 20, &ff_frame);
    ff_frame.timestamp_us = now;
    isotp_on_can_frame(&link, &ff_frame); /* Receiver enters RECV_CF */

    /* Poll at 20ms: no timeout yet */
    now += 20000;
    isotp_poll(&link, now, test_bus_send_cb, &bus);
    TEST_ASSERT(isotp_get_rx_status(&link) == ISOTP_BUSY, "Receiver still waiting for CF at 20 ms");

    /* Poll at 60ms (> 50ms N_Cr): timeout triggers */
    now += 40000;
    isotp_poll(&link, now, test_bus_send_cb, &bus);
    TEST_ASSERT(isotp_get_rx_status(&link) == ISOTP_TIMEOUT, "Receiver status is ISOTP_TIMEOUT on N_Cr timeout");
    TEST_ASSERT(!isotp_has_rx_data(&link), "Incomplete payload discarded on timeout");

    /* 3. Clean Reset */
    isotp_reset(&link);
    TEST_ASSERT(isotp_get_tx_status(&link) == ISOTP_OK, "TX status cleared to ISOTP_OK on reset");
    TEST_ASSERT(isotp_get_rx_status(&link) == ISOTP_OK, "RX status cleared to ISOTP_OK on reset");
}

/* ========================================================================= */
/* Test Suite 9: Malformed Frames, Truncations, and Preemption               */
/* ========================================================================= */
static void test_malformed_and_edge_cases(void) {
    printf("--- Running test_malformed_and_edge_cases ---\n");

    isotp_link_t link;
    uint8_t tx_buf[64], rx_buf[64];
    isotp_init(&link, 0x7E0, 0x7E8, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));

    /* 1. Out-of-order Sequence Number triggers ISOTP_WRONG_SN */
    uint8_t p[20] = {0};
    can_frame_t ff;
    isotp_pack_ff(0x7E8, p, 20, &ff);
    isotp_on_can_frame(&link, &ff);

    /* Send CF with SN=3 instead of expected SN=1 */
    can_frame_t bad_cf;
    isotp_pack_cf(0x7E8, p, 7, 3, &bad_cf);
    isotp_on_can_frame(&link, &bad_cf);
    TEST_ASSERT(isotp_get_rx_status(&link) == ISOTP_WRONG_SN, "Wrong SN correctly detected and set to ISOTP_WRONG_SN");

    /* 2. Buffer Overflow on receiver First Frame sends FC OVFLW */
    can_frame_t huge_ff;
    isotp_pack_ff(0x7E8, p, 100, &huge_ff); /* 100 bytes > 64-byte rx_buf */
    isotp_on_can_frame(&link, &huge_ff);
    TEST_ASSERT(isotp_get_rx_status(&link) == ISOTP_OVERFLOW, "First Frame exceeding buffer triggers ISOTP_OVERFLOW");

    test_virtual_bus_t bus;
    test_bus_init(&bus);
    isotp_poll(&link, 1000, test_bus_send_cb, &bus);
    can_frame_t fc_resp;
    bool got_fc = test_bus_pop(&bus, &fc_resp);
    TEST_ASSERT(got_fc && fc_resp.data[0] == 0x32, "Receiver automatically emitted FC OVFLW (0x32)");

    /* 3. Functional broadcast ID 0x7DF rejects multi-frame (FF) */
    can_frame_t func_ff;
    isotp_pack_ff(0x7DF, p, 20, &func_ff);
    isotp_on_can_frame(&link, &func_ff);
    TEST_ASSERT(isotp_get_rx_status(&link) == ISOTP_INVALID_PARAM, "First Frame rejected on functional broadcast ID 0x7DF");

    /* 4. Interleaved Preemption: unsolicited SF aborts active multi-frame */
    isotp_reset(&link);
    isotp_on_can_frame(&link, &ff); /* Starts multi-frame */
    TEST_ASSERT(isotp_get_rx_status(&link) == ISOTP_BUSY, "Multi-frame active");

    uint8_t sf_payload[2] = { 0x19, 0x02 };
    can_frame_t sf;
    isotp_pack_sf(0x7E8, sf_payload, 2, &sf);
    isotp_on_can_frame(&link, &sf); /* Preemption */
    TEST_ASSERT(isotp_has_rx_data(&link), "Unsolicited SF preempted multi-frame cleanly");

    uint8_t out[10];
    uint16_t out_len = isotp_receive(&link, out, sizeof(out));
    TEST_ASSERT(out_len == 2 && memcmp(out, sf_payload, 2) == 0, "Preempted SF data successfully retrieved");
}

static void can_bus_sim_send_adapter(const can_frame_t *frame, void *user_data) {
    can_bus_sim_t *sim = (can_bus_sim_t *)user_data;
    can_bus_sim_send(sim, frame);
}

/* ========================================================================= */
/* Test Suite 10: CAN Bus Simulator Integration & VIN vin[3] Restoration    */
/* ========================================================================= */
static void test_can_bus_sim_vin_restoration(void) {
    printf("--- Running test_can_bus_sim_vin_restoration ---\n");

    can_bus_sim_t sim;
    can_bus_sim_init(&sim);
    can_bus_sim_enable_ecu(&sim, true);

    isotp_link_t tester;
    uint8_t tx_buf[128], rx_buf[128];
    isotp_init(&tester, 0x7E0, 0x7E8, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));

    /* Tester sends OBD-II Mode 09 PID 02 (VIN Readout) */
    uint8_t req_vin[2] = { 0x09, 0x02 };
    isotp_send(&tester, req_vin, sizeof(req_vin));

    /* Poll tester to emit request onto simulated bus */
    can_frame_t f;
    isotp_poll(&tester, 1000, can_bus_sim_send_adapter, &sim);

    /* Read and deliver tester request to simulated ECU */
    can_bus_sim_recv(&sim, &f);

    /* Virtual ECU generated First Frame */
    bool got_ff = can_bus_sim_recv(&sim, &f);
    TEST_ASSERT(got_ff && (f.data[0] >> 4) == ISOTP_PCI_FF, "Simulated ECU generated First Frame");
    isotp_on_can_frame(&tester, &f);

    /* Tester sends Flow Control CTS to ECU */
    isotp_poll(&tester, 2000, can_bus_sim_send_adapter, &sim);
    can_bus_sim_recv(&sim, &f); /* Pop tester FC from queue */

    /* ECU generated CF1 and CF2 */
    can_frame_t cf1, cf2;
    bool got_cf1 = can_bus_sim_recv(&sim, &cf1);
    bool got_cf2 = can_bus_sim_recv(&sim, &cf2);
    TEST_ASSERT(got_cf1 && cf1.data[0] == 0x21, "ECU generated CF1");
    TEST_ASSERT(got_cf2 && cf2.data[0] == 0x22, "ECU generated CF2");

    /* Specifically verify vin[3] 'A' is restored in CF1 data[1]! */
    TEST_ASSERT(cf1.data[1] == 'A', "CRITICAL: vin[3] 'A' restored in CF1 byte 1 (bugfix verified)");
    TEST_ASSERT(cf1.data[2] == 'A', "CF1 byte 2 is vin[4] 'A'");
    TEST_ASSERT(cf1.data[3] == '7', "CF1 byte 3 is vin[5] '7'");
    TEST_ASSERT(cf1.data[4] == 'N', "CF1 byte 4 is vin[6] 'N'");
    TEST_ASSERT(cf1.data[5] == 'E', "CF1 byte 5 is vin[7] 'E'");
    TEST_ASSERT(cf1.data[6] == '0', "CF1 byte 6 is vin[8] '0'");
    TEST_ASSERT(cf1.data[7] == 'G', "CF1 byte 7 is vin[9] 'G'");

    /* Deliver CF1 and CF2 to tester */
    isotp_on_can_frame(&tester, &cf1);
    isotp_on_can_frame(&tester, &cf2);

    TEST_ASSERT(isotp_has_rx_data(&tester), "Tester successfully reassembled full VIN response");

    uint8_t vin_resp[32];
    uint16_t vin_len = isotp_receive(&tester, vin_resp, sizeof(vin_resp));
    TEST_ASSERT(vin_len == 20, "VIN response total length is 20 bytes");
    TEST_ASSERT(vin_resp[0] == 0x49 && vin_resp[1] == 0x02 && vin_resp[2] == 0x01, "Response header is 0x49 0x02 0x01");

    char vin_str[18] = {0};
    memcpy(vin_str, &vin_resp[3], 16);
    TEST_ASSERT(strcmp(vin_str, "TMBAA7NE0G012345") == 0, "Full 16-character VIN matches 'TMBAA7NE0G012345' perfectly");

    can_bus_sim_destroy(&sim);
}

/* ========================================================================= */
/* Main Test Runner                                                          */
/* ========================================================================= */
int main(void) {
    printf("====================================================\n");
    printf("       ISO-TP (ISO 15765-2) NETWORK LAYER TESTS     \n");
    printf("====================================================\n");

    test_sf_pack_unpack();
    test_ff_cf_pack_unpack();
    test_fc_and_stmin();
    test_sf_e2e_transfer();
    test_multi_frame_sn_rollover();
    test_flow_control_features();
    test_max_4095_byte_transfer();
    test_protocol_timeouts();
    test_malformed_and_edge_cases();
    test_can_bus_sim_vin_restoration();

    printf("\n====================================================\n");
    printf("TEST RESULTS: %d / %d PASSED\n", tests_passed, tests_run);
    printf("====================================================\n");

    return (tests_passed == tests_run && tests_run > 0) ? 0 : 1;
}
