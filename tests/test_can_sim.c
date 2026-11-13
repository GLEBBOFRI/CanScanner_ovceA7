#include "bus/can_frame.h"
#include "sim/can_dump_parser.h"
#include "sim/can_bus_sim.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>

static int tests_run = 0;
static int tests_passed = 0;

#define TEST_ASSERT(cond, msg) do { \
    tests_run++; \
    if (!(cond)) { \
        printf("  [FAIL] %s:%d: %s\n", __FILE__, __LINE__, msg); \
    } else { \
        tests_passed++; \
        printf("  [OK]   %s\n", msg); \
    } \
} while(0)

static void test_can_frame_basics(void) {
    printf("--- Running test_can_frame_basics ---\n");
    can_frame_t frame;
    uint8_t data[8] = { 0x04, 0x41, 0x0C, 0x1B, 0x58, 0x00, 0x00, 0x00 };
    can_frame_init(&frame, 0x7E8, data, 8, 1700000000123456ULL);

    TEST_ASSERT(!can_frame_is_extended(&frame), "Standard 11-bit ID is not extended");
    TEST_ASSERT(can_frame_get_raw_id(&frame) == 0x7E8, "Raw ID is 0x7E8");
    TEST_ASSERT(frame.can_dlc == 8, "DLC is 8");

    char str[64];
    int len = can_frame_to_candump_str(&frame, str, sizeof(str));
    TEST_ASSERT(len > 0, "Formatted candump string");
    TEST_ASSERT(strstr(str, "7E8#04410C1B58000000") != NULL, "String contains correct ID and data");

    can_frame_t copy = frame;
    TEST_ASSERT(can_frame_equals(&frame, &copy), "Frame equals its copy");
}

static void test_can_dump_parser(void) {
    printf("--- Running test_can_dump_parser ---\n");
    can_frame_t f;

    /* 1. Standard compact SocketCAN line */
    const char *line1 = "(1700000000.108200) can0 7E8#04410C1B58000000";
    bool ok1 = can_dump_parse_line(line1, &f);
    TEST_ASSERT(ok1, "Parsed compact socketcan format");
    TEST_ASSERT(can_frame_get_raw_id(&f) == 0x7E8, "Parsed ID 0x7E8");
    TEST_ASSERT(f.can_dlc == 8, "Parsed DLC 8");
    TEST_ASSERT(f.data[0] == 0x04 && f.data[1] == 0x41 && f.data[2] == 0x0C, "Parsed data bytes match");

    /* 2. Verbose bracket format */
    const char *line2 = "(1700000000.207800) can0 7E8 [8] 03 41 0D 3C 00 00 00 00";
    bool ok2 = can_dump_parse_line(line2, &f);
    TEST_ASSERT(ok2, "Parsed bracket format");
    TEST_ASSERT(f.data[2] == 0x0D && f.data[3] == 0x3C, "Speed data is 60 km/h (0x3C)");

    /* 3. Simple hash line without timestamp */
    const char *line3 = "7E0#02010C0000000000";
    bool ok3 = can_dump_parse_line(line3, &f);
    TEST_ASSERT(ok3, "Parsed simple line without timestamp");
    TEST_ASSERT(can_frame_get_raw_id(&f) == 0x7E0, "Parsed ID 0x7E0");

    /* 4. Comment and empty line */
    TEST_ASSERT(!can_dump_parse_line("# comment line", &f), "Ignored comment line");
    TEST_ASSERT(!can_dump_parse_line("   ", &f), "Ignored empty whitespace line");
}

static void test_can_dump_file_loading(void) {
    printf("--- Running test_can_dump_file_loading ---\n");
    can_dump_buffer_t buf;

    int count = can_dump_load_file("sim/dumps/octavia_mqb_sample.log", &buf);
    TEST_ASSERT(count > 0, "Loaded frames from octavia_mqb_sample.log");
    TEST_ASSERT(buf.count == (size_t)count, "Buffer count matches return value");
}

static void test_can_dump_streaming(void) {
    FILE *stream = tmpfile();
    TEST_ASSERT(stream != NULL, "Opened temporary replay stream");
    if (!stream) return;

    for (size_t i = 0; i < 320U; ++i) fputc('x', stream);
    fputs("7E8#AA\n", stream); /* The tail of a malformed line is not a frame. */
    const size_t total = CAN_DUMP_BATCH_CAPACITY + 50U;
    for (size_t i = 0; i < total; ++i) {
        fputs(i + 1 == total ? "7E8#AA" : "7E8#AA\n", stream);
    }
    if (fseek(stream, 0, SEEK_SET) != 0) {
        TEST_ASSERT(false, "Rewound temporary replay stream");
        fclose(stream);
        return;
    }

    can_frame_t frame;
    size_t count = 0;
    int status;
    while ((status = can_dump_read_frame(stream, &frame)) > 0) ++count;
    TEST_ASSERT(status == 0 && count == total, "Stream reads beyond batch capacity and handles EOF");
    fclose(stream);
}

static void test_can_bus_filtering(void) {
    printf("--- Running test_can_bus_filtering ---\n");
    can_bus_sim_t sim;
    can_bus_sim_init(&sim);
    can_bus_sim_enable_ecu(&sim, false);

    /* Filter: accept ONLY ID 0x7E8 (mask 0x7FF, id 0x7E8) */
    can_bus_sim_set_filter(&sim, 0x7FF, 0x7E8);

    can_frame_t f_engine, f_abs, f_diag;
    uint8_t d[8] = {0};
    can_frame_init(&f_engine, 0x0FD, d, 8, 100);
    can_frame_init(&f_abs, 0x1A0, d, 8, 200);
    can_frame_init(&f_diag, 0x7E8, d, 8, 300);

    can_bus_sim_send(&sim, &f_engine);
    can_bus_sim_send(&sim, &f_abs);
    can_bus_sim_send(&sim, &f_diag);

    can_frame_t received;
    bool got_frame = can_bus_sim_recv(&sim, &received);
    TEST_ASSERT(got_frame, "Received frame through filter");
    TEST_ASSERT(can_frame_get_raw_id(&received) == 0x7E8, "Filtered frame is exactly 0x7E8");

    bool has_more = can_bus_sim_recv(&sim, &received);
    TEST_ASSERT(!has_more, "No unwanted frames passed through filter");

    can_bus_sim_destroy(&sim);
}

static void test_virtual_ecu_simulation(void) {
    printf("--- Running test_virtual_ecu_simulation ---\n");
    can_bus_sim_t sim;
    can_bus_sim_init(&sim);
    can_bus_sim_enable_ecu(&sim, true);

    sim.vehicle.rpm = 2000;
    sim.vehicle.speed_kmh = 80;
    sim.vehicle.oil_temp_c = 95;
    sim.vehicle.boost_mbar = 2200;

    /* 1. Request RPM (PID 0x0C) */
    uint8_t req_rpm[8] = { 0x02, 0x01, 0x0C, 0, 0, 0, 0, 0 };
    can_frame_t f_req;
    can_frame_init(&f_req, 0x7E0, req_rpm, 8, 1000);
    can_bus_sim_send(&sim, &f_req);

    can_frame_t f_resp;
    bool got_req = can_bus_sim_recv(&sim, &f_resp);
    TEST_ASSERT(got_req && can_frame_get_raw_id(&f_resp) == 0x7E0, "Pop request from bus");

    bool got_resp = can_bus_sim_recv(&sim, &f_resp);
    TEST_ASSERT(got_resp, "ECU generated response");
    TEST_ASSERT(can_frame_get_raw_id(&f_resp) == 0x7E8, "Response ID is 0x7E8");
    TEST_ASSERT(f_resp.data[1] == 0x41 && f_resp.data[2] == 0x0C, "Response service 0x41 PID 0x0C");
    uint16_t decoded_rpm = (((uint16_t)f_resp.data[3] << 8) | f_resp.data[4]) / 4;
    TEST_ASSERT(decoded_rpm == 2000, "Decoded RPM matches simulated 2000 RPM");

    /* 2. Request Oil Temp via UDS (DID 0x202F) */
    uint8_t req_oil[8] = { 0x03, 0x22, 0x20, 0x2F, 0, 0, 0, 0 };
    can_frame_init(&f_req, 0x7E0, req_oil, 8, 2000);
    can_bus_sim_send(&sim, &f_req);

    can_bus_sim_recv(&sim, &f_resp); /* Pop request */
    got_resp = can_bus_sim_recv(&sim, &f_resp);
    TEST_ASSERT(got_resp, "ECU generated UDS response");
    TEST_ASSERT(f_resp.data[1] == 0x62 && f_resp.data[2] == 0x20 && f_resp.data[3] == 0x2F, "UDS positive response 0x62 DID 0x202F");
    int decoded_oil = (int)f_resp.data[5] - 40;
    TEST_ASSERT(decoded_oil == 95, "Decoded Oil Temp matches 95 C");

    /* 3. Multi-frame VIN Readout */
    uint8_t req_vin[8] = { 0x02, 0x09, 0x02, 0, 0, 0, 0, 0 };
    can_frame_init(&f_req, 0x7E0, req_vin, 8, 3000);
    can_bus_sim_send(&sim, &f_req);

    can_bus_sim_recv(&sim, &f_resp); /* Pop request */
    got_resp = can_bus_sim_recv(&sim, &f_resp);
    TEST_ASSERT(got_resp && f_resp.data[0] == 0x10, "ECU sent ISO-TP First Frame (0x10)");
    TEST_ASSERT(f_resp.data[5] == 'T' && f_resp.data[6] == 'M' && f_resp.data[7] == 'B', "First Frame contains 'TMB'");

    /* Send Flow Control */
    uint8_t fc[8] = { 0x30, 0x00, 0x00, 0, 0, 0, 0, 0 };
    can_frame_init(&f_req, 0x7E0, fc, 8, 4000);
    can_bus_sim_send(&sim, &f_req);

    can_bus_sim_recv(&sim, &f_resp); /* Pop FC */
    can_frame_t cf1, cf2;
    bool got_cf1 = can_bus_sim_recv(&sim, &cf1);
    bool got_cf2 = can_bus_sim_recv(&sim, &cf2);
    TEST_ASSERT(got_cf1 && cf1.data[0] == 0x21, "ECU sent Consecutive Frame 1 (0x21)");
    TEST_ASSERT(got_cf2 && cf2.data[0] == 0x22, "ECU sent Consecutive Frame 2 (0x22)");

    can_bus_sim_destroy(&sim);
}

int main(void) {
    printf("==================================================\n");
    printf("       CAN BUS SIMULATOR UNIT TESTS (PURE C)      \n");
    printf("==================================================\n");

    test_can_frame_basics();
    test_can_dump_parser();
    test_can_dump_file_loading();
    test_can_dump_streaming();
    test_can_bus_filtering();
    test_virtual_ecu_simulation();

    printf("\n==================================================\n");
    printf("TEST RESULTS: %d / %d PASSED\n", tests_passed, tests_run);
    printf("==================================================\n");

    return (tests_passed == tests_run) ? 0 : 1;
}
