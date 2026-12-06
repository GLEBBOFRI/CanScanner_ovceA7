#include "bus/can_frame.h"
#include <stdio.h>
#include <string.h>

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

int main(void) {
    printf("==================================================\n");
    printf("       CAN FRAME UNIT TESTS      \n");
    printf("==================================================\n");

    test_can_frame_basics();

    printf("\n==================================================\n");
    printf("TEST RESULTS: %d / %d PASSED\n", tests_passed, tests_run);
    printf("==================================================\n");

    return (tests_passed == tests_run) ? 0 : 1;
}
