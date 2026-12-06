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
    /* Return the TM1637 ACK level when the driver reads DIO */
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
/* MAIN TEST RUNNER ENTRY POINT                                              */
/* ========================================================================= */

int main(void) {
    printf("====================================================================\n");
    printf("   ŠKODA OCTAVIA A7 CWVA 1.6 MPI TELEMETRY COMPLEX: E2E TEST SUITE  \n");
    printf("   Standard: Pure C17 (-std=c17 -Wall -Wextra -Wpedantic -Werror -O2)\n");
    printf("====================================================================\n\n");

    printf(">>> RUNNING TIER 1: FEATURE COVERAGE <<<\n");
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

    printf(">>> RUNNING TIER 4: APPLICATION WORKLOADS <<<\n");
    g_e2e_ctx.current_suite = "Tier 4: Application Workloads";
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
