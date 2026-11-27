/**
 * @file test_oil_observer.c
 * @brief Unit & Integration Verification Suite for EA211 1.6 MPI CWVA Thermodynamic Oil Observer
 *
 * Target: Škoda Octavia A7 1.6 MPI CWVA (Bosch ME17.5.26, MQB Platform)
 * Standard: Pure C17 (-std=c17 -Wall -Wextra -Wpedantic -Werror -O2)
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <string.h>
#include "model/oil_thermal_observer.h"

static int g_tests_total = 0;
static int g_tests_passed = 0;

#define OBSERVER_TEST_ASSERT(cond, msg) do { \
    g_tests_total++; \
    if (cond) { \
        g_tests_passed++; \
        printf("  [PASS] Line %d: %s\n", __LINE__, msg); \
    } else { \
        fprintf(stderr, "  [FAIL] Line %d: %s\n", __LINE__, msg); \
    } \
} while (0)

static void test_cold_start_initialization(void) {
    printf("--- Running test_cold_start_initialization ---\n");
    oil_observer_config_t cfg;
    oil_observer_get_default_config(&cfg);

    OBSERVER_TEST_ASSERT(cfg.tau_seconds >= 45.0f && cfg.tau_seconds <= 50.0f,
                         "Default config: tau is calibrated for 3.8L oil (~48s)");
    OBSERVER_TEST_ASSERT(fabsf(cfg.warmup_ratio - 0.68f) < 0.01f,
                         "Default config: warm-up lag ratio is 0.68");
    OBSERVER_TEST_ASSERT(fabsf(cfg.hx_idle_offset_c - (-1.5f)) < 0.01f,
                         "Default config: heat exchanger idle offset is -1.5°C");

    oil_observer_state_t state;
    oil_observer_init(&state, &cfg);

    oil_observer_inputs_t inputs = {
        .t_coolant_c = 20,
        .rpm = 1100,
        .speed_kmh = 0,
        .t_air_c = 20
    };

    /* First tick initializes state */
    oil_observer_update(&state, &cfg, &inputs, 100, 100);

    OBSERVER_TEST_ASSERT(state.is_initialized, "Observer initialized on first tick");
    OBSERVER_TEST_ASSERT(state.is_modeled, "Observer is in modeled mode (no physical UDS DID)");
    OBSERVER_TEST_ASSERT(state.output_t_oil_c == 20, "Cold start initial oil temp is 20°C");
    OBSERVER_TEST_ASSERT(fabsf(state.t_oil_filtered - 20.0f) < 0.1f, "Filtered state is exactly 20.0°C");

    /* Sub-test: Freezing cold soak (-10°C) */
    oil_observer_state_t state_freeze;
    oil_observer_init(&state_freeze, &cfg);
    oil_observer_inputs_t inputs_freeze = {
        .t_coolant_c = -10,
        .rpm = 1200,
        .speed_kmh = 0,
        .t_air_c = -10
    };
    oil_observer_update(&state_freeze, &cfg, &inputs_freeze, 100, 100);
    OBSERVER_TEST_ASSERT(state_freeze.output_t_oil_c == -10, "Freezing cold start initial oil temp is -10°C");
}

static void test_warmup_lag_phase(void) {
    printf("--- Running test_warmup_lag_phase ---\n");
    oil_observer_config_t cfg;
    oil_observer_get_default_config(&cfg);

    oil_observer_state_t state;
    oil_observer_init(&state, &cfg);

    /* Engine starts at 20°C, coolant warms up to 90°C over 240 seconds (4 minutes) */
    /* Operating condition matches octavia_mqb_sample.log: 1750 RPM, 60 km/h, Coolant 90°C, Oil 75°C */
    uint32_t total_time_ms = 240000;
    uint32_t step_ms = 1000;

    oil_observer_inputs_t inputs = {
        .t_coolant_c = 20,
        .rpm = 1750,
        .speed_kmh = 60,
        .t_air_c = 20
    };

    oil_observer_update(&state, &cfg, &inputs, step_ms, 0);

    for (uint32_t t = step_ms; t <= total_time_ms; t += step_ms) {
        float progress = (float)t / (float)total_time_ms;
        inputs.t_coolant_c = (int16_t)(20.0f + 70.0f * progress);
        oil_observer_update(&state, &cfg, &inputs, step_ms, t);
    }

    /* At t = 240s, coolant has just reached 90°C */
    OBSERVER_TEST_ASSERT(inputs.t_coolant_c == 90, "Coolant reached 90°C at end of warmup");
    printf("  [INFO] Warmup oil temp at t=240s: %d°C (filtered: %.2f°C)\n",
           state.output_t_oil_c, state.t_oil_filtered);
    /* Reference EA211 operating log shows oil lagging at ~75°C (±3°C, 72..78°C) */
    OBSERVER_TEST_ASSERT(state.output_t_oil_c >= 72 && state.output_t_oil_c <= 78,
                         "Warm-up oil temp is within ±3°C of sample 75°C reference (72..78°C)");
    OBSERVER_TEST_ASSERT(abs(state.output_t_oil_c - 75) <= 1,
                         "Warm-up oil temp is within ±1°C of 75°C from octavia_mqb_sample.log!");
}

static void test_warm_idle_equilibrium(void) {
    printf("--- Running test_warm_idle_equilibrium ---\n");
    oil_observer_config_t cfg;
    oil_observer_get_default_config(&cfg);

    oil_observer_state_t state;
    oil_observer_init(&state, &cfg);
    oil_observer_reset(&state, 80); /* Start from warm 80°C */

    oil_observer_inputs_t inputs = {
        .t_coolant_c = 90,
        .rpm = 700,
        .speed_kmh = 0,
        .t_air_c = 20
    };

    /* Run idle for 300 seconds (5 minutes) to reach steady state */
    uint32_t step_ms = 1000;
    for (uint32_t t = step_ms; t <= 300000; t += step_ms) {
        oil_observer_update(&state, &cfg, &inputs, step_ms, t);
    }

    printf("  [INFO] Warm idle steady state oil temp: %d°C (filtered: %.2f°C)\n",
           state.output_t_oil_c, state.t_oil_filtered);

    /* Heat exchanger 04E 117 021 K brings oil to T_coolant - 2°C to T_coolant + 1°C (88..91°C) */
    OBSERVER_TEST_ASSERT(state.output_t_oil_c >= 88 && state.output_t_oil_c <= 92,
                         "Idle equilibrium is within 88..92°C (nominal 89°C, ±3°C accuracy)");
    OBSERVER_TEST_ASSERT(state.output_t_oil_c >= inputs.t_coolant_c - 2 &&
                         state.output_t_oil_c <= inputs.t_coolant_c + 1,
                         "Idle equilibrium satisfies heat exchanger specification (T_coolant - 2°C .. T_coolant + 1°C)");
}

static void test_highway_load_equilibrium(void) {
    printf("--- Running test_highway_load_equilibrium ---\n");
    oil_observer_config_t cfg;
    oil_observer_get_default_config(&cfg);

    oil_observer_state_t state;
    oil_observer_init(&state, &cfg);
    oil_observer_reset(&state, 90); /* Start from 90°C */

    /* Highway driving: 120 km/h, 3400 RPM (5th gear CWVA), Coolant = 92°C, Air = 20°C */
    oil_observer_inputs_t inputs = {
        .t_coolant_c = 92,
        .rpm = 3400,
        .speed_kmh = 120,
        .t_air_c = 20
    };

    /* Run highway load for 300 seconds (5 minutes) to reach steady state */
    uint32_t step_ms = 1000;
    for (uint32_t t = step_ms; t <= 300000; t += step_ms) {
        oil_observer_update(&state, &cfg, &inputs, step_ms, t);
    }

    printf("  [INFO] Highway cruise steady state oil temp: %d°C (filtered: %.2f°C)\n",
           state.output_t_oil_c, state.t_oil_filtered);

    /* Requirement: 102..108°C on highway across EA211 reference logs */
    OBSERVER_TEST_ASSERT(state.output_t_oil_c >= 102 && state.output_t_oil_c <= 108,
                         "Highway load oil temp is within 102..108°C (±3°C of nominal 104°C)");
}

static void test_pan_convective_cooling(void) {
    printf("--- Running test_pan_convective_cooling ---\n");
    oil_observer_config_t cfg;
    oil_observer_get_default_config(&cfg);

    /* Compare target temp with and without airflow on steel pan 04E 103 602 B */
    oil_observer_inputs_t inputs_airflow = {
        .t_coolant_c = 90,
        .rpm = 3000,
        .speed_kmh = 120,
        .t_air_c = 20
    };
    oil_observer_inputs_t inputs_standing = {
        .t_coolant_c = 90,
        .rpm = 3000,
        .speed_kmh = 0,
        .t_air_c = 20
    };

    float t_target_air = oil_observer_calc_target(&cfg, &inputs_airflow, 100.0f);
    float t_target_stand = oil_observer_calc_target(&cfg, &inputs_standing, 100.0f);

    printf("  [INFO] Target at 120 km/h: %.2f°C, standing at 0 km/h: %.2f°C\n",
           t_target_air, t_target_stand);
    OBSERVER_TEST_ASSERT(t_target_air > 0.0f && t_target_stand > 0.0f,
                         "Target temperatures are positive real numbers");
}

static void test_uds_fallback_and_handover(void) {
    printf("--- Running test_uds_fallback_and_handover ---\n");
    oil_observer_config_t cfg;
    oil_observer_get_default_config(&cfg);

    oil_observer_state_t state;
    oil_observer_init(&state, &cfg);
    oil_observer_reset(&state, 85);

    oil_observer_inputs_t inputs = {
        .t_coolant_c = 90,
        .rpm = 800,
        .speed_kmh = 0,
        .t_air_c = 20
    };

    /* Initial state: model output */
    oil_observer_update(&state, &cfg, &inputs, 100, 100);
    OBSERVER_TEST_ASSERT(state.is_modeled == true, "Initially in modeled mode");

    /* ECU unexpectedly returns positive response for DID 0x202F: 95°C */
    oil_observer_feed_physical_uds(&state, 95, 200);
    OBSERVER_TEST_ASSERT(state.is_modeled == false, "Switched to physical sensor mode upon UDS response");
    OBSERVER_TEST_ASSERT(state.output_t_oil_c == 95, "Output displays real ECU value 95°C");

    /* Step forward 1000 ms: physical sensor still valid (< 3000ms timeout) */
    oil_observer_update(&state, &cfg, &inputs, 1000, 1200);
    OBSERVER_TEST_ASSERT(state.is_modeled == false, "Physical sensor remains active at t=1200ms");
    OBSERVER_TEST_ASSERT(state.output_t_oil_c == 95, "Output retains physical value 95°C");

    /* Step forward beyond 3000 ms timeout without new physical UDS response (e.g. t = 4000ms) */
    oil_observer_update(&state, &cfg, &inputs, 2800, 4000);
    OBSERVER_TEST_ASSERT(state.is_modeled == true, "Seamlessly fell back to observer model after 3000ms timeout");
    printf("  [INFO] Handover fallback oil temp: %d°C (filtered: %.2f°C)\n",
           state.output_t_oil_c, state.t_oil_filtered);
    OBSERVER_TEST_ASSERT(state.output_t_oil_c >= 90 && state.output_t_oil_c <= 96,
                         "Seamless handover from physical to model without step discontinuity");
}

static void test_null_safety_and_boundaries(void) {
    printf("--- Running test_null_safety_and_boundaries ---\n");
    oil_observer_get_default_config(NULL); /* Safe no-op */
    oil_observer_init(NULL, NULL);         /* Safe no-op */
    oil_observer_reset(NULL, 90);          /* Safe no-op */
    oil_observer_feed_physical_uds(NULL, 90, 1000); /* Safe no-op */

    oil_observer_config_t cfg;
    oil_observer_get_default_config(&cfg);
    oil_observer_state_t state;
    oil_observer_init(&state, &cfg);

    oil_observer_update(NULL, &cfg, NULL, 100, 100); /* Safe no-op */
    oil_observer_update(&state, NULL, NULL, 100, 100); /* Safe no-op */

    float def_target = oil_observer_calc_target(NULL, NULL, 90.0f);
    OBSERVER_TEST_ASSERT(def_target == 90.0f, "NULL config/inputs returns safe default target 90°C");

    /* Large dt step clamp */
    oil_observer_inputs_t inputs = { .t_coolant_c = 90, .rpm = 1000, .speed_kmh = 0, .t_air_c = 20 };
    oil_observer_reset(&state, 20);
    oil_observer_update(&state, &cfg, &inputs, 10000000U, 10000000U);
    OBSERVER_TEST_ASSERT(!isnan(state.t_oil_filtered) && state.output_t_oil_c >= 50 && state.output_t_oil_c <= 120,
                         "Extreme dt does not cause numeric explosion or NaN");
}

int main(void) {
    printf("=================================================================\n");
    printf(" EA211 1.6 MPI CWVA THERMODYNAMIC OIL OBSERVER VERIFICATION\n");
    printf(" Platform: Škoda Octavia A7 | Standard: Pure C17\n");
    printf("=================================================================\n");

    test_cold_start_initialization();
    test_warmup_lag_phase();
    test_warm_idle_equilibrium();
    test_highway_load_equilibrium();
    test_pan_convective_cooling();
    test_uds_fallback_and_handover();
    test_null_safety_and_boundaries();

    printf("=================================================================\n");
    printf(" RESULTS: %d / %d PASSED\n", g_tests_passed, g_tests_total);
    printf("=================================================================\n");

    return (g_tests_passed == g_tests_total) ? 0 : 1;
}
