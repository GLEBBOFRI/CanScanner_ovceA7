#include "model/oil_thermal_observer.h"
#include "uds/obd_live.h"

#include <assert.h>
#include <stdio.h>

static const oil_observer_inputs_t winter = {
    .engine_valid = true, .speed_valid = true, .ambient_valid = true, .load_valid = true,
    .coolant_c = -20, .ambient_c = -22, .rpm = 1200, .load_raw = 68,
};

static void advance(oil_observer_state_t *state, const oil_observer_config_t *cfg,
                    const oil_observer_inputs_t *in, uint32_t *now, unsigned seconds) {
    for (unsigned i = 0; i < seconds * 5U; ++i) {
        *now += 200U;
        oil_observer_update(state, cfg, in, *now);
    }
}

static void test_trip(void) {
    oil_observer_config_t cfg;
    oil_observer_get_default_config(&cfg);
    oil_observer_state_t state = {0};
    oil_observer_inputs_t in = winter;
    uint32_t time = 0;

    oil_observer_update(&state, &cfg, &in, time);
    assert(state.source == OIL_SOURCE_ESTIMATE && state.output_c == -20);
    printf("Winter cold soak %d\n", state.output_c);

    for (int t = 1; t <= 240; ++t) {
        in.coolant_c = (int16_t)(-20 + t * 102 / 240);
        advance(&state, &cfg, &in, &time, 1);
    }
    assert(state.output_c > -20 && state.output_c < in.coolant_c - 10);
    printf("After four-minute warm-up, ECT %d / Oil %d\n", in.coolant_c, state.output_c);

    in.rpm = 800;
    in.load_raw = 45;
    advance(&state, &cfg, &in, &time, 1200);
    const float idle = state.oil_c;
    assert(idle > 76 && idle < 90);
    printf("Idle %.1f\n", (double)idle);

    in.speed_kmh = 105;
    in.rpm = 2200;
    in.load_raw = 105;
    advance(&state, &cfg, &in, &time, 900);
    const float cruise = state.oil_c;
    assert(cruise > idle + 8.0f);
    printf("Cruise %.1f\n", (double)cruise);

    in.rpm = 3900;
    in.load_raw = 230;
    advance(&state, &cfg, &in, &time, 1);
    assert(state.oil_c > cruise && state.oil_c < cruise + 1.0f);
    advance(&state, &cfg, &in, &time, 600);
    const float high = state.oil_c;
    assert(high > cruise + 20.0f && high < 180.0f);
    printf("High load %.1f\n", (double)high);

    in.rpm = 1900;
    in.load_raw = 28;
    advance(&state, &cfg, &in, &time, 120);
    assert(state.oil_c < high - 10.0f && state.oil_c > in.coolant_c + 7);
    printf("Post-load coast %.1f\n", (double)state.oil_c);

    const float pre_stop = state.oil_c;
    in.rpm = 0;
    in.speed_kmh = 0;
    advance(&state, &cfg, &in, &time, 60);
    assert(state.oil_c < pre_stop && state.oil_c > pre_stop - 5.0f);
    const float stopped = state.oil_c;
    in.engine_valid = false;
    advance(&state, &cfg, &in, &time, 30);
    assert(state.source == OIL_SOURCE_UNAVAILABLE && state.oil_c == stopped);
    in.engine_valid = true;
    in.rpm = 800;
    advance(&state, &cfg, &in, &time, 1);
    assert(state.source == OIL_SOURCE_ESTIMATE && state.oil_c > in.coolant_c + 4);
    printf("Hot restart with retained history %.1f\n", (double)state.oil_c);

    state = (oil_observer_state_t){0};
    oil_observer_update(&state, &cfg, &in, time);
    assert(state.source == OIL_SOURCE_ESTIMATE_STARTING && state.output_c == in.coolant_c);
    advance(&state, &cfg, &in, &time, 20);
    assert(state.source == OIL_SOURCE_ESTIMATE_STARTING);
    advance(&state, &cfg, &in, &time, 350);
    assert(state.source == OIL_SOURCE_ESTIMATE);
    printf("Warm start after power loss %.1f (after model convergence)\n", (double)state.oil_c);
}

static void test_fallback_and_wrap(void) {
    oil_observer_config_t cfg;
    oil_observer_get_default_config(&cfg);
    oil_observer_state_t state = {0};
    oil_observer_inputs_t in = {.engine_valid = true, .coolant_c = 30, .rpm = 800};
    uint32_t time = 0;
    oil_observer_update(&state, &cfg, &in, time);
    assert(state.source == OIL_SOURCE_UNAVAILABLE);
    in.intake_valid = true;
    in.intake_c = 29;
    advance(&state, &cfg, &in, &time, 1);
    assert(state.source == OIL_SOURCE_ESTIMATE_LIMITED && state.output_c == 30);
    assert(state.ambient_reference_valid && state.ambient_reference_c == 29);
    in.intake_c = 55; /* Heat-soaked intake cannot replace outside air during a trip. */
    advance(&state, &cfg, &in, &time, 10);
    assert(state.ambient_reference_c == 29);
    printf("Summer cold soak with IAT cross-check 30\n");

    state = (oil_observer_state_t){0};
    in.engine_valid = false;
    time = UINT32_MAX - 100;
    oil_observer_feed_ecu(&state, 103, time);
    advance(&state, &cfg, &in, &time, 2);
    assert(state.source == OIL_SOURCE_ECU && state.output_c == 103);
    oil_observer_feed_ecu(&state, 215, time);
    advance(&state, &cfg, &in, &time, 2);
    assert(state.source == OIL_SOURCE_UNAVAILABLE);
    in.coolant_c = 82;
    in.engine_valid = true;
    advance(&state, &cfg, &in, &time, 1);
    assert(state.source == OIL_SOURCE_ESTIMATE_LIMITED && state.output_c >= 102);
    in.engine_valid = false;
    advance(&state, &cfg, &in, &time, 125);
    assert(!state.initialized && state.source == OIL_SOURCE_UNAVAILABLE);
}

static void test_obd(void) {
    obd_live_t live = {0};
    const uint8_t oil[] = {0x41, 0x5C, 135};
    const uint8_t page0[] = {0x41, 0, 0x10, 0, 0, 1};
    const uint8_t page20[] = {0x41, 0x20, 0, 0, 0, 1};
    const uint8_t page40[] = {0x41, 0x40, 0x04, 0, 0, 0x10};
    const uint8_t rpm[] = {0x41, 0x0C, 0x0C, 0x80};
    const uint8_t iat[] = {0x41, 0x0F, 168};
    assert(!obd_live_accept(&live, false, 0x5C, oil, sizeof(oil), 0));
    assert(!obd_live_accept(&live, false, 0x40, page40, sizeof(page40), 0));
    assert(!obd_live_accept(&live, false, 0, page0, sizeof(page0) - 1, 0));
    assert(obd_live_accept(&live, false, 0, page0, sizeof(page0), 0));
    assert(obd_live_accept(&live, false, 0x20, page20, sizeof(page20), 0));
    assert(obd_live_accept(&live, false, 0x40, page40, sizeof(page40), 0));
    assert(!obd_live_accept(&live, false, 0x05, rpm, sizeof(rpm), 0));
    assert(!obd_live_accept(&live, false, 0x0C, rpm, sizeof(rpm) - 1, 0));
    assert(obd_live_accept(&live, false, 0x0C, rpm, sizeof(rpm), 0));
    assert(live.rpm.value == 800 && obd_sample_fresh(&live.rpm, 0, 1000));
    assert(!obd_sample_fresh(&live.rpm, 1001, 1000));
    assert(obd_live_accept(&live, false, 0x0F, iat, sizeof(iat), UINT32_MAX - 100));
    assert(live.intake.value == 128 && obd_sample_fresh(&live.intake, 100, 1000));
    assert(obd_live_accept(&live, false, 0x5C, oil, sizeof(oil), 0));
    assert(live.oil.value == 95);
    const uint8_t uds_rpm[] = {0x62, 0xF4, 0x0C, 0x0C, 0x80};
    const uint8_t old_did[] = {0x62, 0x20, 0x2F, 135};
    assert(!obd_live_accept(&live, true, 0x5C, old_did, sizeof(old_did), 3));
    assert(obd_live_accept(&live, true, 0x0C, uds_rpm, sizeof(uds_rpm), 3));
    assert(live.rpm.value == 800);
    obd_live_expire(&live, 4000, 2500, 3500);
    assert(!live.rpm.valid && !live.intake.valid);
    assert(!obd_sample_fresh(&live.rpm, 3, 2500)); /* Even after the clock wraps. */
    const uint8_t expected[] = {0x04, 0x5C, 0x46};
    for (unsigned lap = 0; lap < sizeof(expected); ++lap) {
        for (unsigned i = 0; i < 5; ++i) {
            assert(obd_live_next_pid(&live, true) != expected[lap]);
        }
        assert(obd_live_next_pid(&live, true) == expected[lap]);
    }
}

int main(void) {
    test_trip();
    test_fallback_and_wrap();
    test_obd();
    return 0;
}
