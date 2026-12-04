#include "oil_thermal_observer.h"

#define ECU_FRESH_MS 3500U
#define MAX_INTEGRATION_STEP_MS 3000U
#define MAX_HISTORY_GAP_MS 120000U
#define STARTUP_INPUT_WAIT_MS 3000U
#define START_HALF_SPAN_C 35.0f
#define DISPLAY_HALF_SPAN_C 10.0f

static float clamp(float value, float low, float high) {
    return value < low ? low : (value > high ? high : value);
}

void oil_observer_get_default_config(oil_observer_config_t *cfg) {
    *cfg = (oil_observer_config_t){
        .capacity_j_per_k = 7500.0f,
        .coolant_running_w_per_k = 32.0f,
        .coolant_stopped_w_per_k = 5.0f,
        .pan_still_w_per_k = 1.8f,
        .pan_at_100_kmh_extra_w_per_k = 2.2f,
        .friction_w_per_krpm = 200.0f,
        .load_w_per_krpm = 620.0f,
        .fallback_load = 0.25f,
        .fallback_ambient_c = 20.0f,
    };
}

void oil_observer_feed_ecu(oil_observer_state_t *state, int16_t temp_c, uint32_t now_ms) {
    if (temp_c < -40 || temp_c > 180) return;
    state->ecu_valid = true;
    state->ecu_ms = now_ms;
    state->ecu_c = temp_c;
}

static void initialize_model(oil_observer_state_t *state, const oil_observer_inputs_t *in) {
    /* Cold soak can only be inferred. IAT can provide a cross-check at startup. */
    const int16_t air = in->ambient_valid ? in->ambient_c : in->intake_c;
    const int difference = in->coolant_c - air;
    const bool cold_soak = (in->ambient_valid || in->intake_valid) &&
                           in->coolant_c <= 35 && difference >= -6 && difference <= 6;
    state->oil_c = (float)in->coolant_c;
    state->history_half_span_c = cold_soak ? 6.0f : START_HALF_SPAN_C;
    state->ambient_reference_valid = cold_soak;
    state->ambient_reference_c = air;
    state->initialized = true;
}

void oil_observer_update(oil_observer_state_t *state, const oil_observer_config_t *cfg,
                         const oil_observer_inputs_t *in, uint32_t now_ms) {
    state->source = OIL_SOURCE_UNAVAILABLE;
    if (state->ecu_valid) {
        if (now_ms - state->ecu_ms <= ECU_FRESH_MS) {
            /* Anchor at the ECU value even if the model inputs have dropped out. */
            state->source = OIL_SOURCE_ECU;
            state->output_c = state->ecu_c;
            state->oil_c = (float)state->ecu_c;
            state->history_half_span_c = 0.0f;
            state->last_model_ms = now_ms;
            state->initialized = true;
            state->startup_pending = false;
            return;
        }
        state->ecu_valid = false;
    }

    if (!in->engine_valid || in->coolant_c < -40 || in->coolant_c > 150 || in->rpm > 8000) {
        state->startup_pending = false;
        if (state->initialized && now_ms - state->last_model_ms > MAX_HISTORY_GAP_MS) {
            state->initialized = false;
        }
        return;
    }

    const uint32_t dt_ms = now_ms - state->last_model_ms;
    if (!state->initialized || dt_ms > MAX_HISTORY_GAP_MS) {
        state->initialized = false;
        if (!state->startup_pending) {
            state->startup_pending = true;
            state->startup_ms = now_ms;
        }
        if (in->coolant_c <= 35 && !in->ambient_valid && !in->intake_valid &&
            now_ms - state->startup_ms < STARTUP_INPUT_WAIT_MS) return;
        state->startup_pending = false;
        initialize_model(state, in);
    } else if (dt_ms > MAX_INTEGRATION_STEP_MS) {
        /* Unknown engine history. Keep the prior center and widen its startup band. */
        state->history_half_span_c = clamp(state->history_half_span_c + (float)dt_ms * 0.0002f,
                                            0.0f, START_HALF_SPAN_C);
    } else {
        const bool running = in->rpm != 0;
        const float krpm = (float)in->rpm / 1000.0f;
        const float load = in->load_valid ? (float)in->load_raw / 255.0f : cfg->fallback_load;
        const float speed = in->speed_valid ? (float)in->speed_kmh : 0.0f;
        if (in->ambient_valid) {
            state->ambient_reference_valid = true;
            state->ambient_reference_c = in->ambient_c;
        }
        const float air = state->ambient_reference_valid ? (float)state->ambient_reference_c : cfg->fallback_ambient_c;
        const float g_coolant = running ? cfg->coolant_running_w_per_k : cfg->coolant_stopped_w_per_k;
        const float g_pan = cfg->pan_still_w_per_k +
                           cfg->pan_at_100_kmh_extra_w_per_k * clamp(speed / 100.0f, 0.0f, 2.0f);
        const float heat = krpm * (cfg->friction_w_per_krpm + cfg->load_w_per_krpm * load);
        const float s_over_c = (float)dt_ms / (1000.0f * cfg->capacity_j_per_k);
        const float denominator = 1.0f + s_over_c * (g_coolant + g_pan);
        state->oil_c = (state->oil_c + s_over_c *
                       (heat + g_coolant * (float)in->coolant_c + g_pan * air)) / denominator;
        state->history_half_span_c /= denominator;
    }
    state->last_model_ms = now_ms;

    if (state->oil_c >= -40.0f && state->oil_c <= 180.0f) {
        if (state->history_half_span_c > DISPLAY_HALF_SPAN_C) {
            state->source = OIL_SOURCE_ESTIMATE_STARTING;
        } else {
            state->source = (in->ambient_valid && in->speed_valid && (in->rpm == 0 || in->load_valid))
                            ? OIL_SOURCE_ESTIMATE : OIL_SOURCE_ESTIMATE_LIMITED;
        }
        state->output_c = (int16_t)(state->oil_c + (state->oil_c >= 0.0f ? 0.5f : -0.5f));
    }
}
