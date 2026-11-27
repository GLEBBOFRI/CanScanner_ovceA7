/**
 * @file oil_thermal_observer.c
 * @brief Thermodynamic Oil Temperature Observer Model for Škoda Octavia A7 1.6 MPI CWVA
 *
 * Target: Škoda Octavia A7 (EA211 CWVA, Bosch ME17.5.26, MQB Platform)
 * Standard: Pure C17 (-std=c17 -Wall -Wextra -Wpedantic -Werror -O2)
 */

#include "oil_thermal_observer.h"
#include <string.h>

void oil_observer_get_default_config(oil_observer_config_t *cfg) {
    if (!cfg) return;
    cfg->tau_seconds       = 48.0f; /* 48 s first-order time constant for 3.8L engine oil */
    cfg->warmup_ratio      = 0.68f; /* 68% of coolant temperature rise during warm-up phase */
    cfg->hx_idle_offset_c  = -1.5f; /* 04E 117 021 K brings oil to T_coolant - 1.5°C at warm idle */
    cfg->k_fric_rpm_sq     = 1.0f;  /* +1.0°C per (RPM/1000)^2 from hydrodynamic bearing/ring friction */
    cfg->k_load_speed      = 6.0f;  /* +6.0°C per 100 km/h of aerodynamic/road resistance load */
    cfg->k_aero_cooling    = 0.05f; /* Convective airflow cooling from exposed steel oil pan 04E 103 602 B */
    cfg->uds_timeout_ms    = 3000U; /* 3000 ms timeout before falling back to model from physical DID */
}

void oil_observer_init(oil_observer_state_t *state, const oil_observer_config_t *cfg) {
    if (!state) return;
    (void)cfg;
    memset(state, 0, sizeof(*state));
    state->is_modeled = true;
    state->is_initialized = false;
    state->output_t_oil_c = 20;
    state->t_oil_filtered = 20.0f;
}

void oil_observer_reset(oil_observer_state_t *state, int16_t initial_temp_c) {
    if (!state) return;
    state->t_oil_filtered = (float)initial_temp_c;
    state->output_t_oil_c = initial_temp_c;
    state->is_initialized = true;
    state->is_modeled = true;
    state->last_phys_uds_ms = 0;
    state->phys_t_oil_c = 0;
}

float oil_observer_calc_target(const oil_observer_config_t *cfg,
                               const oil_observer_inputs_t *inputs,
                               float current_oil_temp) {
    if (!cfg || !inputs) return 90.0f;

    float t_coolant = (float)inputs->t_coolant_c;
    float t_air = (float)inputs->t_air_c;
    float rpm_k = (float)inputs->rpm / 1000.0f;
    float speed_pct = (float)inputs->speed_kmh / 100.0f;

    /* Continuous warm-up progress factor based on oil temperature evolution */
    float delta_warm_span = 85.0f - t_air;
    if (delta_warm_span < 10.0f) {
        delta_warm_span = 10.0f;
    }
    float warmup_blend = (current_oil_temp - t_air) / delta_warm_span;
    if (warmup_blend < 0.0f) warmup_blend = 0.0f;
    if (warmup_blend > 1.0f) warmup_blend = 1.0f;

    /* Base temperature: blends warm-up lag target into heat exchanger equilibrium (04E 117 021 K) */
    float t_base_warm = t_air + (t_coolant - t_air) * cfg->warmup_ratio;
    float t_base_hot  = t_coolant + cfg->hx_idle_offset_c;
    float t_base = (1.0f - warmup_blend) * t_base_warm + warmup_blend * t_base_hot;

    /* Mechanical and hydrodynamic friction: quadratic in RPM */
    float delta_fric = cfg->k_fric_rpm_sq * (rpm_k * rpm_k);

    /* Engine combustion load under driving resistance: linear in vehicle speed */
    float delta_load = cfg->k_load_speed * speed_pct;

    /* Airflow convective heat loss from exposed steel oil pan 04E 103 602 B */
    float delta_t_pan = current_oil_temp - t_air;
    if (delta_t_pan < 0.0f) {
        delta_t_pan = 0.0f;
    }
    float delta_cooling = cfg->k_aero_cooling * speed_pct * delta_t_pan;

    float t_target = t_base + delta_fric + delta_load - delta_cooling;
    return t_target;
}

void oil_observer_update(oil_observer_state_t *state,
                         const oil_observer_config_t *cfg,
                         const oil_observer_inputs_t *inputs,
                         uint32_t dt_ms,
                         uint32_t now_ms) {
    if (!state || !cfg || !inputs) return;

    if (!state->is_initialized) {
        /* Cold soak heuristic: if coolant is close to ambient, start at ambient */
        if (inputs->t_coolant_c <= inputs->t_air_c + 5) {
            state->t_oil_filtered = (float)inputs->t_air_c;
        } else {
            state->t_oil_filtered = (float)inputs->t_air_c +
                ((float)inputs->t_coolant_c - (float)inputs->t_air_c) * cfg->warmup_ratio;
        }
        state->output_t_oil_c = (int16_t)(state->t_oil_filtered >= 0.0f ?
                                          state->t_oil_filtered + 0.5f :
                                          state->t_oil_filtered - 0.5f);
        state->is_initialized = true;
        state->is_modeled = true;
        state->last_update_ms = now_ms;
        return;
    }

    float dt_s = (float)dt_ms / 1000.0f;
    if (dt_s > 0.0f) {
        float t_target = oil_observer_calc_target(cfg, inputs, state->t_oil_filtered);
        float alpha = dt_s / (cfg->tau_seconds + dt_s);
        if (alpha > 1.0f) alpha = 1.0f;
        state->t_oil_filtered += alpha * (t_target - state->t_oil_filtered);
    }

    state->last_update_ms = now_ms;

    /* Check physical UDS DID 0x202F fallback */
    bool phys_valid = (state->last_phys_uds_ms > 0) &&
                      ((now_ms - state->last_phys_uds_ms) <= cfg->uds_timeout_ms);

    if (phys_valid) {
        state->output_t_oil_c = state->phys_t_oil_c;
        state->is_modeled = false;
        /* Sync filter state smoothly to physical reading */
        state->t_oil_filtered = (float)state->phys_t_oil_c;
    } else {
        state->output_t_oil_c = (int16_t)(state->t_oil_filtered >= 0.0f ?
                                          state->t_oil_filtered + 0.5f :
                                          state->t_oil_filtered - 0.5f);
        state->is_modeled = true;
    }
}

void oil_observer_feed_physical_uds(oil_observer_state_t *state,
                                    int16_t uds_oil_temp_c,
                                    uint32_t now_ms) {
    if (!state) return;
    state->phys_t_oil_c = uds_oil_temp_c;
    state->last_phys_uds_ms = now_ms;
    state->output_t_oil_c = uds_oil_temp_c;
    state->is_modeled = false;
    state->t_oil_filtered = (float)uds_oil_temp_c;
}
