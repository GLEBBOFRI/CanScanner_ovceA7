#ifndef OIL_THERMAL_OBSERVER_H
#define OIL_THERMAL_OBSERVER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    OIL_SOURCE_UNAVAILABLE,
    OIL_SOURCE_ESTIMATE,
    OIL_SOURCE_ECU,
    OIL_SOURCE_ESTIMATE_LIMITED,
    OIL_SOURCE_ESTIMATE_STARTING
} oil_source_t;

typedef struct {
    float capacity_j_per_k;
    float coolant_running_w_per_k;
    float coolant_stopped_w_per_k;
    float pan_still_w_per_k;
    float pan_at_100_kmh_extra_w_per_k;
    float friction_w_per_krpm;
    float load_w_per_krpm;
    float fallback_load;
    float fallback_ambient_c;
} oil_observer_config_t;

typedef struct {
    bool engine_valid;  /* Fresh and plausible ECT and RPM are both required. */
    bool speed_valid;
    bool ambient_valid;
    bool intake_valid;
    bool load_valid;
    int16_t coolant_c;
    int16_t ambient_c;
    int16_t intake_c;
    uint16_t rpm;
    uint8_t speed_kmh;
    uint8_t load_raw;   /* SAE 01 04, 0..255 represents 0..100%. */
} oil_observer_inputs_t;

typedef struct {
    float oil_c;
    float history_half_span_c; /* Uncertainty in the initial state only. */
    int16_t output_c;
    oil_source_t source;
    bool initialized;
    bool startup_pending;
    bool ambient_reference_valid;
    int16_t ambient_reference_c;
    uint32_t startup_ms;
    bool ecu_valid;
    int16_t ecu_c;
    uint32_t ecu_ms;
    uint32_t last_model_ms;
} oil_observer_state_t;

void oil_observer_get_default_config(oil_observer_config_t *cfg);
void oil_observer_feed_ecu(oil_observer_state_t *state, int16_t temp_c, uint32_t now_ms);
void oil_observer_update(oil_observer_state_t *state, const oil_observer_config_t *cfg,
                         const oil_observer_inputs_t *inputs, uint32_t now_ms);

#endif
