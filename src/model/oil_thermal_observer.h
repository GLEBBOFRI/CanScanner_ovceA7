/**
 * @file oil_thermal_observer.h
 * @brief Thermodynamic Oil Temperature Observer Model for Škoda Octavia A7 1.6 MPI CWVA
 *
 * Target: Škoda Octavia A7 (EA211 CWVA, Bosch ME17.5.26, MQB Platform)
 * Hardware Profile:
 * - Engine Oil Capacity: 3.8 L (VW 502 00 / 504 00 standard)
 * - Oil Sump: Stamped steel pan 04E 103 602 B (Russian spec, PR-QI4, blind pan without G266 TOG sensor)
 * - Heat Exchanger: Oil-to-coolant plate heat exchanger 04E 117 021 K
 *
 * Standard: Pure C17 (-std=c17 -Wall -Wextra -Wpedantic -Werror -O2)
 * Uses caller-owned storage. The modeled output is an estimate pending on-vehicle calibration.
 */

#ifndef OIL_THERMAL_OBSERVER_H
#define OIL_THERMAL_OBSERVER_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Observer Model Physical Calibration Constants
 */
typedef struct {
    float    tau_seconds;        /**< Thermal mass inertia time constant (tau ~48s for 3.8L oil) */
    float    warmup_ratio;       /**< Warm-up lag coefficient (0.68f) */
    float    hx_idle_offset_c;   /**< Heat exchanger equilibrium offset at idle (-1.5°C) */
    float    k_fric_rpm_sq;      /**< Hydrodynamic friction gain per (RPM/1000)^2 (1.0°C) */
    float    k_load_speed;       /**< Engine combustion load gain per (Speed/100) (6.0°C) */
    float    k_aero_cooling;     /**< Sump convective airflow cooling gain (0.05°C per (v/100)*deltaT) */
    uint32_t uds_timeout_ms;     /**< Timeout for physical UDS DID 0x202F fallback (3000 ms) */
} oil_observer_config_t;

/**
 * @brief Real-time Telemetry Inputs for Model Tick
 */
typedef struct {
    int16_t  t_coolant_c;   /**< Engine coolant temperature from PID 0x05 or DID 0xF405 (°C) */
    uint16_t rpm;           /**< Engine RPM from PID 0x0C */
    uint8_t  speed_kmh;     /**< Vehicle speed from PID 0x0D (km/h) */
    int16_t  t_air_c;       /**< Intake air / ambient temp from PID 0x0F (°C) */
} oil_observer_inputs_t;

/**
 * @brief Observer Internal State and Outputs
 */
typedef struct {
    float    t_oil_filtered;      /**< Continuous low-pass filtered oil temperature (°C) */
    int16_t  output_t_oil_c;      /**< Clean integer oil temperature for HUD/BLE display (°C) */
    bool     is_modeled;          /**< true = observer model output; false = physical UDS DID 0x202F */
    bool     is_initialized;      /**< true once first valid telemetry packet has been processed */
    uint32_t last_update_ms;      /**< Timestamp of previous update tick (ms) */
    uint32_t last_phys_uds_ms;    /**< Timestamp of last valid physical DID 0x202F frame (ms) */
    int16_t  phys_t_oil_c;        /**< Last physical DID 0x202F decoded reading (°C) */
} oil_observer_state_t;

/**
 * @brief Load factory-calibrated EA211 1.6 MPI CWVA configuration parameters
 * @param cfg Pointer to destination config structure
 */
void oil_observer_get_default_config(oil_observer_config_t *cfg);

/**
 * @brief Initialize observer state
 * @param state Pointer to state structure
 * @param cfg Pointer to configuration parameters (may be NULL)
 */
void oil_observer_init(oil_observer_state_t *state, const oil_observer_config_t *cfg);

/**
 * @brief Reset observer state with a specific initial temperature
 * @param state Pointer to state structure
 * @param initial_temp_c Initial temperature in °C
 */
void oil_observer_reset(oil_observer_state_t *state, int16_t initial_temp_c);

/**
 * @brief Compute instantaneous steady-state target oil temperature
 * @param cfg Pointer to configuration
 * @param inputs Pointer to current telemetry inputs
 * @param current_oil_temp Current filtered oil temperature (°C)
 * @return Instantaneous target equilibrium temperature (°C)
 */
float oil_observer_calc_target(const oil_observer_config_t *cfg,
                               const oil_observer_inputs_t *inputs,
                               float current_oil_temp);

/**
 * @brief Execute a time step for the thermal observer
 * @param state Pointer to state structure
 * @param cfg Pointer to configuration
 * @param inputs Pointer to current telemetry inputs
 * @param dt_ms Time elapsed since previous update (ms)
 * @param now_ms Current monotonic millisecond timestamp (ms)
 */
void oil_observer_update(oil_observer_state_t *state,
                         const oil_observer_config_t *cfg,
                         const oil_observer_inputs_t *inputs,
                         uint32_t dt_ms,
                         uint32_t now_ms);

/**
 * @brief Feed incoming physical UDS DID 0x202F response from ECU (0x7E8)
 * @param state Pointer to state structure
 * @param uds_oil_temp_c Decoded physical oil temperature (((A << 8) | B) - 40)
 * @param now_ms Current monotonic millisecond timestamp (ms)
 */
void oil_observer_feed_physical_uds(oil_observer_state_t *state,
                                    int16_t uds_oil_temp_c,
                                    uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* OIL_THERMAL_OBSERVER_H */
