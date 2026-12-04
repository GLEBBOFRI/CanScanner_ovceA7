#ifndef VEHICLE_AUX_H
#define VEHICLE_AUX_H

#include "bus/can_frame.h"

typedef enum {
    VEHICLE_AUX_ATF,
    VEHICLE_AUX_SOC,
    VEHICLE_AUX_BATTERY_MV,
    VEHICLE_AUX_COUNT
} vehicle_aux_sensor_t;

typedef struct {
    int32_t value;
    uint32_t updated_ms;
    uint32_t next_request_ms;
    bool valid;
    bool scheduled;
    bool missed;
} vehicle_aux_sample_t;

typedef struct {
    vehicle_aux_sample_t samples[VEHICLE_AUX_COUNT];
    vehicle_aux_sensor_t pending_sensor;
    uint32_t request_ms;
    bool pending;
} vehicle_aux_t;

/* Zero-initialize before use. Call from the active diagnostics loop only. */
bool vehicle_aux_next_request(vehicle_aux_t *aux, uint32_t now_ms, can_frame_t *frame);
bool vehicle_aux_on_frame(vehicle_aux_t *aux, const can_frame_t *frame,
                          uint32_t now_ms, vehicle_aux_sensor_t *updated);
bool vehicle_aux_get(const vehicle_aux_t *aux, vehicle_aux_sensor_t sensor,
                     uint32_t now_ms, int32_t *value);
/* Keep the last good ATF for the display across reconnects, with its stale marker set. */
void vehicle_aux_reset(vehicle_aux_t *aux);
bool vehicle_aux_last_atf(const vehicle_aux_t *aux, uint32_t now_ms, int16_t *value, bool *fresh);
bool vehicle_aux_response_id(uint32_t can_id);
bool vehicle_aux_decode_obd_voltage(const uint8_t *payload, uint16_t len,
                                    uint16_t *millivolts);

#endif
