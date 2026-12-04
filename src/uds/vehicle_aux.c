#include "vehicle_aux.h"
#include "isotp/isotp_fsm.h"

typedef struct {
    uint16_t tx_id;
    uint16_t rx_id;
    uint16_t did;
    uint16_t interval_ms;
    uint8_t data_len;
} sensor_profile_t;

static const sensor_profile_t profiles[VEHICLE_AUX_COUNT] = {
    [VEHICLE_AUX_ATF]        = {0x7E1, 0x7E9, 0x2104, 2000, 1},
    [VEHICLE_AUX_SOC]        = {0x710, 0x77A, 0x2A0C, 6000, 1},
    [VEHICLE_AUX_BATTERY_MV] = {0x710, 0x77A, 0x2A07, 4000, 2}
};

#define AUX_RESPONSE_TIMEOUT_MS 250U
#define AUX_RETRY_MS 15000U

bool vehicle_aux_next_request(vehicle_aux_t *aux, uint32_t now_ms, can_frame_t *frame) {
    if (aux->pending) {
        if (now_ms - aux->request_ms < AUX_RESPONSE_TIMEOUT_MS) return false;
        vehicle_aux_sample_t *sample = &aux->samples[aux->pending_sensor];
        sample->missed = true;
        if (aux->pending_sensor != VEHICLE_AUX_ATF || !sample->valid) {
            sample->next_request_ms = now_ms + AUX_RETRY_MS;
        }
        aux->pending = false;
    }

    for (vehicle_aux_sensor_t sensor = 0; sensor < VEHICLE_AUX_COUNT; ++sensor) {
        vehicle_aux_sample_t *sample = &aux->samples[sensor];
        if (sample->scheduled && now_ms - sample->next_request_ms > UINT32_MAX / 2U) continue;

        const sensor_profile_t *profile = &profiles[sensor];
        const uint8_t payload[] = {0x22, (uint8_t)(profile->did >> 8), (uint8_t)profile->did};
        if (!isotp_pack_sf(profile->tx_id, payload, sizeof(payload), frame)) return false;
        sample->next_request_ms = now_ms + profile->interval_ms;
        sample->scheduled = true;
        aux->pending_sensor = sensor;
        aux->request_ms = now_ms;
        aux->pending = true;
        return true;
    }
    return false;
}

bool vehicle_aux_response_id(uint32_t can_id) {
    return can_id == profiles[VEHICLE_AUX_ATF].rx_id ||
           can_id == profiles[VEHICLE_AUX_SOC].rx_id;
}

bool vehicle_aux_on_frame(vehicle_aux_t *aux, const can_frame_t *frame,
                          uint32_t now_ms, vehicle_aux_sensor_t *updated) {
    if (!aux->pending || now_ms - aux->request_ms >= AUX_RESPONSE_TIMEOUT_MS) return false;
    const vehicle_aux_sensor_t sensor = aux->pending_sensor;
    const sensor_profile_t *profile = &profiles[sensor];
    if (frame->can_id != profile->rx_id) return false;

    uint8_t data[7], len;
    if (!isotp_unpack_sf(frame, data, &len)) return false;
    vehicle_aux_sample_t *sample = &aux->samples[sensor];
    if (len == 3 && data[0] == 0x7F && data[1] == 0x22) {
        if (data[2] != 0x78) {
            aux->pending = false;
            sample->missed = true;
            sample->next_request_ms = now_ms + AUX_RETRY_MS;
        }
        return false;
    }
    if (len != 3 + profile->data_len || data[0] != 0x62 ||
        data[1] != (uint8_t)(profile->did >> 8) || data[2] != (uint8_t)profile->did) {
        return false;
    }

    aux->pending = false;
    int32_t value = data[3];
    if (sensor == VEHICLE_AUX_ATF) {
        value -= 40;
        if (value > 180) {
            sample->missed = true;
            return false;
        }
    } else if (sensor == VEHICLE_AUX_BATTERY_MV) {
        value = value * 256 + data[4] + 4000;
    }
    if ((sensor == VEHICLE_AUX_SOC && value > 100) ||
        (sensor == VEHICLE_AUX_BATTERY_MV && value > 18000)) {
        sample->valid = false;
        sample->next_request_ms = now_ms + AUX_RETRY_MS;
        return false;
    }
    sample->value = value;
    sample->updated_ms = now_ms;
    sample->valid = true;
    sample->missed = false;
    *updated = sensor;
    return true;
}

bool vehicle_aux_get(const vehicle_aux_t *aux, vehicle_aux_sensor_t sensor,
                     uint32_t now_ms, int32_t *value) {
    if ((unsigned)sensor >= VEHICLE_AUX_COUNT) return false;
    const vehicle_aux_sample_t *sample = &aux->samples[sensor];
    if (!sample->valid || now_ms - sample->updated_ms >= profiles[sensor].interval_ms * 3U) {
        return false;
    }
    *value = sample->value;
    return true;
}

void vehicle_aux_reset(vehicle_aux_t *aux) {
    const vehicle_aux_sample_t last_atf = aux->samples[VEHICLE_AUX_ATF];
    *aux = (vehicle_aux_t){0};
    aux->samples[VEHICLE_AUX_ATF] = (vehicle_aux_sample_t){
        .value = last_atf.value, .valid = last_atf.valid, .missed = true,
    };
}

bool vehicle_aux_last_atf(const vehicle_aux_t *aux, uint32_t now_ms, int16_t *value, bool *fresh) {
    const vehicle_aux_sample_t *atf = &aux->samples[VEHICLE_AUX_ATF];
    *fresh = false;
    if (!atf->valid) return false;
    int32_t current;
    *value = (int16_t)atf->value;
    *fresh = !atf->missed && vehicle_aux_get(aux, VEHICLE_AUX_ATF, now_ms, &current);
    return true;
}

bool vehicle_aux_decode_obd_voltage(const uint8_t *payload, uint16_t len,
                                    uint16_t *millivolts) {
    if (len != 4 || payload[0] != 0x41 || payload[1] != 0x42) return false;
    const uint16_t value = (uint16_t)((uint16_t)payload[2] * 256U + payload[3]);
    if (value < 4000U || value > 18000U) return false;
    *millivolts = value;
    return true;
}
