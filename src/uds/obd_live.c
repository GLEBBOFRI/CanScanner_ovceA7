#include "obd_live.h"
#include "vehicle_aux.h"

bool obd_sample_fresh(const obd_sample_t *sample, uint32_t now_ms, uint32_t max_age_ms) {
    return sample->valid && now_ms - sample->ms <= max_age_ms;
}

void obd_live_expire(obd_live_t *live, uint32_t now_ms, uint32_t engine_age_ms, uint32_t optional_age_ms) {
    obd_sample_t *const engine[] = {&live->coolant, &live->rpm, &live->speed, &live->intake};
    obd_sample_t *const optional[] = {&live->load, &live->voltage, &live->ambient};
    for (unsigned i = 0; i < sizeof(engine) / sizeof(engine[0]); ++i) {
        engine[i]->valid = obd_sample_fresh(engine[i], now_ms, engine_age_ms);
    }
    for (unsigned i = 0; i < sizeof(optional) / sizeof(optional[0]); ++i) {
        optional[i]->valid = obd_sample_fresh(optional[i], now_ms, optional_age_ms);
    }
}

static bool supports(const obd_live_t *live, uint8_t pid) {
    const unsigned index = (pid - 1U) / 32U;
    const unsigned bit = 31U - (pid - 1U) % 32U;
    return index < live->support_count && (live->supported[index] & (UINT32_C(1) << bit));
}

uint8_t obd_live_next_pid(obd_live_t *live, bool allow_probe) {
    static const uint8_t scan[] = {OBD_LIVE_RPM, OBD_LIVE_ECT, OBD_LIVE_SPEED, OBD_LIVE_IAT, OBD_LIVE_VOLT};
    if (live->scan_index < sizeof(scan)) return scan[live->scan_index++];

    live->scan_index = 0;
    const uint8_t page = (uint8_t)(32U * live->support_count);
    if (allow_probe && live->support_count < 3 && (page == 0 || supports(live, page))) return page;

    /* Add at most one optional request per lap while keeping the same frame rate. */
    static const uint8_t optional[] = {OBD_LIVE_LOAD, OBD_LIVE_OIL, OBD_LIVE_AMBIENT};
    for (unsigned i = 0; i < sizeof(optional); ++i) {
        const uint8_t pid = optional[live->optional_index];
        live->optional_index = (uint8_t)((live->optional_index + 1U) % sizeof(optional));
        if (supports(live, pid)) return pid;
    }
    return scan[live->scan_index++];
}

bool obd_live_accept(obd_live_t *live, bool uds, uint8_t requested_pid,
                     const uint8_t *p, uint16_t len, uint32_t now_ms) {
    if (uds) {
        if (len < 4 || p[0] != 0x62 || p[1] != 0xF4) return false;
        ++p;
        --len;
    } else if (len < 3 || p[0] != 0x41) {
        return false;
    }
    if (p[1] != requested_pid) return false;
    if (requested_pid == 0 || requested_pid == 0x20 || requested_pid == 0x40) {
        const unsigned page = requested_pid / 32U;
        if (len != 6 || page != live->support_count || (page > 0 && !supports(live, requested_pid))) {
            return false;
        }
        live->supported[page] = (uint32_t)p[2] << 24 | (uint32_t)p[3] << 16 |
                                (uint32_t)p[4] << 8 | (uint32_t)p[5];
        ++live->support_count;
        return true;
    }
    if (len != (requested_pid == OBD_LIVE_RPM || requested_pid == OBD_LIVE_VOLT ? 4 : 3)) return false;

    obd_sample_t *sample;
    int32_t value = p[2];
    switch (requested_pid) {
        case OBD_LIVE_RPM:
            sample = &live->rpm;
            value = ((int32_t)p[2] * 256 + p[3]) / 4;
            if (value > 8000) return false;
            break;
        case OBD_LIVE_ECT:
            sample = &live->coolant;
            value -= 40;
            if (value > 150) return false;
            break;
        case OBD_LIVE_SPEED:
            sample = &live->speed;
            break;
        case OBD_LIVE_IAT:
            sample = &live->intake;
            value -= 40;
            break;
        case OBD_LIVE_VOLT: {
            uint16_t mv;
            const uint8_t voltage[] = {0x41, OBD_LIVE_VOLT, p[2], p[3]};
            if (!vehicle_aux_decode_obd_voltage(voltage, sizeof(voltage), &mv)) return false;
            sample = &live->voltage;
            value = mv;
            break;
        }
        case OBD_LIVE_LOAD:
            if (!supports(live, requested_pid)) return false;
            sample = &live->load;
            break;
        case OBD_LIVE_AMBIENT:
            if (!supports(live, requested_pid)) return false;
            sample = &live->ambient;
            value -= 40;
            if (value > 65) return false;
            break;
        case OBD_LIVE_OIL:
            if (!supports(live, requested_pid)) return false;
            sample = &live->oil;
            value -= 40;
            if (value > 180) return false;
            break;
        default:
            return false;
    }
    *sample = (obd_sample_t){.ms = now_ms, .value = value, .valid = true};
    return true;
}
