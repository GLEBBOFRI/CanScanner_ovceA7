#ifndef OBD_LIVE_H
#define OBD_LIVE_H

#include <stdbool.h>
#include <stdint.h>

enum {
    OBD_LIVE_LOAD = 0x04, OBD_LIVE_ECT = 0x05, OBD_LIVE_RPM = 0x0C, OBD_LIVE_SPEED = 0x0D,
    OBD_LIVE_IAT = 0x0F, OBD_LIVE_VOLT = 0x42, OBD_LIVE_AMBIENT = 0x46, OBD_LIVE_OIL = 0x5C
};

typedef struct {
    uint32_t ms;
    int32_t value;
    bool valid;
} obd_sample_t;

typedef struct {
    obd_sample_t load, coolant, rpm, speed, intake, voltage, ambient, oil;
    uint32_t supported[3];
    uint8_t support_count;
    uint8_t scan_index;
    uint8_t optional_index;
} obd_live_t;

bool obd_sample_fresh(const obd_sample_t *sample, uint32_t now_ms, uint32_t max_age_ms);
void obd_live_expire(obd_live_t *live, uint32_t now_ms, uint32_t engine_age_ms, uint32_t optional_age_ms);
bool obd_live_accept(obd_live_t *live, bool uds, uint8_t requested_pid,
                     const uint8_t *payload, uint16_t length, uint32_t now_ms);
uint8_t obd_live_next_pid(obd_live_t *live, bool allow_probe);

#endif
