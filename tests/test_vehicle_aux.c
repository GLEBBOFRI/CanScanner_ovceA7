#include "uds/vehicle_aux.h"

#include <assert.h>
#include <stdio.h>

static can_frame_t response(uint32_t id, uint8_t pci, uint8_t sid,
                            uint8_t a, uint8_t b, uint8_t c, uint8_t d) {
    const uint8_t data[8] = {pci, sid, a, b, c, d};
    can_frame_t frame;
    can_frame_init(&frame, id, data, sizeof(data), 0);
    return frame;
}

int main(void) {
    vehicle_aux_t aux = {0};
    vehicle_aux_sensor_t updated;
    int32_t value;
    can_frame_t frame;

    assert(vehicle_aux_next_request(&aux, 100U, &frame) && frame.can_id == 0x7E1);
    assert(frame.data[0] == 3 && frame.data[1] == 0x22 && frame.data[2] == 0x21 && frame.data[3] == 0x04);
    assert(!vehicle_aux_next_request(&aux, 101U, &frame));
    frame = response(0x7E8, 4, 0x62, 0x21, 0x04, 130, 0);
    assert(!vehicle_aux_on_frame(&aux, &frame, 110U, &updated));
    frame.can_id = 0x7E9;
    frame.can_dlc = 4;
    assert(!vehicle_aux_on_frame(&aux, &frame, 110U, &updated));
    frame.can_dlc = 8;
    assert(vehicle_aux_on_frame(&aux, &frame, 110U, &updated) && updated == VEHICLE_AUX_ATF);
    assert(vehicle_aux_get(&aux, VEHICLE_AUX_ATF, 111U, &value) && value == 90);
    int16_t atf;
    bool fresh;
    assert(vehicle_aux_last_atf(&aux, 111U, &atf, &fresh) && atf == 90 && fresh);
    assert(!vehicle_aux_get(&aux, VEHICLE_AUX_ATF, 6110U, &value));

    assert(vehicle_aux_next_request(&aux, 111U, &frame) && frame.can_id == 0x710);
    assert(frame.data[2] == 0x2A && frame.data[3] == 0x0C);
    frame = response(0x77A, 4, 0x62, 0x2A, 0x0C, 82, 0);
    assert(vehicle_aux_on_frame(&aux, &frame, 112U, &updated) && updated == VEHICLE_AUX_SOC);
    assert(vehicle_aux_get(&aux, VEHICLE_AUX_SOC, 112U, &value) && value == 82);

    assert(vehicle_aux_next_request(&aux, 113U, &frame) && frame.data[3] == 0x07);
    frame = response(0x77A, 5, 0x62, 0x2A, 0x07, 0x27, 0x10);
    assert(vehicle_aux_on_frame(&aux, &frame, 114U, &updated) && updated == VEHICLE_AUX_BATTERY_MV);
    assert(vehicle_aux_get(&aux, VEHICLE_AUX_BATTERY_MV, 114U, &value) && value == 14000);

    assert(vehicle_aux_next_request(&aux, 2110U, &frame));
    frame = response(0x7E9, 3, 0x7F, 0x22, 0x31, 0, 0);
    assert(!vehicle_aux_on_frame(&aux, &frame, 2111U, &updated));
    assert(vehicle_aux_last_atf(&aux, 2111U, &atf, &fresh) && atf == 90 && !fresh);
    assert(!vehicle_aux_next_request(&aux, 4112U, &frame));
    assert(vehicle_aux_next_request(&aux, 6111U, &frame) && frame.data[3] == 0x0C);
    frame = response(0x77A, 4, 0x62, 0x2A, 0x0C, 0xFF, 0);
    assert(!vehicle_aux_on_frame(&aux, &frame, 6112U, &updated));
    assert(!vehicle_aux_get(&aux, VEHICLE_AUX_SOC, 6112U, &value));

    vehicle_aux_reset(&aux);
    assert(vehicle_aux_last_atf(&aux, 7000U, &atf, &fresh) && atf == 90 && !fresh);
    assert(vehicle_aux_next_request(&aux, 7000U, &frame) && frame.can_id == 0x7E1);
    frame = response(0x7E9, 4, 0x62, 0x21, 0x04, 130, 0);
    assert(vehicle_aux_on_frame(&aux, &frame, 7010U, &updated));
    assert(vehicle_aux_last_atf(&aux, 7010U, &atf, &fresh) && atf == 90 && fresh);
    assert(vehicle_aux_next_request(&aux, 9000U, &frame) && frame.can_id == 0x7E1);
    assert(vehicle_aux_next_request(&aux, 9250U, &frame) && frame.can_id == 0x710);
    assert(vehicle_aux_last_atf(&aux, 9250U, &atf, &fresh) && atf == 90 && !fresh);
    assert(vehicle_aux_next_request(&aux, 11000U, &frame) && frame.can_id == 0x7E1);
    frame = response(0x7E9, 4, 0x62, 0x21, 0x04, 125, 0);
    assert(vehicle_aux_on_frame(&aux, &frame, 11010U, &updated));
    assert(vehicle_aux_last_atf(&aux, 11010U, &atf, &fresh) && atf == 85 && fresh);

    aux = (vehicle_aux_t){0};
    assert(vehicle_aux_next_request(&aux, UINT32_MAX - 100U, &frame));
    frame = response(0x7E9, 4, 0x62, 0x21, 0x04, 35, 0);
    assert(vehicle_aux_on_frame(&aux, &frame, 110U, &updated));
    assert(vehicle_aux_get(&aux, VEHICLE_AUX_ATF, 111U, &value) && value == -5);
    aux = (vehicle_aux_t){0};
    assert(vehicle_aux_next_request(&aux, 100U, &frame));
    assert(!vehicle_aux_on_frame(&aux, &frame, 350U, &updated));
    assert(vehicle_aux_next_request(&aux, 350U, &frame) && frame.can_id == 0x710);

    const uint8_t obd[] = {0x41, 0x42, 0x36, 0xB0};
    uint16_t millivolts;
    assert(vehicle_aux_decode_obd_voltage(obd, sizeof(obd), &millivolts) && millivolts == 14000);
    assert(!vehicle_aux_decode_obd_voltage(obd, sizeof(obd) - 1, &millivolts));
    puts("ATF, SOC and voltage polling tests passed");
    return 0;
}
