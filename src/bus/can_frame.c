#include "can_frame.h"
#include <stdio.h>
#include <string.h>

void can_frame_init(can_frame_t *frame, uint32_t id, const uint8_t *data, uint8_t dlc, uint64_t timestamp_us) {
    if (!frame) return;
    frame->can_id = id;
    frame->can_dlc = (dlc > CAN_MAX_DLEN) ? CAN_MAX_DLEN : dlc;
    frame->timestamp_us = timestamp_us;
    memset(frame->data, 0, sizeof(frame->data));
    if (data && frame->can_dlc > 0) {
        memcpy(frame->data, data, frame->can_dlc);
    }
}

bool can_frame_is_extended(const can_frame_t *frame) {
    if (!frame) return false;
    return (frame->can_id & CAN_EFF_FLAG) != 0;
}

uint32_t can_frame_get_raw_id(const can_frame_t *frame) {
    if (!frame) return 0;
    if (can_frame_is_extended(frame)) {
        return frame->can_id & CAN_EFF_MASK;
    }
    return frame->can_id & CAN_SFF_MASK;
}

bool can_frame_equals(const can_frame_t *a, const can_frame_t *b) {
    if (!a || !b) return false;
    if (a->can_id != b->can_id) return false;
    if (a->can_dlc != b->can_dlc) return false;
    return memcmp(a->data, b->data, a->can_dlc) == 0;
}

int can_frame_to_candump_str(const can_frame_t *frame, char *buf, size_t buf_len) {
    if (!frame || !buf || buf_len < 32) return -1;

    uint32_t raw_id = can_frame_get_raw_id(frame);
    uint64_t sec = frame->timestamp_us / 1000000ULL;
    uint32_t usec = (uint32_t)(frame->timestamp_us % 1000000ULL);

    int offset = 0;
    if (frame->timestamp_us > 0) {
        offset = snprintf(buf, buf_len, "(%llu.%06u) can0 %03X#",
                          (unsigned long long)sec, (unsigned)usec, (unsigned)raw_id);
    } else {
        offset = snprintf(buf, buf_len, "can0 %03X#", (unsigned)raw_id);
    }

    if (offset < 0 || (size_t)offset >= buf_len) return -1;

    for (uint8_t i = 0; i < frame->can_dlc; i++) {
        if ((size_t)(offset + 2) >= buf_len) return -1;
        int written = snprintf(buf + offset, buf_len - (size_t)offset, "%02X", frame->data[i]);
        if (written < 0) return -1;
        offset += written;
    }

    return offset;
}
