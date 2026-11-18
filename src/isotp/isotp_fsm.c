#include "isotp_fsm.h"
#include <string.h>

bool isotp_pack_sf(uint32_t can_id, const uint8_t *payload, uint8_t len, can_frame_t *out_frame) {
    if (!payload || len == 0 || len > 7 || !out_frame) {
        return false;
    }

    out_frame->can_id = can_id;
    out_frame->can_dlc = 8;
    out_frame->timestamp_us = 0;
    out_frame->data[0] = len & 0x0FU; /* PCI = 0x0, DL = len */

    memcpy(&out_frame->data[1], payload, len);
    if (len < 7) {
        memset(&out_frame->data[1 + len], 0x00, 7 - len);
    }
    return true;
}

bool isotp_unpack_sf(const can_frame_t *frame, uint8_t *out_buf, uint8_t *out_len) {
    if (!frame || !out_buf || !out_len) {
        return false;
    }

    uint8_t pci = (frame->data[0] >> 4) & 0x0FU;
    if (pci != ISOTP_PCI_SF) {
        return false;
    }

    uint8_t sf_dl = frame->data[0] & 0x0FU;
    if (sf_dl == 0 || sf_dl > 7) {
        return false;
    }

    /* DLC must accommodate Byte 0 + payload length */
    if (frame->can_dlc < (uint8_t)(sf_dl + 1U)) {
        return false;
    }

    memcpy(out_buf, &frame->data[1], sf_dl);
    *out_len = sf_dl;
    return true;
}

bool isotp_pack_ff(uint32_t can_id, const uint8_t *payload, uint16_t total_len, can_frame_t *out_frame) {
    if (!payload || total_len < 8 || total_len > ISOTP_MAX_PAYLOAD || !out_frame) {
        return false;
    }

    out_frame->can_id = can_id;
    out_frame->can_dlc = 8;
    out_frame->timestamp_us = 0;
    out_frame->data[0] = 0x10U | (uint8_t)((total_len >> 8) & 0x0FU);
    out_frame->data[1] = (uint8_t)(total_len & 0xFFU);

    memcpy(&out_frame->data[2], payload, 6);
    return true;
}

bool isotp_unpack_ff(const can_frame_t *frame, uint16_t *out_total_len, uint8_t *out_first_6_bytes) {
    if (!frame || !out_total_len || !out_first_6_bytes) {
        return false;
    }

    if (frame->can_dlc < 8) {
        return false; /* First Frame on Classical CAN must have DLC 8 */
    }

    uint8_t pci = (frame->data[0] >> 4) & 0x0FU;
    if (pci != ISOTP_PCI_FF) {
        return false;
    }

    uint16_t ff_dl = (((uint16_t)(frame->data[0] & 0x0FU)) << 8) | (uint16_t)frame->data[1];
    if (ff_dl < 8 || ff_dl > ISOTP_MAX_PAYLOAD) {
        return false;
    }

    memcpy(out_first_6_bytes, &frame->data[2], 6);
    *out_total_len = ff_dl;
    return true;
}

bool isotp_pack_cf(uint32_t can_id, const uint8_t *payload_chunk, uint8_t chunk_len, uint8_t sn, can_frame_t *out_frame) {
    if (!payload_chunk || chunk_len == 0 || chunk_len > 7 || !out_frame) {
        return false;
    }

    out_frame->can_id = can_id;
    out_frame->can_dlc = 8;
    out_frame->timestamp_us = 0;
    out_frame->data[0] = 0x20U | (sn & 0x0FU);

    memcpy(&out_frame->data[1], payload_chunk, chunk_len);
    if (chunk_len < 7) {
        memset(&out_frame->data[1 + chunk_len], 0x00, 7 - chunk_len);
    }
    return true;
}

bool isotp_unpack_cf(const can_frame_t *frame, uint8_t *out_sn, const uint8_t **out_payload, uint8_t *out_len) {
    if (!frame || !out_sn || !out_payload || !out_len) {
        return false;
    }

    if (frame->can_dlc < 2) {
        return false;
    }

    uint8_t pci = (frame->data[0] >> 4) & 0x0FU;
    if (pci != ISOTP_PCI_CF) {
        return false;
    }

    *out_sn = frame->data[0] & 0x0FU;
    *out_payload = &frame->data[1];
    *out_len = frame->can_dlc - 1U;
    return true;
}

bool isotp_pack_fc(uint32_t can_id, uint8_t flow_status, uint8_t block_size, uint8_t st_min, can_frame_t *out_frame) {
    if (!out_frame || flow_status > 2) {
        return false;
    }

    out_frame->can_id = can_id;
    out_frame->can_dlc = 8;
    out_frame->timestamp_us = 0;
    out_frame->data[0] = 0x30U | (flow_status & 0x0FU);
    out_frame->data[1] = block_size;
    out_frame->data[2] = st_min;
    memset(&out_frame->data[3], 0x00, 5);
    return true;
}

bool isotp_unpack_fc(const can_frame_t *frame, uint8_t *out_fs, uint8_t *out_bs, uint8_t *out_stmin) {
    if (!frame || !out_fs || !out_bs || !out_stmin) {
        return false;
    }

    if (frame->can_dlc < 3) {
        return false;
    }

    uint8_t pci = (frame->data[0] >> 4) & 0x0FU;
    if (pci != ISOTP_PCI_FC) {
        return false;
    }

    *out_fs = frame->data[0] & 0x0FU;
    *out_bs = frame->data[1];
    *out_stmin = frame->data[2];
    return true;
}

uint64_t isotp_decode_stmin_us(uint8_t stmin_raw) {
    if (stmin_raw <= 0x7FU) {
        return (uint64_t)stmin_raw * 1000ULL;
    }
    if (stmin_raw >= 0xF1U && stmin_raw <= 0xF9U) {
        return (uint64_t)(stmin_raw - 0xF0U) * 100ULL;
    }
    /* Reserved values (0x80..0xF0, 0xFA..0xFF) default to 127 ms per ISO 15765-2 */
    return 127000ULL;
}
