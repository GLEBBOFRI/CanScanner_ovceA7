/**
 * @file uds_dtc.c
 * @brief Implementation of UDS Diagnostic Trouble Code (DTC) Services 0x19 and 0x14
 *        ISO 14229-1 (UDS), ISO 15031-6, SAE J2012-DA
 *        Pure C17 Standard | Zero Runtime Malloc
 */

#include "uds_dtc.h"
#include <string.h>

static const char k_hex_table[16] = {
    '0', '1', '2', '3', '4', '5', '6', '7',
    '8', '9', 'A', 'B', 'C', 'D', 'E', 'F'
};

bool uds_dtc_format_code(uint8_t dtc_high, uint8_t dtc_mid, char out_code[6]) {
    if (!out_code) {
        return false;
    }

    /* 1. Category Character (bits 7..6 of high byte) */
    char category = 'P';
    switch (dtc_high >> 6) {
        case 0: category = 'P'; break; /* Powertrain */
        case 1: category = 'C'; break; /* Chassis */
        case 2: category = 'B'; break; /* Body */
        case 3: category = 'U'; break; /* Network */
        default: category = 'P'; break;
    }

    /* 2. First Digit (bits 5..4 of high byte: 0..3) */
    char d0 = k_hex_table[(dtc_high >> 4) & 0x03];

    /* 3. Second Digit (bits 3..0 of high byte: 0..F) */
    char d1 = k_hex_table[dtc_high & 0x0F];

    /* 4. Third Digit (bits 7..4 of middle byte: 0..F) */
    char d2 = k_hex_table[(dtc_mid >> 4) & 0x0F];

    /* 5. Fourth Digit (bits 3..0 of middle byte: 0..F) */
    char d3 = k_hex_table[dtc_mid & 0x0F];

    out_code[0] = category;
    out_code[1] = d0;
    out_code[2] = d1;
    out_code[3] = d2;
    out_code[4] = d3;
    out_code[5] = '\0';

    return true;
}

void uds_format_dtc(uint32_t raw_dtc, char out_str[6]) {
    if (!out_str) {
        return;
    }
    uint8_t dtc_high = (uint8_t)((raw_dtc >> 16) & 0xFF);
    uint8_t dtc_mid  = (uint8_t)((raw_dtc >> 8) & 0xFF);
    (void)uds_dtc_format_code(dtc_high, dtc_mid, out_str);
}

bool uds_dtc_format_with_ftb(uint32_t raw_dtc, char out_str[9]) {
    if (!out_str) {
        return false;
    }
    char base[6];
    uds_format_dtc(raw_dtc, base);

    uint8_t ftb = (uint8_t)(raw_dtc & 0xFF);
    out_str[0] = base[0];
    out_str[1] = base[1];
    out_str[2] = base[2];
    out_str[3] = base[3];
    out_str[4] = base[4];
    out_str[5] = '-';
    out_str[6] = k_hex_table[(ftb >> 4) & 0x0F];
    out_str[7] = k_hex_table[ftb & 0x0F];
    out_str[8] = '\0';

    return true;
}

uint16_t uds_build_read_dtc_request(uint8_t status_mask, uint8_t *out_buf, uint16_t max_len) {
    if (!out_buf || max_len < 3) {
        return 0;
    }
    out_buf[0] = UDS_SID_READ_DTC_INFO;
    out_buf[1] = UDS_DTC_SUBFUNC_REPORT_BY_STATUS_MASK;
    out_buf[2] = status_mask;
    return 3;
}

uint16_t uds_parse_read_dtc_response(const uint8_t *payload, uint16_t len,
                                    uint32_t *out_dtcs, uint8_t *out_statuses, uint16_t max_dtcs) {
    if (!payload || len < 3 || !out_dtcs || !out_statuses || max_dtcs == 0) {
        return 0;
    }

    /* Check SID and subfunction */
    if (payload[0] != UDS_SID_READ_DTC_RESP || payload[1] != UDS_DTC_SUBFUNC_REPORT_BY_STATUS_MASK) {
        return 0;
    }

    /* payload[2] is DTCStatusAvailabilityMask */
    uint16_t count = 0;
    uint16_t offset = 3;

    while ((offset + 4U <= len) && (count < max_dtcs)) {
        uint32_t raw = ((uint32_t)payload[offset] << 16) |
                       ((uint32_t)payload[offset + 1] << 8) |
                       (uint32_t)payload[offset + 2];
        out_dtcs[count] = raw;
        out_statuses[count] = payload[offset + 3];
        count++;
        offset += 4U;
    }

    return count;
}

uint16_t uds_parse_dtc_entries(const uint8_t *payload, uint16_t len,
                              uds_dtc_entry_t *out_entries, uint16_t max_entries,
                              uint8_t *out_avail_mask) {
    if (!payload || len < 3 || !out_entries || max_entries == 0) {
        return 0;
    }

    if (payload[0] != UDS_SID_READ_DTC_RESP || payload[1] != UDS_DTC_SUBFUNC_REPORT_BY_STATUS_MASK) {
        return 0;
    }

    if (out_avail_mask) {
        *out_avail_mask = payload[2];
    }

    uint16_t count = 0;
    uint16_t offset = 3;

    while ((offset + 4U <= len) && (count < max_entries)) {
        uint8_t high = payload[offset];
        uint8_t mid  = payload[offset + 1];
        uint8_t low  = payload[offset + 2];
        uint8_t status = payload[offset + 3];

        out_entries[count].raw_dtc = ((uint32_t)high << 16) | ((uint32_t)mid << 8) | (uint32_t)low;
        out_entries[count].failure_type = low;
        out_entries[count].status_mask = status;
        (void)uds_dtc_format_code(high, mid, out_entries[count].obd_code);

        count++;
        offset += 4U;
    }

    return count;
}

uint16_t uds_build_clear_dtc_request(uint32_t group_mask, uint8_t *out_buf, uint16_t max_len) {
    if (!out_buf || max_len < 4) {
        return 0;
    }
    out_buf[0] = UDS_SID_CLEAR_DIAG_INFO;
    out_buf[1] = (uint8_t)((group_mask >> 16) & 0xFF);
    out_buf[2] = (uint8_t)((group_mask >> 8) & 0xFF);
    out_buf[3] = (uint8_t)(group_mask & 0xFF);
    return 4;
}

bool uds_parse_clear_dtc_response(const uint8_t *payload, uint16_t len) {
    if (!payload || len < 1) {
        return false;
    }
    return (payload[0] == UDS_SID_CLEAR_DIAG_RESP);
}
