/**
 * @file uds_dtc.h
 * @brief UDS Diagnostic Trouble Code (DTC) Service 0x19 and 0x14 Definition
 *        ISO 14229-1 (UDS), ISO 15031-6, SAE J2012-DA
 *        Pure C17 Standard | Zero Runtime Malloc
 */

#ifndef UDS_DTC_H
#define UDS_DTC_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "uds_dids.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Decoded DTC Record Entry (SAE J2012 / ISO 14229 Annex D)
 */
typedef struct {
    uint32_t raw_dtc;        /**< 24-bit raw DTC: (High << 16) | (Mid << 8) | Low/FTB */
    char     obd_code[6];    /**< 5-character standard alphanumeric code + null, e.g. "P0118" */
    uint8_t  failure_type;   /**< Failure Type Byte (FTB / Low byte) */
    uint8_t  status_mask;    /**< StatusOfDTC byte */
} uds_dtc_entry_t;

/**
 * @brief Build Service 0x19 Subfunction 0x02 (reportDTCByStatusMask) request buffer
 *
 * @param status_mask Status mask filter (e.g. 0x08 for confirmed DTCs, 0xFF for all)
 * @param out_buf Pre-allocated destination buffer (at least 3 bytes)
 * @param max_len Maximum length of out_buf
 * @return Number of request bytes encoded (3), or 0 on error
 */
uint16_t uds_build_read_dtc_request(uint8_t status_mask, uint8_t *out_buf, uint16_t max_len);

/**
 * @brief Parse Service 0x19 Subfunction 0x02 positive response (SID 0x59)
 *
 * @param payload Response payload bytes
 * @param len Length of response payload
 * @param out_dtcs Destination array for 24-bit raw DTCs
 * @param out_statuses Destination array for DTC status bytes
 * @param max_dtcs Maximum capacity of out_dtcs and out_statuses arrays
 * @return Number of DTC records successfully parsed
 */
uint16_t uds_parse_read_dtc_response(const uint8_t *payload, uint16_t len,
                                    uint32_t *out_dtcs, uint8_t *out_statuses, uint16_t max_dtcs);

/**
 * @brief Parse Service 0x19 response directly into structured uds_dtc_entry_t records
 *
 * @param payload Response payload bytes
 * @param len Length of payload
 * @param out_entries Array of uds_dtc_entry_t structures to populate
 * @param max_entries Capacity of out_entries
 * @param out_avail_mask Optional pointer to receive DTCStatusAvailabilityMask
 * @return Number of DTC entries populated
 */
uint16_t uds_parse_dtc_entries(const uint8_t *payload, uint16_t len,
                              uds_dtc_entry_t *out_entries, uint16_t max_entries,
                              uint8_t *out_avail_mask);

/**
 * @brief Format 24-bit raw DTC number into standard 5-character OBD string
 *        e.g. 0x011800 -> "P0118", 0x403100 -> "C0031", 0x810000 -> "B0100", 0xC10000 -> "U0100"
 *
 * @param raw_dtc 24-bit raw DTC number
 * @param out_str Output buffer with capacity of at least 6 bytes (5 chars + null)
 */
void uds_format_dtc(uint32_t raw_dtc, char out_str[6]);

/**
 * @brief Format DTC from high and middle bytes into 5-character OBD string
 *
 * @param dtc_high DTC high byte
 * @param dtc_mid DTC middle byte
 * @param out_code Output buffer with capacity of at least 6 bytes
 * @return true on success, false if out_code is NULL
 */
bool uds_dtc_format_code(uint8_t dtc_high, uint8_t dtc_mid, char out_code[6]);

/**
 * @brief Format DTC with Failure Type Byte (FTB) extension (e.g. "P0118-16")
 *
 * @param raw_dtc 24-bit raw DTC number
 * @param out_str Output buffer with capacity of at least 9 bytes (8 chars + null)
 * @return true on success, false on NULL or invalid param
 */
bool uds_dtc_format_with_ftb(uint32_t raw_dtc, char out_str[9]);

/**
 * @brief Build Service 0x14 (ClearDiagnosticInformation) request buffer
 *
 * @param group_mask 24-bit functional group (e.g. 0xFFFFFF for AllGroupsDTC, 0xFFFF33 for Powertrain)
 * @param out_buf Destination buffer (at least 4 bytes)
 * @param max_len Maximum length of out_buf
 * @return Number of request bytes encoded (4), or 0 on error
 */
uint16_t uds_build_clear_dtc_request(uint32_t group_mask, uint8_t *out_buf, uint16_t max_len);

/**
 * @brief Parse Service 0x14 positive response (SID 0x54)
 *
 * @param payload Response payload bytes
 * @param len Length of response payload
 * @return true if valid positive response 0x54, false otherwise
 */
bool uds_parse_clear_dtc_response(const uint8_t *payload, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* UDS_DTC_H */
