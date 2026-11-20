/**
 * @file uds_client.h
 * @brief Pure C17 UDS (ISO 14229) & OBD-II Diagnostic Client
 *        Škoda Octavia A7 1.6 MPI CWVA (EA211, MQB Architecture)
 *        Zero Runtime Malloc | Full Negative Response & Timer Extension
 */

#ifndef UDS_CLIENT_H
#define UDS_CLIENT_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "uds_dids.h"
#include "uds_nrc.h"
#include "uds_dtc.h"
#include "../isotp/isotp.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Default Client Timeout Parameters (microseconds) */
#define UDS_DEFAULT_P2_TIMEOUT_US        150000ULL   /* 150 ms standard response timeout */
#define UDS_DEFAULT_P2_STAR_TIMEOUT_US  2000000ULL   /* 2000 ms extended timeout for NRC 0x78 */
#define UDS_MAX_PAYLOAD_SIZE                512U

/* ========================================================================= */
/* 1. Vehicle Telemetry Output Structure (Specification Interface Contract 3)    */
/* ========================================================================= */

#ifndef VEHICLE_TELEMETRY_DEFINED
#define VEHICLE_TELEMETRY_DEFINED
typedef struct {
    int16_t  oil_temp_c;          /**< Real Oil Temp (-40..215 °C) */
    int16_t  coolant_temp_c;      /**< Real Coolant Temp (-40..215 °C) */
    uint16_t battery_mv;         /**< Battery Voltage in mV */
    int16_t  battery_current_01a; /**< Battery Current in 0.1A (+ charge, - discharge) */
    int16_t  intake_temp_c;       /**< Intake Air Temp (-40..215 °C) */
    uint16_t fuel_liters_01l;    /**< Fuel Level in 0.1 L */
    bool     valid_flags[6];     /**< Data validity indicators for each parameter */
    uint32_t last_update_ms[6];  /**< Monotonic timestamp of last update */
} vehicle_telemetry_t;
#endif

/* ========================================================================= */
/* 2. Client Finite State Machine States & Status Codes                      */
/* ========================================================================= */

typedef enum {
    UDS_CLIENT_STATE_IDLE = 0,
    UDS_CLIENT_STATE_SENDING_REQ,
    UDS_CLIENT_STATE_AWAITING_RESP,
    UDS_CLIENT_STATE_RESP_PENDING,   /**< NRC 0x78 received, waiting with P2* timer */
    UDS_CLIENT_STATE_RESP_RECEIVED,  /**< Complete positive response received */
    UDS_CLIENT_STATE_ERROR           /**< Error or Negative Response received */
} uds_client_state_t;

typedef enum {
    UDS_STATUS_OK = 0,
    UDS_STATUS_BUSY,
    UDS_STATUS_TIMEOUT,
    UDS_STATUS_ERR_NRC,
    UDS_STATUS_ERR_TRANSPORT,
    UDS_STATUS_ERR_PARAM,
    UDS_STATUS_ERR_CONDITIONS,
    UDS_STATUS_ERR_FORMAT
} uds_status_t;

/* Client Configuration */
typedef struct {
    uint32_t request_can_id;      /**< Target Request CAN ID (e.g. 0x7E0) */
    uint32_t response_can_id;     /**< Expected Response CAN ID (e.g. 0x7E8) */
    uint64_t p2_timeout_us;       /**< Client P2 response timeout in microseconds */
    uint64_t p2_star_timeout_us;  /**< Client P2* timeout in microseconds for NRC 0x78 */
} uds_client_config_t;

/* Client Control Block (Zero runtime heap allocations) */
typedef struct {
    uds_client_state_t    state;
    uds_status_t          status;
    uds_client_config_t   config;
    isotp_link_t         *link;
    uint64_t              timer_start_us;
    uint64_t              current_timeout_us;
    uint8_t               active_sid;
    uint16_t              active_did;
    uint8_t               last_rejected_sid;
    uint8_t               last_nrc;
    uint16_t              p2_star_count;
    vehicle_telemetry_t   telemetry;
    uint8_t               rx_buf[UDS_MAX_PAYLOAD_SIZE];
    uint16_t              rx_len;
} uds_client_t;

/* ========================================================================= */
/* 3. Pure Helper Functions (Stateless Encoding / Decoding)                  */
/* ========================================================================= */

/**
 * @brief Build Service 0x22 ReadDataByIdentifier request frame
 */
uint16_t uds_build_read_did_request(uint16_t did, uint8_t *out_buf, uint16_t max_len);

/**
 * @brief Parse Service 0x22 positive response header (SID 0x62)
 */
bool uds_parse_read_did_response(const uint8_t *payload, uint16_t len,
                                uint16_t *out_did, const uint8_t **out_data, uint16_t *out_data_len);

/**
 * @brief Parse Motor Oil Temperature (DID 0x202F)
 * Formula: Raw16 - 40 °C (or Raw8 - 40 °C)
 */
bool uds_parse_oil_temp(const uint8_t *data, uint16_t len, int16_t *out_temp_c);

/**
 * @brief Parse Coolant Temperature (DID 0xF405 / OBD-II PID 0x05)
 * Formula: A - 40 °C
 */
bool uds_parse_coolant_temp(const uint8_t *data, uint16_t len, int16_t *out_temp_c);

/**
 * @brief Parse Battery Voltage and Current (DID 0x2012)
 * Voltage: mV uint16 big-endian (0.001 V)
 * Current: 0.1A int16 big-endian (signed)
 */
bool uds_parse_battery_vi(const uint8_t *data, uint16_t len, uint16_t *out_mv, int16_t *out_current_01a);

/**
 * @brief Parse Intake Air Temperature (DID 0xF40F / OBD-II PID 0x0F)
 * Formula: A - 40 °C
 */
bool uds_parse_intake_temp(const uint8_t *data, uint16_t len, int16_t *out_temp_c);

/**
 * @brief Parse Fuel Tank Level (DID 0x229B / DID 0x028C)
 * Value: uint16 big-endian in 0.1 L units
 */
bool uds_parse_fuel_level(const uint8_t *data, uint16_t len, uint16_t *out_liters_01l);

/**
 * @brief Parse Negative Response frame (0x7F)
 */
bool uds_parse_negative_response(const uint8_t *payload, uint16_t len,
                                uint8_t *out_rejected_sid, uint8_t *out_nrc);

/**
 * @brief Update vehicle_telemetry_t structure from parsed DID data
 */
bool uds_telemetry_update_from_did(vehicle_telemetry_t *telemetry, uint16_t did,
                                   const uint8_t *data, uint16_t len, uint32_t timestamp_ms);

/**
 * @brief Clear telemetry structure to initial default invalid state
 */
void uds_telemetry_init(vehicle_telemetry_t *telemetry);

/* ========================================================================= */
/* 4. Client Lifecycle and FSM Operations                                    */
/* ========================================================================= */

/**
 * @brief Initialize UDS client instance with pre-allocated link and configuration
 */
uds_status_t uds_client_init(uds_client_t *client, const uds_client_config_t *cfg, isotp_link_t *link);

/**
 * @brief Reset client state machine back to IDLE
 */
void uds_client_reset(uds_client_t *client);

/**
 * @brief Initiate asynchronous Service 0x22 ReadDataByIdentifier request
 */
uds_status_t uds_client_request_did(uds_client_t *client, uint16_t did, uint64_t now_us);

/**
 * @brief Initiate asynchronous Service 0x19 ReadDTCInformation request
 */
uds_status_t uds_client_request_dtc(uds_client_t *client, uint8_t status_mask, uint64_t now_us);

/**
 * @brief Initiate asynchronous Service 0x14 ClearDiagnosticInformation request
 */
uds_status_t uds_client_request_clear_dtc(uds_client_t *client, uint32_t group_mask, uint64_t now_us);

/**
 * @brief Periodic poll routine for UDS client FSM (processes timeouts and responses)
 */
uds_status_t uds_client_poll(uds_client_t *client, uint64_t now_us);

/**
 * @brief Directly process an incoming diagnostic response payload buffer
 */
uds_status_t uds_client_process_response(uds_client_t *client, const uint8_t *payload,
                                         uint16_t len, uint64_t now_us);

/**
 * @brief Query current client state
 */
uds_client_state_t uds_client_get_state(const uds_client_t *client);

/**
 * @brief Query current execution status
 */
uds_status_t uds_client_get_status(const uds_client_t *client);

/**
 * @brief Get last received Negative Response Code (NRC)
 */
uint8_t uds_client_get_last_nrc(const uds_client_t *client);

/**
 * @brief Get last rejected Service ID
 */
uint8_t uds_client_get_last_rejected_sid(const uds_client_t *client);

/**
 * @brief Get pointer to current decoded vehicle telemetry structure
 */
const vehicle_telemetry_t *uds_client_get_telemetry(const uds_client_t *client);

#ifdef __cplusplus
}
#endif

#endif /* UDS_CLIENT_H */
