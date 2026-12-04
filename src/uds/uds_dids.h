/**
 * @file uds_dids.h
 * @brief Authoritative UDS Data Identifiers (DIDs), PIDs, and Service Definitions
 *        Target: Škoda Octavia A7 1.6 MPI CWVA (EA211, MQB Architecture)
 *        Standards: ISO 14229-1 (UDS), SAE J1979 (OBD-II), ISO 15031-6
 */

#ifndef UDS_DIDS_H
#define UDS_DIDS_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================= */
/* 1. Standard Diagnostic CAN Identifiers (11-bit VAG MQB Powertrain)        */
/* ========================================================================= */

#define UDS_CAN_ID_TESTER_REQ          0x7E0U  /* Physical Request to Engine ECU (ME17.5.26) */
#define UDS_CAN_ID_ECU_RESP            0x7E8U  /* Physical Response from Engine ECU */
#define UDS_CAN_ID_FUNCTIONAL_REQ      0x7DFU  /* Functional Broadcast Request (All ECUs) */
#define UDS_CAN_ID_CLUSTER_REQ         0x714U  /* Instrument Cluster J285 Request */
#define UDS_CAN_ID_CLUSTER_RESP        0x77EU  /* Instrument Cluster J285 Response */

/* Compatibility aliases */
#ifndef CAN_ID_TESTER_REQ
#define CAN_ID_TESTER_REQ              UDS_CAN_ID_TESTER_REQ
#endif
#ifndef CAN_ID_ECU_RESP
#define CAN_ID_ECU_RESP                UDS_CAN_ID_ECU_RESP
#endif
#ifndef CAN_ID_FUNCTIONAL_REQ
#define CAN_ID_FUNCTIONAL_REQ          UDS_CAN_ID_FUNCTIONAL_REQ
#endif
#ifndef CAN_ID_CLUSTER_REQ
#define CAN_ID_CLUSTER_REQ             UDS_CAN_ID_CLUSTER_REQ
#endif
#ifndef CAN_ID_CLUSTER_RESP
#define CAN_ID_CLUSTER_RESP            UDS_CAN_ID_CLUSTER_RESP
#endif

/* ========================================================================= */
/* 2. UDS & OBD-II Service Identifiers (SIDs)                                */
/* ========================================================================= */

#define UDS_SID_DIAGNOSTIC_SESSION_CONTROL 0x10U
#define UDS_SID_ECU_RESET                  0x11U
#define UDS_SID_CLEAR_DIAG_INFO            0x14U
#define UDS_SID_CLEAR_DIAGNOSTIC_INFO      0x14U
#define UDS_SID_READ_DTC_INFO              0x19U
#define UDS_SID_READ_DTC_INFORMATION       0x19U
#define UDS_SID_READ_DATA_BY_ID            0x22U
#define UDS_SID_READ_DATA_BY_IDENTIFIER    0x22U
#define UDS_SID_SECURITY_ACCESS            0x27U
#define UDS_SID_WRITE_DATA_BY_IDENTIFIER   0x2EU
#define UDS_SID_TESTER_PRESENT             0x3EU
#define UDS_SID_NEGATIVE_RESPONSE          0x7FU

/* Positive response SID offset (+0x40) */
#define UDS_RESP_OFFSET                    0x40U
#define UDS_SID_CLEAR_DIAG_RESP            0x54U  /* 0x14 + 0x40 */
#define UDS_SID_READ_DTC_RESP              0x59U  /* 0x19 + 0x40 */
#define UDS_SID_READ_DID_RESP              0x62U  /* 0x22 + 0x40 */

/* SAE J1979 OBD-II Modes */
#define OBD_SID_CURRENT_DATA               0x01U
#define OBD_SID_CURRENT_DATA_RESP          0x41U
#define OBD_SID_FREEZE_FRAME               0x02U
#define OBD_SID_READ_DTC                   0x03U
#define OBD_SID_CLEAR_DTC                  0x04U
#define OBD_SID_VEHICLE_INFO               0x09U
#define OBD_SID_VEHICLE_INFO_RESP          0x49U

/* ========================================================================= */
/* 3. Sample Data Identifiers (DIDs) for Škoda Octavia A7 1.6 MPI CWVA     */
/* ========================================================================= */

/**
 * @brief Oil temperature identifier in the legacy host fixtures
 * Format: 2 bytes uint16 big-endian (or 1 byte in some firmware), formula: raw - 40 °C.
 * Log trace verification (line 18): 0x62 0x20 0x2F 0x00 0x73 -> 0x0073 (115) - 40 = 75 °C.
 * Range: -40 °C .. +215 °C. Alert threshold on EA211: > 108 °C.
 */
#define UDS_DID_OIL_TEMP                   0x202FU

/**
 * @brief Coolant Temperature DID 0xF405 / OBD-II PID 0x05
 * Format: 1 byte uint8 A, formula: A - 40 °C.
 * Direct unbuffered reading from sensor G62.
 * Range: -40 °C .. +215 °C. Warning threshold: > 105 °C.
 */
#define UDS_DID_COOLANT_TEMP               0xF405U
#define OBD_PID_COOLANT_TEMP               0x05U

/**
 * @brief Battery Terminal 30 Voltage & Net Current DID 0x2012
 * Format: 4-byte payload:
 *   Bytes 0..1: uint16 big-endian, Terminal 30 Voltage in mV (0.001 V resolution)
 *   Bytes 2..3: int16 big-endian two's complement, Net Current in 0.1 A (+ charging, - drain)
 * Note: If current sensor J367 is absent, current field is 0x7FFF.
 * Warning thresholds: Voltage < 11.9 V (drain alert) or > 15.0 V (surge alert).
 */
#define UDS_DID_BATTERY_STATUS             0x2012U
#define UDS_DID_BATTERY_VI                 0x2012U
#define UDS_BATTERY_CURRENT_NA             ((int16_t)0x7FFF)

/**
 * @brief Intake Air Temperature DID 0xF40F / OBD-II PID 0x0F
 * Format: 1 byte uint8 A, formula: A - 40 °C.
 * Reading from combined G42/G71 MAP sensor on EA211 intake plenum.
 * Range: -40 °C .. +215 °C.
 */
#define UDS_DID_INTAKE_TEMP                0xF40FU
#define UDS_DID_INTAKE_AIR_TEMP            0xF40FU
#define OBD_PID_INTAKE_TEMP                0x0FU
#define OBD_PID_INTAKE_AIR_TEMP            0x0FU

/**
 * @brief Accurate Fuel Tank Level in Liters
 * DID 0x229B: Filtered fuel level in 0.1 L (uint16 big-endian).
 * DID 0x028C: Raw float resistance / unfiltered fuel sensor reading.
 * Nominal capacity for Octavia A7 1.6 MPI: 50.0 L (500 in 0.1 L units).
 */
#define UDS_DID_FUEL_LEVEL_PRI             0x229BU
#define UDS_DID_FUEL_LEVEL_LITERS          0x229BU
#define UDS_DID_FUEL_LEVEL_SEC             0x028CU
#define UDS_DID_FUEL_FLOAT_RAW             0x028CU

/**
 * @brief MAP identifier in the legacy host fixtures
 * The fixtures use a synthetic payload. In WWH-OBD F40C is engine speed.
 * Format: 2 bytes uint16 big-endian, absolute pressure in mbar.
 */
#define UDS_DID_BOOST_PRESSURE             0xF40CU

/* Standard OBD-II Mode 01 PIDs */
#define OBD_PID_ENGINE_RPM                 0x0CU
#define OBD_PID_VEHICLE_SPEED              0x0DU
#define OBD_PID_VIN                        0x02U

/* ========================================================================= */
/* 4. Service 0x19 ReadDTCInformation Subfunctions & Status Masks             */
/* ========================================================================= */

#define UDS_DTC_SUBFUNC_REPORT_BY_STATUS_MASK 0x02U

#define UDS_DTC_MASK_TEST_FAILED                        0x01U
#define UDS_DTC_MASK_TEST_FAILED_THIS_OP_CYCLE          0x02U
#define UDS_DTC_MASK_PENDING_DTC                        0x04U
#define UDS_DTC_MASK_CONFIRMED_DTC                      0x08U
#define UDS_DTC_MASK_TEST_NOT_COMPLETED_SINCE_LAST_CLR  0x10U
#define UDS_DTC_MASK_TEST_FAILED_SINCE_LAST_CLR         0x20U
#define UDS_DTC_MASK_TEST_NOT_COMPLETED_THIS_OP_CYCLE   0x40U
#define UDS_DTC_MASK_WARNING_INDICATOR_REQUESTED        0x80U
#define UDS_DTC_MASK_ALL                                0xFFU

/* Standard VAG Status Masks */
#define UDS_DTC_STATUS_MASK_CONFIRMED                   0x08U
#define UDS_DTC_STATUS_MASK_ACTIVE_OR_PENDING           0x0CU
#define UDS_DTC_STATUS_MASK_ALL_FAULTS                  0xFFU

/* ========================================================================= */
/* 5. Service 0x14 ClearDiagnosticInformation Groups                         */
/* ========================================================================= */

#define UDS_CLEAR_DTC_ALL_GROUPS                        0xFFFFFFU
#define UDS_CLEAR_DTC_POWERTRAIN                        0xFFFF33U

/* Telemetry index channels matching vehicle_telemetry_t */
typedef enum {
    UDS_TELEM_IDX_OIL_TEMP     = 0,
    UDS_TELEM_IDX_COOLANT_TEMP = 1,
    UDS_TELEM_IDX_BATTERY_VOLT = 2,
    UDS_TELEM_IDX_BATTERY_CURR = 3,
    UDS_TELEM_IDX_INTAKE_TEMP  = 4,
    UDS_TELEM_IDX_FUEL_LEVEL   = 5,
    UDS_TELEM_NUM_CHANNELS     = 6
} uds_telemetry_channel_idx_t;

#ifdef __cplusplus
}
#endif

#endif /* UDS_DIDS_H */
