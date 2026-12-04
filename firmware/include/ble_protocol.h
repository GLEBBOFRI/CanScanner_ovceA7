/**
 * @file ble_protocol.h
 * @brief Authoritative BLE GATT Binary Wire Protocol & ABI Specification
 *        Škoda Octavia A7 1.6 MPI CWVA (EA211, MQB Architecture)
 *        ESP32-C3 SuperMini <-> Apple iOS (CoreBluetooth / SwiftUI)
 *
 * Standards: Bluetooth Core Spec 5.0, C17 Standard (-std=c17)
 * Endianness: Strictly Little-Endian across all multibyte wire fields
 * Wire layout of the legacy packets is verified with compile-time checks.
 * Live telemetry fits the standard 23-byte ATT MTU. A706 uses GATT reads for longer reports.
 */

#ifndef BLE_PROTOCOL_H
#define BLE_PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================= */
/* 1. GATT Service and Characteristic 128-bit Custom UUIDs                   */
/* ========================================================================= */

/**
 * @brief Primary Service Name Advertised in BLE Beacon
 */
#define BLE_GAP_DEVICE_NAME                "OCTAVIA-A7-HUD"

/**
 * @brief Primary GATT Service UUID (OCTAVIA-A7-HUD)
 * 128-bit: 0000A700-0000-1000-8000-00805F9B34FB (16-bit alias: 0xA700)
 */
#define BLE_UUID_OCTAVIA_SERVICE           "0000A700-0000-1000-8000-00805F9B34FB"
#define BLE_UUID16_OCTAVIA_SERVICE         0xA700U

/**
 * @brief Characteristic 1: Live Telemetry
 * Properties: Read, Notify (5..10 Hz periodic stream)
 * 128-bit: 0000A701-0000-1000-8000-00805F9B34FB (16-bit alias: 0xA701)
 */
#define BLE_UUID_CHAR_LIVE_TELEM           "0000A701-0000-1000-8000-00805F9B34FB"
#define BLE_UUID16_CHAR_LIVE_TELEM         0xA701U

/**
 * @brief Characteristic 2: Slot Configuration
 * Properties: Read, Write (Instant deflector OLED update)
 * 128-bit: 0000A702-0000-1000-8000-00805F9B34FB (16-bit alias: 0xA702)
 */
#define BLE_UUID_CHAR_SLOT_CONFIG          "0000A702-0000-1000-8000-00805F9B34FB"
#define BLE_UUID16_CHAR_SLOT_CONFIG        0xA702U

/**
 * @brief Characteristic 3: Service Commands
 * Properties: Write, Notify (Diagnostic commands like Clear DTC & response)
 * 128-bit: 0000A703-0000-1000-8000-00805F9B34FB (16-bit alias: 0xA703)
 */
#define BLE_UUID_CHAR_SVC_COMMAND          "0000A703-0000-1000-8000-00805F9B34FB"
#define BLE_UUID16_CHAR_SVC_COMMAND        0xA703U

/**
 * @brief Characteristic 4: Live Diagnostic Log Stream
 * Properties: Notify (Real-time text log stream for live terminal & underground parking testing)
 * 128-bit: 0000A704-0000-1000-8000-00805F9B34FB (16-bit alias: 0xA704)
 */
#define BLE_UUID_CHAR_LOG_STREAM           "0000A704-0000-1000-8000-00805F9B34FB"
#define BLE_UUID16_CHAR_LOG_STREAM         0xA704U
#define BLE_UUID16_CHAR_AUX_TELEMETRY      0xA705U
#define BLE_UUID16_CHAR_DTC                0xA706U

/* Alternative proprietary vendor 128-bit UUID family (if custom base required) */
#define BLE_UUID_OCTAVIA_SVC_VENDOR        "E8A70001-EA21-4B3B-8C7A-534B4F444137"
#define BLE_UUID_CHAR_TELEM_VENDOR         "E8A70002-EA21-4B3B-8C7A-534B4F444137"
#define BLE_UUID_CHAR_SLOT_VENDOR          "E8A70003-EA21-4B3B-8C7A-534B4F444137"
#define BLE_UUID_CHAR_CMD_VENDOR           "E8A70004-EA21-4B3B-8C7A-534B4F444137"

/* ========================================================================= */
/* 2. Live Telemetry Bitmasks and Enumerations                               */
/* ========================================================================= */

/**
 * @brief Validity flags bitmask (uint8_t)
 * Indicates whether decoded sensor data is fresh and valid from UDS/CAN bus.
 */
typedef enum {
    BLE_TELEM_VALID_OIL_TEMP       = (1U << 0), /* 0x01: Oil temperature valid */
    BLE_TELEM_VALID_COOLANT_TEMP   = (1U << 1), /* 0x02: Coolant temperature valid */
    BLE_TELEM_VALID_BATTERY_VOLT   = (1U << 2), /* 0x04: Battery voltage valid */
    BLE_TELEM_VALID_ENGINE_RPM     = (1U << 3), /* 0x08: Engine RPM valid */
    BLE_TELEM_VALID_VEHICLE_SPEED  = (1U << 4), /* 0x10: Vehicle speed valid */
    BLE_TELEM_VALID_FUEL_LEVEL     = (1U << 5), /* 0x20: Fuel level valid */
    BLE_TELEM_VALID_INTAKE_TEMP    = (1U << 6), /* 0x40: Intake manifold temp valid */
    BLE_TELEM_VALID_CAN_CONNECTED  = (1U << 7)  /* 0x80: CAN bus active & receiving */
} ble_telem_valid_flags_t;

/**
 * @brief Alert flags bitmask (uint8_t)
 * Active alarm indicators for HUD visual blinker and iOS cockpit styling.
 */
typedef enum {
    BLE_ALERT_FLAG_OIL_HIGH        = (1U << 0), /* 0x01: Oil temp > 108 °C */
    BLE_ALERT_FLAG_COOLANT_HIGH    = (1U << 1), /* 0x02: Coolant temp > 105 °C */
    BLE_ALERT_FLAG_BATT_LOW        = (1U << 2), /* 0x04: Battery voltage < 11.9 V */
    BLE_ALERT_FLAG_BATT_HIGH       = (1U << 3), /* 0x08: Battery voltage > 15.0 V */
    BLE_ALERT_FLAG_FUEL_LOW        = (1U << 4), /* 0x10: Fuel level < 7.0 L (reserve) */
    BLE_ALERT_FLAG_RPM_REDLINE     = (1U << 5), /* 0x20: Engine RPM > 5500 RPM */
    BLE_ALERT_FLAG_DTC_PRESENT     = (1U << 6), /* 0x40: DTC fault codes detected */
    BLE_ALERT_FLAG_COMM_TIMEOUT    = (1U << 7)  /* 0x80: Communication timeout with ECU */
} ble_alert_flags_t;

/* ========================================================================= */
/* 3. Live Telemetry Packet Wire ABI Structure                               */
/* ========================================================================= */


/**
 * @brief Strictly Packed Binary Wire Telemetry Packet (20 Bytes)
 *
 * Transmitted via Characteristic 1 notifications at 5..10 Hz.
 * Fits within the default ATT MTU of 23 bytes (20 payload bytes) without fragmentation.
 * All multibyte integers are Little-Endian.
 * All 16-bit fields are aligned on 2-byte boundaries (offsets 0, 2, 4, 6, 8, 10, 12, 14).
 */
typedef struct {
    uint16_t sequence_id;        /**< [Bytes 0..1] Monotonic packet counter (0..65535) */
    uint16_t timestamp_ms;       /**< [Bytes 2..3] Monotonic time in ms modulo 65536 */
    int16_t  oil_temp_c;         /**< [Bytes 4..5] Motor Oil Temp in °C (-40..+215) */
    int16_t  coolant_temp_c;     /**< [Bytes 6..7] Coolant Temp in °C (-40..+215) */
    uint16_t battery_mv;         /**< [Bytes 8..9] Battery Voltage in mV (e.g. 12400) */
    uint16_t engine_rpm;         /**< [Bytes 10..11] Engine RPM (0..7000) */
    uint16_t vehicle_speed_kmh;  /**< [Bytes 12..13] Vehicle Speed in km/h (0..300) */
    uint16_t fuel_level_01l;     /**< [Bytes 14..15] Fuel Level in 0.1 L (e.g. 450 = 45.0 L) */
    int8_t   intake_temp_c;      /**< [Byte 16] Intake Air Temp in °C (-40..+125) */
    uint8_t  valid_flags;        /**< [Byte 17] Bitmask of valid sensor channels */
    uint8_t  alert_flags;        /**< [Byte 18] Bitmask of active warning flags */
    uint8_t  reserved;           /**< [Byte 19] Oil source (0 unspecified, 1 estimate, 2 ECU, 3 limited, 4 starting) */
} ble_telemetry_packet_t;

#define BLE_TELEMETRY_PACKET_SIZE 20U

/* A705: flags, signed little-endian ATF in °C, unsigned battery SOC in %. */
typedef struct {
    uint8_t bytes[4];
} ble_aux_packet_t;

#define BLE_AUX_VALID_ATF 0x01U /* ATF value present, including last known value. */
#define BLE_AUX_VALID_SOC 0x02U
#define BLE_AUX_ATF_OUTDATED 0x04U

static inline ble_aux_packet_t ble_aux_encode(uint8_t flags, int16_t atf, uint8_t soc) {
    uint16_t temp = (uint16_t)atf;
    return (ble_aux_packet_t){{flags, (uint8_t)temp, (uint8_t)(temp >> 8), soc}};
}

/* ========================================================================= */
/* 4. Slot Configuration Wire ABI Structure                                  */
/* ========================================================================= */

/**
 * @brief Display slot sensor assignment enum
 */
typedef enum {
    BLE_SLOT_PARAM_OIL_TEMP       = 0x00U, /**< 0: Engine Oil Temperature */
    BLE_SLOT_PARAM_COOLANT_TEMP   = 0x01U, /**< 1: Engine Coolant Temperature */
    BLE_SLOT_PARAM_BATTERY_VOLT   = 0x02U, /**< 2: Battery Terminal Voltage */
    BLE_SLOT_PARAM_FUEL_LEVEL     = 0x03U, /**< 3: Fuel Level in Liters */
    BLE_SLOT_PARAM_INTAKE_TEMP    = 0x04U, /**< 4: Intake Manifold Air Temp */
    BLE_SLOT_PARAM_VEHICLE_SPEED  = 0x05U, /**< 5: Vehicle Speed in km/h */
    BLE_SLOT_PARAM_ENGINE_RPM_100 = 0x06U, /**< 6: Engine RPM / 100 (e.g. 85 = 850 RPM) */
    BLE_SLOT_PARAM_ATF_TEMP        = 0x07U,
    BLE_SLOT_PARAM_BATTERY_SOC     = 0x08U,
    BLE_SLOT_PARAM_DISABLED       = 0xFFU  /**< 0xFF: Display Slot Turned Off */
} ble_slot_param_t;

#define BLE_SLOT_COUNT 4U

/**
 * @brief 4-Slot Display Configuration Packet (4 Bytes)
 *
 * Transmitted via Characteristic 2 (Read / Write).
 * Controls which sensor parameter is rendered in each quadrant of the air vent OLED.
 */
typedef struct {
    uint8_t slots[BLE_SLOT_COUNT]; /**< [Bytes 0..3] Sensor assignment for slots 0..3 */
} ble_slot_config_packet_t;

#define BLE_SLOT_CONFIG_PACKET_SIZE 4U

/* ========================================================================= */
/* 5. Service Commands Wire ABI Structure                                    */
/* ========================================================================= */

/**
 * @brief Diagnostic & Service Command Identifiers
 */
typedef enum {
    BLE_CMD_ID_PING               = 0x00U, /**< 0x00: Health Ping / Echo */
    BLE_CMD_ID_CLEAR_DTC          = 0x01U, /**< 0x01: Clear ECU DTC Fault Codes (UDS 0x14 / OBD Mode 04) */
    BLE_CMD_ID_READ_DTC           = 0x02U, /**< 0x02: Read ECU DTC Fault Codes (UDS 0x19) */
    BLE_CMD_ID_SET_BRIGHTNESS     = 0x03U, /**< 0x03: Set Display Brightness (0..7) */
    BLE_CMD_ID_REBOOT_ESP32       = 0x04U, /**< 0x04: Soft Reboot ESP32 HUD Computer */
    BLE_CMD_ID_SET_DIAG_MODE      = 0x05U  /**< 0x05: Switch Diagnostic Mode (param_high = 0..3) */
} ble_command_id_t;

/**
 * @brief Diagnostic Engine Operational Modes (Škoda Octavia A7 MQB)
 */
typedef enum {
    BLE_DIAG_MODE_OBD2_STD        = 0x00U, /**< 0: Standard OBD-II 0x7DF broadcast */
    BLE_DIAG_MODE_UDS_EXTENDED    = 0x01U, /**< 1: VAG UDS Extended Session (0x10 0x03) 0x7E0 */
    BLE_DIAG_MODE_UDS_DEFAULT     = 0x02U, /**< 2: VAG UDS Default Session 0x7E0 */
    BLE_DIAG_MODE_PASSIVE_SNIFF   = 0x03U  /**< 3: Passive CAN Sniffer (Listen-only) */
} ble_diag_mode_t;

/**
 * @brief Diagnostic & Service Command Response Status
 */
typedef enum {
    BLE_CMD_STATUS_SUCCESS        = 0x00U, /**< 0x00: Operation Succeeded (UDS 0x54) */
    BLE_CMD_STATUS_BUSY           = 0x01U, /**< 0x01: Client Busy / Request in Progress */
    BLE_CMD_STATUS_FAILED_NRC     = 0x02U, /**< 0x02: ECU Returned Negative Response (NRC) */
    BLE_CMD_STATUS_TIMEOUT        = 0x03U, /**< 0x03: Diagnostic P2/P2* Response Timeout */
    BLE_CMD_STATUS_ERR_TRANSPORT  = 0x04U, /**< 0x04: ISO-TP or CAN Bus Transport Error */
    BLE_CMD_STATUS_INVALID_PARAM  = 0x05U, /**< 0x05: Malformed Command Parameters */
    BLE_CMD_STATUS_READ_ONLY      = 0x06U,
    BLE_CMD_STATUS_CONDITIONS     = 0x07U,
    BLE_CMD_STATUS_BAD_RESPONSE   = 0x08U
} ble_command_status_t;

/* A706 request: operation, VAG module address, transaction token, confirmation. */
typedef struct {
    uint8_t operation, module, token, confirmation;
} ble_dtc_request_t;

static inline bool ble_dtc_operation_allowed(uint8_t operation, bool encrypted) {
    return operation == BLE_CMD_ID_READ_DTC ||
           (operation == BLE_CMD_ID_CLEAR_DTC && encrypted);
}

#define BLE_DTC_CONFIRM_CLEAR 0xA5U
#define BLE_DTC_HEADER_SIZE 6U
#define BLE_DTC_MAX_RECORDS 32U

/* Result: token, module, operation, status, detail, record count. Each record
 * is three DTC bytes followed by its UDS status. Detail is NRC on failure,
 * or bit 0 (list truncated) on a successful read. */
typedef struct {
    uint16_t length;
    uint8_t bytes[BLE_DTC_HEADER_SIZE + 4U * BLE_DTC_MAX_RECORDS];
} ble_dtc_report_t;

static inline ble_dtc_report_t ble_dtc_result(ble_dtc_request_t req, uint8_t status, uint8_t detail) {
    return (ble_dtc_report_t){
        .length = BLE_DTC_HEADER_SIZE,
        .bytes = {req.token, req.module, req.operation, status, detail, 0},
    };
}

static inline bool ble_dtc_set_records(ble_dtc_report_t *report, const uint8_t *data, uint16_t length) {
    if (length < 3U || data[0] != 0x59U || data[1] != 0x02U || (length - 3U) % 4U != 0) return false;
    uint16_t count = (length - 3U) / 4U;
    if (count > BLE_DTC_MAX_RECORDS) {
        count = BLE_DTC_MAX_RECORDS;
        report->bytes[4] = 1U;
    }
    report->bytes[5] = (uint8_t)count;
    report->length = (uint16_t)(BLE_DTC_HEADER_SIZE + 4U * count);
    for (uint16_t i = 0; i < count * 4U; ++i) report->bytes[BLE_DTC_HEADER_SIZE + i] = data[3U + i];
    return true;
}

/**
 * @brief Command Request Structure (4 Bytes)
 * Written by iOS app to Characteristic 3.
 */
typedef struct {
    uint8_t command_id;          /**< [Byte 0] Command identifier (e.g. 0x01 for Clear DTC) */
    uint8_t param_high;          /**< [Byte 1] Parameter High Byte (Group mask or subfunction) */
    uint8_t param_mid;           /**< [Byte 2] Parameter Middle Byte */
    uint8_t param_low;           /**< [Byte 3] Parameter Low Byte */
} ble_command_request_t;

#define BLE_CMD_REQUEST_SIZE 4U

/**
 * @brief Command Response Notification Structure (4 Bytes)
 * Notified by ESP32 to iOS app via Characteristic 3 upon execution completion.
 */
typedef struct {
    uint8_t command_id;          /**< [Byte 0] Mirrored command ID (e.g. 0x01) */
    uint8_t status;              /**< [Byte 1] Execution status (ble_command_status_t) */
    uint8_t error_code;          /**< [Byte 2] UDS NRC code (if status == 0x02) or 0 */
    uint8_t reserved;            /**< [Byte 3] Reserved / Echo */
} ble_command_response_t;

#define BLE_CMD_RESPONSE_SIZE 4U

#ifndef __cplusplus
_Static_assert(sizeof(ble_telemetry_packet_t) == BLE_TELEMETRY_PACKET_SIZE, "A701 size");
_Static_assert(offsetof(ble_telemetry_packet_t, timestamp_ms) == 2 &&
               offsetof(ble_telemetry_packet_t, oil_temp_c) == 4 &&
               offsetof(ble_telemetry_packet_t, coolant_temp_c) == 6 &&
               offsetof(ble_telemetry_packet_t, battery_mv) == 8 &&
               offsetof(ble_telemetry_packet_t, engine_rpm) == 10 &&
               offsetof(ble_telemetry_packet_t, vehicle_speed_kmh) == 12 &&
               offsetof(ble_telemetry_packet_t, fuel_level_01l) == 14 &&
               offsetof(ble_telemetry_packet_t, intake_temp_c) == 16 &&
               offsetof(ble_telemetry_packet_t, valid_flags) == 17 &&
               offsetof(ble_telemetry_packet_t, alert_flags) == 18 &&
               offsetof(ble_telemetry_packet_t, reserved) == 19, "A701 offsets");
_Static_assert(sizeof(ble_slot_config_packet_t) == BLE_SLOT_CONFIG_PACKET_SIZE, "A702 size");
_Static_assert(sizeof(ble_command_request_t) == BLE_CMD_REQUEST_SIZE &&
               sizeof(ble_command_response_t) == BLE_CMD_RESPONSE_SIZE, "A703 sizes");
_Static_assert(sizeof(ble_aux_packet_t) == 4, "A705 size");
#endif

/* ========================================================================= */
/* 6. Pure C17 Helper / Conversion Functions                                 */
/* ========================================================================= */

/**
 * @brief Calculate simple 8-bit CRC / Checksum over buffer (Dallas/Maxim 1-Wire polynomial 0x31)
 */
static inline uint8_t ble_crc8(const uint8_t *data, size_t len) {
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; ++j) {
            if (crc & 0x80U) {
                crc = (uint8_t)((crc << 1) ^ 0x31U);
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

#ifdef __cplusplus
}
#endif

#endif /* BLE_PROTOCOL_H */
