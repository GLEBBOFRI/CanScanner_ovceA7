/**
 * @file ble_server.h
 * @brief Native BLE GATT Server implementation for ESP32-C3
 *        Škoda Octavia A7 1.6 MPI CWVA Telemetry Complex
 */

#ifndef BLE_SERVER_H
#define BLE_SERVER_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "ble_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize BLE GATT server, characteristics, callbacks, and start advertising.
 * @return true on success, false on failure.
 */
bool ble_server_init(void);

/**
 * @brief Check if a central BLE client is currently connected.
 */
bool ble_server_is_connected(void);

/**
 * @brief Notify live telemetry packet (Characteristic 0xA701) to connected client.
 * @param packet Pointer to 20-byte packed telemetry packet.
 * @return true if notified, false otherwise.
 */
bool ble_server_notify_telemetry(const ble_telemetry_packet_t *packet);
void ble_server_notify_auxiliary(const ble_aux_packet_t *packet);

/**
 * @brief Check if new slot configuration has arrived from Characteristic 0xA702.
 * If new configuration is present, copies it into out_config and clears update flag.
 * @param out_config Destination buffer (4 bytes).
 * @return true if updated, false if no new configuration.
 */
bool ble_server_pop_slot_config(ble_slot_config_packet_t *out_config);

/**
 * @brief Read current slot configuration (Characteristic 0xA702).
 * @param out_config Destination buffer (4 bytes).
 */
void ble_server_get_slot_config(ble_slot_config_packet_t *out_config);

/**
 * @brief Set current slot configuration (Characteristic 0xA702) programmatically.
 * @param config Pointer to 4-byte slot config.
 */
void ble_server_set_slot_config(const ble_slot_config_packet_t *config);

/**
 * @brief Dequeue next service command received from Characteristic 0xA703.
 * Non-blocking, thread-safe.
 * @param out_req Destination buffer for command request (4 bytes).
 * @return true if command retrieved, false if queue is empty.
 */
bool ble_server_dequeue_command(ble_command_request_t *out_req);

bool ble_server_notify_command_response(const ble_command_response_t *response);
bool ble_server_pop_dtc_request(ble_dtc_request_t *request, uint32_t *connection);
bool ble_server_can_clear_dtc(uint8_t module);
bool ble_server_dtc_connection_matches(uint32_t connection);
void ble_server_set_dtc_report(const ble_dtc_report_t *report, uint32_t connection);

/**
 * @brief Notify raw diagnostic log string (Characteristic 0xA704) to connected central.
 * @param log_line Null-terminated UTF-8 string.
 * @return true if notified, false otherwise.
 */
bool ble_server_notify_log(const char *log_line);

#ifdef __cplusplus
}
#endif

#endif /* BLE_SERVER_H */
