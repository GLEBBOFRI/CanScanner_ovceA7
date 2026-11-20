/**
 * @file uds_client.c
 * @brief Implementation of Pure C17 UDS & OBD-II Diagnostic Client
 *        Škoda Octavia A7 1.6 MPI CWVA (EA211, MQB Platform)
 *        Zero Runtime Malloc | Full Negative Response & Timer Extension
 */

#include "uds_client.h"
#include <string.h>

/* ========================================================================= */
/* 1. Pure Helper Functions (Stateless Encoding / Decoding)                  */
/* ========================================================================= */

uint16_t uds_build_read_did_request(uint16_t did, uint8_t *out_buf, uint16_t max_len) {
    if (!out_buf || max_len < 3) {
        return 0;
    }
    out_buf[0] = UDS_SID_READ_DATA_BY_ID;
    out_buf[1] = (uint8_t)((did >> 8) & 0xFF);
    out_buf[2] = (uint8_t)(did & 0xFF);
    return 3;
}

bool uds_parse_read_did_response(const uint8_t *payload, uint16_t len,
                                uint16_t *out_did, const uint8_t **out_data, uint16_t *out_data_len) {
    if (!payload || len < 3) {
        return false;
    }
    if (payload[0] != (UDS_SID_READ_DATA_BY_ID + UDS_RESP_OFFSET)) {
        return false;
    }
    if (out_did) {
        *out_did = ((uint16_t)payload[1] << 8) | (uint16_t)payload[2];
    }
    if (out_data) {
        *out_data = &payload[3];
    }
    if (out_data_len) {
        *out_data_len = len - 3U;
    }
    return true;
}

bool uds_parse_oil_temp(const uint8_t *data, uint16_t len, int16_t *out_temp_c) {
    if (!data || len < 1 || !out_temp_c) {
        return false;
    }
    if (len >= 2) {
        /* Big-Endian 16-bit raw value */
        uint16_t raw = ((uint16_t)data[0] << 8) | (uint16_t)data[1];
        *out_temp_c = (int16_t)raw - 40;
    } else {
        /* Single-byte fallback */
        *out_temp_c = (int16_t)data[0] - 40;
    }
    return true;
}

bool uds_parse_coolant_temp(const uint8_t *data, uint16_t len, int16_t *out_temp_c) {
    if (!data || len < 1 || !out_temp_c) {
        return false;
    }
    *out_temp_c = (int16_t)data[0] - 40;
    return true;
}

bool uds_parse_battery_vi(const uint8_t *data, uint16_t len, uint16_t *out_mv, int16_t *out_current_01a) {
    if (!data || len < 4 || !out_mv || !out_current_01a) {
        return false;
    }
    *out_mv = ((uint16_t)data[0] << 8) | (uint16_t)data[1];
    *out_current_01a = (int16_t)(((uint16_t)data[2] << 8) | (uint16_t)data[3]);
    return true;
}

bool uds_parse_intake_temp(const uint8_t *data, uint16_t len, int16_t *out_temp_c) {
    if (!data || len < 1 || !out_temp_c) {
        return false;
    }
    *out_temp_c = (int16_t)data[0] - 40;
    return true;
}

bool uds_parse_fuel_level(const uint8_t *data, uint16_t len, uint16_t *out_liters_01l) {
    if (!data || len < 2 || !out_liters_01l) {
        return false;
    }
    *out_liters_01l = ((uint16_t)data[0] << 8) | (uint16_t)data[1];
    return true;
}

bool uds_parse_negative_response(const uint8_t *payload, uint16_t len,
                                uint8_t *out_rejected_sid, uint8_t *out_nrc) {
    if (!payload || len < 3) {
        return false;
    }
    if (payload[0] != UDS_SID_NEGATIVE_RESPONSE) {
        return false;
    }
    if (out_rejected_sid) {
        *out_rejected_sid = payload[1];
    }
    if (out_nrc) {
        *out_nrc = payload[2];
    }
    return true;
}

void uds_telemetry_init(vehicle_telemetry_t *telemetry) {
    if (!telemetry) return;
    memset(telemetry, 0, sizeof(*telemetry));
}

bool uds_telemetry_update_from_did(vehicle_telemetry_t *telemetry, uint16_t did,
                                   const uint8_t *data, uint16_t len, uint32_t timestamp_ms) {
    if (!telemetry || !data || len == 0) {
        return false;
    }

    switch (did) {
        case UDS_DID_OIL_TEMP: {
            int16_t temp = 0;
            if (uds_parse_oil_temp(data, len, &temp)) {
                telemetry->oil_temp_c = temp;
                telemetry->valid_flags[UDS_TELEM_IDX_OIL_TEMP] = true;
                telemetry->last_update_ms[UDS_TELEM_IDX_OIL_TEMP] = timestamp_ms;
                return true;
            }
            break;
        }

        case UDS_DID_COOLANT_TEMP: {
            int16_t temp = 0;
            if (uds_parse_coolant_temp(data, len, &temp)) {
                telemetry->coolant_temp_c = temp;
                telemetry->valid_flags[UDS_TELEM_IDX_COOLANT_TEMP] = true;
                telemetry->last_update_ms[UDS_TELEM_IDX_COOLANT_TEMP] = timestamp_ms;
                return true;
            }
            break;
        }

        case UDS_DID_BATTERY_VI: {
            uint16_t mv = 0;
            int16_t curr = 0;
            if (uds_parse_battery_vi(data, len, &mv, &curr)) {
                telemetry->battery_mv = mv;
                telemetry->battery_current_01a = curr;
                telemetry->valid_flags[UDS_TELEM_IDX_BATTERY_VOLT] = true;
                telemetry->last_update_ms[UDS_TELEM_IDX_BATTERY_VOLT] = timestamp_ms;
                telemetry->valid_flags[UDS_TELEM_IDX_BATTERY_CURR] = true;
                telemetry->last_update_ms[UDS_TELEM_IDX_BATTERY_CURR] = timestamp_ms;
                return true;
            }
            break;
        }

        case UDS_DID_INTAKE_AIR_TEMP: {
            int16_t temp = 0;
            if (uds_parse_intake_temp(data, len, &temp)) {
                telemetry->intake_temp_c = temp;
                telemetry->valid_flags[UDS_TELEM_IDX_INTAKE_TEMP] = true;
                telemetry->last_update_ms[UDS_TELEM_IDX_INTAKE_TEMP] = timestamp_ms;
                return true;
            }
            break;
        }

        case UDS_DID_FUEL_LEVEL_PRI:
        case UDS_DID_FUEL_LEVEL_SEC: {
            uint16_t liters_01l = 0;
            if (uds_parse_fuel_level(data, len, &liters_01l)) {
                telemetry->fuel_liters_01l = liters_01l;
                telemetry->valid_flags[UDS_TELEM_IDX_FUEL_LEVEL] = true;
                telemetry->last_update_ms[UDS_TELEM_IDX_FUEL_LEVEL] = timestamp_ms;
                return true;
            }
            break;
        }

        default:
            break;
    }

    return false;
}

/* ========================================================================= */
/* 2. Client Lifecycle and FSM Operations                                    */
/* ========================================================================= */

uds_status_t uds_client_init(uds_client_t *client, const uds_client_config_t *cfg, isotp_link_t *link) {
    if (!client) {
        return UDS_STATUS_ERR_PARAM;
    }

    memset(client, 0, sizeof(*client));

    if (cfg) {
        client->config = *cfg;
    } else {
        client->config.request_can_id     = UDS_CAN_ID_TESTER_REQ;
        client->config.response_can_id    = UDS_CAN_ID_ECU_RESP;
        client->config.p2_timeout_us      = UDS_DEFAULT_P2_TIMEOUT_US;
        client->config.p2_star_timeout_us = UDS_DEFAULT_P2_STAR_TIMEOUT_US;
    }

    /* Fallback protection for 0 timeouts */
    if (client->config.p2_timeout_us == 0) {
        client->config.p2_timeout_us = UDS_DEFAULT_P2_TIMEOUT_US;
    }
    if (client->config.p2_star_timeout_us == 0) {
        client->config.p2_star_timeout_us = UDS_DEFAULT_P2_STAR_TIMEOUT_US;
    }

    client->link = link;
    client->state = UDS_CLIENT_STATE_IDLE;
    client->status = UDS_STATUS_OK;

    return UDS_STATUS_OK;
}

void uds_client_reset(uds_client_t *client) {
    if (!client) return;

    client->state              = UDS_CLIENT_STATE_IDLE;
    client->status             = UDS_STATUS_OK;
    client->timer_start_us     = 0;
    client->current_timeout_us = 0;
    client->active_sid         = 0;
    client->active_did         = 0;
    client->last_rejected_sid  = 0;
    client->last_nrc           = 0;
    client->p2_star_count      = 0;
    client->rx_len             = 0;
}

uds_status_t uds_client_request_did(uds_client_t *client, uint16_t did, uint64_t now_us) {
    if (!client) {
        return UDS_STATUS_ERR_PARAM;
    }

    if (client->state == UDS_CLIENT_STATE_SENDING_REQ ||
        client->state == UDS_CLIENT_STATE_AWAITING_RESP ||
        client->state == UDS_CLIENT_STATE_RESP_PENDING) {
        return UDS_STATUS_BUSY;
    }

    uint8_t req[3];
    uint16_t req_len = uds_build_read_did_request(did, req, sizeof(req));
    if (req_len != 3) {
        client->state = UDS_CLIENT_STATE_ERROR;
        client->status = UDS_STATUS_ERR_PARAM;
        return client->status;
    }

    if (client->link) {
        isotp_status_t ist = isotp_send(client->link, req, req_len);
        if (ist != ISOTP_OK) {
            client->state = UDS_CLIENT_STATE_ERROR;
            client->status = UDS_STATUS_ERR_TRANSPORT;
            return client->status;
        }
    }

    client->active_sid         = UDS_SID_READ_DATA_BY_ID;
    client->active_did         = did;
    client->state              = UDS_CLIENT_STATE_AWAITING_RESP;
    client->status             = UDS_STATUS_BUSY;
    client->timer_start_us     = now_us;
    client->current_timeout_us = client->config.p2_timeout_us;
    client->p2_star_count      = 0;
    client->last_nrc           = 0;
    client->last_rejected_sid  = 0;
    client->rx_len             = 0;

    return UDS_STATUS_OK;
}

uds_status_t uds_client_request_dtc(uds_client_t *client, uint8_t status_mask, uint64_t now_us) {
    if (!client) {
        return UDS_STATUS_ERR_PARAM;
    }

    if (client->state == UDS_CLIENT_STATE_SENDING_REQ ||
        client->state == UDS_CLIENT_STATE_AWAITING_RESP ||
        client->state == UDS_CLIENT_STATE_RESP_PENDING) {
        return UDS_STATUS_BUSY;
    }

    uint8_t req[3];
    uint16_t req_len = uds_build_read_dtc_request(status_mask, req, sizeof(req));
    if (req_len != 3) {
        client->state = UDS_CLIENT_STATE_ERROR;
        client->status = UDS_STATUS_ERR_PARAM;
        return client->status;
    }

    if (client->link) {
        isotp_status_t ist = isotp_send(client->link, req, req_len);
        if (ist != ISOTP_OK) {
            client->state = UDS_CLIENT_STATE_ERROR;
            client->status = UDS_STATUS_ERR_TRANSPORT;
            return client->status;
        }
    }

    client->active_sid         = UDS_SID_READ_DTC_INFO;
    client->active_did         = 0;
    client->state              = UDS_CLIENT_STATE_AWAITING_RESP;
    client->status             = UDS_STATUS_BUSY;
    client->timer_start_us     = now_us;
    client->current_timeout_us = client->config.p2_timeout_us;
    client->p2_star_count      = 0;
    client->last_nrc           = 0;
    client->last_rejected_sid  = 0;
    client->rx_len             = 0;

    return UDS_STATUS_OK;
}

uds_status_t uds_client_request_clear_dtc(uds_client_t *client, uint32_t group_mask, uint64_t now_us) {
    if (!client) {
        return UDS_STATUS_ERR_PARAM;
    }

    if (client->state == UDS_CLIENT_STATE_SENDING_REQ ||
        client->state == UDS_CLIENT_STATE_AWAITING_RESP ||
        client->state == UDS_CLIENT_STATE_RESP_PENDING) {
        return UDS_STATUS_BUSY;
    }

    uint8_t req[4];
    uint16_t req_len = uds_build_clear_dtc_request(group_mask, req, sizeof(req));
    if (req_len != 4) {
        client->state = UDS_CLIENT_STATE_ERROR;
        client->status = UDS_STATUS_ERR_PARAM;
        return client->status;
    }

    if (client->link) {
        isotp_status_t ist = isotp_send(client->link, req, req_len);
        if (ist != ISOTP_OK) {
            client->state = UDS_CLIENT_STATE_ERROR;
            client->status = UDS_STATUS_ERR_TRANSPORT;
            return client->status;
        }
    }

    client->active_sid         = UDS_SID_CLEAR_DIAG_INFO;
    client->active_did         = 0;
    client->state              = UDS_CLIENT_STATE_AWAITING_RESP;
    client->status             = UDS_STATUS_BUSY;
    client->timer_start_us     = now_us;
    client->current_timeout_us = client->config.p2_timeout_us;
    client->p2_star_count      = 0;
    client->last_nrc           = 0;
    client->last_rejected_sid  = 0;
    client->rx_len             = 0;

    return UDS_STATUS_OK;
}

uds_status_t uds_client_process_response(uds_client_t *client, const uint8_t *payload,
                                         uint16_t len, uint64_t now_us) {
    if (!client || !payload || len == 0) {
        if (client) {
            client->state = UDS_CLIENT_STATE_ERROR;
            client->status = UDS_STATUS_ERR_PARAM;
        }
        return UDS_STATUS_ERR_PARAM;
    }

    /* 1. Negative Response Handling (0x7F) */
    if (payload[0] == UDS_SID_NEGATIVE_RESPONSE) {
        if (len < 3) {
            client->state = UDS_CLIENT_STATE_ERROR;
            client->status = UDS_STATUS_ERR_FORMAT;
            return client->status;
        }

        uint8_t rej_sid = payload[1];
        uint8_t nrc = payload[2];
        client->last_rejected_sid = rej_sid;
        client->last_nrc = nrc;

        /* CRITICAL: NRC 0x78 (ResponsePending) timeout extension */
        if (nrc == UDS_NRC_RESPONSE_PENDING) {
            client->state = UDS_CLIENT_STATE_RESP_PENDING;
            client->status = UDS_STATUS_BUSY;
            client->timer_start_us = now_us;
            client->current_timeout_us = client->config.p2_star_timeout_us;
            client->p2_star_count++;
            return UDS_STATUS_BUSY;
        }

        /* Non-0x78 NRC terminates request with error */
        client->state = UDS_CLIENT_STATE_ERROR;
        if (nrc == UDS_NRC_CONDITIONS_NOT_CORRECT) {
            client->status = UDS_STATUS_ERR_CONDITIONS;
        } else {
            client->status = UDS_STATUS_ERR_NRC;
        }
        return client->status;
    }

    /* 2. UDS Positive Response (0x40 + active_sid) */
    if (client->active_sid != 0 && payload[0] == (client->active_sid + UDS_RESP_OFFSET)) {
        client->state = UDS_CLIENT_STATE_RESP_RECEIVED;
        client->status = UDS_STATUS_OK;

        /* If response to ReadDataByIdentifier (0x22 -> 0x62) */
        if (client->active_sid == UDS_SID_READ_DATA_BY_ID) {
            uint16_t resp_did = 0;
            const uint8_t *did_data = NULL;
            uint16_t did_data_len = 0;
            if (uds_parse_read_did_response(payload, len, &resp_did, &did_data, &did_data_len)) {
                uint32_t ts_ms = (uint32_t)(now_us / 1000ULL);
                (void)uds_telemetry_update_from_did(&client->telemetry, resp_did, did_data, did_data_len, ts_ms);
            }
        }
        return UDS_STATUS_OK;
    }

    /* 3. OBD-II Positive Response (Mode 01 -> 0x41) */
    if (client->active_sid == OBD_SID_CURRENT_DATA && payload[0] == OBD_SID_CURRENT_DATA_RESP) {
        client->state = UDS_CLIENT_STATE_RESP_RECEIVED;
        client->status = UDS_STATUS_OK;
        if (len >= 3 && payload[1] == OBD_PID_COOLANT_TEMP) {
            int16_t t = 0;
            if (uds_parse_coolant_temp(&payload[2], len - 2, &t)) {
                uint32_t ts_ms = (uint32_t)(now_us / 1000ULL);
                client->telemetry.coolant_temp_c = t;
                client->telemetry.valid_flags[UDS_TELEM_IDX_COOLANT_TEMP] = true;
                client->telemetry.last_update_ms[UDS_TELEM_IDX_COOLANT_TEMP] = ts_ms;
            }
        }
        return UDS_STATUS_OK;
    }

    /* 4. Service 0x14 Positive Response (0x54) unsolicited or directly fed */
    if (payload[0] == UDS_SID_CLEAR_DIAG_RESP) {
        client->state = UDS_CLIENT_STATE_RESP_RECEIVED;
        client->status = UDS_STATUS_OK;
        return UDS_STATUS_OK;
    }

    /* 5. Service 0x19 Positive Response (0x59) directly fed */
    if (payload[0] == UDS_SID_READ_DTC_RESP) {
        client->state = UDS_CLIENT_STATE_RESP_RECEIVED;
        client->status = UDS_STATUS_OK;
        return UDS_STATUS_OK;
    }

    /* 6. Service 0x22 Positive Response (0x62) directly fed without prior active_sid */
    if (payload[0] == UDS_SID_READ_DID_RESP) {
        uint16_t resp_did = 0;
        const uint8_t *did_data = NULL;
        uint16_t did_data_len = 0;
        if (uds_parse_read_did_response(payload, len, &resp_did, &did_data, &did_data_len)) {
            uint32_t ts_ms = (uint32_t)(now_us / 1000ULL);
            (void)uds_telemetry_update_from_did(&client->telemetry, resp_did, did_data, did_data_len, ts_ms);
            client->state = UDS_CLIENT_STATE_RESP_RECEIVED;
            client->status = UDS_STATUS_OK;
            return UDS_STATUS_OK;
        }
    }

    /* Format or SID mismatch */
    client->state = UDS_CLIENT_STATE_ERROR;
    client->status = UDS_STATUS_ERR_FORMAT;
    return client->status;
}

uds_status_t uds_client_poll(uds_client_t *client, uint64_t now_us) {
    if (!client) {
        return UDS_STATUS_ERR_PARAM;
    }

    if (client->state == UDS_CLIENT_STATE_AWAITING_RESP ||
        client->state == UDS_CLIENT_STATE_RESP_PENDING) {

        /* 1. Protocol Timeout Evaluation (P2 or P2*) */
        if (now_us >= client->timer_start_us &&
            (now_us - client->timer_start_us) >= client->current_timeout_us) {
            client->state = UDS_CLIENT_STATE_ERROR;
            client->status = UDS_STATUS_TIMEOUT;
            return client->status;
        }

        /* 2. Check for incoming ISO-TP diagnostic payload */
        if (client->link && isotp_has_rx_data(client->link)) {
            client->rx_len = isotp_receive(client->link, client->rx_buf, sizeof(client->rx_buf));
            if (client->rx_len > 0) {
                return uds_client_process_response(client, client->rx_buf, client->rx_len, now_us);
            }
        }
    }

    return client->status;
}

uds_client_state_t uds_client_get_state(const uds_client_t *client) {
    return client ? client->state : UDS_CLIENT_STATE_ERROR;
}

uds_status_t uds_client_get_status(const uds_client_t *client) {
    return client ? client->status : UDS_STATUS_ERR_PARAM;
}

uint8_t uds_client_get_last_nrc(const uds_client_t *client) {
    return client ? client->last_nrc : 0;
}

uint8_t uds_client_get_last_rejected_sid(const uds_client_t *client) {
    return client ? client->last_rejected_sid : 0;
}

const vehicle_telemetry_t *uds_client_get_telemetry(const uds_client_t *client) {
    return client ? &client->telemetry : NULL;
}
