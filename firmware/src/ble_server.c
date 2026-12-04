/**
 * @file ble_server.c
 * @brief Pure C17 Native NimBLE GATT Server implementation for ESP32-C3
 *        Škoda Octavia A7 1.6 MPI CWVA (EA211, MQB Architecture)
 *
 * C17 project source. The command queue is static and NimBLE owns its transport buffers.
 */

#include "ble_server.h"
#include "ble_protocol.h"

#include <stdio.h>
#include <string.h>

/* FreeRTOS static primitives */
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

/* ESP-IDF NVS & NimBLE C stack */
#include "nvs_flash.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_sm.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#define CMD_QUEUE_CAPACITY 8U

/**
 * @brief Override weak Arduino-ESP32 bleInUse() symbol.
 * In esp32-hal-misc.c, Arduino releases the entire BT controller memory pool
 * at boot if bleInUse() returns false. Returning true preserves the memory for NimBLE.
 */
bool bleInUse(void) {
    return true;
}

/* Static FreeRTOS queue storage for zero-malloc command reception */
static StaticQueue_t s_cmd_queue_struct;
static uint8_t       s_cmd_queue_storage[CMD_QUEUE_CAPACITY * sizeof(ble_command_request_t)];
static QueueHandle_t s_cmd_queue = NULL;

/* Connection state and handles */
static uint16_t s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static portMUX_TYPE s_live_mux = portMUX_INITIALIZER_UNLOCKED;

/* Characteristic value attribute handles */
static uint16_t s_char_telem_val_handle = 0;
static uint16_t s_char_slot_val_handle = 0;
static uint16_t s_char_cmd_val_handle = 0;
static uint16_t s_char_log_val_handle = 0;
static uint16_t s_char_aux_val_handle = 0;
static uint16_t s_char_dtc_val_handle = 0;
static ble_dtc_request_t s_dtc_request;
static ble_dtc_report_t s_dtc_report;
static bool s_dtc_queued;
static uint32_t s_dtc_connection;

/* Cached latest telemetry & last command response for GATT read operations */
static ble_telemetry_packet_t s_latest_telemetry;
static ble_command_response_t s_last_cmd_resp;
static ble_aux_packet_t s_latest_aux;
static portMUX_TYPE s_aux_mux = portMUX_INITIALIZER_UNLOCKED;

/* Slot configuration state with thread-safe critical section */
static portMUX_TYPE s_slot_mux = portMUX_INITIALIZER_UNLOCKED;
static ble_slot_config_packet_t s_slot_config = {
    .slots = {
        BLE_SLOT_PARAM_OIL_TEMP,
        BLE_SLOT_PARAM_COOLANT_TEMP,
        BLE_SLOT_PARAM_BATTERY_VOLT,
        BLE_SLOT_PARAM_VEHICLE_SPEED
    }
};
static volatile bool s_slot_updated = false;

/* 16-bit UUID definitions */
static const ble_uuid16_t s_uuid_svc        = BLE_UUID16_INIT(BLE_UUID16_OCTAVIA_SERVICE);
static const ble_uuid16_t s_uuid_chr_telem  = BLE_UUID16_INIT(BLE_UUID16_CHAR_LIVE_TELEM);
static const ble_uuid16_t s_uuid_chr_slot   = BLE_UUID16_INIT(BLE_UUID16_CHAR_SLOT_CONFIG);
static const ble_uuid16_t s_uuid_chr_cmd    = BLE_UUID16_INIT(BLE_UUID16_CHAR_SVC_COMMAND);
static const ble_uuid16_t s_uuid_chr_log    = BLE_UUID16_INIT(BLE_UUID16_CHAR_LOG_STREAM);
static const ble_uuid16_t s_uuid_chr_aux    = BLE_UUID16_INIT(BLE_UUID16_CHAR_AUX_TELEMETRY);
static const ble_uuid16_t s_uuid_chr_dtc    = BLE_UUID16_INIT(BLE_UUID16_CHAR_DTC);

static int  ble_gap_event(struct ble_gap_event *event, void *arg);
static void ble_advertise(void);
static void ble_on_sync(void);
static void ble_on_reset(int reason);
static void nimble_host_task(void *param);
void ble_store_config_init(void);

static uint16_t connection_handle(void) {
    portENTER_CRITICAL(&s_live_mux);
    const uint16_t handle = s_conn_handle;
    portEXIT_CRITICAL(&s_live_mux);
    return handle;
}

static void set_connection_handle(uint16_t handle) {
    portENTER_CRITICAL(&s_live_mux);
    s_conn_handle = handle;
    ++s_dtc_connection;
    s_dtc_queued = false;
    s_dtc_report.length = 0;
    portEXIT_CRITICAL(&s_live_mux);
}

/* GATT Characteristic Access Callback */
static int gatt_svr_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                               struct ble_gatt_access_ctxt *ctxt, void *arg) {
    (void)arg;

    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        if (attr_handle == s_char_dtc_val_handle) {
            portENTER_CRITICAL(&s_live_mux);
            const ble_dtc_report_t report = s_dtc_report;
            portEXIT_CRITICAL(&s_live_mux);
            return os_mbuf_append(ctxt->om, report.bytes, report.length) == 0 ?
                   0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        if (attr_handle == s_char_telem_val_handle) {
            portENTER_CRITICAL(&s_live_mux);
            const ble_telemetry_packet_t packet = s_latest_telemetry;
            portEXIT_CRITICAL(&s_live_mux);
            int rc = os_mbuf_append(ctxt->om, &packet, sizeof(packet));
            return (rc == 0) ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        if (attr_handle == s_char_slot_val_handle) {
            ble_slot_config_packet_t cur_slots;
            portENTER_CRITICAL(&s_slot_mux);
            cur_slots = s_slot_config;
            portEXIT_CRITICAL(&s_slot_mux);
            int rc = os_mbuf_append(ctxt->om, &cur_slots, sizeof(cur_slots));
            return (rc == 0) ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        if (attr_handle == s_char_cmd_val_handle) {
            portENTER_CRITICAL(&s_live_mux);
            const ble_command_response_t response = s_last_cmd_resp;
            portEXIT_CRITICAL(&s_live_mux);
            int rc = os_mbuf_append(ctxt->om, &response, sizeof(response));
            return (rc == 0) ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        if (attr_handle == s_char_aux_val_handle) {
            portENTER_CRITICAL(&s_aux_mux);
            ble_aux_packet_t packet = s_latest_aux;
            portEXIT_CRITICAL(&s_aux_mux);
            int rc = os_mbuf_append(ctxt->om, packet.bytes, sizeof(packet.bytes));
            return (rc == 0) ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        return BLE_ATT_ERR_UNLIKELY;
    }

    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        if (attr_handle == s_char_dtc_val_handle) {
            uint8_t bytes[4];
            uint16_t length;
            if (ble_hs_mbuf_to_flat(ctxt->om, bytes, sizeof(bytes), &length) != 0 || length != sizeof(bytes)) {
                return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
            }
            bool encrypted = false;
            if (bytes[0] == BLE_CMD_ID_CLEAR_DTC) {
                struct ble_gap_conn_desc connection;
                encrypted = ble_gap_conn_find(conn_handle, &connection) == 0 && connection.sec_state.encrypted;
            }
            if (!ble_dtc_operation_allowed(bytes[0], encrypted)) {
                return bytes[0] == BLE_CMD_ID_CLEAR_DTC ? BLE_ATT_ERR_INSUFFICIENT_ENC :
                       BLE_ATT_ERR_WRITE_NOT_PERMITTED;
            }
            portENTER_CRITICAL(&s_live_mux);
            const bool available = !s_dtc_queued;
            if (available) {
                s_dtc_request = (ble_dtc_request_t){bytes[0], bytes[1], bytes[2], bytes[3]};
                s_dtc_queued = true;
            }
            portEXIT_CRITICAL(&s_live_mux);
            return available ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        if (attr_handle == s_char_slot_val_handle) {
            uint8_t buf[BLE_SLOT_CONFIG_PACKET_SIZE];
            uint16_t len = 0;
            int rc = ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf), &len);
            if (rc == 0 && len >= BLE_SLOT_CONFIG_PACKET_SIZE) {
                portENTER_CRITICAL(&s_slot_mux);
                memcpy(s_slot_config.slots, buf, BLE_SLOT_CONFIG_PACKET_SIZE);
                s_slot_updated = true;
                portEXIT_CRITICAL(&s_slot_mux);
                printf("[BLE] Slot config updated via Char 0xA702: [0x%02X, 0x%02X, 0x%02X, 0x%02X]\n",
                       buf[0], buf[1], buf[2], buf[3]);
                return 0;
            }
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }

        if (attr_handle == s_char_cmd_val_handle) {
            uint8_t buf[BLE_CMD_REQUEST_SIZE];
            uint16_t len = 0;
            int rc = ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf), &len);
            if (rc == 0 && len >= BLE_CMD_REQUEST_SIZE) {
                ble_command_request_t req;
                memcpy(&req, buf, sizeof(req));
                if (s_cmd_queue == NULL || xQueueSend(s_cmd_queue, &req, 0) != pdTRUE) {
                    return BLE_ATT_ERR_INSUFFICIENT_RES;
                }
                return 0;
            }
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }

        return BLE_ATT_ERR_UNLIKELY;
    }

    return BLE_ATT_ERR_UNLIKELY;
}

/* GATT Services Table */
static const struct ble_gatt_svc_def s_gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = (const ble_uuid_t *)&s_uuid_svc,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                /* Characteristic 1: Live Telemetry (Read, Notify) */
                .uuid = (const ble_uuid_t *)&s_uuid_chr_telem,
                .access_cb = gatt_svr_chr_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_char_telem_val_handle,
            },
            {
                /* Characteristic 2: Slot Configuration (Read, Write) */
                .uuid = (const ble_uuid_t *)&s_uuid_chr_slot,
                .access_cb = gatt_svr_chr_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE,
                .val_handle = &s_char_slot_val_handle,
            },
            {
                /* Characteristic 3: Service Commands (Write, Notify) */
                .uuid = (const ble_uuid_t *)&s_uuid_chr_cmd,
                .access_cb = gatt_svr_chr_access,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_char_cmd_val_handle,
            },
            {
                /* Characteristic 4: Live Diagnostic Log Stream (Notify) */
                .uuid = (const ble_uuid_t *)&s_uuid_chr_log,
                .access_cb = gatt_svr_chr_access,
                .flags = BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_char_log_val_handle,
            },
            {
                .uuid = (const ble_uuid_t *)&s_uuid_chr_aux,
                .access_cb = gatt_svr_chr_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_char_aux_val_handle,
            },
            {
                .uuid = (const ble_uuid_t *)&s_uuid_chr_dtc,
                .access_cb = gatt_svr_chr_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE,
                .val_handle = &s_char_dtc_val_handle,
            },
            {
                0, /* Sentinel */
            }
        },
    },
    {
        0, /* Sentinel */
    },
};

static void ble_advertise(void) {
    struct ble_gap_adv_params adv_params;
    struct ble_hs_adv_fields fields;
    int rc;

    memset(&fields, 0, sizeof(fields));

    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.tx_pwr_lvl_is_present = 1;
    fields.tx_pwr_lvl = BLE_HS_ADV_TX_PWR_LVL_AUTO;

    const char *name = ble_svc_gap_device_name();
    fields.name = (uint8_t *)name;
    fields.name_len = (uint8_t)strlen(name);
    fields.name_is_complete = 1;

    static const ble_uuid16_t s_adv_uuids[] = {
        BLE_UUID16_INIT(BLE_UUID16_OCTAVIA_SERVICE)
    };
    fields.uuids16 = (ble_uuid16_t *)s_adv_uuids;
    fields.num_uuids16 = 1;
    fields.uuids16_is_complete = 1;

    rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        printf("[BLE] Failed to set adv fields: rc=%d\n", rc);
        return;
    }

    memset(&adv_params, 0, sizeof(adv_params));
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    adv_params.itvl_min = 32; /* 20 ms */
    adv_params.itvl_max = 64; /* 40 ms */

    uint8_t own_addr_type = BLE_OWN_ADDR_PUBLIC;
    rc = ble_hs_id_infer_auto(0, &own_addr_type);
    if (rc != 0) {
        own_addr_type = BLE_OWN_ADDR_PUBLIC;
    }

    rc = ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER,
                           &adv_params, ble_gap_event, NULL);
    if (rc != 0) {
        printf("[BLE] Failed to start adv: rc=%d\n", rc);
    } else {
        printf("[BLE] Advertising active as '%s' (Service 0x%04X)\n", name, BLE_UUID16_OCTAVIA_SERVICE);
    }
}

static int ble_gap_event(struct ble_gap_event *event, void *arg) {
    (void)arg;
    switch (event->type) {
        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0) {
                set_connection_handle(event->connect.conn_handle);
                printf("[BLE] Central connected (conn_handle=%u)\n", (unsigned)event->connect.conn_handle);
            } else {
                set_connection_handle(BLE_HS_CONN_HANDLE_NONE);
                ble_advertise();
            }
            break;

        case BLE_GAP_EVENT_DISCONNECT:
            set_connection_handle(BLE_HS_CONN_HANDLE_NONE);
            if (s_cmd_queue != NULL) xQueueReset(s_cmd_queue);
            printf("[BLE] Central disconnected (reason=%d). Resuming advertising...\n", event->disconnect.reason);
            ble_advertise();
            break;

        case BLE_GAP_EVENT_ADV_COMPLETE:
            ble_advertise();
            break;

        case BLE_GAP_EVENT_SUBSCRIBE:
            printf("[BLE] Client subscribed: attr_handle=%u cur_notify=%d\n",
                   (unsigned)event->subscribe.attr_handle, event->subscribe.cur_notify);
            break;

        case BLE_GAP_EVENT_MTU:
            printf("[BLE] MTU update: val=%u conn=%u\n",
                   (unsigned)event->mtu.value, (unsigned)event->mtu.conn_handle);
            break;

        case BLE_GAP_EVENT_ENC_CHANGE:
            printf("[BLE] Encryption status: %d\n", event->enc_change.status);
            break;

        default:
            break;
    }
    return 0;
}

static void ble_on_sync(void) {
    uint8_t own_addr_type = BLE_OWN_ADDR_PUBLIC;
    int rc = ble_hs_id_infer_auto(0, &own_addr_type);
    if (rc != 0) {
        printf("[BLE] Note: id_infer_auto rc=%d\n", rc);
    }
    ble_advertise();
}

static void ble_on_reset(int reason) {
    printf("[BLE] BLE host reset: reason=%d\n", reason);
}

static void nimble_host_task(void *param) {
    (void)param;
    printf("[BLE] NimBLE host task executing...\n");
    nimble_port_run();
    nimble_port_freertos_deinit();
}

bool ble_server_init(void) {
    /* 1. Static FreeRTOS queue for service commands */
    if (s_cmd_queue == NULL) {
        s_cmd_queue = xQueueCreateStatic(CMD_QUEUE_CAPACITY,
                                        sizeof(ble_command_request_t),
                                        s_cmd_queue_storage,
                                        &s_cmd_queue_struct);
        if (s_cmd_queue == NULL) {
            printf("[BLE] Failed to initialize static command queue!\n");
            return false;
        }
    }

    /* 2. NVS Flash initialization for BLE storage */
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    /* 3. Native NimBLE Port initialization */
    esp_err_t nb_err = nimble_port_init();
    if (nb_err != ESP_OK) {
        printf("[BLE] nimble_port_init failed: %d\n", nb_err);
        return false;
    }

    /* 4. Host configuration */
    ble_hs_cfg.sync_cb = ble_on_sync;
    ble_hs_cfg.reset_cb = ble_on_reset;
    ble_hs_cfg.sm_io_cap = BLE_HS_IO_NO_INPUT_OUTPUT;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;

    /* 5. Set GAP device name & init GAP/GATT standard services */
    ble_svc_gap_device_name_set(BLE_GAP_DEVICE_NAME);
    ble_svc_gap_init();
    ble_svc_gatt_init();

    /* 6. Register Octavia A7 Telemetry Service (0xA700) */
    int rc = ble_gatts_count_cfg(s_gatt_svcs);
    if (rc != 0) {
        printf("[BLE] ble_gatts_count_cfg failed: rc=%d\n", rc);
        return false;
    }

    rc = ble_gatts_add_svcs(s_gatt_svcs);
    if (rc != 0) {
        printf("[BLE] ble_gatts_add_svcs failed: rc=%d\n", rc);
        return false;
    }

    /* 7. Start NimBLE FreeRTOS host thread */
    ble_store_config_init();
    nimble_port_freertos_init(nimble_host_task);

    memset(&s_latest_telemetry, 0, sizeof(s_latest_telemetry));
    memset(&s_last_cmd_resp, 0, sizeof(s_last_cmd_resp));

    printf("[BLE] NimBLE GATT Server initialized (Service 0x%04X, Chars: 0xA701..0xA706)\n",
           BLE_UUID16_OCTAVIA_SERVICE);
    return true;
}

bool ble_server_is_connected(void) {
    return connection_handle() != BLE_HS_CONN_HANDLE_NONE;
}

bool ble_server_notify_telemetry(const ble_telemetry_packet_t *packet) {
    if (packet == NULL) return false;
    portENTER_CRITICAL(&s_live_mux);
    s_latest_telemetry = *packet;
    const uint16_t handle = s_conn_handle;
    portEXIT_CRITICAL(&s_live_mux);
    if (handle == BLE_HS_CONN_HANDLE_NONE) {
        return false;
    }

    struct os_mbuf *om = ble_hs_mbuf_from_flat(packet, sizeof(ble_telemetry_packet_t));
    if (om == NULL) {
        return false;
    }

    int rc = ble_gatts_notify_custom(handle, s_char_telem_val_handle, om);
    return (rc == 0);
}

void ble_server_notify_auxiliary(const ble_aux_packet_t *packet) {
    portENTER_CRITICAL(&s_aux_mux);
    s_latest_aux = *packet;
    portEXIT_CRITICAL(&s_aux_mux);
    if (ble_server_is_connected()) ble_gatts_chr_updated(s_char_aux_val_handle);
}

bool ble_server_pop_slot_config(ble_slot_config_packet_t *out_config) {
    bool updated = false;
    portENTER_CRITICAL(&s_slot_mux);
    if (s_slot_updated) {
        if (out_config != NULL) {
            *out_config = s_slot_config;
        }
        s_slot_updated = false;
        updated = true;
    }
    portEXIT_CRITICAL(&s_slot_mux);
    return updated;
}

void ble_server_get_slot_config(ble_slot_config_packet_t *out_config) {
    if (out_config == NULL) return;
    portENTER_CRITICAL(&s_slot_mux);
    *out_config = s_slot_config;
    portEXIT_CRITICAL(&s_slot_mux);
}

void ble_server_set_slot_config(const ble_slot_config_packet_t *config) {
    if (config == NULL) return;
    portENTER_CRITICAL(&s_slot_mux);
    s_slot_config = *config;
    portEXIT_CRITICAL(&s_slot_mux);
}

bool ble_server_dequeue_command(ble_command_request_t *out_req) {
    if (s_cmd_queue == NULL || out_req == NULL) {
        return false;
    }
    return (xQueueReceive(s_cmd_queue, out_req, 0) == pdTRUE);
}

bool ble_server_pop_dtc_request(ble_dtc_request_t *request, uint32_t *connection) {
    portENTER_CRITICAL(&s_live_mux);
    const bool queued = s_dtc_queued;
    if (queued) {
        *request = s_dtc_request;
        *connection = s_dtc_connection;
    }
    s_dtc_queued = false;
    portEXIT_CRITICAL(&s_live_mux);
    return queued;
}

bool ble_server_can_clear_dtc(uint8_t module) {
    portENTER_CRITICAL(&s_live_mux);
    const bool allowed = s_dtc_report.length > BLE_DTC_HEADER_SIZE &&
                         s_dtc_report.bytes[1] == module &&
                         s_dtc_report.bytes[2] == BLE_CMD_ID_READ_DTC &&
                         s_dtc_report.bytes[3] == BLE_CMD_STATUS_SUCCESS;
    portEXIT_CRITICAL(&s_live_mux);
    return allowed;
}

bool ble_server_dtc_connection_matches(uint32_t connection) {
    portENTER_CRITICAL(&s_live_mux);
    const bool matched = s_conn_handle != BLE_HS_CONN_HANDLE_NONE && s_dtc_connection == connection;
    portEXIT_CRITICAL(&s_live_mux);
    return matched;
}

void ble_server_set_dtc_report(const ble_dtc_report_t *report, uint32_t connection) {
    portENTER_CRITICAL(&s_live_mux);
    if (s_conn_handle != BLE_HS_CONN_HANDLE_NONE && s_dtc_connection == connection) s_dtc_report = *report;
    portEXIT_CRITICAL(&s_live_mux);
}

bool ble_server_notify_command_response(const ble_command_response_t *response) {
    if (response == NULL) return false;
    portENTER_CRITICAL(&s_live_mux);
    s_last_cmd_resp = *response;
    const uint16_t handle = s_conn_handle;
    portEXIT_CRITICAL(&s_live_mux);
    if (handle == BLE_HS_CONN_HANDLE_NONE) {
        return true;
    }

    struct os_mbuf *om = ble_hs_mbuf_from_flat(response, sizeof(ble_command_response_t));
    if (om == NULL) {
        return false;
    }

    int rc = ble_gatts_notify_custom(handle, s_char_cmd_val_handle, om);
    return (rc == 0);
}

bool ble_server_notify_log(const char *log_line) {
    const uint16_t handle = connection_handle();
    if (handle == BLE_HS_CONN_HANDLE_NONE || log_line == NULL) {
        return false;
    }

    size_t len = strlen(log_line);
    if (len == 0) return true;
    if (len > 120) len = 120; /* Keep within default ATT MTU window to prevent fragmentation */

    struct os_mbuf *om = ble_hs_mbuf_from_flat(log_line, (uint16_t)len);
    if (om == NULL) {
        return false;
    }

    int rc = ble_gatts_notify_custom(handle, s_char_log_val_handle, om);
    return (rc == 0);
}
