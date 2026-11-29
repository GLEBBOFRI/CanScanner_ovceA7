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
static volatile bool     s_connected = false;
static volatile uint16_t s_conn_handle = BLE_HS_CONN_HANDLE_NONE;

/* Characteristic value attribute handles */
static uint16_t s_char_telem_val_handle = 0;
static uint16_t s_char_slot_val_handle = 0;
static uint16_t s_char_cmd_val_handle = 0;
static uint16_t s_char_log_val_handle = 0;
static uint16_t s_char_aux_val_handle = 0;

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

static int  ble_gap_event(struct ble_gap_event *event, void *arg);
static void ble_advertise(void);
static void ble_on_sync(void);
static void ble_on_reset(int reason);
static void nimble_host_task(void *param);

/* GATT Characteristic Access Callback */
static int gatt_svr_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                               struct ble_gatt_access_ctxt *ctxt, void *arg) {
    (void)conn_handle;
    (void)arg;

    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        if (attr_handle == s_char_telem_val_handle) {
            int rc = os_mbuf_append(ctxt->om, &s_latest_telemetry, sizeof(s_latest_telemetry));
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
            int rc = os_mbuf_append(ctxt->om, &s_last_cmd_resp, sizeof(s_last_cmd_resp));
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
                if (s_cmd_queue != NULL) {
                    if (xQueueSend(s_cmd_queue, &req, 0) != pdTRUE) {
                        printf("[BLE] Command queue full, dropped cmd 0x%02X!\n", req.command_id);
                    } else {
                        printf("[BLE] Received command: 0x%02X (params: 0x%02X 0x%02X 0x%02X)\n",
                               req.command_id, req.param_high, req.param_mid, req.param_low);
                    }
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
                s_conn_handle = event->connect.conn_handle;
                s_connected = true;
                printf("[BLE] Central connected (conn_handle=%u)\n", (unsigned)s_conn_handle);
            } else {
                s_connected = false;
                s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
                ble_advertise();
            }
            break;

        case BLE_GAP_EVENT_DISCONNECT:
            s_connected = false;
            s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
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
    ble_hs_cfg.sm_bonding = 0;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_sc = 1;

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
    nimble_port_freertos_init(nimble_host_task);

    memset(&s_latest_telemetry, 0, sizeof(s_latest_telemetry));
    memset(&s_last_cmd_resp, 0, sizeof(s_last_cmd_resp));

    printf("[BLE] NimBLE GATT Server initialized (Service 0x%04X, Chars: 0xA701..0xA705)\n",
           BLE_UUID16_OCTAVIA_SERVICE);
    return true;
}

bool ble_server_is_connected(void) {
    return s_connected;
}

bool ble_server_notify_telemetry(const ble_telemetry_packet_t *packet) {
    if (packet == NULL) return false;
    s_latest_telemetry = *packet;
    if (!s_connected || s_conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        return false;
    }

    struct os_mbuf *om = ble_hs_mbuf_from_flat(packet, sizeof(ble_telemetry_packet_t));
    if (om == NULL) {
        return false;
    }

    int rc = ble_gatts_notify_custom(s_conn_handle, s_char_telem_val_handle, om);
    return (rc == 0);
}

void ble_server_notify_auxiliary(const ble_aux_packet_t *packet) {
    portENTER_CRITICAL(&s_aux_mux);
    s_latest_aux = *packet;
    portEXIT_CRITICAL(&s_aux_mux);
    if (s_connected) ble_gatts_chr_updated(s_char_aux_val_handle);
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

bool ble_server_notify_command_response(const ble_command_response_t *response) {
    if (response == NULL) return false;
    s_last_cmd_resp = *response;
    if (!s_connected || s_conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        return true;
    }

    struct os_mbuf *om = ble_hs_mbuf_from_flat(response, sizeof(ble_command_response_t));
    if (om == NULL) {
        return false;
    }

    int rc = ble_gatts_notify_custom(s_conn_handle, s_char_cmd_val_handle, om);
    return (rc == 0);
}

bool ble_server_notify_log(const char *log_line) {
    if (!s_connected || s_conn_handle == BLE_HS_CONN_HANDLE_NONE || log_line == NULL) {
        return false;
    }

    size_t len = strlen(log_line);
    if (len == 0) return true;
    if (len > 120) len = 120; /* Keep within default ATT MTU window to prevent fragmentation */

    struct os_mbuf *om = ble_hs_mbuf_from_flat(log_line, (uint16_t)len);
    if (om == NULL) {
        return false;
    }

    int rc = ble_gatts_notify_custom(s_conn_handle, s_char_log_val_handle, om);
    return (rc == 0);
}
