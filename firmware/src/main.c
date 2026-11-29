/**
 * @file main.c
 * @brief Pure C17 Multi-Mode Diagnostic Engine & Virtual Telemetry Computer
 *        Škoda Octavia A7 1.6 MPI CWVA (EA211, MQB Architecture)
 *        ESP32-C3 SuperMini + SSD1306/SSD1315 OLED HUD + NimBLE GATT Server
 *
 * Application logic in C; platform APIs and task lifecycle supplied by the SDK.
 * Hardware Profile:
 *   - ECU: Bosch ME17.5.26 (04E 907 309 AF)
 *   - Gateway: Low Gateway J533 (5Q0 907 530), CAN 2.0A 11-bit Standard ID only (500 kbps)
 *   - Engine: EA211 1.6 MPI CWVA (110 hp, 155 Nm, Russian spec PR-QI4)
 *   - Sump: Stamped steel pan 04E 103 602 B (blind pan, no G266 TOG sensor)
 *   - Heat Exchanger: Oil-to-coolant plate heat exchanger 04E 117 021 K
 *
 * Diagnostic Modes:
 *   Mode 0 (Default): Standard OBD-II (0x7DF broadcast -> 0x7E8) + Thermodynamic Oil Observer (±3°C)
 *   Mode 1: VAG UDS Extended Session (0x7E0 -> 0x7E8, 0x10 0x03 + TesterPresent 0x3E 0x80)
 *   Mode 2: VAG UDS Default Session (0x7E0 -> 0x7E8, raw fallback)
 *   Mode 3: Passive CAN Sniffer (Listen-only on OBD-II pins 6/14, zero TX)
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdarg.h>
#include <inttypes.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/twai.h"
#include "driver/i2c.h"
#include "driver/gpio.h"

/* Pure C17 Protocol Stack Headers */
#include "can_frame.h"
#include "isotp.h"
#include "uds_client.h"
#include "uds_dids.h"
#include "uds_nrc.h"
#include "vehicle_aux.h"
#include "ssd1306.h"

/* BLE GATT Server & Protocol */
#include "ble_protocol.h"
#include "ble_server.h"

/* Thermodynamic Oil Temperature Observer Model */
#include "oil_thermal_observer.h"

/* Hardware Pin Configuration */
#define I2C_SDA_PIN     GPIO_NUM_8
#define I2C_SCL_PIN     GPIO_NUM_9
#define OLED_ADDR       0x3C

#define CAN_TX_PIN      GPIO_NUM_4
#define CAN_RX_PIN      GPIO_NUM_5

/* Static Memory Buffers (Zero Runtime Malloc) */
static uint8_t isotp_tx_buffer[512];
static uint8_t isotp_rx_buffer[512];

static isotp_link_t          isotp_link;
static uds_client_t          uds_client;
static ssd1306_t             oled_dev;
static oil_observer_state_t  s_oil_observer;
static oil_observer_config_t s_oil_cfg;
static vehicle_aux_t         s_vehicle_aux;
static uint16_t              s_obd_battery_mv;
static uint32_t              s_obd_battery_ms;

#define BATTERY_VOLTAGE_MAX_AGE_MS 3500U

static bool     twai_installed = false;
static bool     can_traffic_detected = false;
static uint32_t last_rx_frame_time_ms = 0;

/* Active Diagnostic Mode (0..3) */
static uint8_t  s_diag_mode = BLE_DIAG_MODE_OBD2_STD;
static bool     s_uds_extended_session_active = false;
static uint32_t s_last_tester_present_ms = 0;
static uint32_t s_sniff_count = 0;
static uint16_t s_last_sniff_id = 0;

/* Decoded Values for SAE J1979 OBD-II Mode 01 */
static uint16_t s_obd_rpm = 0;
static int16_t  s_obd_coolant_c = 0;
static uint16_t s_obd_speed_kmh = 0;
static int8_t   s_obd_iat_c = 0;
static bool     s_obd_has_rpm = false;
static bool     s_obd_has_coolant = false;
static bool     s_obd_has_speed = false;
static bool     s_obd_has_iat = false;

/* State Machine for Demand-Driven UDS Oil Poll in Mode 0 (0x10 0x03 -> DID 0x202F -> 0x10 0x01) */
typedef enum {
    OIL_POLL_IDLE = 0,
    OIL_POLL_WAIT_SESSION,
    OIL_POLL_WAIT_DID,
    OIL_POLL_WAIT_CLOSE
} periodic_oil_state_t;

static periodic_oil_state_t s_oil_poll_state = OIL_POLL_IDLE;
static uint32_t s_oil_state_start_ms = 0;
static uint32_t s_last_oil_poll_ms = 0;

/* OBD-II Mode 01 Cyclic Polling State */
typedef enum {
    OBD_STATE_IDLE = 0,
    OBD_STATE_AWAIT_RESP
} obd_req_state_t;

static obd_req_state_t s_obd_state = OBD_STATE_IDLE;
static uint8_t         s_obd_active_pid = 0;
static uint32_t        s_obd_req_start_ms = 0;
static uint8_t         s_obd_poll_index = 0;

/* 4 Quadrants Configuration for OLED HUD */
static uint8_t active_slots[BLE_SLOT_COUNT] = {
    BLE_SLOT_PARAM_OIL_TEMP,
    BLE_SLOT_PARAM_COOLANT_TEMP,
    BLE_SLOT_PARAM_BATTERY_VOLT,
    BLE_SLOT_PARAM_VEHICLE_SPEED
};

static volatile bool s_trigger_immediate_oil_poll = false;

/* Service Command Execution State (Clear DTC / Mode Switch) */
typedef enum {
    CMD_EXEC_IDLE = 0,
    CMD_EXEC_WAIT_CLIENT_IDLE,
    CMD_EXEC_RUNNING
} ble_cmd_exec_state_t;

static ble_cmd_exec_state_t  s_cmd_state = CMD_EXEC_IDLE;
static ble_command_request_t s_active_cmd;
static uint32_t              s_cmd_start_ms = 0;

/* Static inline time helper functions */
static inline uint32_t get_time_ms(void) {
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static inline uint64_t get_time_us(void) {
    return (uint64_t)esp_timer_get_time();
}

static inline void delay_ms(uint32_t ms) {
    vTaskDelay(pdMS_TO_TICKS(ms));
}

static inline bool is_oil_temp_needed(void) {
    for (int i = 0; i < BLE_SLOT_COUNT; ++i) {
        if (active_slots[i] == BLE_SLOT_PARAM_OIL_TEMP) {
            return true;
        }
    }
    return false;
}

static const char* get_mode_name(uint8_t mode) {
    switch (mode) {
        case BLE_DIAG_MODE_OBD2_STD:      return "Standard OBD-II (0x7DF)";
        case BLE_DIAG_MODE_UDS_EXTENDED:  return "VAG UDS Extended (0x7E0)";
        case BLE_DIAG_MODE_UDS_DEFAULT:   return "VAG UDS Default (0x7E0)";
        case BLE_DIAG_MODE_PASSIVE_SNIFF: return "Passive CAN Sniffer";
        default:                          return "Unknown Mode";
    }
}

static const char* get_mode_hud_tag(uint8_t mode) {
    switch (mode) {
        case BLE_DIAG_MODE_OBD2_STD:      return "OBD2";
        case BLE_DIAG_MODE_UDS_EXTENDED:  return "UDS-EXT";
        case BLE_DIAG_MODE_UDS_DEFAULT:   return "UDS-DEF";
        case BLE_DIAG_MODE_PASSIVE_SNIFF: return "SNIFF";
        default:                          return "DIAG";
    }
}

/**
 * @brief Stream diagnostic logs to Console and BLE Characteristic 4 (0xA704)
 */
static void diag_log(const char *fmt, ...) {
    char buf[128];
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(buf, sizeof(buf) - 2, fmt, args);
    va_end(args);
    if (len < 0) return;
    if (len > (int)sizeof(buf) - 2) len = (int)sizeof(buf) - 2;
    if (len == 0 || buf[len - 1] != '\n') {
        buf[len] = '\n';
        buf[len + 1] = '\0';
        len++;
    }
    printf("%s", buf);
    ble_server_notify_log(buf);
}

static esp_err_t oled_i2c_write(uint8_t addr, const uint8_t *data, size_t len, TickType_t timeout) {
    /* The HUD task serializes all OLED writes and probes. */
    static _Alignas(max_align_t) uint8_t storage[I2C_LINK_RECOMMENDED_SIZE(1)];
    i2c_cmd_handle_t cmd = i2c_cmd_link_create_static(storage, sizeof(storage));
    if (!cmd) return ESP_ERR_NO_MEM;

    esp_err_t result = i2c_master_start(cmd);
    if (result == ESP_OK) result = i2c_master_write_byte(cmd, (uint8_t)(addr << 1), true);
    if (result == ESP_OK && len != 0) result = i2c_master_write(cmd, data, len, true);
    if (result == ESP_OK) result = i2c_master_stop(cmd);
    if (result == ESP_OK) result = i2c_master_cmd_begin(I2C_NUM_0, cmd, timeout);
    i2c_cmd_link_delete_static(cmd);
    return result;
}

static int esp32_i2c_send(uint8_t addr, const uint8_t *data, size_t len, void *user_data) {
    (void)user_data;
    esp_err_t err = oled_i2c_write(addr, data, len, pdMS_TO_TICKS(50));
    return (err == ESP_OK) ? 0 : -1;
}

/**
 * @brief Initialize Native ESP-IDF I2C Driver on GPIO 8(SDA) / 9(SCL) at 400 kHz
 */
static bool init_i2c_driver(void) {
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_SDA_PIN,
        .scl_io_num = I2C_SCL_PIN,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 400000,
        .clk_flags = 0
    };
    if (i2c_param_config(I2C_NUM_0, &conf) != ESP_OK) {
        printf("[I2C] param_config failed!\n");
        return false;
    }
    if (i2c_driver_install(I2C_NUM_0, conf.mode, 0, 0, 0) != ESP_OK) {
        printf("[I2C] driver_install failed!\n");
        return false;
    }
    printf("[I2C] Master initialized on SDA=GPIO8, SCL=GPIO9 at 400 kHz\n");
    return true;
}

/**
 * @brief ISO-TP CAN Frame Transmit Callback
 */
static void on_can_send(const can_frame_t *frame, void *user_data) {
    (void)user_data;
    if (!twai_installed) return;

    /* In Passive CAN Sniffer mode (Mode 3), transmission is strictly suppressed! */
    if (s_diag_mode == BLE_DIAG_MODE_PASSIVE_SNIFF) {
        return;
    }

    twai_message_t msg;
    memset(&msg, 0, sizeof(msg));
    msg.identifier = frame->can_id & 0x7FFU;
    msg.extd = 0; /* 11-bit standard VAG ID */
    msg.rtr = 0;
    msg.data_length_code = frame->can_dlc;
    memcpy(msg.data, frame->data, frame->can_dlc);

    esp_err_t res = twai_transmit(&msg, pdMS_TO_TICKS(5));
    if (res == ESP_OK) {
        char hex[32];
        hex[0] = '\0';
        int off = 0;
        for (uint8_t i = 0; i < frame->can_dlc && off < 28; i++) {
            off += snprintf(hex + off, sizeof(hex) - off, "%02X ", frame->data[i]);
        }
        diag_log("[CAN TX] 0x%03X DLC:%d [%s]", (unsigned)(frame->can_id & 0x7FFU), frame->can_dlc, hex);
    }
}

static void on_aux_response(const can_frame_t *frame, uint32_t now_ms) {
    vehicle_aux_sensor_t sensor;
    if (!vehicle_aux_on_frame(&s_vehicle_aux, frame, now_ms, &sensor)) return;
    int32_t value;
    if (!vehicle_aux_get(&s_vehicle_aux, sensor, now_ms, &value)) return;
    if (sensor == VEHICLE_AUX_ATF) diag_log("ATF %d C", (int)value);
    if (sensor == VEHICLE_AUX_SOC) diag_log("SOC %d%%", (int)value);
}

static uint16_t measured_battery_mv(const vehicle_telemetry_t *telem, uint32_t now_ms) {
    if (s_diag_mode == BLE_DIAG_MODE_PASSIVE_SNIFF) return 0;
    int32_t gateway_mv;
    if (vehicle_aux_get(&s_vehicle_aux, VEHICLE_AUX_BATTERY_MV, now_ms, &gateway_mv)) {
        return (uint16_t)gateway_mv;
    }
    if (s_diag_mode == BLE_DIAG_MODE_OBD2_STD &&
        now_ms - s_obd_battery_ms < BATTERY_VOLTAGE_MAX_AGE_MS) {
        return s_obd_battery_mv;
    }
    if (s_diag_mode != BLE_DIAG_MODE_OBD2_STD && telem &&
        telem->valid_flags[UDS_TELEM_IDX_BATTERY_VOLT] &&
        now_ms - telem->last_update_ms[UDS_TELEM_IDX_BATTERY_VOLT] < BATTERY_VOLTAGE_MAX_AGE_MS) {
        return telem->battery_mv;
    }
    return 0;
}

/**
 * @brief Receive and filter incoming raw CAN frames from ESP32-C3 TWAI hardware buffer
 */
static void poll_can_rx(void) {
    if (!twai_installed) return;

    twai_message_t rx_msg;
    uint32_t now_ms = get_time_ms();
    static uint32_t last_sniff_ble_ms = 0;

    while (twai_receive(&rx_msg, 0) == ESP_OK) {
        /* Drop RTR and 29-bit Extended frames (Low Gateway J533 only has 11-bit standard) */
        if (rx_msg.rtr || rx_msg.extd) {
            continue;
        }

        can_frame_t frame;
        uint32_t id = rx_msg.identifier & 0x7FFU;
        can_frame_init(&frame, id, rx_msg.data, rx_msg.data_length_code, get_time_us());

        if (s_diag_mode != BLE_DIAG_MODE_PASSIVE_SNIFF && vehicle_aux_response_id(id)) {
            /* Keep extended measurements out of the engine link and its liveness check. */
            if (s_cmd_state == CMD_EXEC_IDLE) on_aux_response(&frame, now_ms);
            continue;
        }

        can_traffic_detected = true;
        last_rx_frame_time_ms = now_ms;

        if (s_diag_mode == BLE_DIAG_MODE_PASSIVE_SNIFF) {
            s_sniff_count++;
            s_last_sniff_id = (uint16_t)id;
            char hex[32];
            hex[0] = '\0';
            int off = 0;
            for (uint8_t i = 0; i < frame.can_dlc && off < 28; i++) {
                off += snprintf(hex + off, sizeof(hex) - off, "%02X ", frame.data[i]);
            }
            printf("[SNIFF] #%u ID:0x%03X DLC:%d [%s]\n", (unsigned)s_sniff_count, (unsigned)s_last_sniff_id, frame.can_dlc, hex);
            if (ble_server_is_connected() && (now_ms - last_sniff_ble_ms >= 40)) {
                last_sniff_ble_ms = now_ms;
                char buf[80];
                snprintf(buf, sizeof(buf), "[SNIFF] 0x%03X DLC:%d [%s]\n", (unsigned)s_last_sniff_id, frame.can_dlc, hex);
                ble_server_notify_log(buf);
            }
            continue;
        }

        /* Diagnostic response logging (0x7E8 response or functional 0x7DF) */
        if (id == UDS_CAN_ID_ECU_RESP || id == ISOTP_ID_FUNCTIONAL) {
            char hex[32];
            hex[0] = '\0';
            int off = 0;
            for (uint8_t i = 0; i < frame.can_dlc && off < 28; i++) {
                off += snprintf(hex + off, sizeof(hex) - off, "%02X ", frame.data[i]);
            }
            diag_log("[CAN RX] 0x%03X DLC:%d [%s]", (unsigned)id, frame.can_dlc, hex);
        }

        /* Feed to ISO-TP network layer FSM */
        isotp_on_can_frame(&isotp_link, &frame);
    }
}

/**
 * @brief Initialize Native ESP-IDF TWAI CAN Driver on GPIO 4(TX) / 5(RX) at 500 kbps
 */
static bool init_twai_driver(void) {
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
    g_config.rx_queue_len = 32;
    g_config.tx_queue_len = 32;

    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
        printf("[TWAI] Driver install failed!\n");
        return false;
    }

    if (twai_start() != ESP_OK) {
        printf("[TWAI] Start failed!\n");
        return false;
    }

    printf("[TWAI] CAN controller active: 500 kbps on GPIO 4(TX)/5(RX) [Low Gateway J533, 11-bit Standard ID]\n");
    twai_installed = true;
    return true;
}

/**
 * @brief Centered string drawing helper for SSD1306
 */
static void draw_string_centered(ssd1306_t *dev, int center_x, int y, const char *str, uint8_t scale, ssd1306_color_t color) {
    if (!dev || !str) return;
    int len = (int)strlen(str);
    int width = len * 6 * (int)scale;
    int x = center_x - width / 2;
    if (x < 0) x = 0;
    ssd1306_draw_string(dev, x, y, str, scale, color);
}

/**
 * @brief Render a single HUD quadrant according to slot parameter ID
 */
typedef struct {
    uint8_t valid;
    int16_t atf_c;
    uint8_t soc_percent;
} auxiliary_hud_data_t;

static auxiliary_hud_data_t read_auxiliary_hud(uint32_t now_ms, bool can_online) {
    auxiliary_hud_data_t aux = {0};
    if (!can_online || s_diag_mode == BLE_DIAG_MODE_PASSIVE_SNIFF) return aux;

    int32_t value;
    if (vehicle_aux_get(&s_vehicle_aux, VEHICLE_AUX_ATF, now_ms, &value)) {
        aux.valid |= BLE_AUX_VALID_ATF;
        aux.atf_c = (int16_t)value;
    }
    if (vehicle_aux_get(&s_vehicle_aux, VEHICLE_AUX_SOC, now_ms, &value)) {
        aux.valid |= BLE_AUX_VALID_SOC;
        aux.soc_percent = (uint8_t)value;
    }
    return aux;
}

static void render_quadrant(ssd1306_t *dev, int center_x, int label_y, int value_y,
                            uint8_t param_id, const octavia_hud_data_t *hud,
                            const vehicle_telemetry_t *telem, const auxiliary_hud_data_t *aux) {
    char val_buf[16];
    const char *label = "--";
    val_buf[0] = '\0';

    switch (param_id) {
        case BLE_SLOT_PARAM_OIL_TEMP:
            label = "OIL";
            snprintf(val_buf, sizeof(val_buf), "%d C", (int)hud->oil_temp_c);
            break;
        case BLE_SLOT_PARAM_COOLANT_TEMP:
            label = "ECT";
            snprintf(val_buf, sizeof(val_buf), "%d C", (int)hud->coolant_temp_c);
            break;
        case BLE_SLOT_PARAM_BATTERY_VOLT:
            label = "BAT";
            if (hud->battery_mv != 0) {
                snprintf(val_buf, sizeof(val_buf), "%u.%01uV", (unsigned)(hud->battery_mv / 1000), (unsigned)((hud->battery_mv % 1000) / 100));
            } else {
                snprintf(val_buf, sizeof(val_buf), "--");
            }
            break;
        case BLE_SLOT_PARAM_FUEL_LEVEL:
            label = "GAS";
            snprintf(val_buf, sizeof(val_buf), "%uL", (unsigned)hud->fuel_liters);
            break;
        case BLE_SLOT_PARAM_INTAKE_TEMP:
            label = "IAT";
            snprintf(val_buf, sizeof(val_buf), "%d C", (int)(telem && telem->valid_flags[UDS_TELEM_IDX_INTAKE_TEMP] ? telem->intake_temp_c : (s_obd_has_iat ? s_obd_iat_c : 25)));
            break;
        case BLE_SLOT_PARAM_VEHICLE_SPEED:
            label = "SPD";
            snprintf(val_buf, sizeof(val_buf), "%ukm", (unsigned)hud->speed_kmh);
            break;
        case BLE_SLOT_PARAM_ENGINE_RPM_100:
            label = "RPM";
            snprintf(val_buf, sizeof(val_buf), "%u", (unsigned)(hud->engine_rpm / 100));
            break;
        case BLE_SLOT_PARAM_ATF_TEMP:
            label = "ATF";
            snprintf(val_buf, sizeof(val_buf), "--");
            if (aux && (aux->valid & BLE_AUX_VALID_ATF)) {
                snprintf(val_buf, sizeof(val_buf), "%d C", (int)aux->atf_c);
            }
            break;
        case BLE_SLOT_PARAM_BATTERY_SOC:
            label = "SOC";
            snprintf(val_buf, sizeof(val_buf), "--");
            if (aux && (aux->valid & BLE_AUX_VALID_SOC)) {
                snprintf(val_buf, sizeof(val_buf), "%u%%", (unsigned)aux->soc_percent);
            }
            break;
        case BLE_SLOT_PARAM_DISABLED:
        default:
            label = "--";
            snprintf(val_buf, sizeof(val_buf), "--");
            break;
    }

    draw_string_centered(dev, center_x, label_y, label, 1, SSD1306_COLOR_WHITE);
    draw_string_centered(dev, center_x, value_y, val_buf, 1, SSD1306_COLOR_WHITE);
}

/**
 * @brief Dynamic HUD renderer with 4 quadrant configuration
 */
static void render_octavia_hud_custom(ssd1306_t *dev, const octavia_hud_data_t *hud,
                                      const uint8_t slots[BLE_SLOT_COUNT], const vehicle_telemetry_t *telem,
                                      const auxiliary_hud_data_t *aux) {
    if (!dev || !hud) return;

    ssd1306_clear(dev);

    /* 1. Upper status bar (Y = 0..7) */
    ssd1306_draw_string(dev, 2, 0, "OCTAVIA A7", 1, SSD1306_COLOR_WHITE);

    char status_str[24];
    snprintf(status_str, sizeof(status_str), "%s %s", get_mode_hud_tag(s_diag_mode), hud->can_status ? hud->can_status : "OK");
    int status_x = 126 - (int)(strlen(status_str) * 6);
    if (status_x < 55) status_x = 55;
    ssd1306_draw_string(dev, status_x, 0, status_str, 1, SSD1306_COLOR_WHITE);

    /* 2. Tachometer bar for EA211 CWVA (Y = 9..14) */
    ssd1306_draw_tachometer_bar(dev, 2, 9, 124, 6, hud->engine_rpm, 6500);

    /* In Passive CAN Sniffer mode, show frame count */
    if (s_diag_mode == BLE_DIAG_MODE_PASSIVE_SNIFF) {
        ssd1306_draw_hline(dev, 0, 16, 128, SSD1306_COLOR_WHITE);
        draw_string_centered(dev, 64, 22, "PASSIVE SNIFFER", 1, SSD1306_COLOR_WHITE);
        char sniff_buf[32];
        snprintf(sniff_buf, sizeof(sniff_buf), "FRAMES: %u", (unsigned)s_sniff_count);
        draw_string_centered(dev, 64, 36, sniff_buf, 1, SSD1306_COLOR_WHITE);
        snprintf(sniff_buf, sizeof(sniff_buf), "LAST ID: 0x%03X", (unsigned)s_last_sniff_id);
        draw_string_centered(dev, 64, 50, sniff_buf, 1, SSD1306_COLOR_WHITE);
        return;
    }

    /* 3. Grid dividing lines */
    ssd1306_draw_hline(dev, 0, 16, 128, SSD1306_COLOR_WHITE);
    ssd1306_draw_vline(dev, 63, 17, 47, SSD1306_COLOR_WHITE);
    ssd1306_draw_hline(dev, 0, 39, 128, SSD1306_COLOR_WHITE);

    /* 4. Critical Warning Banner for Oil Overheat > 108°C */
    if (hud->warning_active) {
        ssd1306_draw_rect(dev, 4, 20, 120, 40, true, SSD1306_COLOR_WHITE);
        ssd1306_draw_rect(dev, 6, 22, 116, 36, false, SSD1306_COLOR_BLACK);
        ssd1306_draw_string(dev, 12, 26, "! WARNING !", 1, SSD1306_COLOR_BLACK);
        if (hud->warning_msg) {
            ssd1306_draw_string(dev, 12, 42, hud->warning_msg, 1, SSD1306_COLOR_BLACK);
        } else {
            ssd1306_draw_string(dev, 12, 42, "CHECK ENGINE", 1, SSD1306_COLOR_BLACK);
        }
        return;
    }

    /* 5. Render 4 Quadrants */
    render_quadrant(dev, 31, 19, 29, slots[0], hud, telem, aux); /* Top-Left */
    render_quadrant(dev, 95, 19, 29, slots[1], hud, telem, aux); /* Top-Right */
    render_quadrant(dev, 31, 42, 52, slots[2], hud, telem, aux); /* Bottom-Left */
    render_quadrant(dev, 95, 42, 52, slots[3], hud, telem, aux); /* Bottom-Right */
}

/**
 * @brief Needle sweep / Staging animation on boot (Like Škoda Octavia A7 instrument cluster staging)
 */
static void octavia_hud_staging_sweep(ssd1306_t *dev, const uint8_t slots[BLE_SLOT_COUNT]) {
    if (!dev) return;

    const int STEPS = 25;
    const uint32_t STEP_DELAY_MS = 25;

    /* Sweep UP 0 -> STEPS */
    for (int i = 0; i <= STEPS; i++) {
        float ratio = (float)i / (float)STEPS;
        octavia_hud_data_t hud;
        memset(&hud, 0, sizeof(hud));
        hud.can_status     = "STAGING";
        hud.engine_rpm     = (uint16_t)(ratio * 6500.0f);
        hud.oil_temp_c     = (int16_t)(20.0f + ratio * (130.0f - 20.0f));
        hud.coolant_temp_c = (int16_t)(20.0f + ratio * (120.0f - 20.0f));
        hud.battery_mv     = (uint16_t)(12000.0f + ratio * (16000.0f - 12000.0f));
        hud.fuel_liters    = (uint8_t)(ratio * 50.0f);
        hud.speed_kmh      = (uint8_t)(ratio * 240.0f);
        hud.warning_active = false;
        hud.warning_msg    = NULL;

        render_octavia_hud_custom(dev, &hud, slots, NULL, NULL);
        ssd1306_update(dev);
        delay_ms(STEP_DELAY_MS);
    }

    delay_ms(100);

    /* Sweep DOWN STEPS -> 0 */
    for (int i = STEPS; i >= 0; i--) {
        float ratio = (float)i / (float)STEPS;
        octavia_hud_data_t hud;
        memset(&hud, 0, sizeof(hud));
        hud.can_status     = (i == 0) ? "READY" : "STAGING";
        hud.engine_rpm     = (uint16_t)(ratio * 6500.0f);
        hud.oil_temp_c     = (int16_t)(20.0f + ratio * (130.0f - 20.0f));
        hud.coolant_temp_c = (int16_t)(20.0f + ratio * (120.0f - 20.0f));
        hud.battery_mv     = (uint16_t)(12000.0f + ratio * (16000.0f - 12000.0f));
        hud.fuel_liters    = (uint8_t)(ratio * 50.0f);
        hud.speed_kmh      = (uint8_t)(ratio * 240.0f);
        hud.warning_active = false;
        hud.warning_msg    = NULL;

        render_octavia_hud_custom(dev, &hud, slots, NULL, NULL);
        ssd1306_update(dev);
        delay_ms(STEP_DELAY_MS);
    }

    delay_ms(150);
}

void hud_setup(void) {
    delay_ms(300);

    printf("\n=======================================================\n");
    printf("  ŠKODA OCTAVIA A7 AMBITION CWVA TELEMETRY COMPUTER    \n");
    printf("  Pure C17 Multi-Mode Diagnostic Engine (OBD-II / UDS) \n");
    printf("  ESP32-C3 TWAI + Native NimBLE GATT Server (0xA700)   \n");
    printf("  Thermodynamic Oil Observer Model (EA211 CWVA)        \n");
    printf("=======================================================\n");

    /* 1. Initialize Thermodynamic Oil Temperature Observer Model */
    oil_observer_get_default_config(&s_oil_cfg);
    oil_observer_init(&s_oil_observer, &s_oil_cfg);

    /* 2. Initialize Native I2C Master Driver & SSD1306/SSD1315 HUD Display */
    if (init_i2c_driver()) {
        delay_ms(30);
        ssd1306_err_t err = ssd1306_init(&oled_dev, OLED_ADDR, esp32_i2c_send, NULL);
        if (err == SSD1306_OK) {
            printf("[OLED] Display driver initialized successfully (0x%02X).\n", OLED_ADDR);
            octavia_hud_staging_sweep(&oled_dev, active_slots);
        } else {
            printf("[OLED] Display init failed: %d\n", err);
        }
    }

    /* 3. Initialize ISO-TP Network Layer (Default Mode 0: Functional 0x7DF -> 0x7E8) */
    isotp_status_t iso_res = isotp_init(&isotp_link,
                                        ISOTP_ID_FUNCTIONAL,
                                        UDS_CAN_ID_ECU_RESP,
                                        isotp_tx_buffer, sizeof(isotp_tx_buffer),
                                        isotp_rx_buffer, sizeof(isotp_rx_buffer));
    if (iso_res == ISOTP_OK) {
        printf("[ISO-TP] Network layer initialized (0x7DF -> 0x7E8).\n");
    }

    /* 4. Initialize UDS Diagnostic Client */
    uds_client_config_t uds_cfg = {
        .request_can_id     = ISOTP_ID_FUNCTIONAL,
        .response_can_id    = UDS_CAN_ID_ECU_RESP,
        .p2_timeout_us      = UDS_DEFAULT_P2_TIMEOUT_US,
        .p2_star_timeout_us = UDS_DEFAULT_P2_STAR_TIMEOUT_US
    };
    uds_status_t uds_res = uds_client_init(&uds_client, &uds_cfg, &isotp_link);
    if (uds_res == UDS_STATUS_OK) {
        printf("[UDS] Diagnostic client initialized (Mode 0: Standard OBD-II).\n");
    }

    /* 5. Initialize Native TWAI CAN Driver on GPIO 4(TX)/5(RX) at 500 kbps */
    init_twai_driver();

    /* 6. Initialize Pure C NimBLE GATT Server */
    if (ble_server_init()) {
        printf("[BLE] GATT Server active: 0xA701, 0xA702, 0xA703, 0xA704.\n");
    } else {
        printf("[BLE] Failed to initialize BLE GATT server!\n");
    }

    diag_log("[MODE] Active: MODE %u (%s)", (unsigned)s_diag_mode, get_mode_name(s_diag_mode));
}

void hud_loop(void) {
    /* 1. Receive incoming raw CAN frames from TWAI hardware buffer */
    poll_can_rx();
    uint64_t now_us = get_time_us();
    uint32_t now_ms = (uint32_t)(now_us / 1000U);

    /* 2. Poll ISO-TP network layer (FSM transmission / reception tick) */
    isotp_poll(&isotp_link, now_us, on_can_send, NULL);

    /* 3. Centralized ISO-TP payload dispatch & UDS Client tick */
    if (s_diag_mode == BLE_DIAG_MODE_UDS_EXTENDED || s_diag_mode == BLE_DIAG_MODE_UDS_DEFAULT) {
        uds_client_poll(&uds_client, now_us);

        /* The BLE command handler owns the result of its in-flight request. */
        uds_client_state_t cstate = uds_client_get_state(&uds_client);
        if (s_cmd_state != CMD_EXEC_RUNNING && cstate == UDS_CLIENT_STATE_RESP_RECEIVED) {
            const vehicle_telemetry_t *t = uds_client_get_telemetry(&uds_client);
            if (uds_client.active_did == UDS_DID_OIL_TEMP && t &&
                t->valid_flags[UDS_TELEM_IDX_OIL_TEMP] &&
                t->last_update_ms[UDS_TELEM_IDX_OIL_TEMP] == now_ms) {
                oil_observer_feed_physical_uds(&s_oil_observer, t->oil_temp_c, now_ms);
            }
            diag_log("[UDS RX] Request completed OK");
            uds_client_reset(&uds_client);
        } else if (s_cmd_state != CMD_EXEC_RUNNING && cstate == UDS_CLIENT_STATE_ERROR) {
            uds_status_t ustatus = uds_client_get_status(&uds_client);
            uint8_t unrc = uds_client_get_last_nrc(&uds_client);
            diag_log("[UDS ERR] Request failed (Status: %d, NRC: 0x%02X)", (int)ustatus, (unsigned)unrc);
            uds_client_reset(&uds_client);
        }
    }

    /* 4. Execute Periodic Time Step for EA211 CWVA Thermodynamic Oil Observer */
    static uint32_t last_oil_observer_tick_ms = 0;
    if (now_ms - last_oil_observer_tick_ms >= 100) {
        uint32_t dt_ms = (last_oil_observer_tick_ms == 0) ? 100 : (now_ms - last_oil_observer_tick_ms);
        last_oil_observer_tick_ms = now_ms;

        int16_t cur_coolant = 90;
        uint16_t cur_rpm = 850;
        uint8_t cur_speed = 0;
        int16_t cur_air = 20;

        if (s_diag_mode == BLE_DIAG_MODE_OBD2_STD) {
            if (s_obd_has_coolant) cur_coolant = s_obd_coolant_c;
            if (s_obd_has_rpm)     cur_rpm = s_obd_rpm;
            if (s_obd_has_speed)   cur_speed = (uint8_t)s_obd_speed_kmh;
            if (s_obd_has_iat)     cur_air = (int16_t)s_obd_iat_c;
        } else {
            const vehicle_telemetry_t *t = uds_client_get_telemetry(&uds_client);
            if (t) {
                if (t->valid_flags[UDS_TELEM_IDX_COOLANT_TEMP]) cur_coolant = t->coolant_temp_c;
                if (t->valid_flags[UDS_TELEM_IDX_INTAKE_TEMP])  cur_air = (int16_t)t->intake_temp_c;
            }
        }

        oil_observer_inputs_t obs_inputs = {
            .t_coolant_c = cur_coolant,
            .rpm         = cur_rpm,
            .speed_kmh   = cur_speed,
            .t_air_c     = cur_air
        };
        oil_observer_update(&s_oil_observer, &s_oil_cfg, &obs_inputs, dt_ms, now_ms);
    }

    /* 5. Process Incoming BLE Commands (Clear DTC, Mode Switch, Ping) */
    if (s_cmd_state == CMD_EXEC_IDLE) {
        if (ble_server_dequeue_command(&s_active_cmd)) {
            if (s_active_cmd.command_id == BLE_CMD_ID_SET_DIAG_MODE) {
                /* Dynamic Mode Switch without reboot */
                uint8_t requested_mode = s_active_cmd.param_high;
                if (requested_mode <= BLE_DIAG_MODE_PASSIVE_SNIFF) {
                    s_diag_mode = requested_mode;
                    s_vehicle_aux = (vehicle_aux_t){0};
                    s_obd_battery_mv = 0;
                    s_uds_extended_session_active = false;
                    s_obd_state = OBD_STATE_IDLE;
                    s_cmd_state = CMD_EXEC_IDLE;
                    s_sniff_count = 0;

                    isotp_reset(&isotp_link);
                    uds_client_reset(&uds_client);

                    if (s_diag_mode == BLE_DIAG_MODE_OBD2_STD) {
                        isotp_link.tx_id = ISOTP_ID_FUNCTIONAL; /* 0x7DF */
                        isotp_link.rx_id = UDS_CAN_ID_ECU_RESP; /* 0x7E8 */
                        uds_client.config.request_can_id = ISOTP_ID_FUNCTIONAL;
                    } else {
                        isotp_link.tx_id = UDS_CAN_ID_TESTER_REQ; /* 0x7E0 */
                        isotp_link.rx_id = UDS_CAN_ID_ECU_RESP;   /* 0x7E8 */
                        uds_client.config.request_can_id = UDS_CAN_ID_TESTER_REQ;
                    }

                    diag_log("[MODE] Active: MODE %u (%s)", (unsigned)s_diag_mode, get_mode_name(s_diag_mode));

                    ble_command_response_t resp = {
                        .command_id = BLE_CMD_ID_SET_DIAG_MODE,
                        .status = BLE_CMD_STATUS_SUCCESS,
                        .error_code = 0,
                        .reserved = s_diag_mode
                    };
                    ble_server_notify_command_response(&resp);
                } else {
                    diag_log("[MODE] Invalid mode requested: %u", (unsigned)requested_mode);
                    ble_command_response_t resp = {
                        .command_id = BLE_CMD_ID_SET_DIAG_MODE,
                        .status = BLE_CMD_STATUS_INVALID_PARAM,
                        .error_code = 0,
                        .reserved = requested_mode
                    };
                    ble_server_notify_command_response(&resp);
                }
            } else if (s_active_cmd.command_id == BLE_CMD_ID_CLEAR_DTC) {
                if (s_diag_mode == BLE_DIAG_MODE_PASSIVE_SNIFF) {
                    diag_log("[DTC] Clear DTC rejected in Passive Sniffer mode (TX disabled)");
                    ble_command_response_t resp = {
                        .command_id = BLE_CMD_ID_CLEAR_DTC,
                        .status = BLE_CMD_STATUS_ERR_TRANSPORT,
                        .error_code = 0,
                        .reserved = 0
                    };
                    ble_server_notify_command_response(&resp);
                } else if (s_diag_mode == BLE_DIAG_MODE_OBD2_STD) {
                    /* SAE J1979 Mode 04: Clear/Reset Emission-Related Diagnostic Information */
                    diag_log("[OBD TX] 0x7DF Mode 04 Clear DTC request broadcast");
                    uint8_t clr_req[1] = {0x04};
                    isotp_send(&isotp_link, clr_req, 1);
                    s_cmd_state = CMD_EXEC_RUNNING;
                    s_cmd_start_ms = now_ms;
                } else {
                    /* UDS Service 0x14 ClearDiagnosticInformation (0xFFFFFF) */
                    diag_log("[BLE] Clear DTC command received, waiting for UDS client IDLE...");
                    s_cmd_state = CMD_EXEC_WAIT_CLIENT_IDLE;
                    s_cmd_start_ms = now_ms;
                }
            } else if (s_active_cmd.command_id == BLE_CMD_ID_PING) {
                ble_command_response_t resp = {
                    .command_id = BLE_CMD_ID_PING,
                    .status = BLE_CMD_STATUS_SUCCESS,
                    .error_code = 0,
                    .reserved = 0
                };
                ble_server_notify_command_response(&resp);
            } else {
                ble_command_response_t resp = {
                    .command_id = s_active_cmd.command_id,
                    .status = BLE_CMD_STATUS_INVALID_PARAM,
                    .error_code = 0,
                    .reserved = 0
                };
                ble_server_notify_command_response(&resp);
            }
        }
    } else if (s_cmd_state == CMD_EXEC_WAIT_CLIENT_IDLE) {
        if (uds_client_get_state(&uds_client) == UDS_CLIENT_STATE_IDLE) {
            uint32_t group_mask = ((uint32_t)s_active_cmd.param_high << 16) |
                                  ((uint32_t)s_active_cmd.param_mid << 8) |
                                  (uint32_t)s_active_cmd.param_low;
            if (group_mask == 0) {
                group_mask = UDS_CLEAR_DTC_ALL_GROUPS; /* 0xFFFFFF */
            }
            diag_log("[UDS TX] 0x7E0 Service 0x14 Clear DTC (group mask: 0x%06X)...", (unsigned)group_mask);
            uds_status_t res = uds_client_request_clear_dtc(&uds_client, group_mask, now_us);
            if (res == UDS_STATUS_OK) {
                s_cmd_state = CMD_EXEC_RUNNING;
                s_cmd_start_ms = now_ms;
            } else {
                ble_command_response_t resp = {
                    .command_id = BLE_CMD_ID_CLEAR_DTC,
                    .status = (res == UDS_STATUS_BUSY) ? (uint8_t)BLE_CMD_STATUS_BUSY : (uint8_t)BLE_CMD_STATUS_ERR_TRANSPORT,
                    .error_code = 0,
                    .reserved = 0
                };
                ble_server_notify_command_response(&resp);
                s_cmd_state = CMD_EXEC_IDLE;
            }
        } else if (now_ms - s_cmd_start_ms > 500) {
            diag_log("[UDS] Clear DTC aborted: client busy timeout!");
            ble_command_response_t resp = {
                .command_id = BLE_CMD_ID_CLEAR_DTC,
                .status = BLE_CMD_STATUS_TIMEOUT,
                .error_code = 0,
                .reserved = 0
            };
            ble_server_notify_command_response(&resp);
            s_cmd_state = CMD_EXEC_IDLE;
        }
    } else if (s_cmd_state == CMD_EXEC_RUNNING) {
        if (s_diag_mode == BLE_DIAG_MODE_OBD2_STD) {
            if (isotp_has_rx_data(&isotp_link)) {
                uint8_t rx_data[16];
                uint16_t rx_len = isotp_receive(&isotp_link, rx_data, sizeof(rx_data));
                if (rx_len >= 1 && rx_data[0] == 0x44) {
                    diag_log("[OBD RX] Mode 04 Clear DTC COMPLETED (0x44 OK)");
                    ble_command_response_t resp = {
                        .command_id = BLE_CMD_ID_CLEAR_DTC,
                        .status = BLE_CMD_STATUS_SUCCESS,
                        .error_code = 0,
                        .reserved = 0
                    };
                    ble_server_notify_command_response(&resp);
                    s_cmd_state = CMD_EXEC_IDLE;
                } else if (rx_len >= 3 && rx_data[0] == 0x7F) {
                    /* Bug Fix: Safe array bounds check rx_len >= 3 before accessing rx_data[2] */
                    diag_log("[OBD NRC] Clear DTC rejected NRC: 0x%02X", rx_data[2]);
                    ble_command_response_t resp = {
                        .command_id = BLE_CMD_ID_CLEAR_DTC,
                        .status = BLE_CMD_STATUS_FAILED_NRC,
                        .error_code = rx_data[2],
                        .reserved = 0
                    };
                    ble_server_notify_command_response(&resp);
                    s_cmd_state = CMD_EXEC_IDLE;
                } else if (rx_len > 0 && rx_data[0] == 0x7F) {
                    diag_log("[OBD NRC] Clear DTC rejected (malformed NRC length: %u)", (unsigned)rx_len);
                    ble_command_response_t resp = {
                        .command_id = BLE_CMD_ID_CLEAR_DTC,
                        .status = BLE_CMD_STATUS_FAILED_NRC,
                        .error_code = 0,
                        .reserved = 0
                    };
                    ble_server_notify_command_response(&resp);
                    s_cmd_state = CMD_EXEC_IDLE;
                }
            } else if (now_ms - s_cmd_start_ms > 2000) {
                diag_log("[TIMEOUT] Mode 04 Clear DTC timeout!");
                ble_command_response_t resp = {
                    .command_id = BLE_CMD_ID_CLEAR_DTC,
                    .status = BLE_CMD_STATUS_TIMEOUT,
                    .error_code = 0,
                    .reserved = 0
                };
                ble_server_notify_command_response(&resp);
                s_cmd_state = CMD_EXEC_IDLE;
            }
        } else {
            /* Mode 1 & 2: Awaiting UDS Service 0x14 response */
            uds_client_state_t client_state = uds_client_get_state(&uds_client);
            if (client_state == UDS_CLIENT_STATE_RESP_RECEIVED) {
                diag_log("[UDS RX] Service 0x14 Clear DTC COMPLETED (0x54 OK)");
                ble_command_response_t resp = {
                    .command_id = BLE_CMD_ID_CLEAR_DTC,
                    .status = BLE_CMD_STATUS_SUCCESS,
                    .error_code = 0,
                    .reserved = 0
                };
                ble_server_notify_command_response(&resp);
                uds_client_reset(&uds_client);
                s_cmd_state = CMD_EXEC_IDLE;
            } else if (client_state == UDS_CLIENT_STATE_ERROR) {
                uds_status_t status = uds_client_get_status(&uds_client);
                uint8_t nrc = uds_client_get_last_nrc(&uds_client);
                diag_log("[UDS NRC] Service 0x14 Clear DTC FAILED (Status: %d, NRC: 0x%02X)", (int)status, (unsigned)nrc);
                uint8_t ble_status = BLE_CMD_STATUS_ERR_TRANSPORT;
                if (nrc != 0) {
                    ble_status = BLE_CMD_STATUS_FAILED_NRC;
                } else if (status == UDS_STATUS_TIMEOUT) {
                    ble_status = BLE_CMD_STATUS_TIMEOUT;
                }
                ble_command_response_t resp = {
                    .command_id = BLE_CMD_ID_CLEAR_DTC,
                    .status = ble_status,
                    .error_code = nrc,
                    .reserved = 0
                };
                ble_server_notify_command_response(&resp);
                uds_client_reset(&uds_client);
                s_cmd_state = CMD_EXEC_IDLE;
            } else if (now_ms - s_cmd_start_ms > 3000) {
                diag_log("[TIMEOUT] Service 0x14 Clear DTC TIMEOUT!");
                ble_command_response_t resp = {
                    .command_id = BLE_CMD_ID_CLEAR_DTC,
                    .status = BLE_CMD_STATUS_TIMEOUT,
                    .error_code = 0,
                    .reserved = 0
                };
                ble_server_notify_command_response(&resp);
                uds_client_reset(&uds_client);
                s_cmd_state = CMD_EXEC_IDLE;
            }
        }
    }

    /* 6. Process OLED HUD Slot Configuration Updates from BLE (0xA702) */
    ble_slot_config_packet_t new_slots;
    if (ble_server_pop_slot_config(&new_slots)) {
        memcpy(active_slots, new_slots.slots, BLE_SLOT_COUNT);
        bool has_oil = is_oil_temp_needed();

        printf("[MAIN] OLED slot configuration updated: [0x%02X, 0x%02X, 0x%02X, 0x%02X]\n",
               active_slots[0], active_slots[1], active_slots[2], active_slots[3]);

        if (has_oil) {
            s_trigger_immediate_oil_poll = true;
            diag_log("[OIL] Oil window selected in slots! Triggering immediate UDS poll cycle.");
        }
    }

    /* 7. Diagnostic Polling Cycles per Mode */
    static uint32_t last_req_ms = 0;
    static uint8_t  poll_step = 0;

    if (s_cmd_state == CMD_EXEC_IDLE) {
        if (s_diag_mode == BLE_DIAG_MODE_OBD2_STD) {
            /* --- MODE 0: Standard OBD-II 0x7DF Polling + Demand-Driven UDS Oil Poll --- */
            if (s_oil_poll_state != OIL_POLL_IDLE) {
                if (!is_oil_temp_needed() && s_oil_poll_state != OIL_POLL_WAIT_CLOSE) {
                    diag_log("[OIL] Oil window no longer active, aborting poll and closing session");
                    uint8_t close_sess[2] = {0x10, 0x01};
                    isotp_send(&isotp_link, close_sess, 2);
                    s_oil_poll_state = OIL_POLL_WAIT_CLOSE;
                    s_oil_state_start_ms = now_ms;
                } else if (s_oil_poll_state == OIL_POLL_WAIT_SESSION) {
                    if (isotp_has_rx_data(&isotp_link)) {
                        uint8_t rx_sess[16];
                        uint16_t rx_len = isotp_receive(&isotp_link, rx_sess, sizeof(rx_sess));
                        if (rx_len >= 2 && rx_sess[0] == 0x50 && rx_sess[1] == 0x03) {
                            diag_log("[OIL] Extended Session ACTIVE, requesting DID 0x202F...");
                            uint8_t q_oil[3] = {0x22, 0x20, 0x2F};
                            isotp_send(&isotp_link, q_oil, 3);
                            s_oil_poll_state = OIL_POLL_WAIT_DID;
                            s_oil_state_start_ms = now_ms;
                        } else {
                            diag_log("[OIL] Session open rejected (0x%02X), returning to 0x7DF OBD", rx_sess[0]);
                            isotp_link.tx_id = ISOTP_ID_FUNCTIONAL;
                            s_oil_poll_state = OIL_POLL_IDLE;
                            s_last_oil_poll_ms = now_ms;
                        }
                    } else if (now_ms - s_oil_state_start_ms > 400) {
                        diag_log("[OIL] Session open timeout, returning to 0x7DF OBD");
                        isotp_link.tx_id = ISOTP_ID_FUNCTIONAL;
                        s_oil_poll_state = OIL_POLL_IDLE;
                        s_last_oil_poll_ms = now_ms;
                    }
                } else if (s_oil_poll_state == OIL_POLL_WAIT_DID) {
                    if (isotp_has_rx_data(&isotp_link)) {
                        uint8_t rx_did[32];
                        uint16_t rx_len = isotp_receive(&isotp_link, rx_did, sizeof(rx_did));
                        if (rx_len >= 5 && rx_did[0] == 0x62 && rx_did[1] == 0x20 && rx_did[2] == 0x2F) {
                            int16_t phys_oil = (int16_t)(((uint16_t)rx_did[3] << 8) | rx_did[4]) - 40;
                            oil_observer_feed_physical_uds(&s_oil_observer, phys_oil, now_ms);
                            diag_log("[OIL] Real Oil Temp received: %d C! Closing session...", (int)phys_oil);
                        } else if (rx_len >= 4 && rx_did[0] == 0x62 && rx_did[1] == 0x20 && rx_did[2] == 0x2F) {
                            int16_t phys_oil = (int16_t)rx_did[3] - 40;
                            oil_observer_feed_physical_uds(&s_oil_observer, phys_oil, now_ms);
                            diag_log("[OIL] Real Oil Temp received: %d C! Closing session...", (int)phys_oil);
                        } else if (rx_len >= 3 && rx_did[0] == 0x7F) {
                            diag_log("[OIL] DID 0x202F rejected (NRC: 0x%02X), closing session...", (unsigned)rx_did[2]);
                        } else {
                            diag_log("[OIL] DID 0x202F response: 0x%02X 0x%02X, closing session...", rx_did[0], rx_did[1]);
                        }
                        /* Close session by returning to Default Session 0x10 0x01 */
                        uint8_t close_sess[2] = {0x10, 0x01};
                        isotp_send(&isotp_link, close_sess, 2);
                        s_oil_poll_state = OIL_POLL_WAIT_CLOSE;
                        s_oil_state_start_ms = now_ms;
                    } else if (now_ms - s_oil_state_start_ms > 400) {
                        diag_log("[OIL] Read DID timeout, closing session...");
                        uint8_t close_sess[2] = {0x10, 0x01};
                        isotp_send(&isotp_link, close_sess, 2);
                        s_oil_poll_state = OIL_POLL_WAIT_CLOSE;
                        s_oil_state_start_ms = now_ms;
                    }
                } else if (s_oil_poll_state == OIL_POLL_WAIT_CLOSE) {
                    if (isotp_has_rx_data(&isotp_link) || now_ms - s_oil_state_start_ms > 200) {
                        if (isotp_has_rx_data(&isotp_link)) {
                            uint8_t dummy[16];
                            isotp_receive(&isotp_link, dummy, sizeof(dummy));
                        }
                        diag_log("[OIL] Session closed cleanly, resuming 0x7DF OBD-II loop.");
                        isotp_link.tx_id = ISOTP_ID_FUNCTIONAL; /* 0x7DF */
                        isotp_reset(&isotp_link);
                        s_oil_poll_state = OIL_POLL_IDLE;
                        s_last_oil_poll_ms = now_ms;
                        s_obd_state = OBD_STATE_IDLE;
                    }
                }
            } else {
                /* Check whether to trigger demand-driven oil poll */
                bool need_oil = is_oil_temp_needed();
                bool trigger_oil = need_oil && (s_trigger_immediate_oil_poll ||
                                               (s_last_oil_poll_ms == 0 && now_ms > 3000) ||
                                               (now_ms - s_last_oil_poll_ms >= 30000));

                if (trigger_oil && s_obd_state == OBD_STATE_IDLE) {
                    s_trigger_immediate_oil_poll = false;
                    diag_log("[OIL] Oil window active! Opening 0x7E0 Extended Session for DID 0x202F...");
                    isotp_reset(&isotp_link);
                    isotp_link.tx_id = UDS_CAN_ID_TESTER_REQ; /* 0x7E0 */
                    uint8_t sess_req[2] = {0x10, 0x03};
                    isotp_send(&isotp_link, sess_req, 2);
                    s_oil_poll_state = OIL_POLL_WAIT_SESSION;
                    s_oil_state_start_ms = now_ms;
                    s_last_oil_poll_ms = now_ms;
                } else {
                    /* High-speed SAE J1979 OBD-II PID cycle on 0x7DF */
                    if (isotp_has_rx_data(&isotp_link)) {
                        uint8_t rx_payload[32];
                        uint16_t rx_len = isotp_receive(&isotp_link, rx_payload, sizeof(rx_payload));
                        if (rx_len >= 2 && rx_payload[0] == 0x41) {
                            uint8_t pid = rx_payload[1];
                            if (pid == 0x0C && rx_len >= 4) {
                                s_obd_rpm = ((uint16_t)rx_payload[2] * 256 + rx_payload[3]) / 4;
                                s_obd_has_rpm = true;
                                diag_log("[OBD RX] PID 0x0C (RPM): %u rpm", (unsigned)s_obd_rpm);
                            } else if (pid == 0x05 && rx_len >= 3) {
                                s_obd_coolant_c = (int16_t)rx_payload[2] - 40;
                                s_obd_has_coolant = true;
                                diag_log("[OBD RX] PID 0x05 (Coolant): %d C", (int)s_obd_coolant_c);
                            } else if (pid == 0x0D && rx_len >= 3) {
                                s_obd_speed_kmh = (uint16_t)rx_payload[2];
                                s_obd_has_speed = true;
                                diag_log("[OBD RX] PID 0x0D (Speed): %u km/h", (unsigned)s_obd_speed_kmh);
                            } else if (pid == 0x0F && rx_len >= 3) {
                                s_obd_iat_c = (int8_t)rx_payload[2] - 40;
                                s_obd_has_iat = true;
                                diag_log("[OBD RX] PID 0x0F (IAT): %d C", (int)s_obd_iat_c);
                            } else if (pid == 0x42 && s_obd_state == OBD_STATE_AWAIT_RESP &&
                                       s_obd_active_pid == pid &&
                                       vehicle_aux_decode_obd_voltage(rx_payload, rx_len, &s_obd_battery_mv)) {
                                s_obd_battery_ms = now_ms;
                            }
                        } else if (rx_len >= 3 && rx_payload[0] == 0x7F) {
                            diag_log("[OBD NRC] PID 0x%02X NRC: 0x%02X", rx_payload[1], rx_payload[2]);
                        }
                        s_obd_state = OBD_STATE_IDLE;
                    } else if (s_obd_state == OBD_STATE_AWAIT_RESP && now_ms - s_obd_req_start_ms > 150) {
                        diag_log("[TIMEOUT] OBD-II response timeout for PID 0x%02X", s_obd_active_pid);
                        isotp_reset(&isotp_link);
                        s_obd_state = OBD_STATE_IDLE;
                    }

                    /* Dispatch next PID on 120 ms interval */
                    if (s_obd_state == OBD_STATE_IDLE && now_ms - last_req_ms >= 120) {
                        last_req_ms = now_ms;
                        static const uint8_t pids[] = {0x0C, 0x05, 0x0D, 0x0F, 0x42};
                        uint8_t pid = pids[s_obd_poll_index];
                        s_obd_poll_index = (uint8_t)((s_obd_poll_index + 1) % sizeof(pids));

                        uint8_t q[2] = {0x01, pid};
                        isotp_send(&isotp_link, q, 2);
                        s_obd_active_pid = pid;
                        s_obd_req_start_ms = now_ms;
                        s_obd_state = OBD_STATE_AWAIT_RESP;
                        if (pid != 0x42) {
                            diag_log("[OBD TX] 0x7DF Mode 01 PID 0x%02X (%s)",
                                     pid, (pid==0x0C)?"RPM":(pid==0x05)?"Coolant":(pid==0x0D)?"Speed":"IAT");
                        }
                    }
                }
            }
        } else if (s_diag_mode == BLE_DIAG_MODE_UDS_EXTENDED) {
            /* --- MODE 1: VAG UDS Extended Session (0x10 0x03) --- */
            if (!s_uds_extended_session_active) {
                if (now_ms - last_req_ms >= 600) {
                    last_req_ms = now_ms;
                    diag_log("[UDS TX] 0x7E0 DiagnosticSessionControl(ExtendedSession 0x03)");
                    uint8_t sess_req[2] = {0x10, 0x03};
                    isotp_send(&isotp_link, sess_req, 2);
                }
                if (isotp_has_rx_data(&isotp_link)) {
                    uint8_t rx_data[16];
                    uint16_t rx_len = isotp_receive(&isotp_link, rx_data, sizeof(rx_data));
                    if (rx_len >= 2 && rx_data[0] == 0x50 && rx_data[1] == 0x03) {
                        s_uds_extended_session_active = true;
                        s_last_tester_present_ms = now_ms;
                        diag_log("[UDS RX] 0x7E8 SessionControl (0x50 0x03) Extended Session ACTIVE");
                    }
                }
            } else {
                /* Periodic TesterPresent (0x3E 0x80) every 2000 ms */
                if (now_ms - s_last_tester_present_ms >= 2000) {
                    s_last_tester_present_ms = now_ms;
                    uint8_t tp_req[2] = {0x3E, 0x80};
                    isotp_send(&isotp_link, tp_req, 2);
                    diag_log("[UDS TX] 0x7E0 TesterPresent (0x3E 0x80)");
                }

                /* Cyclic DID polling on 120 ms interval */
                if (now_ms - last_req_ms >= 120 && uds_client_get_state(&uds_client) == UDS_CLIENT_STATE_IDLE) {
                    last_req_ms = now_ms;
                    uint16_t target_did = UDS_DID_OIL_TEMP;
                    switch (poll_step) {
                        case 0: target_did = UDS_DID_OIL_TEMP; poll_step = 1; break;
                        case 1: target_did = UDS_DID_COOLANT_TEMP; poll_step = 2; break;
                        case 2: target_did = UDS_DID_BATTERY_STATUS; poll_step = 3; break;
                        case 3: target_did = UDS_DID_FUEL_LEVEL_LITERS; poll_step = 0; break;
                        default: poll_step = 0; break;
                    }
                    diag_log("[UDS TX] 0x7E0 ReadDID 0x%04X", (unsigned)target_did);
                    uds_client_request_did(&uds_client, target_did, now_us);
                }
            }
        } else if (s_diag_mode == BLE_DIAG_MODE_UDS_DEFAULT) {
            /* --- MODE 2: VAG UDS Default Session (Raw Fallback) --- */
            if (now_ms - last_req_ms >= 120 && uds_client_get_state(&uds_client) == UDS_CLIENT_STATE_IDLE) {
                last_req_ms = now_ms;
                uint16_t target_did = UDS_DID_OIL_TEMP;
                switch (poll_step) {
                    case 0: target_did = UDS_DID_OIL_TEMP; poll_step = 1; break;
                    case 1: target_did = UDS_DID_COOLANT_TEMP; poll_step = 2; break;
                    case 2: target_did = UDS_DID_BATTERY_STATUS; poll_step = 3; break;
                    case 3: target_did = UDS_DID_FUEL_LEVEL_LITERS; poll_step = 0; break;
                    default: poll_step = 0; break;
                }
                diag_log("[UDS TX] 0x7E0 ReadDID 0x%04X (Default Session)", (unsigned)target_did);
                uds_client_request_did(&uds_client, target_did, now_us);
            }
        } else {
            /* --- MODE 3: Passive CAN Sniffer --- */
            /* Frames are captured live in poll_can_rx() */
        }
    }

    if (twai_installed && can_traffic_detected && now_ms - last_rx_frame_time_ms < 1500U &&
        s_cmd_state == CMD_EXEC_IDLE && s_diag_mode != BLE_DIAG_MODE_PASSIVE_SNIFF) {
        can_frame_t request;
        if (vehicle_aux_next_request(&s_vehicle_aux, now_ms, &request)) {
            on_can_send(&request, NULL);
        }
    }

    const bool has_recent_can = can_traffic_detected && now_ms - last_rx_frame_time_ms < 1500U;
    const auxiliary_hud_data_t aux = read_auxiliary_hud(now_ms, has_recent_can);
    static uint32_t last_aux_telem_ms;
    if (now_ms - last_aux_telem_ms >= 1000U) {
        last_aux_telem_ms = now_ms;
        const ble_aux_packet_t packet = ble_aux_encode(aux.valid, aux.atf_c, aux.soc_percent);
        ble_server_notify_auxiliary(&packet);
    }

    /* 8. Live Telemetry Streaming to BLE Client (10 Hz) */
    static uint32_t last_ble_telem_ms = 0;
    static uint16_t ble_telemetry_seq = 0;

    if (now_ms - last_ble_telem_ms >= 100) {
        last_ble_telem_ms = now_ms;

        if (ble_server_is_connected()) {
            const vehicle_telemetry_t *telem = uds_client_get_telemetry(&uds_client);

            ble_telemetry_packet_t pkt;
            memset(&pkt, 0, sizeof(pkt));

            pkt.sequence_id = ble_telemetry_seq++;
            pkt.timestamp_ms = (uint16_t)(now_ms & 0xFFFF);

            if (has_recent_can) {
                pkt.valid_flags = BLE_TELEM_VALID_CAN_CONNECTED;

                if (s_diag_mode == BLE_DIAG_MODE_OBD2_STD) {
                    if (s_obd_has_rpm) {
                        pkt.engine_rpm = s_obd_rpm;
                        pkt.valid_flags |= BLE_TELEM_VALID_ENGINE_RPM;
                    } else {
                        pkt.engine_rpm = 850;
                    }

                    if (s_obd_has_speed) {
                        pkt.vehicle_speed_kmh = (uint8_t)s_obd_speed_kmh;
                        pkt.valid_flags |= BLE_TELEM_VALID_VEHICLE_SPEED;
                    }

                    if (s_obd_has_coolant) {
                        pkt.coolant_temp_c = s_obd_coolant_c;
                        pkt.valid_flags |= BLE_TELEM_VALID_COOLANT_TEMP;
                    } else {
                        pkt.coolant_temp_c = 90;
                    }

                    /* Thermodynamic Oil Temperature Observer output (No coolant mirroring!) */
                    pkt.oil_temp_c = s_oil_observer.output_t_oil_c;
                    pkt.valid_flags |= BLE_TELEM_VALID_OIL_TEMP;

                    if (s_obd_has_iat) {
                        pkt.intake_temp_c = s_obd_iat_c;
                        pkt.valid_flags |= BLE_TELEM_VALID_INTAKE_TEMP;
                    } else {
                        pkt.intake_temp_c = 22;
                    }

                    pkt.fuel_level_01l = 450;
                    pkt.valid_flags |= BLE_TELEM_VALID_FUEL_LEVEL;
                } else if (s_diag_mode == BLE_DIAG_MODE_PASSIVE_SNIFF) {
                    pkt.engine_rpm = 0;
                    pkt.vehicle_speed_kmh = 0;
                    pkt.battery_mv = 12400;
                    pkt.oil_temp_c = 0;
                    pkt.coolant_temp_c = 0;
                    pkt.fuel_level_01l = 0;
                    pkt.intake_temp_c = 0;
                } else {
                    /* UDS Modes 1 and 2 */
                    if (telem && telem->valid_flags[UDS_TELEM_IDX_OIL_TEMP]) {
                        pkt.oil_temp_c = telem->oil_temp_c;
                    } else {
                        pkt.oil_temp_c = s_oil_observer.output_t_oil_c;
                    }
                    pkt.valid_flags |= BLE_TELEM_VALID_OIL_TEMP;

                    if (telem && telem->valid_flags[UDS_TELEM_IDX_COOLANT_TEMP]) {
                        pkt.valid_flags |= BLE_TELEM_VALID_COOLANT_TEMP;
                        pkt.coolant_temp_c = telem->coolant_temp_c;
                    } else {
                        pkt.coolant_temp_c = 90;
                    }

                    if (telem && telem->valid_flags[UDS_TELEM_IDX_FUEL_LEVEL]) {
                        pkt.valid_flags |= BLE_TELEM_VALID_FUEL_LEVEL;
                        pkt.fuel_level_01l = telem->fuel_liters_01l;
                    } else {
                        pkt.fuel_level_01l = 450;
                    }

                    if (telem && telem->valid_flags[UDS_TELEM_IDX_INTAKE_TEMP]) {
                        pkt.valid_flags |= BLE_TELEM_VALID_INTAKE_TEMP;
                        pkt.intake_temp_c = (int8_t)telem->intake_temp_c;
                    } else {
                        pkt.intake_temp_c = 25;
                    }

                    pkt.engine_rpm = 850;
                    pkt.vehicle_speed_kmh = 0;
                    pkt.valid_flags |= (uint8_t)(BLE_TELEM_VALID_ENGINE_RPM | BLE_TELEM_VALID_VEHICLE_SPEED);
                }

                /* Alert Thresholds */
                if (pkt.oil_temp_c > 108) pkt.alert_flags |= BLE_ALERT_FLAG_OIL_HIGH;
                if (pkt.coolant_temp_c > 105) pkt.alert_flags |= BLE_ALERT_FLAG_COOLANT_HIGH;
                if (s_diag_mode != BLE_DIAG_MODE_PASSIVE_SNIFF) {
                    pkt.battery_mv = measured_battery_mv(telem, now_ms);
                    if (pkt.battery_mv != 0) {
                        pkt.valid_flags |= BLE_TELEM_VALID_BATTERY_VOLT;
                        if (pkt.battery_mv < 11900) pkt.alert_flags |= BLE_ALERT_FLAG_BATT_LOW;
                        if (pkt.battery_mv > 15000) pkt.alert_flags |= BLE_ALERT_FLAG_BATT_HIGH;
                    }
                }
                if (pkt.fuel_level_01l < 70) pkt.alert_flags |= BLE_ALERT_FLAG_FUEL_LOW;
                if (pkt.engine_rpm > 5500) pkt.alert_flags |= BLE_ALERT_FLAG_RPM_REDLINE;
            } else {
                pkt.valid_flags = 0;
                pkt.alert_flags = BLE_ALERT_FLAG_COMM_TIMEOUT;
                pkt.battery_mv = 5130;
                pkt.oil_temp_c = 0;
                pkt.coolant_temp_c = 0;
                pkt.engine_rpm = 0;
                pkt.vehicle_speed_kmh = 0;
                pkt.fuel_level_01l = 0;
                pkt.intake_temp_c = 0;
            }

            ble_server_notify_telemetry(&pkt);
        }
    }

    /* 9. Render Telemetry to OLED HUD (10 FPS) with Hot-Plug Protection FSM */
    static uint32_t last_hud_render_ms = 0;
    if (now_ms - last_hud_render_ms >= 100) {
        last_hud_render_ms = now_ms;

        const vehicle_telemetry_t *telem = uds_client_get_telemetry(&uds_client);

        octavia_hud_data_t hud;
        memset(&hud, 0, sizeof(hud));

        if (has_recent_can) {
            hud.can_status = "CAN OK";
            if (s_diag_mode == BLE_DIAG_MODE_OBD2_STD) {
                hud.engine_rpm     = s_obd_has_rpm ? s_obd_rpm : 850;
                hud.speed_kmh      = s_obd_has_speed ? (uint8_t)s_obd_speed_kmh : 0;
                hud.coolant_temp_c = s_obd_has_coolant ? s_obd_coolant_c : 90;
                /* HUD Oil Temperature comes from Thermodynamic Observer (No coolant mirroring!) */
                hud.oil_temp_c     = s_oil_observer.output_t_oil_c;
                hud.fuel_liters    = 45;
            } else {
                hud.oil_temp_c     = (telem && telem->valid_flags[UDS_TELEM_IDX_OIL_TEMP]) ? telem->oil_temp_c : s_oil_observer.output_t_oil_c;
                hud.coolant_temp_c = (telem && telem->valid_flags[UDS_TELEM_IDX_COOLANT_TEMP]) ? telem->coolant_temp_c : 90;
                hud.fuel_liters    = (telem && telem->valid_flags[UDS_TELEM_IDX_FUEL_LEVEL]) ? (uint8_t)(telem->fuel_liters_01l / 10) : 45;
                hud.engine_rpm     = 850;
                hud.speed_kmh      = 0;
            }
            hud.battery_mv     = measured_battery_mv(telem, now_ms);
            hud.warning_active = (hud.oil_temp_c > 108);
            hud.warning_msg    = hud.warning_active ? "OIL OVERHEAT!" : NULL;
        } else {
            hud.can_status     = "NO CAN";
            hud.engine_rpm     = 0;
            hud.oil_temp_c     = 0;
            hud.coolant_temp_c = 0;
            hud.fuel_liters    = 0;
            hud.speed_kmh      = 0;
            hud.warning_active = false;
            hud.warning_msg    = NULL;
        }

        /* OLED standby and reconnect handling */
        static bool oled_online = true;
        static bool oled_sleeping = false;
        static uint32_t last_reconnect_check_ms = 0;

        bool is_active = has_recent_can || ble_server_is_connected();

        if (oled_online) {
            if (!is_active) {
                /* Enter sleep if inactive for >10 seconds to protect OLED against burn-in and save power */
                if (!oled_sleeping && now_ms > 10000 && (now_ms - last_rx_frame_time_ms > 10000)) {
                    ssd1306_clear(&oled_dev);
                    ssd1306_update(&oled_dev);
                    ssd1306_set_display_on(&oled_dev, false);
                    oled_sleeping = true;
                    printf("[OLED] Standby timeout (no CAN/BLE) -> Entering Display Sleep.\n");
                }
            } else {
                /* Wake up display if active */
                if (oled_sleeping) {
                    ssd1306_set_display_on(&oled_dev, true);
                    oled_sleeping = false;
                    printf("[OLED] Activity detected (CAN/BLE) -> Waking up Display.\n");
                }
            }

            if (!oled_sleeping) {
                render_octavia_hud_custom(&oled_dev, &hud, active_slots, telem, &aux);
                if (ssd1306_update(&oled_dev) != SSD1306_OK) {
                    oled_online = false;
                    printf("[OLED] Display unplugged.\n");
                }
            }
        } else {
            if (now_ms - last_reconnect_check_ms >= 300) {
                last_reconnect_check_ms = now_ms;
                /* Probe I2C address 0x3C */
                esp_err_t probe_err = oled_i2c_write(OLED_ADDR, NULL, 0, pdMS_TO_TICKS(10));
                if (probe_err == ESP_OK) {
                    delay_ms(30);
                    ssd1306_init(&oled_dev, OLED_ADDR, esp32_i2c_send, NULL);
                    render_octavia_hud_custom(&oled_dev, &hud, active_slots, telem, &aux);
                    ssd1306_update(&oled_dev);
                    oled_online = true;
                    oled_sleeping = false;
                    printf("[OLED] Display cleanly reconnected via Hot-Plug!\n");
                }
            }
        }
    }
}
