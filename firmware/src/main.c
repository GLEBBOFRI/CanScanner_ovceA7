/* ESP32-C3 display, BLE and CAN diagnostics for the Octavia A7. */

#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdarg.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/twai.h"
#include "driver/i2c.h"
#include "driver/gpio.h"

/* Pure C17 Protocol Stack Headers */
#include "can_frame.h"
#include "isotp.h"
#include "uds_dids.h"
#include "uds_dtc.h"
#include "uds_dids.h"
#include "vehicle_aux.h"
#include "obd_live.h"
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
static uint8_t               s_dtc_tx[4];
static uint8_t               s_dtc_rx[512];
static isotp_link_t          s_dtc_link;
static ble_dtc_request_t     s_dtc_request;
static uint32_t              s_dtc_started_ms, s_dtc_last_read_ms;
static uint32_t              s_dtc_connection;
static bool                  s_dtc_running, s_dtc_pending;
static ssd1306_t             oled_dev;
static oil_observer_state_t  s_oil_observer;
static oil_observer_config_t s_oil_cfg;
static vehicle_aux_t         s_vehicle_aux;

#define ENGINE_SAMPLE_MS 2500U
#define OPTIONAL_SAMPLE_MS 3500U
#define DTC_FIRST_REPLY_MS 600U
#define DTC_TOTAL_MS 6000U
#ifndef CAN_TRACE
#define CAN_TRACE 0
#endif
#ifndef OIL_DEBUG_LOG
#define OIL_DEBUG_LOG 0
#endif

static bool     twai_installed = false;
static bool     can_traffic_detected = false;
static uint32_t last_rx_frame_time_ms = 0;

/* Active Diagnostic Mode (0..3) */
static uint8_t  s_diag_mode = BLE_DIAG_MODE_OBD2_STD;
static bool     s_uds_extended_session_active = false;
static uint32_t s_last_tester_present_ms = 0;
static uint32_t s_sniff_count = 0;
static uint16_t s_last_sniff_id = 0;

static obd_live_t s_engine;
static uint32_t s_last_req_ms;
static uint32_t s_last_engine_reply_ms;
static bool s_engine_replied;
static bool s_waiting_for_pid;
static uint8_t s_requested_pid;
static uint32_t s_request_started_ms;
static bool s_support_backoff;
static uint32_t s_support_failed_ms;

/* 4 Quadrants Configuration for OLED HUD */
static uint8_t active_slots[BLE_SLOT_COUNT] = {
    BLE_SLOT_PARAM_OIL_TEMP,
    BLE_SLOT_PARAM_COOLANT_TEMP,
    BLE_SLOT_PARAM_BATTERY_VOLT,
    BLE_SLOT_PARAM_VEHICLE_SPEED
};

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
    esp_err_t err = oled_i2c_write(addr, data, len, pdMS_TO_TICKS(10));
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
    msg.ss = 1;
    msg.data_length_code = frame->can_dlc;
    memcpy(msg.data, frame->data, frame->can_dlc);

    esp_err_t res = twai_transmit(&msg, 0);
    if (res == ESP_OK && CAN_TRACE) {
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

static uint16_t measured_battery_mv(uint32_t now_ms) {
    int32_t gateway_mv;
    if (vehicle_aux_get(&s_vehicle_aux, VEHICLE_AUX_BATTERY_MV, now_ms, &gateway_mv)) {
        return (uint16_t)gateway_mv;
    }
    return obd_sample_fresh(&s_engine.voltage, now_ms, OPTIONAL_SAMPLE_MS) ?
           (uint16_t)s_engine.voltage.value : 0;
}

/**
 * @brief Receive and filter incoming raw CAN frames from ESP32-C3 TWAI hardware buffer
 */
static void poll_can_rx(uint32_t now_ms) {
    if (!twai_installed) return;

    twai_message_t rx_msg;
    static uint32_t last_sniff_ble_ms = 0;

    for (unsigned received = 0; received < 32 && twai_receive(&rx_msg, 0) == ESP_OK; ++received) {
        /* Drop RTR and 29-bit Extended frames (Low Gateway J533 only has 11-bit standard) */
        if (rx_msg.rtr || rx_msg.extd) {
            continue;
        }

        can_frame_t frame;
        uint32_t id = rx_msg.identifier & 0x7FFU;
        can_frame_init(&frame, id, rx_msg.data, rx_msg.data_length_code, get_time_us());

        can_traffic_detected = true;
        last_rx_frame_time_ms = now_ms;

        const bool aux_reply = vehicle_aux_response_id(id) && frame.can_dlc >= 3 &&
                               (frame.data[0] & 0xF0U) == 0 &&
                               (frame.data[1] == 0x62 || (frame.data[1] == 0x7F && frame.data[2] == 0x22));
        if (s_dtc_running && id == s_dtc_link.rx_id && !aux_reply) {
            isotp_on_can_frame(&s_dtc_link, &frame);
            continue;
        }

        if (s_diag_mode != BLE_DIAG_MODE_PASSIVE_SNIFF && vehicle_aux_response_id(id)) {
            /* Auxiliary traffic can keep the bus online, but cannot refresh engine samples. */
            on_aux_response(&frame, now_ms);
            continue;
        }

        if (s_diag_mode == BLE_DIAG_MODE_PASSIVE_SNIFF) {
            s_sniff_count++;
            s_last_sniff_id = (uint16_t)id;
            char hex[32];
            hex[0] = '\0';
            int off = 0;
            for (uint8_t i = 0; i < frame.can_dlc && off < 28; i++) {
                off += snprintf(hex + off, sizeof(hex) - off, "%02X ", frame.data[i]);
            }
            if (now_ms - last_sniff_ble_ms >= 40) {
                last_sniff_ble_ms = now_ms;
                char buf[80];
                snprintf(buf, sizeof(buf), "[SNIFF] 0x%03X DLC:%d [%s]\n", (unsigned)s_last_sniff_id, frame.can_dlc, hex);
                diag_log("%s", buf);
            }
            continue;
        }

        /* Diagnostic response logging (0x7E8 response or functional 0x7DF) */
        if (CAN_TRACE && (id == UDS_CAN_ID_ECU_RESP || id == ISOTP_ID_FUNCTIONAL)) {
            char hex[32];
            hex[0] = '\0';
            int off = 0;
            for (uint8_t i = 0; i < frame.can_dlc && off < 28; i++) {
                off += snprintf(hex + off, sizeof(hex) - off, "%02X ", frame.data[i]);
            }
            diag_log("[CAN RX] 0x%03X DLC:%d [%s]", (unsigned)id, frame.can_dlc, hex);
        }

        /* Engine PIDs, support maps and session replies fit in one frame. */
        if (frame.can_dlc > 0 && (frame.data[0] & 0xF0U) == 0) {
            isotp_on_can_frame(&isotp_link, &frame);
        }
    }
}

/**
 * @brief Initialize Native ESP-IDF TWAI CAN Driver on GPIO 4(TX) / 5(RX) at 500 kbps
 */
static bool init_twai_driver(bool listen_only) {
    const twai_mode_t mode = listen_only ? TWAI_MODE_LISTEN_ONLY : TWAI_MODE_NORMAL;
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, mode);
    g_config.rx_queue_len = 32;
    g_config.tx_queue_len = 4;
    g_config.alerts_enabled = TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED;

    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
        printf("[TWAI] Driver install failed!\n");
        return false;
    }

    if (twai_start() != ESP_OK) {
        twai_driver_uninstall();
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
    const bool live = can_online && s_diag_mode != BLE_DIAG_MODE_PASSIVE_SNIFF;
    bool atf_fresh;
    if (vehicle_aux_last_atf(&s_vehicle_aux, now_ms, &aux.atf_c, &atf_fresh)) {
        aux.valid |= BLE_AUX_VALID_ATF;
    }
    if (!live || !atf_fresh) aux.valid |= BLE_AUX_ATF_OUTDATED;
    int32_t value;
    if (live && vehicle_aux_get(&s_vehicle_aux, VEHICLE_AUX_SOC, now_ms, &value)) {
        aux.valid |= BLE_AUX_VALID_SOC;
        aux.soc_percent = (uint8_t)value;
    }
    return aux;
}

static void render_quadrant(ssd1306_t *dev, int center_x, int label_y, int value_y,
                            uint8_t param_id, const octavia_hud_data_t *hud,
                            const ble_telemetry_packet_t *pkt, const auxiliary_hud_data_t *aux) {
    char val_buf[16];
    const char *label = "--";
    snprintf(val_buf, sizeof(val_buf), "--");

    switch (param_id) {
        case BLE_SLOT_PARAM_OIL_TEMP:
            label = "OIL";
            if (pkt) {
                switch (pkt->reserved) {
                    case OIL_SOURCE_ECU: label = "OIL ECU"; break;
                    case OIL_SOURCE_ESTIMATE_STARTING: label = "OIL EST*"; break;
                    case OIL_SOURCE_ESTIMATE:
                    case OIL_SOURCE_ESTIMATE_LIMITED: label = "OIL EST"; break;
                }
            }
            if (pkt && !(pkt->valid_flags & BLE_TELEM_VALID_OIL_TEMP)) break;
            snprintf(val_buf, sizeof(val_buf), "%d C", (int)hud->oil_temp_c);
            break;
        case BLE_SLOT_PARAM_COOLANT_TEMP:
            label = "ECT";
            if (pkt && !(pkt->valid_flags & BLE_TELEM_VALID_COOLANT_TEMP)) break;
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
            if (pkt && !(pkt->valid_flags & BLE_TELEM_VALID_FUEL_LEVEL)) break;
            snprintf(val_buf, sizeof(val_buf), "%uL", (unsigned)hud->fuel_liters);
            break;
        case BLE_SLOT_PARAM_INTAKE_TEMP:
            label = "IAT";
            if (pkt && !(pkt->valid_flags & BLE_TELEM_VALID_INTAKE_TEMP)) break;
            snprintf(val_buf, sizeof(val_buf), "%d C", pkt ? (int)pkt->intake_temp_c : 0);
            break;
        case BLE_SLOT_PARAM_VEHICLE_SPEED:
            label = "SPD";
            if (pkt && !(pkt->valid_flags & BLE_TELEM_VALID_VEHICLE_SPEED)) break;
            snprintf(val_buf, sizeof(val_buf), "%ukm", (unsigned)hud->speed_kmh);
            break;
        case BLE_SLOT_PARAM_ENGINE_RPM_100:
            label = "RPM";
            if (pkt && !(pkt->valid_flags & BLE_TELEM_VALID_ENGINE_RPM)) break;
            snprintf(val_buf, sizeof(val_buf), "%u", (unsigned)(hud->engine_rpm / 100));
            break;
        case BLE_SLOT_PARAM_ATF_TEMP:
            label = "ATF";
            if (!aux || (aux->valid & BLE_AUX_ATF_OUTDATED)) {
                label = "OUTDATED";
                if (aux && (aux->valid & BLE_AUX_VALID_ATF)) {
                    snprintf(val_buf, sizeof(val_buf), "ATF %d C", (int)aux->atf_c);
                } else {
                    label = "ATF";
                    snprintf(val_buf, sizeof(val_buf), "OUTDATED");
                }
            } else if (aux->valid & BLE_AUX_VALID_ATF) {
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
                                      const uint8_t slots[BLE_SLOT_COUNT], const ble_telemetry_packet_t *pkt,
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
    render_quadrant(dev, 31, 19, 29, slots[0], hud, pkt, aux); /* Top-Left */
    render_quadrant(dev, 95, 19, 29, slots[1], hud, pkt, aux); /* Top-Right */
    render_quadrant(dev, 31, 42, 52, slots[2], hud, pkt, aux); /* Bottom-Left */
    render_quadrant(dev, 95, 42, 52, slots[3], hud, pkt, aux); /* Bottom-Right */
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
    isotp_init(&s_dtc_link, 0x70E, 0x778, s_dtc_tx, sizeof(s_dtc_tx), s_dtc_rx, sizeof(s_dtc_rx));

    init_twai_driver(false);

    /* 6. Initialize Pure C NimBLE GATT Server */
    if (ble_server_init()) {
        printf("[BLE] GATT Server active: 0xA701, 0xA702, 0xA703, 0xA704.\n");
    } else {
        printf("[BLE] Failed to initialize BLE GATT server!\n");
    }

    diag_log("[MODE] Active: MODE %u (%s)", (unsigned)s_diag_mode, get_mode_name(s_diag_mode));
}

static void reset_engine(void) {
    s_engine = (obd_live_t){0};
    s_engine_replied = false;
    s_waiting_for_pid = false;
    s_support_backoff = false;
    s_uds_extended_session_active = false;
    s_oil_observer.ecu_valid = false;
    s_oil_observer.source = OIL_SOURCE_UNAVAILABLE;
    isotp_reset(&isotp_link);
}

static bool select_mode(uint8_t mode) {
    const bool passive = mode == BLE_DIAG_MODE_PASSIVE_SNIFF;
    const bool was_passive = s_diag_mode == BLE_DIAG_MODE_PASSIVE_SNIFF;
    if (passive != was_passive) {
        if (twai_installed) {
            twai_status_info_t status;
            if (twai_get_status_info(&status) != ESP_OK) return false;
            if (status.state == TWAI_STATE_RUNNING && twai_stop() != ESP_OK) return false;
            if (twai_driver_uninstall() != ESP_OK) return false;
            twai_installed = false;
        }
        if (!init_twai_driver(passive)) {
            init_twai_driver(was_passive);
            return false;
        }
        can_traffic_detected = false;
    }
    if (mode != s_diag_mode) {
        s_diag_mode = mode;
        s_sniff_count = 0;
        vehicle_aux_reset(&s_vehicle_aux);
        reset_engine();
        isotp_link.tx_id = mode == BLE_DIAG_MODE_OBD2_STD ? ISOTP_ID_FUNCTIONAL : UDS_CAN_ID_TESTER_REQ;
    }
    return true;
}

static void process_ble_command(void) {
    ble_command_request_t cmd;
    if (!ble_server_dequeue_command(&cmd)) return;

    ble_command_response_t reply = {
        .command_id = cmd.command_id,
        .status = BLE_CMD_STATUS_INVALID_PARAM,
    };
    switch (cmd.command_id) {
        case BLE_CMD_ID_SET_DIAG_MODE:
            if (s_dtc_running) {
                reply.status = BLE_CMD_STATUS_BUSY;
            } else if (cmd.param_high <= BLE_DIAG_MODE_PASSIVE_SNIFF) {
                reply.status = select_mode(cmd.param_high) ?
                               BLE_CMD_STATUS_SUCCESS : BLE_CMD_STATUS_ERR_TRANSPORT;
                reply.reserved = s_diag_mode;
            }
            break;
        case BLE_CMD_ID_CLEAR_DTC:
            reply.status = BLE_CMD_STATUS_READ_ONLY;
            break;
        case BLE_CMD_ID_PING:
            reply.status = BLE_CMD_STATUS_SUCCESS;
            break;
        default:
            break;
    }
    ble_server_notify_command_response(&reply);
}

static uint16_t dtc_address(uint8_t module) {
    switch (module) {
        case 0x01: return 0x7E0; /* Engine */
        case 0x02: return 0x7E1; /* Transmission */
        case 0x09: return 0x70E; /* J519 central electronics */
        case 0x17: return 0x714; /* Instruments */
        case 0x19: return 0x710; /* Gateway */
        default:   return 0;
    }
}

static void finish_dtc(ble_dtc_report_t *report) {
    s_dtc_running = false;
    isotp_reset(&s_dtc_link);
    ble_server_set_dtc_report(report, s_dtc_connection);
}

static void poll_dtc_reply(uint32_t now_ms, bool can_ready) {
    if (!s_dtc_running) return;
    if (!ble_server_dtc_connection_matches(s_dtc_connection)) {
        s_dtc_running = false;
        isotp_reset(&s_dtc_link);
        return;
    }

    const bool read = s_dtc_request.operation == BLE_CMD_ID_READ_DTC;
    const uint8_t sid = read ? 0x19 : 0x14;
    ble_dtc_report_t report = ble_dtc_result(s_dtc_request, BLE_CMD_STATUS_SUCCESS, 0);
    if (!can_ready) {
        report.bytes[3] = BLE_CMD_STATUS_ERR_TRANSPORT;
    } else if (now_ms - s_dtc_started_ms >= DTC_TOTAL_MS) {
        report.bytes[3] = BLE_CMD_STATUS_TIMEOUT;
    } else if (isotp_has_rx_data(&s_dtc_link)) {
        /* The receive buffer already contains the complete payload. Consume it in place. */
        const uint16_t length = s_dtc_link.rx.received_len;
        const uint8_t *response = s_dtc_link.rx.buf;
        s_dtc_link.rx.has_data = false;
        if (length == 3 && response[0] == 0x7F && response[1] == sid) {
            if (response[2] == 0x78) {
                s_dtc_pending = true;
                return;
            }
            report.bytes[3] = BLE_CMD_STATUS_FAILED_NRC;
            report.bytes[4] = response[2];
        } else if ((read && response[0] == 0x59) || (!read && response[0] == 0x54)) {
            if (read ? !ble_dtc_set_records(&report, response, length) : length != 1) {
                report.bytes[3] = BLE_CMD_STATUS_BAD_RESPONSE;
            } else if (read) {
                s_dtc_last_read_ms = now_ms;
            }
        } else {
            return; /* Another request's response. The overall timeout still applies. */
        }
    } else if (s_dtc_link.rx.status == ISOTP_OVERFLOW || s_dtc_link.rx.status == ISOTP_WRONG_SN ||
               s_dtc_link.rx.status == ISOTP_TIMEOUT) {
        report.bytes[3] = BLE_CMD_STATUS_ERR_TRANSPORT;
    } else if (!s_dtc_pending && s_dtc_link.rx.state != ISOTP_RX_STATE_RECV_CF &&
               now_ms - s_dtc_started_ms >= DTC_FIRST_REPLY_MS) {
        report.bytes[3] = BLE_CMD_STATUS_TIMEOUT;
    } else {
        return;
    }
    finish_dtc(&report);
}

static void start_dtc_request(uint32_t now_ms, bool can_ready) {
    if (s_dtc_running) return;
    ble_dtc_request_t request;
    uint32_t connection;
    if (!ble_server_pop_dtc_request(&request, &connection) || !ble_server_dtc_connection_matches(connection)) return;

    const uint16_t address = dtc_address(request.module);
    const bool clear = request.operation == BLE_CMD_ID_CLEAR_DTC;
    uint8_t status = BLE_CMD_STATUS_INVALID_PARAM;
    if (address && (clear || request.operation == BLE_CMD_ID_READ_DTC)) {
        if (!can_ready || s_diag_mode == BLE_DIAG_MODE_PASSIVE_SNIFF) {
            status = BLE_CMD_STATUS_ERR_TRANSPORT;
        } else if (clear && (request.confirmation != BLE_DTC_CONFIRM_CLEAR ||
                   !ble_server_can_clear_dtc(request.module) || now_ms - s_dtc_last_read_ms > 60000U ||
                   !obd_sample_fresh(&s_engine.rpm, now_ms, ENGINE_SAMPLE_MS) || s_engine.rpm.value != 0 ||
                   !obd_sample_fresh(&s_engine.speed, now_ms, ENGINE_SAMPLE_MS) || s_engine.speed.value != 0)) {
            status = BLE_CMD_STATUS_CONDITIONS;
        } else {
            uint8_t payload[4];
            const uint16_t size = clear ? uds_build_clear_dtc_request(0xFFFFFFU, payload, sizeof(payload)) :
                                          uds_build_read_dtc_request(0xFFU, payload, sizeof(payload));
            isotp_reset(&s_dtc_link);
            s_dtc_link.tx_id = address;
            s_dtc_link.rx_id = address + (address >= 0x7E0 ? 8U : 0x6AU);
            if (isotp_send(&s_dtc_link, payload, size) == ISOTP_OK) {
                s_dtc_running = true;
                s_dtc_pending = false;
                s_dtc_request = request;
                s_dtc_connection = connection;
                s_dtc_started_ms = now_ms;
                status = BLE_CMD_STATUS_BUSY;
                if (request.module == 0x01) {
                    s_waiting_for_pid = false;
                    isotp_reset(&isotp_link);
                }
            } else {
                status = BLE_CMD_STATUS_ERR_TRANSPORT;
            }
        }
    }
    const ble_dtc_report_t report = ble_dtc_result(request, status, 0);
    ble_server_set_dtc_report(&report, connection);
}

static bool read_engine_reply(const uint8_t *response, uint16_t len, bool uds, uint32_t now_ms) {
    if (!obd_live_accept(&s_engine, uds, s_requested_pid, response, len, now_ms)) return false;

    s_engine_replied = true;
    s_last_engine_reply_ms = now_ms;
    if (s_requested_pid == OBD_LIVE_OIL) {
        oil_observer_feed_ecu(&s_oil_observer, (int16_t)s_engine.oil.value, now_ms);
    }
    if ((s_requested_pid & 0x1FU) == 0) {
        diag_log("[ENGINE] %s %02X supported=%08lX", uds ? "DID F4" : "PID",
                 (unsigned)s_requested_pid, (unsigned long)s_engine.supported[s_requested_pid / 32U]);
    }
    return true;
}

static void poll_engine(uint32_t now_ms) {
    const bool uds = s_diag_mode != BLE_DIAG_MODE_OBD2_STD;
    const bool extended = s_diag_mode == BLE_DIAG_MODE_UDS_EXTENDED;
    if (s_engine_replied && now_ms - s_last_engine_reply_ms > 5000U) reset_engine();

    uint8_t response[16];
    const uint16_t len = isotp_receive(&isotp_link, response, sizeof(response));
    if (extended && !s_uds_extended_session_active) {
        if (len >= 2 && response[0] == 0x50 && response[1] == 0x03) {
            s_uds_extended_session_active = true;
            s_last_tester_present_ms = now_ms;
        } else if (now_ms - s_last_req_ms >= 1000U) {
            const uint8_t request[] = {0x10, 0x03};
            if (isotp_send(&isotp_link, request, sizeof(request)) == ISOTP_OK) s_last_req_ms = now_ms;
        }
        return;
    }

    if (s_waiting_for_pid) {
        const bool within_deadline = now_ms - s_request_started_ms < 180U;
        if (len != 0 && within_deadline && read_engine_reply(response, len, uds, now_ms)) {
            s_waiting_for_pid = false;
        } else if (within_deadline && len == 3 && response[0] == 0x7F &&
                   response[1] == (uds ? 0x22 : 0x01) && response[2] != 0x78) {
            if (extended && (response[2] == 0x7E || response[2] == 0x7F)) {
                reset_engine();
                return;
            }
        }
        if (s_waiting_for_pid && now_ms - s_request_started_ms >= 180U) {
            if ((s_requested_pid & 0x1FU) == 0) {
                s_support_backoff = true;
                s_support_failed_ms = now_ms;
            }
            isotp_reset(&isotp_link);
            s_waiting_for_pid = false;
        }
    }

    const bool bus_quiet = !can_traffic_detected || now_ms - last_rx_frame_time_ms >= 1500U;
    const uint32_t interval = !s_engine_replied && now_ms >= 5000U ? (bus_quiet ? 5000U : 400U) : 120U;
    if (s_waiting_for_pid || now_ms - s_last_req_ms < interval) return;
    s_last_req_ms = now_ms;
    if (extended && now_ms - s_last_tester_present_ms >= 2000U) {
        const uint8_t request[] = {0x3E, 0x80};
        if (isotp_send(&isotp_link, request, sizeof(request)) == ISOTP_OK) s_last_tester_present_ms = now_ms;
        return;
    }
    if (s_support_backoff && now_ms - s_support_failed_ms >= 30000U) s_support_backoff = false;
    const uint8_t pid = obd_live_next_pid(&s_engine, !s_support_backoff);
    const uint8_t obd_request[] = {0x01, pid};
    const uint8_t uds_request[] = {0x22, 0xF4, pid};
    if (isotp_send(&isotp_link, uds ? uds_request : obd_request, uds ? sizeof(uds_request) : sizeof(obd_request)) == ISOTP_OK) {
        s_requested_pid = pid;
        s_request_started_ms = now_ms;
        s_waiting_for_pid = true;
    }
}

static void update_oil(uint32_t now_ms) {
    obd_live_expire(&s_engine, now_ms, ENGINE_SAMPLE_MS, OPTIONAL_SAMPLE_MS);
    const oil_observer_inputs_t inputs = {
        .engine_valid = obd_sample_fresh(&s_engine.coolant, now_ms, ENGINE_SAMPLE_MS) &&
                        obd_sample_fresh(&s_engine.rpm, now_ms, ENGINE_SAMPLE_MS),
        .speed_valid = obd_sample_fresh(&s_engine.speed, now_ms, ENGINE_SAMPLE_MS),
        .ambient_valid = obd_sample_fresh(&s_engine.ambient, now_ms, OPTIONAL_SAMPLE_MS),
        .intake_valid = obd_sample_fresh(&s_engine.intake, now_ms, ENGINE_SAMPLE_MS),
        .load_valid = obd_sample_fresh(&s_engine.load, now_ms, OPTIONAL_SAMPLE_MS),
        .coolant_c = (int16_t)s_engine.coolant.value,
        .ambient_c = (int16_t)s_engine.ambient.value,
        .intake_c = (int16_t)s_engine.intake.value,
        .rpm = (uint16_t)s_engine.rpm.value,
        .speed_kmh = (uint8_t)s_engine.speed.value,
        .load_raw = (uint8_t)s_engine.load.value,
    };
    oil_observer_update(&s_oil_observer, &s_oil_cfg, &inputs, now_ms);
    static uint32_t last_log_ms;
    if (OIL_DEBUG_LOG && now_ms - last_log_ms >= 1000U) {
        last_log_ms = now_ms;
        /* Missing input is -999. Source 0 means the output field is absent. */
        printf("OIL,%lu,%d,%d,%d,%d,%d,%d,%u,%d,%d\n", (unsigned long)now_ms,
               s_engine.coolant.valid ? inputs.coolant_c : -999,
               s_engine.rpm.valid ? inputs.rpm : -999,
               inputs.speed_valid ? inputs.speed_kmh : -999,
               inputs.load_valid ? inputs.load_raw : -999,
               inputs.ambient_valid ? inputs.ambient_c : -999,
               inputs.intake_valid ? inputs.intake_c : -999,
               (unsigned)s_oil_observer.source,
               s_oil_observer.source != OIL_SOURCE_UNAVAILABLE ? s_oil_observer.output_c : -999,
               s_oil_observer.initialized ? (int)(10.0f * s_oil_observer.history_half_span_c) : -999);
    }
}

static ble_telemetry_packet_t snapshot(uint32_t now_ms, bool can_online) {
    ble_telemetry_packet_t pkt = { .timestamp_ms = (uint16_t)now_ms };
    if (can_online) pkt.valid_flags = BLE_TELEM_VALID_CAN_CONNECTED;
    else pkt.alert_flags = BLE_ALERT_FLAG_COMM_TIMEOUT;
    if (s_diag_mode == BLE_DIAG_MODE_PASSIVE_SNIFF) return pkt;

    if (obd_sample_fresh(&s_engine.rpm, now_ms, ENGINE_SAMPLE_MS)) {
        pkt.engine_rpm = (uint16_t)s_engine.rpm.value;
        pkt.valid_flags |= BLE_TELEM_VALID_ENGINE_RPM;
        if (pkt.engine_rpm >= 5500) pkt.alert_flags |= BLE_ALERT_FLAG_RPM_REDLINE;
    }
    if (obd_sample_fresh(&s_engine.speed, now_ms, ENGINE_SAMPLE_MS)) {
        pkt.vehicle_speed_kmh = (uint16_t)s_engine.speed.value;
        pkt.valid_flags |= BLE_TELEM_VALID_VEHICLE_SPEED;
    }
    if (obd_sample_fresh(&s_engine.coolant, now_ms, ENGINE_SAMPLE_MS)) {
        pkt.coolant_temp_c = (int16_t)s_engine.coolant.value;
        pkt.valid_flags |= BLE_TELEM_VALID_COOLANT_TEMP;
        if (pkt.coolant_temp_c > 105) pkt.alert_flags |= BLE_ALERT_FLAG_COOLANT_HIGH;
    }
    if (obd_sample_fresh(&s_engine.intake, now_ms, ENGINE_SAMPLE_MS) && s_engine.intake.value <= INT8_MAX) {
        pkt.intake_temp_c = (int8_t)s_engine.intake.value;
        pkt.valid_flags |= BLE_TELEM_VALID_INTAKE_TEMP;
    }
    if (s_oil_observer.source != OIL_SOURCE_UNAVAILABLE) {
        pkt.oil_temp_c = s_oil_observer.output_c;
        pkt.reserved = (uint8_t)s_oil_observer.source;
        pkt.valid_flags |= BLE_TELEM_VALID_OIL_TEMP;
        if (s_oil_observer.source == OIL_SOURCE_ECU && pkt.oil_temp_c > 108) {
            pkt.alert_flags |= BLE_ALERT_FLAG_OIL_HIGH;
        }
    }

    pkt.battery_mv = measured_battery_mv(now_ms);
    if (pkt.battery_mv != 0) {
        pkt.valid_flags |= BLE_TELEM_VALID_BATTERY_VOLT;
        if (pkt.battery_mv < 11900) pkt.alert_flags |= BLE_ALERT_FLAG_BATT_LOW;
        if (pkt.battery_mv > 15000) pkt.alert_flags |= BLE_ALERT_FLAG_BATT_HIGH;
    }
    return pkt;
}

void hud_loop(void) {
    const uint32_t now_ms = get_time_ms();
    static uint32_t last_twai_install_ms;
    if (!twai_installed && now_ms - last_twai_install_ms >= 3000U) {
        last_twai_install_ms = now_ms;
        init_twai_driver(s_diag_mode == BLE_DIAG_MODE_PASSIVE_SNIFF);
    }
    bool can_ready = twai_installed;
    if (twai_installed) {
        uint32_t alerts;
        if (twai_read_alerts(&alerts, 0) == ESP_OK) {
            if (alerts & TWAI_ALERT_BUS_OFF) {
                reset_engine();
                vehicle_aux_reset(&s_vehicle_aux);
                can_traffic_detected = false;
                twai_initiate_recovery();
            }
            if (alerts & TWAI_ALERT_BUS_RECOVERED) twai_start();
        }
        twai_status_info_t status;
        can_ready = twai_get_status_info(&status) == ESP_OK && status.state == TWAI_STATE_RUNNING;
    }
    if (can_ready) {
        poll_can_rx(now_ms);
        isotp_poll(&isotp_link, get_time_us(), on_can_send, NULL);
        if (s_dtc_running && ble_server_dtc_connection_matches(s_dtc_connection)) {
            isotp_poll(&s_dtc_link, get_time_us(), on_can_send, NULL);
        }
    }
    poll_dtc_reply(now_ms, can_ready);
    process_ble_command();
    start_dtc_request(now_ms, can_ready);

    ble_slot_config_packet_t new_slots;
    if (ble_server_pop_slot_config(&new_slots)) memcpy(active_slots, new_slots.slots, BLE_SLOT_COUNT);

    const bool has_recent_can = can_traffic_detected && now_ms - last_rx_frame_time_ms < 1500U;
    if (can_ready && s_diag_mode != BLE_DIAG_MODE_PASSIVE_SNIFF) {
        if (!s_dtc_running || s_dtc_request.module != 0x01) poll_engine(now_ms);
        can_frame_t request;
        if (has_recent_can && vehicle_aux_next_request(&s_vehicle_aux, now_ms, &request)) on_can_send(&request, NULL);
    }
    static uint32_t last_model_tick_ms;
    if (now_ms - last_model_tick_ms >= 200U) {
        last_model_tick_ms = now_ms;
        update_oil(now_ms);
    }

    const auxiliary_hud_data_t aux = read_auxiliary_hud(now_ms, has_recent_can);
    static uint32_t last_aux_telem_ms;
    if (now_ms - last_aux_telem_ms >= 1000U) {
        last_aux_telem_ms = now_ms;
        const ble_aux_packet_t packet = ble_aux_encode(aux.valid, aux.atf_c, aux.soc_percent);
        ble_server_notify_auxiliary(&packet);
    }

    static uint32_t last_hud_render_ms;
    static uint16_t ble_telemetry_seq;
    if (now_ms - last_hud_render_ms >= 100U) {
        last_hud_render_ms = now_ms;
        ble_telemetry_packet_t pkt = snapshot(now_ms, has_recent_can);
        pkt.sequence_id = ble_telemetry_seq++;
        ble_server_notify_telemetry(&pkt);
        const octavia_hud_data_t hud = {
            .oil_temp_c = pkt.oil_temp_c,
            .coolant_temp_c = pkt.coolant_temp_c,
            .battery_mv = pkt.battery_mv,
            .engine_rpm = pkt.engine_rpm,
            .speed_kmh = (uint8_t)pkt.vehicle_speed_kmh,
            .can_status = has_recent_can ? "CAN OK" : "NO CAN",
            .warning_active = (pkt.alert_flags & BLE_ALERT_FLAG_OIL_HIGH) != 0,
            .warning_msg = "OIL HOT (ECU)",
        };

        /* OLED standby and reconnect handling */
        static bool oled_online = true;
        static bool oled_sleeping = false;
        static uint32_t last_reconnect_check_ms = 0;

        bool is_active = has_recent_can || ble_server_is_connected();

        if (oled_online) {
            if (!is_active) {
                /* Enter sleep if inactive for >10 seconds to protect OLED against burn-in and save power */
                if (!oled_sleeping && now_ms > 10000 && (now_ms - last_rx_frame_time_ms > 10000)) {
                    oled_sleeping = ssd1306_set_display_on(&oled_dev, false) == SSD1306_OK;
                    oled_online = oled_sleeping;
                    printf("[OLED] Standby timeout (no CAN/BLE) -> Entering Display Sleep.\n");
                }
            } else {
                /* Wake up display if active */
                if (oled_sleeping) {
                    oled_online = ssd1306_set_display_on(&oled_dev, true) == SSD1306_OK;
                    oled_sleeping = !oled_online;
                    printf("[OLED] Activity detected (CAN/BLE) -> Waking up Display.\n");
                }
            }

            if (oled_online && !oled_sleeping) {
                render_octavia_hud_custom(&oled_dev, &hud, active_slots, &pkt, &aux);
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
                    oled_online = ssd1306_init(&oled_dev, OLED_ADDR, esp32_i2c_send, NULL) == SSD1306_OK;
                    oled_sleeping = false;
                }
            }
        }
    }
    vTaskDelay(1);
}
