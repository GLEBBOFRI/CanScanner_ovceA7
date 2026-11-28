/**
 * @file vcan_cli.c
 * @brief Virtual CAN Bus Command-Line Tool & Telemetry Engine CLI
 *        Škoda Octavia A7 1.6 MPI CWVA (MQB Platform)
 *
 * Provides:
 * - Dump file statistics and unique CAN ID detection
 * - Frame-by-frame replay with inline diagnostic decoding & SSD1306 OLED preview
 * - Interactive Virtual ECU Simulation & parameter polling
 * - Telemetry pipeline (CAN -> ISO-TP -> UDS -> VM -> Display)
 * - DTC scan and clear commands
 *
 * Standard: Pure C17 (-std=c17 -Wall -Wextra -Wpedantic -Werror -O2)
 * Constraints: Zero runtime malloc (no malloc during runtime)
 */

#include "bus/can_frame.h"
#include "sim/can_dump_parser.h"
#include "sim/can_bus_sim.h"
#include "isotp/isotp.h"
#include "uds/uds_client.h"
#include "uds/uds_dids.h"
#include "uds/uds_dtc.h"
#include "uds/uds_nrc.h"
#include "sim/oled_preview.h"
#include "vm/vm.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>

#define CLI_BUFFER_SIZE 512U

/* VM Project Contract Declaration */
static void print_usage(const char *prog_name) {
    printf("=== VAG MQB CAN Bus Simulator (Škoda Octavia A7 1.6 MPI) ===\n");
    printf("Usage: %s <command> [arguments]\n\n", prog_name);
    printf("Commands:\n");
    printf("  stats <dump.log>         - Print frame statistics and unique CAN IDs\n");
    printf("  replay <dump.log>        - Replay dump frame by frame with decode & display\n");
    printf("  ecu                      - Run interactive Octavia A7 ECU simulation\n");
    printf("  pipeline [dump.log]      - Run Telemetry pipeline\n");
    printf("  dtc-scan                 - Read Diagnostic Trouble Codes (Service 0x19)\n");
    printf("  dtc-clear                - Clear Diagnostic Trouble Codes (Service 0x14)\n");
}

static void run_stats(const char *filepath) {
    FILE *stream = fopen(filepath, "r");
    if (!stream) {
        fprintf(stderr, "Error: cannot open dump file '%s'\n", filepath);
        return;
    }

    uint32_t unique_ids[64] = {0};
    uint32_t id_counts[64] = {0};
    size_t unique_count = 0;

    size_t count = 0;
    int status;
    can_frame_t frame;
    while ((status = can_dump_read_frame(stream, &frame)) > 0) {
        ++count;
        uint32_t id = can_frame_get_raw_id(&frame);
        bool found = false;
        for (size_t j = 0; j < unique_count; j++) {
            if (unique_ids[j] == id) {
                id_counts[j]++;
                found = true;
                break;
            }
        }
        if (!found && unique_count < 64) {
            unique_ids[unique_count] = id;
            id_counts[unique_count] = 1;
            unique_count++;
        }
    }

    fclose(stream);
    if (status < 0) {
        fprintf(stderr, "Error reading dump file '%s'\n", filepath);
        return;
    }
    printf("Loaded %zu frames from '%s'\n", count, filepath);
    printf("\nDetected Unique CAN IDs:\n");
    for (size_t j = 0; j < unique_count; j++) {
        const char *desc = "Unknown";
        if (unique_ids[j] == 0x086) desc = "Lenkwinkel (Steering Angle)";
        else if (unique_ids[j] == 0x0FD) desc = "Motor 1 (RPM & Torque)";
        else if (unique_ids[j] == 0x1A0) desc = "ESP (Wheel Speeds)";
        else if (unique_ids[j] == 0x320) desc = "Klima (Climate Status)";
        else if (unique_ids[j] == 0x7E0) desc = "OBD2/UDS Diagnostic Request";
        else if (unique_ids[j] == 0x7E8) desc = "ECU Diagnostic Response";

        printf("  0x%03X: %u frames [%s]\n", unique_ids[j], id_counts[j], desc);
    }

}

static void run_replay(const char *filepath) {
    can_bus_sim_t sim;
    can_bus_sim_init(&sim);
    can_bus_sim_enable_ecu(&sim, false); /* Pure playback without ECU injection */

    int count = can_bus_sim_load_dump(&sim, filepath);
    if (count < 0) {
        fprintf(stderr, "Error loading dump file '%s'\n", filepath);
        return;
    }

    /* Initialize ISO-TP and Display Engine for live decode */
    isotp_link_t replay_link;
    uint8_t tx_buf[64], rx_buf[64];
    isotp_init(&replay_link, 0x7E0, 0x7E8, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));

    ssd1306_t display;
    oled_preview_init(&display);
    display_slots_t slots;
    memset(&slots, 0, sizeof(slots));

    printf("=== Replaying %d frames from dump '%s' ===\n", count, filepath);
    while (can_bus_sim_step_dump(&sim)) {
        can_frame_t frame;
        if (can_bus_sim_recv(&sim, &frame)) {
            char line[128];
            can_frame_to_candump_str(&frame, line, sizeof(line));
            printf("%s", line);

            /* Quick inline decoder for known Octavia frames */
            uint32_t id = can_frame_get_raw_id(&frame);
            if (id == 0x7E8) {
                if (frame.data[1] == 0x41 && frame.data[2] == 0x0C) {
                    uint16_t rpm = (uint16_t)((((uint16_t)frame.data[3] << 8) | frame.data[4]) / 4);
                    printf("  -> [RPM = %u]", rpm);
                } else if (frame.data[1] == 0x41 && frame.data[2] == 0x0D) {
                    printf("  -> [Speed = %u km/h]", frame.data[3]);
                } else if (frame.data[1] == 0x41 && frame.data[2] == 0x05) {
                    printf("  -> [Coolant = %d C]", (int)frame.data[3] - 40);
                } else if (frame.data[1] == 0x62 && frame.data[2] == 0xF4 && frame.data[3] == 0x0C) {
                    uint16_t mbar = (uint16_t)(((uint16_t)frame.data[4] << 8) | frame.data[5]);
                    printf("  -> [Boost = %u mbar absolute]", mbar);
                } else if (frame.data[1] == 0x62 && frame.data[2] == 0x20 && frame.data[3] == 0x2F) {
                    printf("  -> [Oil Temp = %d C]", (int)frame.data[5] - 40);
                    /* Feed into Stack VM Engine */
                    vm_execute_tick(frame.data, frame.can_dlc, &slots);

                }
                isotp_on_can_frame(&replay_link, &frame);
            }
            printf("\n");
        }
    }

    if (sim.replay_error) fprintf(stderr, "Error reading %s\n", filepath);
    oled_preview_render(&display, &slots, true);
    oled_preview_print(&display);

    if (isotp_has_rx_data(&replay_link)) {
        uint8_t vin_buf[32];
        uint16_t vin_len = isotp_receive(&replay_link, vin_buf, sizeof(vin_buf));
        if (vin_len >= 19) {
            char vin_str[18] = {0};
            memcpy(vin_str, &vin_buf[3], 17);
            printf("  -> [ISO-TP Assembled VIN = %s]\n", vin_str);
        }
    }

    can_bus_sim_destroy(&sim);
}

static void run_ecu_demo(void) {
    can_bus_sim_t sim;
    can_bus_sim_init(&sim);
    can_bus_sim_enable_ecu(&sim, true);

    printf("=== Octavia A7 Virtual ECU Simulation ===\n");
    printf("Simulated Engine parameters:\n");
    printf("  RPM: %u, Speed: %u km/h, Coolant: %d C, Oil: %d C, Boost: %u mbar, VIN: %s\n\n",
           sim.vehicle.rpm, sim.vehicle.speed_kmh, sim.vehicle.coolant_temp_c,
           sim.vehicle.oil_temp_c, sim.vehicle.boost_mbar, sim.vehicle.vin);

    /* 1. Send RPM Request */
    printf("[Tester -> ECU] Request Engine RPM (PID 0x0C):\n");
    uint8_t req_rpm[8] = { 0x02, 0x01, 0x0C, 0, 0, 0, 0, 0 };
    can_frame_t f_rpm;
    can_frame_init(&f_rpm, 0x7E0, req_rpm, 8, 1000);
    can_bus_sim_send(&sim, &f_rpm);

    can_frame_t resp;
    while (can_bus_sim_recv(&sim, &resp)) {
        char s[128];
        can_frame_to_candump_str(&resp, s, sizeof(s));
        printf("  Bus frame: %s\n", s);
    }

    /* 2. Send Oil Temp Request (UDS 0x22 DID 0x202F) */
    printf("\n[Tester -> ECU] Request Oil Temp (UDS DID 0x202F):\n");
    uint8_t req_oil[8] = { 0x03, 0x22, 0x20, 0x2F, 0, 0, 0, 0 };
    can_frame_t f_oil;
    can_frame_init(&f_oil, 0x7E0, req_oil, 8, 2000);
    can_bus_sim_send(&sim, &f_oil);

    while (can_bus_sim_recv(&sim, &resp)) {
        char s[128];
        can_frame_to_candump_str(&resp, s, sizeof(s));
        printf("  Bus frame: %s\n", s);
    }

    /* 3. Send Boost Pressure Request (UDS 0x22 DID 0xF40C) */
    printf("\n[Tester -> ECU] Request Boost Pressure (UDS DID 0xF40C):\n");
    uint8_t req_boost[8] = { 0x03, 0x22, 0xF4, 0x0C, 0, 0, 0, 0 };
    can_frame_t f_boost;
    can_frame_init(&f_boost, 0x7E0, req_boost, 8, 3000);
    can_bus_sim_send(&sim, &f_boost);

    while (can_bus_sim_recv(&sim, &resp)) {
        char s[128];
        can_frame_to_candump_str(&resp, s, sizeof(s));
        printf("  Bus frame: %s\n", s);
    }

    /* 4. Multi-frame VIN Readout */
    printf("\n[Tester -> ECU] Request VIN (Mode 09 PID 02) -> Multi-frame ISO-TP:\n");
    uint8_t req_vin[8] = { 0x02, 0x09, 0x02, 0, 0, 0, 0, 0 };
    can_frame_t f_vin;
    can_frame_init(&f_vin, 0x7E0, req_vin, 8, 4000);
    can_bus_sim_send(&sim, &f_vin);

    /* Read First Frame */
    while (can_bus_sim_recv(&sim, &resp)) {
        char s[128];
        can_frame_to_candump_str(&resp, s, sizeof(s));
        printf("  Bus frame: %s\n", s);
    }

    /* Send Flow Control */
    printf("[Tester -> ECU] Sending ISO-TP Flow Control (30 00 00):\n");
    uint8_t fc_data[8] = { 0x30, 0x00, 0x00, 0, 0, 0, 0, 0 };
    can_frame_t f_fc;
    can_frame_init(&f_fc, 0x7E0, fc_data, 8, 5000);
    can_bus_sim_send(&sim, &f_fc);

    /* Read Consecutive Frames */
    while (can_bus_sim_recv(&sim, &resp)) {
        char s[128];
        can_frame_to_candump_str(&resp, s, sizeof(s));
        printf("  Bus frame: %s\n", s);
    }

    can_bus_sim_destroy(&sim);
}

/* Callback for ISO-TP CAN transmission */
static void cli_pipeline_can_send(const can_frame_t *frame, void *user_data) {
    can_bus_sim_t *sim = (can_bus_sim_t *)user_data;
    can_bus_sim_send(sim, frame);
}

static void run_pipeline(const char *dump_path) {
    printf("=== Executing Telemetry pipeline ===\n");
    const char *path = dump_path ? dump_path : "sim/dumps/octavia_mqb_sample.log";

    can_bus_sim_t sim;
    can_bus_sim_init(&sim);
    can_bus_sim_enable_ecu(&sim, false);

    isotp_link_t link;
    uint8_t tx_buf[CLI_BUFFER_SIZE], rx_buf[CLI_BUFFER_SIZE];
    isotp_init(&link, 0x7E0, 0x7E8, tx_buf, sizeof(tx_buf), rx_buf, sizeof(rx_buf));

    uds_client_t client;
    uds_client_config_t cfg = { 0x7E0, 0x7E8, 150000ULL, 2000000ULL };
    uds_client_init(&client, &cfg, &link);

    ssd1306_t display;
    oled_preview_init(&display);
    display_slots_t slots;
    memset(&slots, 0, sizeof(slots));

    int count = can_bus_sim_load_dump(&sim, path);
    if (count > 0) {
        printf("Replaying %d frames through pipeline...\n", count);
        uint64_t now_us = 1000000ULL;
        while (can_bus_sim_step_dump(&sim)) {
            isotp_poll(&link, now_us, cli_pipeline_can_send, &sim);
            can_frame_t frame;
            while (can_bus_sim_recv(&sim, &frame)) {
                uint32_t id = can_frame_get_raw_id(&frame);
                if (id == 0x7E8) {
                    isotp_on_can_frame(&link, &frame);
                }
            }
            if (isotp_has_rx_data(&link)) {
                uint8_t payload[CLI_BUFFER_SIZE];
                uint16_t len = isotp_receive(&link, payload, sizeof(payload));
                uds_client_process_response(&client, payload, len, now_us);
                vm_execute_tick(payload, len, &slots);

            }
            now_us += 10000ULL;
        }

        if (sim.replay_error) {
            fprintf(stderr, "Error reading %s\n", path);
        }
        oled_preview_render(&display, &slots, true);
        oled_preview_print(&display);
        printf("\nPipeline Telemetry Status:\n");
        printf("  Slot 0 (Oil Temp):    %d C [Active: %s, Alert: %s]\n",
               (int)slots.slot_values[0], slots.slot_active[0] ? "YES" : "NO", slots.slot_alerts[0] ? "ALERT" : "OK");
        printf("  Slot 1 (Coolant):     %d C [Active: %s, Alert: %s]\n",
               (int)slots.slot_values[1], slots.slot_active[1] ? "YES" : "NO", slots.slot_alerts[1] ? "ALERT" : "OK");
        printf("  Slot 2 (Battery):     %d.%d V [Active: %s, Alert: %s]\n",
               (int)(slots.slot_values[2] / 10), (int)(abs((int)slots.slot_values[2]) % 10),
               slots.slot_active[2] ? "YES" : "NO", slots.slot_alerts[2] ? "ALERT" : "OK");
        printf("  Slot 3 (Intake/Fuel): %d [Active: %s, Alert: %s]\n",
               (int)slots.slot_values[3], slots.slot_active[3] ? "YES" : "NO", slots.slot_alerts[3] ? "ALERT" : "OK");
    } else {
        fprintf(stderr, "No frames available in '%s'\n", path);
    }

    can_bus_sim_destroy(&sim);

}

static void run_dtc_scan(void) {
    printf("=== UDS Service 0x19 0x02 DTC Scan ===\n");
    /* Simulated query: Send 0x19 0x02 0x08 */
    uint8_t resp_payload[7] = { 0x59, 0x02, 0x08, 0x03, 0x00, 0x00, 0x2F };
    uint32_t dtc_list[4];
    uint8_t status_list[4];
    uint16_t n = uds_parse_read_dtc_response(resp_payload, sizeof(resp_payload), dtc_list, status_list, 4);
    printf("Decoded %u Active DTCs:\n", n);
    for (uint16_t i = 0; i < n; i++) {
        char code[6];
        uds_format_dtc(dtc_list[i], code);
        printf("  [%u] DTC Code: %s (Raw: 0x%06X, Status: 0x%02X)\n",
               i + 1, code, (unsigned int)dtc_list[i], status_list[i]);
    }
}

static void run_dtc_clear(void) {
    printf("=== UDS Service 0x14 Clear DTCs ===\n");
    uint8_t req[4];
    uint16_t req_len = uds_build_clear_dtc_request(0xFFFFFF, req, sizeof(req));
    printf("Built Clear Request: %02X %02X %02X %02X (%u bytes)\n",
           req[0], req[1], req[2], req[3], req_len);
    uint8_t resp[1] = { 0x54 };
    bool ok = uds_parse_clear_dtc_response(resp, sizeof(resp));
    printf("ECU Clear Response: %s (Positive Response 0x54)\n", ok ? "SUCCESS" : "FAILED");
}

int main(int argc, char **argv) {
    if (argc < 2) {
        print_usage(argv[0]);
        return 1;
    }

    if (strcmp(argv[1], "stats") == 0 && argc >= 3) {
        run_stats(argv[2]);
    } else if (strcmp(argv[1], "replay") == 0 && argc >= 3) {
        run_replay(argv[2]);
    } else if (strcmp(argv[1], "ecu") == 0) {
        run_ecu_demo();
    } else if (strcmp(argv[1], "pipeline") == 0) {
        run_pipeline(argc >= 3 ? argv[2] : NULL);
    } else if (strcmp(argv[1], "dtc-scan") == 0) {
        run_dtc_scan();
    } else if (strcmp(argv[1], "dtc-clear") == 0) {
        run_dtc_clear();
    } else {
        print_usage(argv[0]);
        return 1;
    }

    return 0;
}
