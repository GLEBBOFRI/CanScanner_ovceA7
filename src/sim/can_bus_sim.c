#include "can_bus_sim.h"
#include <limits.h>
#include <string.h>
#include <stdio.h>

void can_bus_sim_init(can_bus_sim_t *sim) {
    if (!sim) return;
    memset(sim, 0, sizeof(*sim));
    sim->filter_enabled = false;
    sim->replay_loop = false;
    sim->ecu_sim_enabled = true;

    /* Default Octavia A7 1.4 TSI / 1.8 TSI / 2.0 TDI state */
    sim->vehicle.rpm = 1850;
    sim->vehicle.speed_kmh = 65;
    sim->vehicle.coolant_temp_c = 90;
    sim->vehicle.oil_temp_c = 95;
    sim->vehicle.boost_mbar = 2150; /* 1.15 bar boost */
    sim->vehicle.dsg_clutch_temp = 72;
    strncpy(sim->vehicle.vin, "TMBAA7NE0G0123456", sizeof(sim->vehicle.vin) - 1);

}

void can_bus_sim_destroy(can_bus_sim_t *sim) {
    if (!sim) return;
    if (sim->replay_stream) {
        fclose(sim->replay_stream);
        sim->replay_stream = NULL;
    }
}

void can_bus_sim_set_filter(can_bus_sim_t *sim, uint32_t mask, uint32_t id) {
    if (!sim) return;
    sim->filter_mask = mask;
    sim->filter_id = id & mask;
    sim->filter_enabled = true;
}

bool can_bus_sim_send(can_bus_sim_t *sim, const can_frame_t *frame) {
    if (!sim || !frame) return false;
    if (sim->count >= CAN_SIM_QUEUE_SIZE) return false;

    sim->queue[sim->tail] = *frame;
    sim->tail = (sim->tail + 1) % CAN_SIM_QUEUE_SIZE;
    sim->count++;

    if (sim->ecu_sim_enabled) {
        can_bus_sim_process_ecu(sim);
    }
    return true;
}

bool can_bus_sim_recv(can_bus_sim_t *sim, can_frame_t *frame) {
    if (!sim || !frame) return false;

    while (sim->count > 0) {
        can_frame_t current = sim->queue[sim->head];
        sim->head = (sim->head + 1) % CAN_SIM_QUEUE_SIZE;
        sim->count--;

        /* Check hardware acceptance filter */
        if (sim->filter_enabled) {
            uint32_t raw_id = can_frame_get_raw_id(&current);
            if ((raw_id & sim->filter_mask) != sim->filter_id) {
                continue; /* Skip frame not matching filter */
            }
        }

        *frame = current;
        return true;
    }
    return false;
}

int can_bus_sim_load_dump(can_bus_sim_t *sim, const char *filepath) {
    if (!sim || !filepath) return -1;
    can_bus_sim_destroy(sim);
    sim->replay_error = false;
    FILE *stream = fopen(filepath, "r");
    if (!stream) return -1;

    can_frame_t frame;
    int count = 0;
    int status;
    while ((status = can_dump_read_frame(stream, &frame)) > 0 && count < INT_MAX) {
        ++count;
    }
    if (status != 0 || fseek(stream, 0, SEEK_SET) != 0) {
        fclose(stream);
        return -1;
    }
    sim->replay_stream = stream;
    return count;
}

bool can_bus_sim_step_dump(can_bus_sim_t *sim) {
    if (!sim || !sim->replay_stream || sim->replay_error ||
        sim->count >= CAN_SIM_QUEUE_SIZE) return false;

    can_frame_t frame;
    int status = can_dump_read_frame(sim->replay_stream, &frame);
    if (status == 0 && sim->replay_loop) {
        status = fseek(sim->replay_stream, 0, SEEK_SET) == 0
            ? can_dump_read_frame(sim->replay_stream, &frame)
            : -1;
    }
    sim->replay_error = status < 0;
    return status > 0 && can_bus_sim_send(sim, &frame);
}

void can_bus_sim_enable_ecu(can_bus_sim_t *sim, bool enable) {
    if (!sim) return;
    sim->ecu_sim_enabled = enable;
}

void can_bus_sim_process_ecu(can_bus_sim_t *sim) {
    if (!sim || sim->count == 0) return;

    /* Peek at the latest sent frame to see if it's addressed to the ECU */
    size_t last_idx = (sim->tail == 0) ? (CAN_SIM_QUEUE_SIZE - 1) : (sim->tail - 1);
    can_frame_t req = sim->queue[last_idx];
    uint32_t req_id = can_frame_get_raw_id(&req);

    if (req_id != 0x7E0 && req_id != 0x7DF) {
        return; /* Not a diagnostic request to Engine ECU */
    }

    uint8_t pci_type = (req.data[0] >> 4) & 0x0F;
    uint8_t pci_len = req.data[0] & 0x0F;

    /* 1. Handle Flow Control frame from tester (ISO-TP multi-frame continuation) */
    if (pci_type == 0x03) { /* Flow Control */
        if (sim->isotp_state == 1 || sim->isotp_state == 2) {
            uint8_t flow_status = req.data[0] & 0x0F;
            uint8_t block_size = req.data[1];
            uint8_t st_min = req.data[2];

            if (flow_status == 0x00) { /* CTS (Continue to Send) */
                /* Decode STmin */
                uint64_t stmin_us = 2000; /* default 2ms */
                if (st_min <= 0x7F) {
                    stmin_us = (uint64_t)st_min * 1000ULL;
                    if (stmin_us == 0) {
                        stmin_us = 2000;
                    }
                } else if (st_min >= 0xF1 && st_min <= 0xF9) {
                    stmin_us = (uint64_t)(st_min - 0xF0) * 100ULL;
                } else {
                    stmin_us = 127000ULL; /* reserved -> 127ms */
                }

                if (sim->isotp_state == 1) {
                    /* Send Consecutive Frame 1: vin[3] restored */
                    can_frame_t cf1;
                    uint8_t d1[8] = { 0x21,
                        (uint8_t)sim->vehicle.vin[3], (uint8_t)sim->vehicle.vin[4],
                        (uint8_t)sim->vehicle.vin[5], (uint8_t)sim->vehicle.vin[6],
                        (uint8_t)sim->vehicle.vin[7], (uint8_t)sim->vehicle.vin[8],
                        (uint8_t)sim->vehicle.vin[9] };
                    can_frame_init(&cf1, 0x7E8, d1, 8, req.timestamp_us + stmin_us);
                    sim->queue[sim->tail] = cf1;
                    sim->tail = (sim->tail + 1) % CAN_SIM_QUEUE_SIZE;
                    sim->count++;

                    if (block_size == 1) {
                        /* Pause after 1 frame, wait for next FC before CF2 */
                        sim->isotp_state = 2;
                        return;
                    }

                    /* Send Consecutive Frame 2: vin[10..16] (Full 17-char ISO 3779 VIN) */
                    can_frame_t cf2;
                    uint8_t d2[8] = { 0x22,
                        (uint8_t)sim->vehicle.vin[10], (uint8_t)sim->vehicle.vin[11],
                        (uint8_t)sim->vehicle.vin[12], (uint8_t)sim->vehicle.vin[13],
                        (uint8_t)sim->vehicle.vin[14], (uint8_t)sim->vehicle.vin[15],
                        (uint8_t)sim->vehicle.vin[16] };
                    can_frame_init(&cf2, 0x7E8, d2, 8, req.timestamp_us + stmin_us * 2);
                    sim->queue[sim->tail] = cf2;
                    sim->tail = (sim->tail + 1) % CAN_SIM_QUEUE_SIZE;
                    sim->count++;

                    sim->isotp_state = 0;
                    return;
                } else if (sim->isotp_state == 2) {
                    /* Second CTS received for BlockSize = 1 */
                    can_frame_t cf2;
                    uint8_t d2[8] = { 0x22,
                        (uint8_t)sim->vehicle.vin[10], (uint8_t)sim->vehicle.vin[11],
                        (uint8_t)sim->vehicle.vin[12], (uint8_t)sim->vehicle.vin[13],
                        (uint8_t)sim->vehicle.vin[14], (uint8_t)sim->vehicle.vin[15],
                        (uint8_t)sim->vehicle.vin[16] };
                    can_frame_init(&cf2, 0x7E8, d2, 8, req.timestamp_us + stmin_us);
                    sim->queue[sim->tail] = cf2;
                    sim->tail = (sim->tail + 1) % CAN_SIM_QUEUE_SIZE;
                    sim->count++;

                    sim->isotp_state = 0;
                    return;
                }
            } else if (flow_status == 0x01) { /* WAIT */
                /* Remain in current state, waiting for CTS */
                return;
            } else if (flow_status == 0x02) { /* OVFLW */
                /* Abort transmission */
                sim->isotp_state = 0;
                return;
            } else {
                /* Reserved / invalid */
                sim->isotp_state = 0;
                return;
            }
        }
    }

    /* 2. Handle Single Frame diagnostic requests */
    if (pci_type == 0x00 && pci_len >= 2) {
        uint8_t service = req.data[1];

        /* OBD2 Mode 01: Current Powertrain Diagnostic Data */
        if (service == 0x01 && pci_len >= 2) {
            uint8_t pid = req.data[2];
            can_frame_t resp;
            uint8_t d[8] = {0};

            if (pid == 0x0C) { /* Engine RPM: ((A*256)+B)/4 */
                uint16_t raw_rpm = sim->vehicle.rpm * 4;
                d[0] = 0x04;
                d[1] = 0x41;
                d[2] = 0x0C;
                d[3] = (uint8_t)(raw_rpm >> 8);
                d[4] = (uint8_t)(raw_rpm & 0xFF);
                can_frame_init(&resp, 0x7E8, d, 8, req.timestamp_us + 5000);
                sim->queue[sim->tail] = resp;
                sim->tail = (sim->tail + 1) % CAN_SIM_QUEUE_SIZE;
                sim->count++;
                return;
            } else if (pid == 0x0D) { /* Vehicle Speed: A km/h */
                d[0] = 0x03;
                d[1] = 0x41;
                d[2] = 0x0D;
                d[3] = sim->vehicle.speed_kmh;
                can_frame_init(&resp, 0x7E8, d, 8, req.timestamp_us + 5000);
                sim->queue[sim->tail] = resp;
                sim->tail = (sim->tail + 1) % CAN_SIM_QUEUE_SIZE;
                sim->count++;
                return;
            } else if (pid == 0x05) { /* Coolant Temp: A - 40 */
                d[0] = 0x03;
                d[1] = 0x41;
                d[2] = 0x05;
                d[3] = (uint8_t)(sim->vehicle.coolant_temp_c + 40);
                can_frame_init(&resp, 0x7E8, d, 8, req.timestamp_us + 5000);
                sim->queue[sim->tail] = resp;
                sim->tail = (sim->tail + 1) % CAN_SIM_QUEUE_SIZE;
                sim->count++;
                return;
            }
        }

        /* OBD2 Mode 09 PID 02: Vehicle Identification Number (VIN) -> Multi-frame ISO-TP */
        if (service == 0x09 && req.data[2] == 0x02) {
            can_frame_t ff;
            /* First Frame: total payload length = 20 bytes (0x014) */
            uint8_t d[8] = { 0x10, 0x14, 0x49, 0x02, 0x01,
                (uint8_t)sim->vehicle.vin[0],
                (uint8_t)sim->vehicle.vin[1],
                (uint8_t)sim->vehicle.vin[2] };
            can_frame_init(&ff, 0x7E8, d, 8, req.timestamp_us + 5000);
            sim->queue[sim->tail] = ff;
            sim->tail = (sim->tail + 1) % CAN_SIM_QUEUE_SIZE;
            sim->count++;
            sim->isotp_state = 1; /* Wait for Flow Control */
            return;
        }

        /* UDS Service 0x22: ReadDataByIdentifier */
        if (service == 0x22 && pci_len >= 3) {
            uint16_t did = ((uint16_t)req.data[2] << 8) | req.data[3];
            can_frame_t resp;
            uint8_t d[8] = {0};

            if (did == 0x202F) { /* Engine Oil Temperature */
                d[0] = 0x05;
                d[1] = 0x62;
                d[2] = 0x20;
                d[3] = 0x2F;
                d[4] = 0x00;
                d[5] = (uint8_t)(sim->vehicle.oil_temp_c + 40);
                can_frame_init(&resp, 0x7E8, d, 8, req.timestamp_us + 6000);
                sim->queue[sim->tail] = resp;
                sim->tail = (sim->tail + 1) % CAN_SIM_QUEUE_SIZE;
                sim->count++;
                return;
            } else if (did == 0xF40C) { /* Boost Pressure (absolute mbar) */
                d[0] = 0x05;
                d[1] = 0x62;
                d[2] = 0xF4;
                d[3] = 0x0C;
                d[4] = (uint8_t)(sim->vehicle.boost_mbar >> 8);
                d[5] = (uint8_t)(sim->vehicle.boost_mbar & 0xFF);
                can_frame_init(&resp, 0x7E8, d, 8, req.timestamp_us + 6000);
                sim->queue[sim->tail] = resp;
                sim->tail = (sim->tail + 1) % CAN_SIM_QUEUE_SIZE;
                sim->count++;
                return;
            } else if (did == 0x2015) { /* DSG Clutch Temp */
                d[0] = 0x05;
                d[1] = 0x62;
                d[2] = 0x20;
                d[3] = 0x15;
                d[4] = 0x00;
                d[5] = (uint8_t)(sim->vehicle.dsg_clutch_temp + 40);
                can_frame_init(&resp, 0x7E8, d, 8, req.timestamp_us + 6000);
                sim->queue[sim->tail] = resp;
                sim->tail = (sim->tail + 1) % CAN_SIM_QUEUE_SIZE;
                sim->count++;
                return;
            }
        }
    }
}
