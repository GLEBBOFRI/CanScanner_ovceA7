#ifndef CAN_BUS_SIM_H
#define CAN_BUS_SIM_H

#include "../bus/can_frame.h"
#include "can_dump_parser.h"
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#define CAN_SIM_QUEUE_SIZE 128

/**
 * @brief Dynamic live state of the Virtual Octavia A7 Engine/Vehicle
 */
typedef struct {
    uint16_t rpm;            /**< Revolutions per minute (0..7000) */
    uint8_t  speed_kmh;      /**< Speed in km/h (0..250) */
    int8_t   coolant_temp_c; /**< Coolant temperature in Celsius (-40..150) */
    int8_t   oil_temp_c;     /**< Engine oil temperature in Celsius (-40..150) */
    uint16_t boost_mbar;     /**< Absolute manifold pressure in mbar (1000 = atmospheric, 2200 = 1.2 bar boost) */
    int8_t   dsg_clutch_temp;/**< DSG Clutch temperature in Celsius */
    char     vin[18];        /**< 17-char VIN string + null terminator */
} can_virtual_vehicle_state_t;

/**
 * @brief Software CAN Bus Simulator
 */
typedef struct {
    can_frame_t queue[CAN_SIM_QUEUE_SIZE];
    size_t head;
    size_t tail;
    size_t count;

    /* Hardware filter simulation (11-bit standard ID) */
    uint32_t filter_mask;
    uint32_t filter_id;
    bool filter_enabled;

    FILE *replay_stream;
    bool replay_error;
    bool replay_loop;

    /* Virtual ECU emulation */
    bool ecu_sim_enabled;
    can_virtual_vehicle_state_t vehicle;
    uint8_t isotp_state; /**< 0 = idle, 1 = waiting for Flow Control */
    uint16_t isotp_seq;
} can_bus_sim_t;

/**
 * @brief Initialize CAN bus simulator
 */
void can_bus_sim_init(can_bus_sim_t *sim);

/**
 * @brief Close the replay file, if open.
 */
void can_bus_sim_destroy(can_bus_sim_t *sim);

/**
 * @brief Set hardware acceptance filter
 * @param mask Bitmask of bits to match (e.g. 0x7FF for exact ID, 0x7F8 for 0x7E0..0x7E7)
 * @param id Desired ID to match against masked bits
 */
void can_bus_sim_set_filter(can_bus_sim_t *sim, uint32_t mask, uint32_t id);

/**
 * @brief Send a frame onto the virtual CAN bus
 * @return true on success, false if bus queue is full
 */
bool can_bus_sim_send(can_bus_sim_t *sim, const can_frame_t *frame);

/**
 * @brief Receive next frame from virtual CAN bus matching configured filter
 * @return true if a frame was read, false if queue is empty
 */
bool can_bus_sim_recv(can_bus_sim_t *sim, can_frame_t *frame);

/**
 * @brief Open a candump file for streaming replay.
 * @return Number of valid frames, or -1 on file error. Counts in a first pass.
 */
int can_bus_sim_load_dump(can_bus_sim_t *sim, const char *filepath);

/**
 * @brief Push the next frame into the active bus queue.
 * @return true if a frame was pushed. See replay_error for a file I/O error.
 */
bool can_bus_sim_step_dump(can_bus_sim_t *sim);

/**
 * @brief Enable or disable automated Octavia A7 ECU responses
 */
void can_bus_sim_enable_ecu(can_bus_sim_t *sim, bool enable);

/**
 * @brief Process simulated ECU response logic for any incoming request frame (0x7E0 / 0x7DF)
 */
void can_bus_sim_process_ecu(can_bus_sim_t *sim);

#endif /* CAN_BUS_SIM_H */
