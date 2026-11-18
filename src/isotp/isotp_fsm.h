#ifndef ISOTP_FSM_H
#define ISOTP_FSM_H

#include "../bus/can_frame.h"
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#define ISOTP_MAX_PAYLOAD 4095U

/* Standard 11-bit CAN Identifiers for VAG MQB */
#define ISOTP_ID_TESTER_REQ   0x7E0U
#define ISOTP_ID_ECU_RESP     0x7E8U
#define ISOTP_ID_FUNCTIONAL   0x7DFU

/* Default Protocol Timeouts in microseconds (100 ms VAG MQB operational window) */
#define ISOTP_DEFAULT_N_AS_US 100000ULL /* Transmitter CAN frame confirmation */
#define ISOTP_DEFAULT_N_AR_US 100000ULL /* Receiver Flow Control confirmation */
#define ISOTP_DEFAULT_N_BS_US 150000ULL /* Transmitter wait for Flow Control (150 ms) */
#define ISOTP_DEFAULT_N_BR_US  50000ULL /* Receiver delay before Flow Control (50 ms) */
#define ISOTP_DEFAULT_N_CR_US 150000ULL /* Receiver wait for Consecutive Frame (150 ms) */

#define ISOTP_DEFAULT_WFT_MAX 16U       /* Maximum consecutive FC WAIT frames */

/**
 * @brief ISO 15765-2 Protocol Control Information (PCI) Type (bits 7..4 of Byte 0)
 */
typedef enum {
    ISOTP_PCI_SF = 0x00, /**< Single Frame (1..7 bytes) */
    ISOTP_PCI_FF = 0x01, /**< First Frame (8..4095 bytes) */
    ISOTP_PCI_CF = 0x02, /**< Consecutive Frame */
    ISOTP_PCI_FC = 0x03  /**< Flow Control Frame */
} isotp_pci_type_t;

/**
 * @brief ISO 15765-2 Flow Status (bits 3..0 of Byte 0 for Flow Control)
 */
typedef enum {
    ISOTP_FS_CTS   = 0x00, /**< Continue to Send */
    ISOTP_FS_WAIT  = 0x01, /**< Wait */
    ISOTP_FS_OVFLW = 0x02  /**< Overflow / Buffer not available */
} isotp_flow_status_t;

/**
 * @brief ISO-TP transmission Finite State Machine states
 */
typedef enum {
    ISOTP_TX_STATE_IDLE = 0,
    ISOTP_TX_STATE_SEND_SF,
    ISOTP_TX_STATE_SEND_FF,
    ISOTP_TX_STATE_WAIT_FC,
    ISOTP_TX_STATE_SEND_CF
} isotp_tx_state_t;

/**
 * @brief ISO-TP reception Finite State Machine states
 */
typedef enum {
    ISOTP_RX_STATE_IDLE = 0,
    ISOTP_RX_STATE_SEND_FC,
    ISOTP_RX_STATE_RECV_CF,
    ISOTP_RX_STATE_COMPLETE
} isotp_rx_state_t;

/**
 * @brief ISO-TP operation status codes
 */
typedef enum {
    ISOTP_OK = 0,
    ISOTP_BUSY = 1,
    ISOTP_TIMEOUT = 2,
    ISOTP_OVERFLOW = 3,
    ISOTP_WRONG_SN = 4,
    ISOTP_INVALID_PARAM = 5,
    ISOTP_ERR_TRUNCATED = 6
} isotp_status_t;

/**
 * @brief Decoupled Transmission State Machine context
 */
typedef struct {
    isotp_tx_state_t state;
    isotp_status_t status;
    uint8_t *buf;
    uint16_t buf_size;
    uint16_t len;
    uint16_t offset;
    uint8_t sn;
    uint8_t block_size;
    uint8_t bs_remaining;
    uint8_t wft_count;
    uint64_t st_min_us;
    uint64_t last_cf_tx_us;
    uint64_t timer_start_us;
} isotp_tx_fsm_t;

/**
 * @brief Decoupled Reception State Machine context
 */
typedef struct {
    isotp_rx_state_t state;
    isotp_status_t status;
    uint8_t *buf;
    uint16_t buf_size;
    uint16_t expected_len;
    uint16_t received_len;
    uint8_t expected_sn;
    uint8_t block_size;
    uint8_t bs_counter;
    uint8_t st_min;
    bool has_pending_fc;
    uint8_t pending_fc_fs;
    bool has_data;
    uint64_t timer_start_us;
} isotp_rx_fsm_t;

/**
 * @brief ISO-TP Link structure managing dual decoupled TX/RX channels
 */
struct isotp_link {
    uint32_t tx_id;
    uint32_t rx_id;

    isotp_tx_fsm_t tx;
    isotp_rx_fsm_t rx;

    /* Configured protocol timeouts (us) */
    uint64_t n_as_us;
    uint64_t n_ar_us;
    uint64_t n_bs_us;
    uint64_t n_br_us;
    uint64_t n_cr_us;

    /* Configuration parameters */
    uint8_t rx_block_size;
    uint8_t rx_st_min;
    uint8_t wft_max;
};

typedef struct isotp_link isotp_link_t;

/* --- Low-level packet packing / unpacking helpers --- */

bool isotp_pack_sf(uint32_t can_id, const uint8_t *payload, uint8_t len, can_frame_t *out_frame);
bool isotp_unpack_sf(const can_frame_t *frame, uint8_t *out_buf, uint8_t *out_len);

bool isotp_pack_ff(uint32_t can_id, const uint8_t *payload, uint16_t total_len, can_frame_t *out_frame);
bool isotp_unpack_ff(const can_frame_t *frame, uint16_t *out_total_len, uint8_t *out_first_6_bytes);

bool isotp_pack_cf(uint32_t can_id, const uint8_t *payload_chunk, uint8_t chunk_len, uint8_t sn, can_frame_t *out_frame);
bool isotp_unpack_cf(const can_frame_t *frame, uint8_t *out_sn, const uint8_t **out_payload, uint8_t *out_len);

bool isotp_pack_fc(uint32_t can_id, uint8_t flow_status, uint8_t block_size, uint8_t st_min, can_frame_t *out_frame);
bool isotp_unpack_fc(const can_frame_t *frame, uint8_t *out_fs, uint8_t *out_bs, uint8_t *out_stmin);

uint64_t isotp_decode_stmin_us(uint8_t stmin_raw);

#endif /* ISOTP_FSM_H */
