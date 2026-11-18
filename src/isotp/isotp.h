#ifndef ISOTP_H
#define ISOTP_H

#include "../bus/can_frame.h"
#include "isotp_fsm.h"
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize ISO-TP communication link with caller-provided static buffers.
 * Zero dynamic memory allocation is performed.
 *
 * @param link Pointer to isotp_link_t instance to initialize.
 * @param tx_id 11-bit standard CAN ID used for transmission (e.g. 0x7E0 for tester).
 * @param rx_id 11-bit standard CAN ID listened to for reception (e.g. 0x7E8 for ECU).
 * @param tx_buf Pre-allocated buffer for transmission payloads.
 * @param tx_buf_size Size of tx_buf in bytes (up to 4095).
 * @param rx_buf Pre-allocated buffer for reception payloads.
 * @param rx_buf_size Size of rx_buf in bytes (up to 4095).
 * @return ISOTP_OK on success, or ISOTP_INVALID_PARAM on invalid pointers or sizes.
 */
isotp_status_t isotp_init(isotp_link_t *link, uint32_t tx_id, uint32_t rx_id,
                          uint8_t *tx_buf, uint16_t tx_buf_size,
                          uint8_t *rx_buf, uint16_t rx_buf_size);

/**
 * @brief Periodic tick handler for ISO-TP link.
 * Drives transmission of Single Frames, First Frames, Consecutive Frames, and Flow Control,
 * while enforcing protocol timers (N_As, N_Ar, N_Bs, N_Br, N_Cr) and STmin pacing.
 *
 * @param link Pointer to isotp_link_t instance.
 * @param now_us Current monotonic timestamp in microseconds.
 * @param can_send Callback invoked when a CAN frame is ready to be transmitted on the bus.
 * @param user_data Opaque pointer passed back to can_send callback.
 */
void isotp_poll(isotp_link_t *link, uint64_t now_us,
                void (*can_send)(const can_frame_t *frame, void *user_data),
                void *user_data);

/**
 * @brief Dispatch an incoming CAN frame from the bus to the ISO-TP link.
 * Automatically demultiplexes Flow Control frames to the TX state machine
 * and Single/First/Consecutive Frames to the RX state machine.
 *
 * @param link Pointer to isotp_link_t instance.
 * @param frame Incoming CAN frame from bus.
 */
void isotp_on_can_frame(isotp_link_t *link, const can_frame_t *frame);

/**
 * @brief Enqueue a diagnostic message for transmission (1..4095 bytes).
 * Single Frame (1..7 bytes) or First Frame + Consecutive Frames (8..4095 bytes).
 *
 * @param link Pointer to isotp_link_t instance.
 * @param payload Pointer to data bytes to transmit.
 * @param length Length of payload in bytes (1..4095).
 * @return ISOTP_OK if accepted, ISOTP_BUSY if transmission ongoing,
 *         ISOTP_OVERFLOW if length exceeds tx_buf_size, or ISOTP_INVALID_PARAM.
 */
isotp_status_t isotp_send(isotp_link_t *link, const uint8_t *payload, uint16_t length);

/**
 * @brief Check if a complete diagnostic message has been received and is ready for readout.
 *
 * @param link Pointer to isotp_link_t instance.
 * @return true if complete payload is available, false otherwise.
 */
bool isotp_has_rx_data(const isotp_link_t *link);

/**
 * @brief Retrieve received payload into caller buffer and reset RX channel to IDLE.
 *
 * @param link Pointer to isotp_link_t instance.
 * @param out_payload Destination buffer for payload.
 * @param max_len Maximum bytes to copy into out_payload.
 * @return Number of payload bytes actually copied.
 */
uint16_t isotp_receive(isotp_link_t *link, uint8_t *out_payload, uint16_t max_len);

/**
 * @brief Reset both TX and RX channels to IDLE, clearing any active transfers or errors.
 *
 * @param link Pointer to isotp_link_t instance.
 */
void isotp_reset(isotp_link_t *link);

/**
 * @brief Query current transmission status.
 */
isotp_status_t isotp_get_tx_status(const isotp_link_t *link);

/**
 * @brief Query current reception status.
 */
isotp_status_t isotp_get_rx_status(const isotp_link_t *link);

/**
 * @brief Check if TX channel is currently IDLE.
 */
bool isotp_is_tx_idle(const isotp_link_t *link);

/**
 * @brief Set BlockSize parameter for outgoing Flow Control frames.
 *
 * @param link Pointer to isotp_link_t instance.
 * @param block_size 0 for unlimited block size, 1..255 for batch size.
 */
void isotp_set_rx_block_size(isotp_link_t *link, uint8_t block_size);

/**
 * @brief Set STmin separation time parameter for outgoing Flow Control frames.
 *
 * @param link Pointer to isotp_link_t instance.
 * @param st_min STmin byte (0x00..0x7F in ms, 0xF1..0xF9 in 100..900 us).
 */
void isotp_set_rx_st_min(isotp_link_t *link, uint8_t st_min);

/**
 * @brief Set maximum consecutive Flow Control WAIT frames accepted before aborting.
 *
 * @param link Pointer to isotp_link_t instance.
 * @param wft_max Maximum wait count (default 16).
 */
void isotp_set_wft_max(isotp_link_t *link, uint8_t wft_max);

/**
 * @brief Configure custom protocol timeouts in microseconds.
 *
 * @param link Pointer to isotp_link_t instance.
 * @param n_as_us N_As timeout in us.
 * @param n_ar_us N_Ar timeout in us.
 * @param n_bs_us N_Bs timeout in us.
 * @param n_br_us N_Br timeout in us.
 * @param n_cr_us N_Cr timeout in us.
 */
void isotp_set_timeouts(isotp_link_t *link, uint64_t n_as_us, uint64_t n_ar_us,
                        uint64_t n_bs_us, uint64_t n_br_us, uint64_t n_cr_us);

#ifdef __cplusplus
}
#endif

#endif /* ISOTP_H */
