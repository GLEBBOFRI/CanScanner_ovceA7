#ifndef CAN_FRAME_H
#define CAN_FRAME_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CAN_MAX_DLEN 8

/* CAN 2.0A Standard Architecture (Low Gateway J533, 11-bit standard ID) */
#define CAN_EFF_FLAG 0x80000000U /* EFF/SFF is set in the MSB */
#define CAN_RTR_FLAG 0x40000000U /* Remote transmission request */
#define CAN_ERR_FLAG 0x20000000U /* Error message frame */

#define CAN_SFF_MASK 0x000007FFU /* Standard 11-bit mask (0..2047) - Physical CAN 2.0A only */
#define CAN_EFF_MASK 0x1FFFFFFFU /* Extended 29-bit mask */

/**
 * @brief Representation of a single CAN 2.0A frame (11-bit standard ID)
 */
typedef struct {
    uint32_t can_id;           /**< 11-bit standard ID (0x000..0x7FF) */
    uint8_t can_dlc;           /**< Data length code (0..8) */
    uint8_t data[CAN_MAX_DLEN];/**< Frame payload bytes */
    uint64_t timestamp_us;     /**< Monotonic timestamp in microseconds */
} can_frame_t;

/**
 * @brief Initialize a CAN frame with given parameters
 */
void can_frame_init(can_frame_t *frame, uint32_t id, const uint8_t *data, uint8_t dlc, uint64_t timestamp_us);

/**
 * @brief Check if frame uses 29-bit extended ID
 */
bool can_frame_is_extended(const can_frame_t *frame);

/**
 * @brief Get clean numeric CAN ID without flags
 */
uint32_t can_frame_get_raw_id(const can_frame_t *frame);

/**
 * @brief Compare two frames for equality of ID, DLC and data payload
 */
bool can_frame_equals(const can_frame_t *a, const can_frame_t *b);

/**
 * @brief Format frame into candump string: "(sec.usec) can0 7E0#01020304"
 * @param frame Source CAN frame
 * @param buf Output string buffer
 * @param buf_len Size of buffer (recommended at least 64 bytes)
 * @return Number of characters written or negative on error
 */
int can_frame_to_candump_str(const can_frame_t *frame, char *buf, size_t buf_len);

#ifdef __cplusplus
}
#endif

#endif /* CAN_FRAME_H */
