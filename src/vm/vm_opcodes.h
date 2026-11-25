#ifndef VM_OPCODES_H
#define VM_OPCODES_H

#include <stdint.h>

/* Complete 27-Opcode Instruction Set for Škoda MQB Telemetry Stack VM */
typedef enum {
    /* Flow & Stack Constants */
    OP_NOP               = 0x00, /* ( -- ) No operation */
    OP_PUSH_CONST        = 0x01, /* ( -- c ) Push 32-bit big-endian Q16.16 constant [4B operand] */
    OP_PUSH              = 0x01, /* Canonical alias for OP_PUSH_CONST */
    OP_PUSH_BYTE         = 0x02, /* ( -- c ) Push 8-bit signed integer converted to Q16.16 [1B operand] */

    /* Raw Buffer Ingestion (Loads bytes from raw UDS/CAN payload into Q16.16) */
    OP_LOAD_RAW_U8       = 0x10, /* ( -- val ) Load unsigned 8-bit from raw_buf[offset] [1B offset] */
    OP_LOAD_RAW_U16_BE   = 0x11, /* ( -- val ) Load big-endian unsigned 16-bit [1B offset] */
    OP_LOAD_RAW_U16_LE   = 0x12, /* ( -- val ) Load little-endian unsigned 16-bit [1B offset] */
    OP_LOAD_RAW_S16_BE   = 0x13, /* ( -- val ) Load big-endian signed 16-bit [1B offset] */
    OP_LOAD_RAW_U24_BE   = 0x14, /* ( -- val ) Load big-endian unsigned 24-bit [1B offset] */
    OP_LOAD_RAW_U32_BE   = 0x15, /* ( -- val ) Load big-endian unsigned 32-bit [1B offset] */

    /* Bitwise & Bitfield Extraction Operations */
    OP_BIT_AND           = 0x20, /* ( a b -- a & b ) Bitwise AND */
    OP_MASK              = 0x20, /* Canonical alias for OP_BIT_AND */
    OP_BIT_OR            = 0x21, /* ( a b -- a | b ) Bitwise OR */
    OP_BIT_XOR           = 0x22, /* ( a b -- a ^ b ) Bitwise XOR */
    OP_BIT_NOT           = 0x23, /* ( a -- ~a ) Bitwise NOT */
    OP_SHL               = 0x24, /* ( a n -- a << n ) Logical shift left */
    OP_SHR               = 0x25, /* ( a n -- a >> n ) Logical shift right */
    OP_EXTRACT_BITS      = 0x26, /* ( a -- res ) Extract bitfield: [1B start_bit, 1B length] */
    OP_BIT_EXTRACT       = 0x26, /* Canonical alias for OP_EXTRACT_BITS */

    /* Arithmetic Operations in Q16.16 Fixed-Point */
    OP_ADD               = 0x30, /* ( a b -- a + b ) Fixed-point addition */
    OP_SUB               = 0x31, /* ( a b -- a - b ) Fixed-point subtraction */
    OP_MUL               = 0x32, /* ( a b -- a * b ) Fixed-point multiplication */
    OP_DIV               = 0x33, /* ( a b -- a / b ) Fixed-point division (zero-safe) */
    OP_NEG               = 0x34, /* ( a -- -a ) Negation */
    OP_ABS               = 0x35, /* ( a -- |a| ) Absolute value */
    OP_SCALE_OFFSET      = 0x36, /* ( x -- y ) Y = (x * mul) / div + offset [4B mul, 4B div, 4B offset] */
    OP_SCALE             = 0x37, /* ( x -- y ) Y = (x * mul) / div [4B mul, 4B div] */
    OP_OFFSET            = 0x38, /* ( x -- y ) Y = x + offset [4B offset] */
    OP_MIN               = 0x39, /* ( a b -- min(a,b) ) Minimum */
    OP_MAX               = 0x3A, /* ( a b -- max(a,b) ) Maximum */
    OP_CMP               = 0x3B, /* ( a b -- cmp ) Returns -1.0, 0.0, or +1.0 in Q16.16 */

    /* Warning Thresholds & Range Verification */
    OP_CHECK_RANGE       = 0x40, /* ( val -- val ) Alert if val < min or val > max [4B min, 4B max, 1B code] */
    OP_RANGE_CHECK       = 0x40, /* Canonical alias for OP_CHECK_RANGE */
    OP_CHECK_THRESH_HIGH = 0x41, /* ( val -- val ) Alert if val > thresh [4B thresh, 1B code] */
    OP_ALERT_CHECK       = 0x41, /* Canonical alias for OP_CHECK_THRESH_HIGH */
    OP_CHECK_THRESH_LOW  = 0x42, /* ( val -- val ) Alert if val < thresh [4B thresh, 1B code] */
    OP_CLAMP             = 0x43, /* ( val -- clamped ) Clamp to [min, max] [4B min, 4B max] */

    /* Stack Manipulation */
    OP_DUP               = 0x50, /* ( a -- a a ) Duplicate top stack item */
    OP_POP               = 0x51, /* ( a -- ) Discard top stack item */
    OP_SWAP              = 0x52, /* ( a b -- b a ) Swap top two stack items */

    /* Execution Termination */
    OP_HALT              = 0xFF  /* ( res -- res ) Terminate execution and yield top of stack */
} vm_opcode_t;

typedef vm_opcode_t mqb_opcode_t;

/* Human-readable mnemonic string lookup for disassembly and debug logging */
const char *vm_opcode_name(uint8_t opcode);

#endif /* VM_OPCODES_H */
