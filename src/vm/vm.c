#include "vm.h"
#include <string.h>

/* Global default and active engine instances */
static display_mapping_engine_t s_default_engine;
static display_mapping_engine_t *s_active_engine = NULL;
static bool s_default_inited = false;

/* Stack helpers */
static inline vm_error_t push(vm_context_t *ctx, int32_t val) {
    if (ctx->sp >= VM_STACK_DEPTH) {
        ctx->error = VM_ERR_STACK_OVERFLOW;
        return VM_ERR_STACK_OVERFLOW;
    }
    ctx->stack[ctx->sp++] = val;
    return VM_OK;
}

static inline vm_error_t pop(vm_context_t *ctx, int32_t *val) {
    if (ctx->sp == 0) {
        ctx->error = VM_ERR_STACK_UNDERFLOW;
        return VM_ERR_STACK_UNDERFLOW;
    }
    *val = ctx->stack[--ctx->sp];
    return VM_OK;
}

static inline vm_error_t peek(vm_context_t *ctx, int32_t *val) {
    if (ctx->sp == 0) {
        ctx->error = VM_ERR_STACK_UNDERFLOW;
        return VM_ERR_STACK_UNDERFLOW;
    }
    *val = ctx->stack[ctx->sp - 1];
    return VM_OK;
}

/* Portable Big-Endian serialization helpers */
static inline uint16_t read_u16_be(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static inline uint32_t read_u24_be(const uint8_t *p) {
    return ((uint32_t)p[0] << 16) | ((uint32_t)p[1] << 8) | (uint32_t)p[2];
}

static inline int32_t read_s32_be(const uint8_t *p) {
    return (int32_t)(((uint32_t)p[0] << 24) |
                     ((uint32_t)p[1] << 16) |
                     ((uint32_t)p[2] << 8)  |
                     ((uint32_t)p[3]));
}

static inline void write_u16_be(uint8_t *p, uint16_t val) {
    p[0] = (uint8_t)(val >> 8);
    p[1] = (uint8_t)(val & 0xFF);
}

static inline void write_s32_be(uint8_t *p, int32_t val) {
    p[0] = (uint8_t)(((uint32_t)val >> 24) & 0xFF);
    p[1] = (uint8_t)(((uint32_t)val >> 16) & 0xFF);
    p[2] = (uint8_t)(((uint32_t)val >> 8)  & 0xFF);
    p[3] = (uint8_t)(((uint32_t)val)       & 0xFF);
}

/* Human-readable opcode name lookup */
const char *vm_opcode_name(uint8_t opcode) {
    switch (opcode) {
        case OP_NOP:               return "OP_NOP";
        case OP_PUSH_CONST:        return "OP_PUSH_CONST";
        case OP_PUSH_BYTE:         return "OP_PUSH_BYTE";
        case OP_LOAD_RAW_U8:       return "OP_LOAD_RAW_U8";
        case OP_LOAD_RAW_U16_BE:   return "OP_LOAD_RAW_U16_BE";
        case OP_LOAD_RAW_U16_LE:   return "OP_LOAD_RAW_U16_LE";
        case OP_LOAD_RAW_S16_BE:   return "OP_LOAD_RAW_S16_BE";
        case OP_LOAD_RAW_U24_BE:   return "OP_LOAD_RAW_U24_BE";
        case OP_LOAD_RAW_U32_BE:   return "OP_LOAD_RAW_U32_BE";
        case OP_BIT_AND:           return "OP_BIT_AND";
        case OP_BIT_OR:            return "OP_BIT_OR";
        case OP_BIT_XOR:           return "OP_BIT_XOR";
        case OP_BIT_NOT:           return "OP_BIT_NOT";
        case OP_SHL:               return "OP_SHL";
        case OP_SHR:               return "OP_SHR";
        case OP_EXTRACT_BITS:      return "OP_EXTRACT_BITS";
        case OP_ADD:               return "OP_ADD";
        case OP_SUB:               return "OP_SUB";
        case OP_MUL:               return "OP_MUL";
        case OP_DIV:               return "OP_DIV";
        case OP_NEG:               return "OP_NEG";
        case OP_ABS:               return "OP_ABS";
        case OP_SCALE_OFFSET:      return "OP_SCALE_OFFSET";
        case OP_SCALE:             return "OP_SCALE";
        case OP_OFFSET:            return "OP_OFFSET";
        case OP_MIN:               return "OP_MIN";
        case OP_MAX:               return "OP_MAX";
        case OP_CMP:               return "OP_CMP";
        case OP_CHECK_RANGE:       return "OP_CHECK_RANGE";
        case OP_CHECK_THRESH_HIGH: return "OP_CHECK_THRESH_HIGH";
        case OP_CHECK_THRESH_LOW:  return "OP_CHECK_THRESH_LOW";
        case OP_CLAMP:             return "OP_CLAMP";
        case OP_DUP:               return "OP_DUP";
        case OP_POP:               return "OP_POP";
        case OP_SWAP:              return "OP_SWAP";
        case OP_HALT:              return "OP_HALT";
        default:                   return "OP_UNKNOWN";
    }
}

/* Initialize VM Execution Context */
void vm_context_init(vm_context_t *ctx, const uint8_t *raw_buf, uint16_t raw_len) {
    if (!ctx) return;
    memset(ctx->stack, 0, sizeof(ctx->stack));
    ctx->sp = 0;
    ctx->raw_buf = raw_buf;
    ctx->raw_len = raw_len;
    ctx->instructions_executed = 0;
    ctx->error = VM_OK;
    ctx->warning_active = false;
    ctx->alert_code = 0;
}

/* Execute Bytecode Stream */
vm_error_t vm_execute(vm_context_t *ctx, const uint8_t *bytecode, uint16_t code_len, int32_t *out_result) {
    if (!ctx || !bytecode) {
        if (ctx) ctx->error = VM_ERR_INVALID_PARAM;
        return VM_ERR_INVALID_PARAM;
    }

    uint16_t ip = 0;

    while (ip < code_len) {
        if (ctx->instructions_executed >= VM_MAX_INSTRUCTIONS) {
            ctx->error = VM_ERR_INSTRUCTION_LIMIT;
            return VM_ERR_INSTRUCTION_LIMIT;
        }

        ctx->instructions_executed++;
        uint8_t opcode = bytecode[ip++];

        switch (opcode) {
            case OP_NOP:
                break;

            case OP_PUSH_CONST: {
                if ((size_t)ip + 4 > code_len) {
                    ctx->error = VM_ERR_OUT_OF_BOUNDS;
                    return VM_ERR_OUT_OF_BOUNDS;
                }
                int32_t c = read_s32_be(&bytecode[ip]);
                ip += 4;
                if (push(ctx, c) != VM_OK) return ctx->error;
                break;
            }

            case OP_PUSH_BYTE: {
                if ((size_t)ip + 1 > code_len) {
                    ctx->error = VM_ERR_OUT_OF_BOUNDS;
                    return VM_ERR_OUT_OF_BOUNDS;
                }
                int8_t b = (int8_t)bytecode[ip++];
                if (push(ctx, Q16_FROM_INT(b)) != VM_OK) return ctx->error;
                break;
            }

            case OP_LOAD_RAW_U8: {
                if ((size_t)ip + 1 > code_len) {
                    ctx->error = VM_ERR_OUT_OF_BOUNDS;
                    return VM_ERR_OUT_OF_BOUNDS;
                }
                uint8_t offset = bytecode[ip++];
                if (!ctx->raw_buf || offset >= ctx->raw_len) {
                    ctx->error = VM_ERR_OUT_OF_BOUNDS;
                    return VM_ERR_OUT_OF_BOUNDS;
                }
                uint8_t val = ctx->raw_buf[offset];
                if (push(ctx, Q16_FROM_INT(val)) != VM_OK) return ctx->error;
                break;
            }

            case OP_LOAD_RAW_U16_BE: {
                if ((size_t)ip + 1 > code_len) {
                    ctx->error = VM_ERR_OUT_OF_BOUNDS;
                    return VM_ERR_OUT_OF_BOUNDS;
                }
                uint8_t offset = bytecode[ip++];
                if (!ctx->raw_buf || (uint32_t)offset + 1 >= ctx->raw_len) {
                    ctx->error = VM_ERR_OUT_OF_BOUNDS;
                    return VM_ERR_OUT_OF_BOUNDS;
                }
                uint16_t val = read_u16_be(&ctx->raw_buf[offset]);
                if (push(ctx, Q16_FROM_INT(val)) != VM_OK) return ctx->error;
                break;
            }

            case OP_LOAD_RAW_U16_LE: {
                if ((size_t)ip + 1 > code_len) {
                    ctx->error = VM_ERR_OUT_OF_BOUNDS;
                    return VM_ERR_OUT_OF_BOUNDS;
                }
                uint8_t offset = bytecode[ip++];
                if (!ctx->raw_buf || (uint32_t)offset + 1 >= ctx->raw_len) {
                    ctx->error = VM_ERR_OUT_OF_BOUNDS;
                    return VM_ERR_OUT_OF_BOUNDS;
                }
                uint16_t val = (uint16_t)ctx->raw_buf[offset] | ((uint16_t)ctx->raw_buf[offset + 1] << 8);
                if (push(ctx, Q16_FROM_INT(val)) != VM_OK) return ctx->error;
                break;
            }

            case OP_LOAD_RAW_S16_BE: {
                if ((size_t)ip + 1 > code_len) {
                    ctx->error = VM_ERR_OUT_OF_BOUNDS;
                    return VM_ERR_OUT_OF_BOUNDS;
                }
                uint8_t offset = bytecode[ip++];
                if (!ctx->raw_buf || (uint32_t)offset + 1 >= ctx->raw_len) {
                    ctx->error = VM_ERR_OUT_OF_BOUNDS;
                    return VM_ERR_OUT_OF_BOUNDS;
                }
                int16_t val = (int16_t)read_u16_be(&ctx->raw_buf[offset]);
                if (push(ctx, Q16_FROM_INT(val)) != VM_OK) return ctx->error;
                break;
            }

            case OP_LOAD_RAW_U24_BE: {
                if ((size_t)ip + 1 > code_len) {
                    ctx->error = VM_ERR_OUT_OF_BOUNDS;
                    return VM_ERR_OUT_OF_BOUNDS;
                }
                uint8_t offset = bytecode[ip++];
                if (!ctx->raw_buf || (uint32_t)offset + 2 >= ctx->raw_len) {
                    ctx->error = VM_ERR_OUT_OF_BOUNDS;
                    return VM_ERR_OUT_OF_BOUNDS;
                }
                uint32_t val = read_u24_be(&ctx->raw_buf[offset]);
                if (push(ctx, (int32_t)val) != VM_OK) return ctx->error;
                break;
            }

            case OP_LOAD_RAW_U32_BE: {
                if ((size_t)ip + 1 > code_len) {
                    ctx->error = VM_ERR_OUT_OF_BOUNDS;
                    return VM_ERR_OUT_OF_BOUNDS;
                }
                uint8_t offset = bytecode[ip++];
                if (!ctx->raw_buf || (uint32_t)offset + 3 >= ctx->raw_len) {
                    ctx->error = VM_ERR_OUT_OF_BOUNDS;
                    return VM_ERR_OUT_OF_BOUNDS;
                }
                uint32_t val = (uint32_t)read_s32_be(&ctx->raw_buf[offset]);
                if (push(ctx, (int32_t)val) != VM_OK) return ctx->error;
                break;
            }

            case OP_BIT_AND: {
                int32_t b = 0, a = 0;
                if (pop(ctx, &b) != VM_OK || pop(ctx, &a) != VM_OK) return ctx->error;
                if (push(ctx, a & b) != VM_OK) return ctx->error;
                break;
            }

            case OP_BIT_OR: {
                int32_t b = 0, a = 0;
                if (pop(ctx, &b) != VM_OK || pop(ctx, &a) != VM_OK) return ctx->error;
                if (push(ctx, a | b) != VM_OK) return ctx->error;
                break;
            }

            case OP_BIT_XOR: {
                int32_t b = 0, a = 0;
                if (pop(ctx, &b) != VM_OK || pop(ctx, &a) != VM_OK) return ctx->error;
                if (push(ctx, a ^ b) != VM_OK) return ctx->error;
                break;
            }

            case OP_BIT_NOT: {
                int32_t a = 0;
                if (pop(ctx, &a) != VM_OK) return ctx->error;
                if (push(ctx, ~a) != VM_OK) return ctx->error;
                break;
            }

            case OP_SHL: {
                int32_t n = 0, a = 0;
                if (pop(ctx, &n) != VM_OK || pop(ctx, &a) != VM_OK) return ctx->error;
                int32_t shift = (n >= 65536 || n < 0) ? (n >> 16) : n;
                if (shift < 0 || shift >= 32) {
                    ctx->error = VM_ERR_INVALID_PARAM;
                    return VM_ERR_INVALID_PARAM;
                }
                if (push(ctx, a << shift) != VM_OK) return ctx->error;
                break;
            }

            case OP_SHR: {
                int32_t n = 0, a = 0;
                if (pop(ctx, &n) != VM_OK || pop(ctx, &a) != VM_OK) return ctx->error;
                int32_t shift = (n >= 65536 || n < 0) ? (n >> 16) : n;
                if (shift < 0 || shift >= 32) {
                    ctx->error = VM_ERR_INVALID_PARAM;
                    return VM_ERR_INVALID_PARAM;
                }
                if (push(ctx, (int32_t)((uint32_t)a >> shift)) != VM_OK) return ctx->error;
                break;
            }

            case OP_EXTRACT_BITS: {
                if ((size_t)ip + 2 > code_len) {
                    ctx->error = VM_ERR_OUT_OF_BOUNDS;
                    return VM_ERR_OUT_OF_BOUNDS;
                }
                uint8_t start_bit = bytecode[ip++];
                uint8_t length = bytecode[ip++];
                if (length == 0 || length > 32 || start_bit >= 32) {
                    ctx->error = VM_ERR_INVALID_PARAM;
                    return VM_ERR_INVALID_PARAM;
                }
                int32_t a = 0;
                if (pop(ctx, &a) != VM_OK) return ctx->error;
                uint32_t val = (uint32_t)((a >= 65536 || a < 0) ? (a >> 16) : a);
                uint32_t mask = (length == 32) ? 0xFFFFFFFFU : ((1U << length) - 1U);
                uint32_t extracted = (val >> start_bit) & mask;
                if (push(ctx, Q16_FROM_INT(extracted)) != VM_OK) return ctx->error;
                break;
            }

            case OP_ADD: {
                int32_t b = 0, a = 0;
                if (pop(ctx, &b) != VM_OK || pop(ctx, &a) != VM_OK) return ctx->error;
                if (push(ctx, q16_add(a, b)) != VM_OK) return ctx->error;
                break;
            }

            case OP_SUB: {
                int32_t b = 0, a = 0;
                if (pop(ctx, &b) != VM_OK || pop(ctx, &a) != VM_OK) return ctx->error;
                if (push(ctx, q16_sub(a, b)) != VM_OK) return ctx->error;
                break;
            }

            case OP_MUL: {
                int32_t b = 0, a = 0;
                if (pop(ctx, &b) != VM_OK || pop(ctx, &a) != VM_OK) return ctx->error;
                if (push(ctx, q16_mul(a, b)) != VM_OK) return ctx->error;
                break;
            }

            case OP_DIV: {
                int32_t b = 0, a = 0;
                if (pop(ctx, &b) != VM_OK || pop(ctx, &a) != VM_OK) return ctx->error;
                if (b == 0) {
                    ctx->error = VM_ERR_DIV_BY_ZERO;
                    return VM_ERR_DIV_BY_ZERO;
                }
                if (push(ctx, q16_div(a, b)) != VM_OK) return ctx->error;
                break;
            }

            case OP_NEG: {
                int32_t a = 0;
                if (pop(ctx, &a) != VM_OK) return ctx->error;
                if (push(ctx, q16_neg(a)) != VM_OK) return ctx->error;
                break;
            }

            case OP_ABS: {
                int32_t a = 0;
                if (pop(ctx, &a) != VM_OK) return ctx->error;
                if (push(ctx, q16_abs(a)) != VM_OK) return ctx->error;
                break;
            }

            case OP_SCALE_OFFSET: {
                if ((size_t)ip + 12 > code_len) {
                    ctx->error = VM_ERR_OUT_OF_BOUNDS;
                    return VM_ERR_OUT_OF_BOUNDS;
                }
                int32_t mul = read_s32_be(&bytecode[ip]); ip += 4;
                int32_t div = read_s32_be(&bytecode[ip]); ip += 4;
                int32_t offset = read_s32_be(&bytecode[ip]); ip += 4;
                if (div == 0) {
                    ctx->error = VM_ERR_DIV_BY_ZERO;
                    return VM_ERR_DIV_BY_ZERO;
                }
                int32_t a = 0;
                if (pop(ctx, &a) != VM_OK) return ctx->error;
                if (push(ctx, q16_scale_offset(a, mul, div, offset)) != VM_OK) return ctx->error;
                break;
            }

            case OP_SCALE: {
                if ((size_t)ip + 8 > code_len) {
                    ctx->error = VM_ERR_OUT_OF_BOUNDS;
                    return VM_ERR_OUT_OF_BOUNDS;
                }
                int32_t mul = read_s32_be(&bytecode[ip]); ip += 4;
                int32_t div = read_s32_be(&bytecode[ip]); ip += 4;
                if (div == 0) {
                    ctx->error = VM_ERR_DIV_BY_ZERO;
                    return VM_ERR_DIV_BY_ZERO;
                }
                int32_t a = 0;
                if (pop(ctx, &a) != VM_OK) return ctx->error;
                if (push(ctx, q16_scale(a, mul, div)) != VM_OK) return ctx->error;
                break;
            }

            case OP_OFFSET: {
                if ((size_t)ip + 4 > code_len) {
                    ctx->error = VM_ERR_OUT_OF_BOUNDS;
                    return VM_ERR_OUT_OF_BOUNDS;
                }
                int32_t offset = read_s32_be(&bytecode[ip]); ip += 4;
                int32_t a = 0;
                if (pop(ctx, &a) != VM_OK) return ctx->error;
                if (push(ctx, q16_offset(a, offset)) != VM_OK) return ctx->error;
                break;
            }

            case OP_MIN: {
                int32_t b = 0, a = 0;
                if (pop(ctx, &b) != VM_OK || pop(ctx, &a) != VM_OK) return ctx->error;
                if (push(ctx, q16_min(a, b)) != VM_OK) return ctx->error;
                break;
            }

            case OP_MAX: {
                int32_t b = 0, a = 0;
                if (pop(ctx, &b) != VM_OK || pop(ctx, &a) != VM_OK) return ctx->error;
                if (push(ctx, q16_max(a, b)) != VM_OK) return ctx->error;
                break;
            }

            case OP_CMP: {
                int32_t b = 0, a = 0;
                if (pop(ctx, &b) != VM_OK || pop(ctx, &a) != VM_OK) return ctx->error;
                int32_t cmp = (a < b) ? -Q16_ONE : (a > b) ? Q16_ONE : 0;
                if (push(ctx, cmp) != VM_OK) return ctx->error;
                break;
            }

            case OP_CHECK_RANGE: {
                if ((size_t)ip + 9 > code_len) {
                    ctx->error = VM_ERR_OUT_OF_BOUNDS;
                    return VM_ERR_OUT_OF_BOUNDS;
                }
                int32_t r_min = read_s32_be(&bytecode[ip]); ip += 4;
                int32_t r_max = read_s32_be(&bytecode[ip]); ip += 4;
                uint8_t alert_code = bytecode[ip++];
                int32_t val = 0;
                if (peek(ctx, &val) != VM_OK) return ctx->error;
                if (val < r_min || val > r_max) {
                    ctx->warning_active = true;
                    ctx->alert_code = alert_code;
                }
                break;
            }

            case OP_CHECK_THRESH_HIGH: {
                if ((size_t)ip + 5 > code_len) {
                    ctx->error = VM_ERR_OUT_OF_BOUNDS;
                    return VM_ERR_OUT_OF_BOUNDS;
                }
                int32_t thresh = read_s32_be(&bytecode[ip]); ip += 4;
                uint8_t alert_code = bytecode[ip++];
                int32_t val = 0;
                if (peek(ctx, &val) != VM_OK) return ctx->error;
                if (val > thresh) {
                    ctx->warning_active = true;
                    ctx->alert_code = alert_code;
                }
                break;
            }

            case OP_CHECK_THRESH_LOW: {
                if ((size_t)ip + 5 > code_len) {
                    ctx->error = VM_ERR_OUT_OF_BOUNDS;
                    return VM_ERR_OUT_OF_BOUNDS;
                }
                int32_t thresh = read_s32_be(&bytecode[ip]); ip += 4;
                uint8_t alert_code = bytecode[ip++];
                int32_t val = 0;
                if (peek(ctx, &val) != VM_OK) return ctx->error;
                if (val < thresh) {
                    ctx->warning_active = true;
                    ctx->alert_code = alert_code;
                }
                break;
            }

            case OP_CLAMP: {
                if ((size_t)ip + 8 > code_len) {
                    ctx->error = VM_ERR_OUT_OF_BOUNDS;
                    return VM_ERR_OUT_OF_BOUNDS;
                }
                int32_t c_min = read_s32_be(&bytecode[ip]); ip += 4;
                int32_t c_max = read_s32_be(&bytecode[ip]); ip += 4;
                int32_t val = 0;
                if (pop(ctx, &val) != VM_OK) return ctx->error;
                if (push(ctx, q16_clamp(val, c_min, c_max)) != VM_OK) return ctx->error;
                break;
            }

            case OP_DUP: {
                int32_t val = 0;
                if (peek(ctx, &val) != VM_OK) return ctx->error;
                if (push(ctx, val) != VM_OK) return ctx->error;
                break;
            }

            case OP_POP: {
                int32_t val = 0;
                if (pop(ctx, &val) != VM_OK) return ctx->error;
                break;
            }

            case OP_SWAP: {
                int32_t b = 0, a = 0;
                if (pop(ctx, &b) != VM_OK || pop(ctx, &a) != VM_OK) return ctx->error;
                if (push(ctx, b) != VM_OK || push(ctx, a) != VM_OK) return ctx->error;
                break;
            }

            case OP_HALT:
                goto execution_complete;

            default:
                ctx->error = VM_ERR_UNKNOWN_OPCODE;
                return VM_ERR_UNKNOWN_OPCODE;
        }
    }

execution_complete:
    if (ctx->sp == 0) {
        ctx->error = VM_ERR_EMPTY_STACK;
        return VM_ERR_EMPTY_STACK;
    }

    if (out_result) {
        *out_result = ctx->stack[ctx->sp - 1];
    }
    return VM_OK;
}

/* CRC-16-CCITT Calculation */
uint16_t vm_crc16_ccitt(const uint8_t *data, size_t length) {
    if (!data) return 0;
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < length; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int b = 0; b < 8; b++) {
            if (crc & 0x8000) {
                crc = (uint16_t)((crc << 1) ^ 0x1021);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

/* Build Bytecode Container */
size_t vm_container_build(uint8_t sensor_id, uint16_t uds_did, const uint8_t *code, uint16_t code_len,
                          uint8_t *out_buf, size_t max_buf_len) {
    size_t total_len = VM_BYTECODE_HEADER_SIZE + (size_t)code_len + 2;
    if (!out_buf || max_buf_len < total_len || (!code && code_len > 0)) {
        return 0;
    }

    out_buf[0] = VM_BYTECODE_MAGIC_0;
    out_buf[1] = VM_BYTECODE_MAGIC_1;
    out_buf[2] = VM_BYTECODE_VERSION;
    out_buf[3] = sensor_id;
    write_u16_be(&out_buf[4], uds_did);
    write_u16_be(&out_buf[6], code_len);

    if (code_len > 0) {
        memcpy(&out_buf[VM_BYTECODE_HEADER_SIZE], code, code_len);
    }

    uint16_t crc = vm_crc16_ccitt(out_buf, VM_BYTECODE_HEADER_SIZE + code_len);
    write_u16_be(&out_buf[VM_BYTECODE_HEADER_SIZE + code_len], crc);

    return total_len;
}

/* Verify Bytecode Container */
vm_error_t vm_container_verify(const uint8_t *container, size_t container_len,
                               mqb_bytecode_header_t *out_header,
                               const uint8_t **out_code, uint16_t *out_code_len) {
    if (!container || container_len < VM_BYTECODE_HEADER_SIZE + 2) {
        return VM_ERR_OUT_OF_BOUNDS;
    }

    if (container[0] != VM_BYTECODE_MAGIC_0 || container[1] != VM_BYTECODE_MAGIC_1) {
        return VM_ERR_INVALID_MAGIC;
    }

    uint16_t code_len = read_u16_be(&container[6]);
    if (container_len != VM_BYTECODE_HEADER_SIZE + (size_t)code_len + 2) {
        return VM_ERR_OUT_OF_BOUNDS;
    }

    uint16_t expected_crc = vm_crc16_ccitt(container, VM_BYTECODE_HEADER_SIZE + code_len);
    uint16_t actual_crc = read_u16_be(&container[VM_BYTECODE_HEADER_SIZE + code_len]);
    if (expected_crc != actual_crc) {
        return VM_ERR_CRC_MISMATCH;
    }

    if (out_header) {
        *out_header = (mqb_bytecode_header_t){
            .magic = {container[0], container[1]},
            .version = container[2],
            .sensor_id = container[3],
            .uds_did = read_u16_be(&container[4]),
            .code_length = code_len
        };
    }
    if (out_code) *out_code = &container[VM_BYTECODE_HEADER_SIZE];
    if (out_code_len) *out_code_len = code_len;

    return VM_OK;
}

/* Execute Container directly */
vm_error_t vm_execute_container(vm_context_t *ctx, const uint8_t *container, size_t container_len,
                                int32_t *out_result) {
    if (!ctx || !container) {
        if (ctx) ctx->error = VM_ERR_INVALID_PARAM;
        return VM_ERR_INVALID_PARAM;
    }

    const uint8_t *code = NULL;
    uint16_t code_len = 0;

    vm_error_t err = vm_container_verify(container, container_len, NULL, &code, &code_len);
    if (err != VM_OK) {
        ctx->error = err;
        return err;
    }

    return vm_execute(ctx, code, code_len, out_result);
}

/* Emitter Helper Implementations */
size_t vm_emit_op(uint8_t *buf, size_t offset, vm_opcode_t op) {
    buf[offset++] = (uint8_t)op;
    return offset;
}

size_t vm_emit_push_const(uint8_t *buf, size_t offset, int32_t q16_val) {
    buf[offset++] = OP_PUSH_CONST;
    write_s32_be(&buf[offset], q16_val);
    return offset + 4;
}

size_t vm_emit_push_byte(uint8_t *buf, size_t offset, int8_t val) {
    buf[offset++] = OP_PUSH_BYTE;
    buf[offset++] = (uint8_t)val;
    return offset;
}

size_t vm_emit_load_raw_u8(uint8_t *buf, size_t offset, uint8_t raw_offset) {
    buf[offset++] = OP_LOAD_RAW_U8;
    buf[offset++] = raw_offset;
    return offset;
}

size_t vm_emit_load_raw_u16_be(uint8_t *buf, size_t offset, uint8_t raw_offset) {
    buf[offset++] = OP_LOAD_RAW_U16_BE;
    buf[offset++] = raw_offset;
    return offset;
}

size_t vm_emit_load_raw_u16_le(uint8_t *buf, size_t offset, uint8_t raw_offset) {
    buf[offset++] = OP_LOAD_RAW_U16_LE;
    buf[offset++] = raw_offset;
    return offset;
}

size_t vm_emit_load_raw_s16_be(uint8_t *buf, size_t offset, uint8_t raw_offset) {
    buf[offset++] = OP_LOAD_RAW_S16_BE;
    buf[offset++] = raw_offset;
    return offset;
}

size_t vm_emit_load_raw_u24_be(uint8_t *buf, size_t offset, uint8_t raw_offset) {
    buf[offset++] = OP_LOAD_RAW_U24_BE;
    buf[offset++] = raw_offset;
    return offset;
}

size_t vm_emit_load_raw_u32_be(uint8_t *buf, size_t offset, uint8_t raw_offset) {
    buf[offset++] = OP_LOAD_RAW_U32_BE;
    buf[offset++] = raw_offset;
    return offset;
}

size_t vm_emit_scale_offset(uint8_t *buf, size_t offset, int32_t mul, int32_t div, int32_t q16_offset) {
    buf[offset++] = OP_SCALE_OFFSET;
    write_s32_be(&buf[offset], mul); offset += 4;
    write_s32_be(&buf[offset], div); offset += 4;
    write_s32_be(&buf[offset], q16_offset); offset += 4;
    return offset;
}

size_t vm_emit_scale(uint8_t *buf, size_t offset, int32_t mul, int32_t div) {
    buf[offset++] = OP_SCALE;
    write_s32_be(&buf[offset], mul); offset += 4;
    write_s32_be(&buf[offset], div); offset += 4;
    return offset;
}

size_t vm_emit_offset(uint8_t *buf, size_t offset, int32_t q16_offset) {
    buf[offset++] = OP_OFFSET;
    write_s32_be(&buf[offset], q16_offset); offset += 4;
    return offset;
}

size_t vm_emit_check_range(uint8_t *buf, size_t offset, int32_t q16_min, int32_t q16_max, uint8_t alert_code) {
    buf[offset++] = OP_CHECK_RANGE;
    write_s32_be(&buf[offset], q16_min); offset += 4;
    write_s32_be(&buf[offset], q16_max); offset += 4;
    buf[offset++] = alert_code;
    return offset;
}

size_t vm_emit_check_thresh_high(uint8_t *buf, size_t offset, int32_t q16_thresh, uint8_t alert_code) {
    buf[offset++] = OP_CHECK_THRESH_HIGH;
    write_s32_be(&buf[offset], q16_thresh); offset += 4;
    buf[offset++] = alert_code;
    return offset;
}

size_t vm_emit_check_thresh_low(uint8_t *buf, size_t offset, int32_t q16_thresh, uint8_t alert_code) {
    buf[offset++] = OP_CHECK_THRESH_LOW;
    write_s32_be(&buf[offset], q16_thresh); offset += 4;
    buf[offset++] = alert_code;
    return offset;
}

size_t vm_emit_clamp(uint8_t *buf, size_t offset, int32_t q16_min, int32_t q16_max) {
    buf[offset++] = OP_CLAMP;
    write_s32_be(&buf[offset], q16_min); offset += 4;
    write_s32_be(&buf[offset], q16_max); offset += 4;
    return offset;
}

size_t vm_emit_extract_bits(uint8_t *buf, size_t offset, uint8_t start_bit, uint8_t length) {
    buf[offset++] = OP_EXTRACT_BITS;
    buf[offset++] = start_bit;
    buf[offset++] = length;
    return offset;
}

/* Dynamic 4-Slot Display Mapping Engine */
void vm_engine_init(display_mapping_engine_t *engine) {
    if (!engine) return;
    memset(engine, 0, sizeof(*engine));
    engine->global_brightness = 5;
    engine->night_mode = false;
}

vm_error_t vm_engine_bind_slot(display_mapping_engine_t *engine, uint8_t slot_idx,
                               telemetry_sensor_id_t sensor_id, uint16_t uds_did,
                               slot_format_t format, const uint8_t *bytecode, uint16_t bytecode_len) {
    if (!engine || slot_idx >= 4 || bytecode_len > VM_SLOT_BYTECODE_MAX) {
        return VM_ERR_INVALID_PARAM;
    }

    display_slot_binding_t *s = &engine->slots[slot_idx];
    s->sensor_id = sensor_id;
    s->uds_did = uds_did;
    s->format = format;
    s->last_value_q16 = 0;
    s->has_valid_data = false;
    s->warning_active = false;
    s->alert_code = 0;
    s->bytecode_len = bytecode_len;
    if (bytecode && bytecode_len > 0) {
        memcpy(s->bytecode, bytecode, bytecode_len);
    }

    return VM_OK;
}

/* Default Preset for Škoda Octavia A7 1.6 MPI CWVA */
void vm_engine_init_default(display_mapping_engine_t *engine) {
    if (!engine) return;
    vm_engine_init(engine);

    /* Slot 0: Oil Temp (DID 0x202F), warning > 108 C */
    {
        uint8_t code[32];
        size_t len = 0;
        len = vm_emit_load_raw_u16_be(code, len, 4);
        len = vm_emit_scale_offset(code, len, 1, 1, Q16_FROM_INT(-40));
        len = vm_emit_check_thresh_high(code, len, Q16_FROM_INT(108), 1);
        len = vm_emit_op(code, len, OP_HALT);
        vm_engine_bind_slot(engine, 0, SENSOR_OIL_TEMP, 0x202F, SLOT_FORMAT_INTEGER, code, (uint16_t)len);
    }

    /* Slot 1: Coolant Temp (DID 0xF405), warning > 105 C */
    {
        uint8_t code[32];
        size_t len = 0;
        len = vm_emit_load_raw_u8(code, len, 4);
        len = vm_emit_scale_offset(code, len, 1, 1, Q16_FROM_INT(-40));
        len = vm_emit_check_thresh_high(code, len, Q16_FROM_INT(105), 2);
        len = vm_emit_op(code, len, OP_HALT);
        vm_engine_bind_slot(engine, 1, SENSOR_COOLANT_TEMP, 0xF405, SLOT_FORMAT_INTEGER, code, (uint16_t)len);
    }

    /* Slot 2: Battery Voltage (DID 0x2012), 12.4V -> 124, warning < 11.9V or > 15.0V */
    {
        uint8_t code[32];
        size_t len = 0;
        len = vm_emit_load_raw_u16_be(code, len, 4);
        len = vm_emit_scale(code, len, 1, 1000);
        len = vm_emit_check_thresh_low(code, len, Q16_FROM_FLOAT(11.9f), 3);
        len = vm_emit_check_thresh_high(code, len, Q16_FROM_FLOAT(15.0f), 4);
        len = vm_emit_op(code, len, OP_HALT);
        vm_engine_bind_slot(engine, 2, SENSOR_BATTERY_VOLT, 0x2012, SLOT_FORMAT_TENTHS, code, (uint16_t)len);
    }

    /* Slot 3: Intake Air Temp (DID 0xF40F), warning > 65 C */
    {
        uint8_t code[32];
        size_t len = 0;
        len = vm_emit_load_raw_u8(code, len, 5);
        len = vm_emit_scale_offset(code, len, 1, 1, Q16_FROM_INT(-40));
        len = vm_emit_check_thresh_high(code, len, Q16_FROM_INT(65), 5);
        len = vm_emit_op(code, len, OP_HALT);
        vm_engine_bind_slot(engine, 3, SENSOR_INTAKE_TEMP, 0xF40F, SLOT_FORMAT_INTEGER, code, (uint16_t)len);
    }
}

static inline void vm_format_slot_value(slot_format_t format, int32_t val_q16,
                                        int32_t *out_val, uint8_t *out_decimals) {
    switch (format) {
        case SLOT_FORMAT_INTEGER:
            *out_val = Q16_TO_INT_ROUND(val_q16);
            *out_decimals = 0;
            break;
        case SLOT_FORMAT_TENTHS:
            *out_val = Q16_TO_TENTHS(val_q16);
            *out_decimals = 1;
            break;
        case SLOT_FORMAT_HUNDREDTHS:
            *out_val = Q16_TO_HUNDREDTHS(val_q16);
            *out_decimals = 2;
            break;
        case SLOT_FORMAT_RAW_HEX:
        default:
            *out_val = Q16_TO_INT(val_q16);
            *out_decimals = 0;
            break;
    }
}

/* Execute Mapping Engine */
void vm_engine_execute(display_mapping_engine_t *engine, const uint8_t *raw_buf, uint16_t raw_len,
                       display_slots_t *out_slots) {
    if (!engine || !out_slots) return;
    if (!raw_buf || raw_len == 0) {
        memset(out_slots, 0, sizeof(*out_slots));
        return;
    }

    /* Detect UDS service framing */
    uint16_t incoming_did = 0;
    bool has_did = false;
    const uint8_t *eval_buf = raw_buf;
    uint16_t eval_len = raw_len;
    uint8_t aligned_buf[32];

    if (raw_buf && raw_len >= 4 && raw_buf[1] == 0x62) {
        /* Single-frame CAN format: [PCI, 0x62, DID_HI, DID_LO, ...] */
        incoming_did = read_u16_be(&raw_buf[2]);
        has_did = true;
        if (incoming_did == 0xF405 && raw_len >= 6 && raw_buf[4] == 0x00 && raw_buf[5] != 0x00) {
            if (raw_len <= sizeof(aligned_buf)) {
                memcpy(aligned_buf, raw_buf, raw_len);
                aligned_buf[4] = raw_buf[5];
                eval_buf = aligned_buf;
            }
        }
    } else if (raw_buf && raw_len >= 3 && raw_buf[0] == 0x62) {
        /* Reassembled UDS payload: [0x62, DID_HI, DID_LO, ...] */
        incoming_did = read_u16_be(&raw_buf[1]);
        has_did = true;
        /* Prepend single dummy byte so byte offsets match canonical CAN single frame */
        if (raw_len < sizeof(aligned_buf) - 1) {
            aligned_buf[0] = 0x00;
            memcpy(&aligned_buf[1], raw_buf, raw_len);
            eval_buf = aligned_buf;
            eval_len = raw_len + 1;
        }
    }

    for (uint8_t i = 0; i < 4; i++) {
        display_slot_binding_t *s = &engine->slots[i];

        if (s->bytecode_len == 0) {
            out_slots->slot_active[i] = false;
            out_slots->slot_values[i] = 0;
            out_slots->slot_decimals[i] = 0;
            out_slots->slot_alerts[i] = false;
            continue;
        }

        /* If buffer has a DID, only execute the slot that matches this DID */
        if (has_did && s->uds_did != 0 && s->uds_did != incoming_did) {
            /* Retain previous values for this slot */
            out_slots->slot_active[i] = s->has_valid_data;
            out_slots->slot_alerts[i] = s->warning_active;
            if (s->has_valid_data) {
                vm_format_slot_value(s->format, s->last_value_q16,
                                     &out_slots->slot_values[i],
                                     &out_slots->slot_decimals[i]);
            } else {
                out_slots->slot_values[i] = 0;
                out_slots->slot_decimals[i] = 0;
            }
            continue;
        }

        /* Execute bytecode for this slot */
        vm_context_t ctx;
        vm_context_init(&ctx, eval_buf, eval_len);
        int32_t res_q16 = 0;
        vm_error_t err = vm_execute(&ctx, s->bytecode, s->bytecode_len, &res_q16);

        if (err == VM_OK) {
            s->last_value_q16 = res_q16;
            s->has_valid_data = true;
            s->warning_active = ctx.warning_active;
            s->alert_code = ctx.alert_code;

            out_slots->slot_active[i] = true;
            out_slots->slot_alerts[i] = ctx.warning_active;

            vm_format_slot_value(s->format, res_q16,
                                 &out_slots->slot_values[i],
                                 &out_slots->slot_decimals[i]);
        }
    }
}

void vm_set_active_engine(display_mapping_engine_t *engine) {
    s_active_engine = engine;
}

display_mapping_engine_t *vm_get_active_engine(void) {
    if (!s_active_engine) {
        if (!s_default_inited) {
            vm_engine_init_default(&s_default_engine);
            s_default_inited = true;
        }
        s_active_engine = &s_default_engine;
    }
    return s_active_engine;
}

/* Project Contract: Interface 4 Execution Tick */
void vm_execute_tick(const uint8_t *raw_uds_buf, uint16_t buf_len, display_slots_t *out_slots) {
    display_mapping_engine_t *engine = vm_get_active_engine();
    vm_engine_execute(engine, raw_uds_buf, buf_len, out_slots);
}
