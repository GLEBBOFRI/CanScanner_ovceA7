#include "vm/vm.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>

static int tests_run = 0;
static int tests_passed = 0;

#define TEST_ASSERT(cond, msg) do { \
    tests_run++; \
    if (!(cond)) { \
        printf("  [FAIL] %s:%d: %s\n", __FILE__, __LINE__, msg); \
    } else { \
        tests_passed++; \
        printf("  [OK]   %s\n", msg); \
    } \
} while(0)

/* 1. Q16.16 Fixed-Point Arithmetic Suite */
static void test_q16_arithmetic(void) {
    printf("--- Running test_q16_arithmetic ---\n");

    /* Integer conversions */
    q16_t val42 = Q16_FROM_INT(42);
    TEST_ASSERT(val42 == 2752512, "Q16_FROM_INT(42) exact binary value (42 << 16)");
    TEST_ASSERT(Q16_TO_INT(val42) == 42, "Q16_TO_INT(val42) is 42");

    q16_t val_neg = Q16_FROM_INT(-15);
    TEST_ASSERT(Q16_TO_INT(val_neg) == -15, "Q16_TO_INT(-15) is -15");

    /* Rounding conversions */
    q16_t val_round_up = Q16_FROM_INT(7) + (Q16_HALF + 100);
    q16_t val_round_down = Q16_FROM_INT(7) + (Q16_HALF - 100);
    TEST_ASSERT(Q16_TO_INT_ROUND(val_round_up) == 8, "Round up at > 0.5");
    TEST_ASSERT(Q16_TO_INT_ROUND(val_round_down) == 7, "Round down at < 0.5");

    /* Tenths and hundredths conversions */
    /* 12.4V: in Q16 = 12 * 65536 + 0.4 * 65536 = 786432 + 26214 = 812646 */
    q16_t volt_12_4 = (q16_t)(((int64_t)124 * Q16_ONE) / 10);
    TEST_ASSERT(Q16_TO_TENTHS(volt_12_4) == 124, "Q16_TO_TENTHS(12.4V) is 124");

    q16_t val_1_25 = (q16_t)(((int64_t)125 * Q16_ONE) / 100);
    TEST_ASSERT(Q16_TO_HUNDREDTHS(val_1_25) == 125, "Q16_TO_HUNDREDTHS(1.25) is 125");

    /* Addition & Subtraction */
    q16_t a = Q16_FROM_INT(100);
    q16_t b = Q16_FROM_INT(40);
    TEST_ASSERT(Q16_TO_INT(q16_add(a, b)) == 140, "100 + 40 == 140");
    TEST_ASSERT(Q16_TO_INT(q16_sub(a, b)) == 60, "100 - 40 == 60");
    TEST_ASSERT(Q16_TO_INT(q16_sub(b, a)) == -60, "40 - 100 == -60");

    /* Multiplication (2.5 * 4.0 = 10.0) */
    q16_t q_2_5 = Q16_FROM_INT(2) + Q16_HALF;
    q16_t q_4_0 = Q16_FROM_INT(4);
    q16_t prod = q16_mul(q_2_5, q_4_0);
    TEST_ASSERT(Q16_TO_INT(prod) == 10, "2.5 * 4.0 == 10.0");

    /* Division (10.0 / 4.0 = 2.5) */
    q16_t q_10_0 = Q16_FROM_INT(10);
    q16_t quot = q16_div(q_10_0, q_4_0);
    TEST_ASSERT(quot == q_2_5, "10.0 / 4.0 == 2.5 in Q16");

    /* Zero Division Safety */
    q16_t div_zero = q16_div(q_10_0, 0);
    TEST_ASSERT(div_zero == 0, "q16_div by zero returns 0 safely");

    /* Negation and Absolute value */
    TEST_ASSERT(Q16_TO_INT(q16_neg(a)) == -100, "q16_neg(100) == -100");
    TEST_ASSERT(Q16_TO_INT(q16_abs(q16_neg(a))) == 100, "q16_abs(-100) == 100");

    /* Min, Max, Clamp */
    TEST_ASSERT(q16_min(a, b) == b, "q16_min(100, 40) == 40");
    TEST_ASSERT(q16_max(a, b) == a, "q16_max(100, 40) == 100");
    TEST_ASSERT(q16_clamp(Q16_FROM_INT(150), b, a) == a, "q16_clamp(150, 40, 100) == 100");
    TEST_ASSERT(q16_clamp(Q16_FROM_INT(20), b, a) == b, "q16_clamp(20, 40, 100) == 40");
    TEST_ASSERT(q16_clamp(Q16_FROM_INT(70), b, a) == Q16_FROM_INT(70), "q16_clamp(70, 40, 100) == 70");

    /* Scale & Offset */
    /* Oil Temp formula: (135 * 1) / 1 + (-40) = 95 */
    q16_t raw_oil = Q16_FROM_INT(135);
    q16_t deg_c = q16_scale_offset(raw_oil, 1, 1, Q16_FROM_INT(-40));
    TEST_ASSERT(Q16_TO_INT(deg_c) == 95, "Oil temp: (135 * 1)/1 - 40 == 95 C");

    /* Scale 0.1: (1350 * 1) / 10 + (-40) = 95 */
    q16_t raw_oil_tenths = Q16_FROM_INT(1350);
    q16_t deg_c_tenths = q16_scale_offset(raw_oil_tenths, 1, 10, Q16_FROM_INT(-40));
    TEST_ASSERT(Q16_TO_INT(deg_c_tenths) == 95, "Oil temp tenths: (1350 * 1)/10 - 40 == 95 C");
}

/* 2. Opcode Execution Correctness Suite */
static void test_opcode_execution(void) {
    printf("--- Running test_opcode_execution ---\n");

    vm_context_t ctx;
    uint8_t code[64];
    int32_t result = 0;
    vm_error_t err;

    /* NOP & PUSH_CONST */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_op(code, len, OP_NOP);
        len = vm_emit_push_const(code, len, Q16_FROM_INT(1234));
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "NOP + PUSH_CONST execution successful");
        TEST_ASSERT(Q16_TO_INT(result) == 1234, "PUSH_CONST yielded 1234");
        TEST_ASSERT(ctx.instructions_executed == 3, "Executed exactly 3 instructions");
    }

    /* PUSH_BYTE (signed 8-bit to Q16) */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_push_byte(code, len, -42);
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "PUSH_BYTE execution successful");
        TEST_ASSERT(Q16_TO_INT(result) == -42, "PUSH_BYTE yielded -42");
    }

    /* ADD, SUB, MUL, DIV */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        /* (30 + 12) * 2 / 7 = 12 */
        len = vm_emit_push_const(code, len, Q16_FROM_INT(30));
        len = vm_emit_push_const(code, len, Q16_FROM_INT(12));
        len = vm_emit_op(code, len, OP_ADD);
        len = vm_emit_push_const(code, len, Q16_FROM_INT(2));
        len = vm_emit_op(code, len, OP_MUL);
        len = vm_emit_push_const(code, len, Q16_FROM_INT(7));
        len = vm_emit_op(code, len, OP_DIV);
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "Arithmetic expression executed");
        TEST_ASSERT(Q16_TO_INT(result) == 12, "Expression (30+12)*2/7 == 12");
    }

    /* NEG, ABS, MIN, MAX, CMP */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_push_const(code, len, Q16_FROM_INT(50));
        len = vm_emit_op(code, len, OP_NEG);
        len = vm_emit_op(code, len, OP_ABS);
        len = vm_emit_push_const(code, len, Q16_FROM_INT(80));
        len = vm_emit_op(code, len, OP_MIN); /* min(50, 80) = 50 */
        len = vm_emit_push_const(code, len, Q16_FROM_INT(20));
        len = vm_emit_op(code, len, OP_MAX); /* max(50, 20) = 50 */
        len = vm_emit_push_const(code, len, Q16_FROM_INT(30));
        len = vm_emit_op(code, len, OP_CMP); /* cmp(50, 30) = +1 */
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "NEG, ABS, MIN, MAX, CMP executed");
        TEST_ASSERT(result == Q16_ONE, "CMP(50, 30) returned +1.0 Q16");
    }

    /* Stack operations: DUP, SWAP, POP */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_push_const(code, len, Q16_FROM_INT(10));
        len = vm_emit_op(code, len, OP_DUP);  /* stack: 10, 10 */
        len = vm_emit_push_const(code, len, Q16_FROM_INT(5)); /* stack: 10, 10, 5 */
        len = vm_emit_op(code, len, OP_SWAP); /* stack: 10, 5, 10 */
        len = vm_emit_op(code, len, OP_POP);  /* stack: 10, 5 */
        len = vm_emit_op(code, len, OP_SUB);  /* 10 - 5 = 5 */
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "DUP, SWAP, POP executed");
        TEST_ASSERT(Q16_TO_INT(result) == 5, "Stack manipulation result is 5");
    }

    /* CLAMP, SCALE, OFFSET */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_push_const(code, len, Q16_FROM_INT(200));
        len = vm_emit_scale(code, len, 1, 2); /* 200 / 2 = 100 */
        len = vm_emit_offset(code, len, Q16_FROM_INT(25)); /* 100 + 25 = 125 */
        len = vm_emit_clamp(code, len, Q16_FROM_INT(0), Q16_FROM_INT(110)); /* clamp to 110 */
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "SCALE, OFFSET, CLAMP executed");
        TEST_ASSERT(Q16_TO_INT(result) == 110, "Clamped result is 110");
    }
}

/* 3. Bitwise & Bitfield Extraction Suite */
static void test_bitwise_and_bitfield(void) {
    printf("--- Running test_bitwise_and_bitfield ---\n");

    vm_context_t ctx;
    uint8_t code[64];
    int32_t result = 0;
    vm_error_t err;

    /* OP_BIT_AND / OP_MASK */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_push_const(code, len, Q16_FROM_INT(0x5A));
        len = vm_emit_push_const(code, len, Q16_FROM_INT(0x0F));
        len = vm_emit_op(code, len, OP_BIT_AND);
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "BIT_AND executed");
        TEST_ASSERT(Q16_TO_INT(result) == 0x0A, "0x5A & 0x0F == 0x0A");
    }

    /* OP_BIT_OR, OP_BIT_XOR, OP_BIT_NOT */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_push_const(code, len, Q16_FROM_INT(0x50));
        len = vm_emit_push_const(code, len, Q16_FROM_INT(0x0A));
        len = vm_emit_op(code, len, OP_BIT_OR); /* 0x5A */
        len = vm_emit_push_const(code, len, Q16_FROM_INT(0x0F));
        len = vm_emit_op(code, len, OP_BIT_XOR); /* 0x55 */
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "BIT_OR, BIT_XOR executed");
        TEST_ASSERT(Q16_TO_INT(result) == 0x55, "(0x50 | 0x0A) ^ 0x0F == 0x55");
    }

    /* Shifts: OP_SHL, OP_SHR */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_push_const(code, len, Q16_FROM_INT(0x01));
        len = vm_emit_push_const(code, len, 4); /* shift by 4 */
        len = vm_emit_op(code, len, OP_SHL);
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "SHL executed");
        TEST_ASSERT(Q16_TO_INT(result) == 0x10, "1 << 4 == 16 (0x10)");
    }

    /* OP_EXTRACT_BITS */
    {
        /* Extract bits [5:2] of 0b11011100 = 0xDC */
        /* bits: (0xDC >> 2) & 0x0F = (0x37) & 0x0F = 0x07 */
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_push_const(code, len, Q16_FROM_INT(0xDC));
        len = vm_emit_extract_bits(code, len, 2, 4);
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "EXTRACT_BITS executed");
        TEST_ASSERT(Q16_TO_INT(result) == 0x07, "Extracted bits [5:2] of 0xDC == 0x07");
    }
}

/* 4. Raw Buffer Ingestion Suite */
static void test_raw_buffer_loading(void) {
    printf("--- Running test_raw_buffer_loading ---\n");

    /* Simulated CAN / UDS response payload:
     * [0] = 0x05 (PCI len)
     * [1] = 0x62 (Service)
     * [2] = 0x20 (DID MSB)
     * [3] = 0x2F (DID LSB)
     * [4] = 0x12 (Data 0)
     * [5] = 0x34 (Data 1)
     * [6] = 0x56 (Data 2)
     * [7] = 0x78 (Data 3)
     */
    uint8_t raw_data[8] = { 0x05, 0x62, 0x20, 0x2F, 0x12, 0x34, 0x56, 0x78 };

    vm_context_t ctx;
    uint8_t code[64];
    int32_t result = 0;
    vm_error_t err;

    /* LOAD_RAW_U8 */
    {
        vm_context_init(&ctx, raw_data, sizeof(raw_data));
        size_t len = 0;
        len = vm_emit_load_raw_u8(code, len, 4);
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "LOAD_RAW_U8 executed");
        TEST_ASSERT(Q16_TO_INT(result) == 0x12, "Loaded byte at index 4 is 0x12");
    }

    /* LOAD_RAW_U16_BE and U16_LE */
    {
        vm_context_init(&ctx, raw_data, sizeof(raw_data));
        size_t len = 0;
        len = vm_emit_load_raw_u16_be(code, len, 4);
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "LOAD_RAW_U16_BE executed");
        TEST_ASSERT(Q16_TO_INT(result) == 0x1234, "Loaded U16 BE at 4 is 0x1234");

        vm_context_init(&ctx, raw_data, sizeof(raw_data));
        len = 0;
        len = vm_emit_load_raw_u16_le(code, len, 4);
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "LOAD_RAW_U16_LE executed");
        TEST_ASSERT(Q16_TO_INT(result) == 0x3412, "Loaded U16 LE at 4 is 0x3412");
    }

    /* LOAD_RAW_S16_BE (signed) */
    {
        uint8_t signed_buf[4] = { 0xFF, 0xD8, 0x00, 0x00 }; /* 0xFFD8 = -40 in int16 */
        vm_context_init(&ctx, signed_buf, sizeof(signed_buf));
        size_t len = 0;
        len = vm_emit_load_raw_s16_be(code, len, 0);
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "LOAD_RAW_S16_BE executed");
        TEST_ASSERT(Q16_TO_INT(result) == -40, "Loaded S16 BE 0xFFD8 is -40");
    }

    /* LOAD_RAW_U24_BE and U32_BE */
    {
        vm_context_init(&ctx, raw_data, sizeof(raw_data));
        size_t len = 0;
        len = vm_emit_load_raw_u24_be(code, len, 4);
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "LOAD_RAW_U24_BE executed");
        TEST_ASSERT(result == 0x123456, "Loaded U24 BE at 4 is 0x123456");

        vm_context_init(&ctx, raw_data, sizeof(raw_data));
        len = 0;
        len = vm_emit_load_raw_u32_be(code, len, 4);
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "LOAD_RAW_U32_BE executed");
        TEST_ASSERT((uint32_t)result == 0x12345678U, "Loaded U32 BE at 4 is 0x12345678");
    }
}

/* 5. Stack Boundary Conditions & Zero Runtime Allocation Suite */
static void test_stack_boundary_conditions(void) {
    printf("--- Running test_stack_boundary_conditions ---\n");

    vm_context_t ctx;
    uint8_t code[128];
    int32_t result = 0;
    vm_error_t err;

    /* Stack Underflow on empty pop */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_op(code, len, OP_POP);
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_ERR_STACK_UNDERFLOW, "POP on empty stack returns VM_ERR_STACK_UNDERFLOW");
    }

    /* Stack Underflow on binary operation with single operand */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_push_const(code, len, Q16_FROM_INT(10));
        len = vm_emit_op(code, len, OP_ADD); /* Requires 2 operands */
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_ERR_STACK_UNDERFLOW, "ADD with 1 operand returns VM_ERR_STACK_UNDERFLOW");
    }

    /* Stack Overflow on exceeding 16 operands */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        for (int i = 0; i < 17; i++) {
            len = vm_emit_push_byte(code, len, (int8_t)i);
        }
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_ERR_STACK_OVERFLOW, "Pushing 17 operands triggers VM_ERR_STACK_OVERFLOW");
        TEST_ASSERT(ctx.sp == VM_STACK_DEPTH, "Stack depth clamped at 16");
    }

    /* Empty stack at completion */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_op(code, len, OP_NOP);
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_ERR_EMPTY_STACK, "Halting with empty stack returns VM_ERR_EMPTY_STACK");
    }
}

/* 6. Error Handling & Safety Suite */
static void test_safety_and_errors(void) {
    printf("--- Running test_safety_and_errors ---\n");

    vm_context_t ctx;
    uint8_t code[64];
    int32_t result = 0;
    vm_error_t err;

    /* Division by Zero Handling */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_push_const(code, len, Q16_FROM_INT(100));
        len = vm_emit_push_const(code, len, 0);
        len = vm_emit_op(code, len, OP_DIV);
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_ERR_DIV_BY_ZERO, "Division by zero caught cleanly");
    }

    /* Zero Division in OP_SCALE */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_push_const(code, len, Q16_FROM_INT(100));
        len = vm_emit_scale(code, len, 1, 0);
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_ERR_DIV_BY_ZERO, "OP_SCALE with div=0 returns VM_ERR_DIV_BY_ZERO");
    }

    /* Out of bounds buffer load */
    {
        uint8_t short_buf[2] = { 0x01, 0x02 };
        vm_context_init(&ctx, short_buf, sizeof(short_buf));
        size_t len = 0;
        len = vm_emit_load_raw_u8(code, len, 5); /* index 5 out of range */
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_ERR_OUT_OF_BOUNDS, "Buffer overrun prevented with VM_ERR_OUT_OF_BOUNDS");
    }

    /* Truncated bytecode instruction */
    {
        vm_context_init(&ctx, NULL, 0);
        code[0] = OP_PUSH_CONST; /* Missing 4-byte operand */
        err = vm_execute(&ctx, code, 1, &result);
        TEST_ASSERT(err == VM_ERR_OUT_OF_BOUNDS, "Truncated instruction triggers VM_ERR_OUT_OF_BOUNDS");
    }

    /* Unknown opcode handling */
    {
        vm_context_init(&ctx, NULL, 0);
        code[0] = 0xEE; /* Invalid opcode */
        err = vm_execute(&ctx, code, 1, &result);
        TEST_ASSERT(err == VM_ERR_UNKNOWN_OPCODE, "Unknown opcode triggers VM_ERR_UNKNOWN_OPCODE");
    }

    /* Bounded execution limit (< 256 instructions) */
    {
        vm_context_init(&ctx, NULL, 0);
        ctx.instructions_executed = 256; /* Already reached bound */
        size_t len = 0;
        len = vm_emit_push_byte(code, len, 1);
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_ERR_INSTRUCTION_LIMIT, "Instruction limit capped at 256");
    }
}

/* 7. Bytecode Container & CRC-16-CCITT Verification Suite */
static void test_container_and_crc(void) {
    printf("--- Running test_container_and_crc ---\n");

    /* Check CRC-16-CCITT known standard test vector: "123456789" -> 0x29B1 */
    const uint8_t test_vec[] = "123456789";
    uint16_t crc = vm_crc16_ccitt(test_vec, 9);
    TEST_ASSERT(crc == 0x29B1, "CRC-16-CCITT('123456789') == 0x29B1");

    /* Build valid container */
    uint8_t payload[32];
    size_t code_len = 0;
    code_len = vm_emit_push_const(payload, code_len, Q16_FROM_INT(88));
    code_len = vm_emit_op(payload, code_len, OP_HALT);

    uint8_t container[64];
    size_t cont_len = vm_container_build(SENSOR_OIL_TEMP, 0x202F, payload, (uint16_t)code_len,
                                         container, sizeof(container));
    TEST_ASSERT(cont_len == VM_BYTECODE_HEADER_SIZE + code_len + 2, "Built container has expected size");

    /* Verify container integrity */
    mqb_bytecode_header_t hdr = {0};
    const uint8_t *extracted_code = NULL;
    uint16_t extracted_len = 0;
    vm_error_t err = vm_container_verify(container, cont_len, &hdr, &extracted_code, &extracted_len);
    TEST_ASSERT(err == VM_OK, "Valid container passed verification");
    TEST_ASSERT(hdr.magic[0] == 'M' && hdr.magic[1] == 'Q', "Header magic is 'MQ'");
    TEST_ASSERT(extracted_len == code_len, "Extracted code length matches");

    /* Execute container directly */
    vm_context_t ctx;
    vm_context_init(&ctx, NULL, 0);
    int32_t result = 0;
    err = vm_execute_container(&ctx, container, cont_len, &result);
    TEST_ASSERT(err == VM_OK, "Container executed successfully");
    TEST_ASSERT(Q16_TO_INT(result) == 88, "Container yielded correct result 88");

    /* Verify corruption detection: corrupted magic */
    container[0] = 'X';
    err = vm_container_verify(container, cont_len, &hdr, &extracted_code, &extracted_len);
    TEST_ASSERT(err == VM_ERR_INVALID_MAGIC, "Corrupted magic triggers VM_ERR_INVALID_MAGIC");
    container[0] = 'M'; /* Restore */

    /* Verify corruption detection: corrupted code byte */
    container[VM_BYTECODE_HEADER_SIZE] ^= 0xFF;
    err = vm_container_verify(container, cont_len, &hdr, &extracted_code, &extracted_len);
    TEST_ASSERT(err == VM_ERR_CRC_MISMATCH, "Tampered payload triggers VM_ERR_CRC_MISMATCH");
}

/* 8. Warning & Range Threshold Triggers Suite */
static void test_warning_and_thresholds(void) {
    printf("--- Running test_warning_and_thresholds ---\n");

    vm_context_t ctx;
    uint8_t code[64];
    int32_t result = 0;
    vm_error_t err;

    /* OP_CHECK_RANGE: inside range [20, 80] */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_push_const(code, len, Q16_FROM_INT(50));
        len = vm_emit_check_range(code, len, Q16_FROM_INT(20), Q16_FROM_INT(80), 0xAA);
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "CHECK_RANGE in range executed");
        TEST_ASSERT(!ctx.warning_active, "Value 50 within [20, 80] -> no warning");
    }

    /* OP_CHECK_RANGE: outside range (> 80) */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_push_const(code, len, Q16_FROM_INT(95));
        len = vm_emit_check_range(code, len, Q16_FROM_INT(20), Q16_FROM_INT(80), 0xAA);
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "CHECK_RANGE outside range executed");
        TEST_ASSERT(ctx.warning_active && ctx.alert_code == 0xAA, "Value 95 > 80 -> alert triggered");
    }

    /* Škoda Octavia A7 EA211 CWVA Specific Alert Triggers */
    /* 1. Oil Temp: Threshold > 108 C */
    {
        /* Normal oil temp: 95 C */
        uint8_t raw_normal[8] = { 0x05, 0x62, 0x20, 0x2F, 0x00, 135, 0x00, 0x00 }; /* 135 - 40 = 95 */
        vm_context_init(&ctx, raw_normal, sizeof(raw_normal));
        size_t len = 0;
        len = vm_emit_load_raw_u8(code, len, 5);
        len = vm_emit_scale_offset(code, len, 1, 1, Q16_FROM_INT(-40));
        len = vm_emit_check_thresh_high(code, len, Q16_FROM_INT(108), 1);
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "Oil temp 95 C executed");
        TEST_ASSERT(Q16_TO_INT(result) == 95, "Evaluated oil temp is 95 C");
        TEST_ASSERT(!ctx.warning_active, "Oil temp 95 C <= 108 C -> no warning");

        /* Overheating oil temp: 110 C (110 + 40 = 150) */
        uint8_t raw_overheat[8] = { 0x05, 0x62, 0x20, 0x2F, 0x00, 150, 0x00, 0x00 };
        vm_context_init(&ctx, raw_overheat, sizeof(raw_overheat));
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "Oil temp 110 C executed");
        TEST_ASSERT(Q16_TO_INT(result) == 110, "Evaluated oil temp is 110 C");
        TEST_ASSERT(ctx.warning_active && ctx.alert_code == 1, "Oil temp 110 C > 108 C -> warning active!");
    }

    /* 2. Battery Voltage: Warning if < 11.9V or > 15.0V */
    {
        /* Normal battery: 12.4V (12400 mV = 0x3070) */
        uint8_t raw_bat_ok[8] = { 0x05, 0x62, 0x20, 0x12, 0x30, 0x70, 0x00, 0x00 };
        vm_context_init(&ctx, raw_bat_ok, sizeof(raw_bat_ok));
        size_t len = 0;
        len = vm_emit_load_raw_u16_be(code, len, 4);
        len = vm_emit_scale(code, len, 1, 1000);
        len = vm_emit_check_thresh_low(code, len, Q16_FROM_FLOAT(11.9f), 3);
        len = vm_emit_check_thresh_high(code, len, Q16_FROM_FLOAT(15.0f), 4);
        len = vm_emit_op(code, len, OP_HALT);

        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "Battery 12.4V evaluated");
        TEST_ASSERT(Q16_TO_TENTHS(result) == 124, "Battery tenths is 124");
        TEST_ASSERT(!ctx.warning_active, "12.4V normal -> no warning");

        /* Failing alternator: 11.5V (11500 mV = 0x2CEC) */
        uint8_t raw_bat_low[8] = { 0x05, 0x62, 0x20, 0x12, 0x2C, 0xEC, 0x00, 0x00 };
        vm_context_init(&ctx, raw_bat_low, sizeof(raw_bat_low));
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "Battery 11.5V evaluated");
        TEST_ASSERT(ctx.warning_active && ctx.alert_code == 3, "Battery 11.5V < 11.9V -> warning active!");

        /* Overcharging alternator: 15.2V (15200 mV = 0x3B60) */
        uint8_t raw_bat_high[8] = { 0x05, 0x62, 0x20, 0x12, 0x3B, 0x60, 0x00, 0x00 };
        vm_context_init(&ctx, raw_bat_high, sizeof(raw_bat_high));
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        TEST_ASSERT(err == VM_OK, "Battery 15.2V evaluated");
        TEST_ASSERT(ctx.warning_active && ctx.alert_code == 4, "Battery 15.2V > 15.0V -> warning active!");
    }
}

/* 9. Dynamic 4-Slot Display Mapping Engine Suite */
static void test_display_mapping_engine(void) {
    printf("--- Running test_display_mapping_engine ---\n");

    display_mapping_engine_t engine;
    vm_engine_init_default(&engine);
    display_slots_t slots;
    memset(&slots, 0, sizeof(slots));

    /* Frame 1: Real Oil Temp 95 C (DID 0x202F, byte 5 = 135 = 0x87) */
    uint8_t oil_frame[8] = { 0x05, 0x62, 0x20, 0x2F, 0x00, 135, 0x00, 0x00 };
    vm_engine_execute(&engine, oil_frame, sizeof(oil_frame), &slots);

    TEST_ASSERT(slots.slot_active[0], "Slot 0 (Oil Temp) is active");
    TEST_ASSERT(slots.slot_values[0] == 95, "Slot 0 value is 95 C");
    TEST_ASSERT(slots.slot_decimals[0] == 0, "Slot 0 decimals is 0");
    TEST_ASSERT(!slots.slot_alerts[0], "Slot 0 alert is false");

    /* Frame 2: Coolant Temp 90 C (DID 0xF405, byte 5 = 130 = 0x82) */
    uint8_t coolant_frame[8] = { 0x05, 0x62, 0xF4, 0x05, 0x00, 130, 0x00, 0x00 };
    vm_engine_execute(&engine, coolant_frame, sizeof(coolant_frame), &slots);

    TEST_ASSERT(slots.slot_active[1], "Slot 1 (Coolant Temp) is active");
    TEST_ASSERT(slots.slot_values[1] == 90, "Slot 1 value is 90 C");
    TEST_ASSERT(slots.slot_decimals[1] == 0, "Slot 1 decimals is 0");
    TEST_ASSERT(!slots.slot_alerts[1], "Slot 1 alert is false");
    TEST_ASSERT(slots.slot_values[0] == 95, "Slot 0 retains oil temp 95 C");

    /* Frame 3: Battery Voltage 14.2V (DID 0x2012, 14200 mV = 0x3778) */
    uint8_t bat_frame[8] = { 0x05, 0x62, 0x20, 0x12, 0x37, 0x78, 0x00, 0x00 };
    vm_engine_execute(&engine, bat_frame, sizeof(bat_frame), &slots);

    TEST_ASSERT(slots.slot_active[2], "Slot 2 (Battery Volt) is active");
    TEST_ASSERT(slots.slot_values[2] == 142, "Slot 2 value is 142 (14.2V)");
    TEST_ASSERT(slots.slot_decimals[2] == 1, "Slot 2 decimals is 1 (X.X format)");
    TEST_ASSERT(!slots.slot_alerts[2], "Slot 2 alert is false");

    /* Frame 4: Coolant Overheating 112 C (112 + 40 = 152 = 0x98) */
    uint8_t coolant_hot[8] = { 0x05, 0x62, 0xF4, 0x05, 0x00, 152, 0x00, 0x00 };
    vm_engine_execute(&engine, coolant_hot, sizeof(coolant_hot), &slots);

    TEST_ASSERT(slots.slot_values[1] == 112, "Slot 1 updated to 112 C");
    TEST_ASSERT(slots.slot_alerts[1], "Slot 1 alert triggered (> 105 C)");

    /* Reassembled UDS Payload test (without PCI byte) */
    /* Oil Temp 75 C from dump octavia_mqb_sample.log: 0x62 0x20 0x2F 0x00 0x73 */
    uint8_t dump_uds[5] = { 0x62, 0x20, 0x2F, 0x00, 0x73 };
    vm_engine_execute(&engine, dump_uds, sizeof(dump_uds), &slots);
    TEST_ASSERT(slots.slot_values[0] == 75, "Parsed real dump 75 C from octavia_mqb_sample.log");
    TEST_ASSERT(!slots.slot_alerts[0], "75 C is normal -> no alert");

    /* Direct Contract Function: vm_execute_tick */
    display_slots_t tick_slots;
    memset(&tick_slots, 0, sizeof(tick_slots));
    vm_set_active_engine(NULL); /* Test auto-initialization */
    vm_execute_tick(oil_frame, sizeof(oil_frame), &tick_slots);
    TEST_ASSERT(tick_slots.slot_active[0], "vm_execute_tick activated Slot 0");
    TEST_ASSERT(tick_slots.slot_values[0] == 95, "vm_execute_tick evaluated Slot 0 to 95 C");

    /* Dynamic Slot Rebinding: Rebind Slot 3 to Boost Pressure (DID 0xF40C, absolute mbar) */
    uint8_t boost_code[32];
    size_t blen = 0;
    blen = vm_emit_load_raw_u16_be(boost_code, blen, 4);
    blen = vm_emit_op(boost_code, blen, OP_HALT);
    vm_error_t err = vm_engine_bind_slot(&engine, 3, SENSOR_BOOST_PRESSURE, 0xF40C, SLOT_FORMAT_INTEGER,
                              boost_code, (uint16_t)blen);
    TEST_ASSERT(err == VM_OK, "Rebound Slot 3 to Boost Pressure");

    uint8_t boost_frame[8] = { 0x05, 0x62, 0xF4, 0x0C, 0x04, 0x1A, 0x00, 0x00 }; /* 0x041A = 1050 mbar */
    vm_engine_execute(&engine, boost_frame, sizeof(boost_frame), &slots);
    TEST_ASSERT(slots.slot_active[3], "Slot 3 (Boost Pressure) is active");
    TEST_ASSERT(slots.slot_values[3] == 1050, "Slot 3 value is 1050 mbar");
}

int main(void) {
    printf("==================================================\n");
    printf("   MQB STACK VM & ENGINE UNIT TESTS (PURE C17)    \n");
    printf("==================================================\n");

    test_q16_arithmetic();
    test_opcode_execution();
    test_bitwise_and_bitfield();
    test_raw_buffer_loading();
    test_stack_boundary_conditions();
    test_safety_and_errors();
    test_container_and_crc();
    test_warning_and_thresholds();
    test_display_mapping_engine();

    printf("\n==================================================\n");
    printf("TEST RESULTS: %d / %d PASSED\n", tests_passed, tests_run);
    printf("==================================================\n");

    if (tests_passed == tests_run && tests_run > 0) {
        return 0;
    }
    return 1;
}
