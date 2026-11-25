/**
 * @file stress_vm.c
 * @brief Adversarial Stress Test Suite for Stack Virtual Machine
 *
 * Standard: Pure C17 (-std=c17 -Wall -Wextra -Wpedantic -Werror -O2)
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "vm/vm.h"
#include "vm/vm_types.h"
#include "vm/vm_opcodes.h"
#include "vm/vm_fixed.h"

static int g_stress_tests_run = 0;
static int g_stress_tests_passed = 0;
static int g_stress_tests_failed = 0;

#define STRESS_ASSERT(cond, desc) do { \
    g_stress_tests_run++; \
    if (cond) { \
        g_stress_tests_passed++; \
    } else { \
        g_stress_tests_failed++; \
        printf("  [FAIL] %s:%d: %s\n", __FILE__, __LINE__, desc); \
    } \
} while (0)

#define STRESS_ASSERT_EQ(actual, expected, desc) do { \
    g_stress_tests_run++; \
    if ((actual) == (expected)) { \
        g_stress_tests_passed++; \
    } else { \
        g_stress_tests_failed++; \
        printf("  [FAIL] %s:%d: %s (actual=%ld, expected=%ld)\n", \
               __FILE__, __LINE__, desc, (long)(actual), (long)(expected)); \
    } \
} while (0)

/* ========================================================================= */
/* SUITE 1: BYTECODE VM STACK ADVERSARIAL ATTACKS                            */
/* ========================================================================= */

static void suite1_vm_stack_attacks(void) {
    printf("[SUITE 1] Running Bytecode VM Stack Adversarial Attacks...\n");

    vm_context_t ctx;
    uint8_t code[64];
    int32_t result = 0;
    vm_error_t err;

    /* 1.1: OP_POP on empty stack */
    {
        vm_context_init(&ctx, NULL, 0);
        code[0] = OP_POP;
        code[1] = OP_HALT;
        err = vm_execute(&ctx, code, 2, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.1: OP_POP on empty stack returns VM_ERR_STACK_UNDERFLOW");
        STRESS_ASSERT_EQ(ctx.sp, 0, "1.1: Stack pointer remains 0 (no underflow wrap)");
    }

    /* 1.2: OP_ADD on empty stack */
    {
        vm_context_init(&ctx, NULL, 0);
        code[0] = OP_ADD;
        code[1] = OP_HALT;
        err = vm_execute(&ctx, code, 2, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.2: OP_ADD on empty stack returns VM_ERR_STACK_UNDERFLOW");
    }

    /* 1.3: OP_ADD with 1 operand on stack */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_push_byte(code, len, 10);
        len = vm_emit_op(code, len, OP_ADD);
        len = vm_emit_op(code, len, OP_HALT);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.3: OP_ADD with 1 operand returns VM_ERR_STACK_UNDERFLOW");
    }

    /* 1.4: OP_SUB on empty and 1-operand stack */
    {
        vm_context_init(&ctx, NULL, 0);
        code[0] = OP_SUB;
        code[1] = OP_HALT;
        err = vm_execute(&ctx, code, 2, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.4a: OP_SUB on empty stack returns VM_ERR_STACK_UNDERFLOW");

        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_push_byte(code, len, 5);
        len = vm_emit_op(code, len, OP_SUB);
        len = vm_emit_op(code, len, OP_HALT);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.4b: OP_SUB with 1 operand returns VM_ERR_STACK_UNDERFLOW");
    }

    /* 1.5: OP_MUL on empty and 1-operand stack */
    {
        vm_context_init(&ctx, NULL, 0);
        code[0] = OP_MUL;
        code[1] = OP_HALT;
        err = vm_execute(&ctx, code, 2, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.5: OP_MUL on empty stack returns VM_ERR_STACK_UNDERFLOW");
    }

    /* 1.6: OP_DIV on empty and 1-operand stack */
    {
        vm_context_init(&ctx, NULL, 0);
        code[0] = OP_DIV;
        code[1] = OP_HALT;
        err = vm_execute(&ctx, code, 2, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.6: OP_DIV on empty stack returns VM_ERR_STACK_UNDERFLOW");
    }

    /* 1.7: Bitwise ops (AND, OR, XOR) on empty stack */
    {
        vm_context_init(&ctx, NULL, 0);
        code[0] = OP_BIT_AND;
        code[1] = OP_HALT;
        err = vm_execute(&ctx, code, 2, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.7a: OP_BIT_AND on empty stack returns underflow");

        vm_context_init(&ctx, NULL, 0);
        code[0] = OP_BIT_OR;
        code[1] = OP_HALT;
        err = vm_execute(&ctx, code, 2, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.7b: OP_BIT_OR on empty stack returns underflow");

        vm_context_init(&ctx, NULL, 0);
        code[0] = OP_BIT_XOR;
        code[1] = OP_HALT;
        err = vm_execute(&ctx, code, 2, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.7c: OP_BIT_XOR on empty stack returns underflow");
    }

    /* 1.8: OP_MIN, OP_MAX, OP_CMP on empty stack */
    {
        vm_context_init(&ctx, NULL, 0);
        code[0] = OP_MIN;
        code[1] = OP_HALT;
        err = vm_execute(&ctx, code, 2, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.8a: OP_MIN on empty stack returns underflow");

        vm_context_init(&ctx, NULL, 0);
        code[0] = OP_MAX;
        code[1] = OP_HALT;
        err = vm_execute(&ctx, code, 2, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.8b: OP_MAX on empty stack returns underflow");

        vm_context_init(&ctx, NULL, 0);
        code[0] = OP_CMP;
        code[1] = OP_HALT;
        err = vm_execute(&ctx, code, 2, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.8c: OP_CMP on empty stack returns underflow");
    }

    /* 1.9: OP_SWAP on empty stack and 1-operand stack */
    {
        vm_context_init(&ctx, NULL, 0);
        code[0] = OP_SWAP;
        code[1] = OP_HALT;
        err = vm_execute(&ctx, code, 2, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.9a: OP_SWAP on empty stack returns underflow");

        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_push_byte(code, len, 42);
        len = vm_emit_op(code, len, OP_SWAP);
        len = vm_emit_op(code, len, OP_HALT);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.9b: OP_SWAP with 1 operand returns underflow");
    }

    /* 1.10: Unary ops (NEG, ABS, BIT_NOT) on empty stack */
    {
        vm_context_init(&ctx, NULL, 0);
        code[0] = OP_NEG;
        code[1] = OP_HALT;
        err = vm_execute(&ctx, code, 2, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.10a: OP_NEG on empty stack returns underflow");

        vm_context_init(&ctx, NULL, 0);
        code[0] = OP_ABS;
        code[1] = OP_HALT;
        err = vm_execute(&ctx, code, 2, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.10b: OP_ABS on empty stack returns underflow");

        vm_context_init(&ctx, NULL, 0);
        code[0] = OP_BIT_NOT;
        code[1] = OP_HALT;
        err = vm_execute(&ctx, code, 2, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.10c: OP_BIT_NOT on empty stack returns underflow");
    }

    /* 1.11: OP_CLAMP and OP_EXTRACT_BITS on empty stack */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_clamp(code, len, 0, 100);
        len = vm_emit_op(code, len, OP_HALT);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.11a: OP_CLAMP on empty stack returns underflow");

        vm_context_init(&ctx, NULL, 0);
        len = 0;
        len = vm_emit_extract_bits(code, len, 0, 8);
        len = vm_emit_op(code, len, OP_HALT);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.11b: OP_EXTRACT_BITS on empty stack returns underflow");
    }

    /* 1.12: OP_SCALE and OP_OFFSET on empty stack */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_scale(code, len, 1, 1);
        len = vm_emit_op(code, len, OP_HALT);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.12a: OP_SCALE on empty stack returns underflow");

        vm_context_init(&ctx, NULL, 0);
        len = 0;
        len = vm_emit_offset(code, len, 10);
        len = vm_emit_op(code, len, OP_HALT);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.12b: OP_OFFSET on empty stack returns underflow");

        vm_context_init(&ctx, NULL, 0);
        len = 0;
        len = vm_emit_scale_offset(code, len, 1, 1, 10);
        len = vm_emit_op(code, len, OP_HALT);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_UNDERFLOW, "1.12c: OP_SCALE_OFFSET on empty stack returns underflow");
    }

    /* 1.13: OP_DUP on empty stack */
    {
        vm_context_init(&ctx, NULL, 0);
        code[0] = OP_DUP;
        code[1] = OP_HALT;
        err = vm_execute(&ctx, code, 2, &result);
        printf("    [VERIFY] OP_DUP on empty stack returned: %d (VM_OK=0, VM_ERR_STACK_UNDERFLOW=%d)\n",
               (int)err, (int)VM_ERR_STACK_UNDERFLOW);
        /* If peek bug exists: err is 0 (VM_OK) instead of VM_ERR_STACK_UNDERFLOW */
        bool peek_bug_dup = (err == VM_OK);
        printf("    [VERIFY] PEEK bug in OP_DUP present: %s\n", peek_bug_dup ? "YES (CONFIRMED CRITICAL BUG)" : "NO");
        STRESS_ASSERT(!peek_bug_dup, "1.13: OP_DUP on empty stack must NOT return VM_OK");
    }

    /* 1.14: OP_CHECK_RANGE on empty stack */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_check_range(code, len, 0, 100, 1);
        len = vm_emit_op(code, len, OP_HALT);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        printf("    [VERIFY] OP_CHECK_RANGE on empty stack returned: %d\n", (int)err);
        bool peek_bug_range = (err == VM_OK);
        printf("    [VERIFY] PEEK bug in OP_CHECK_RANGE present: %s\n", peek_bug_range ? "YES (CONFIRMED CRITICAL BUG)" : "NO");
        STRESS_ASSERT(!peek_bug_range, "1.14: OP_CHECK_RANGE on empty stack must NOT return VM_OK");
    }

    /* 1.15: OP_CHECK_THRESH_HIGH on empty stack */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_check_thresh_high(code, len, 100, 1);
        len = vm_emit_op(code, len, OP_HALT);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        printf("    [VERIFY] OP_CHECK_THRESH_HIGH on empty stack returned: %d\n", (int)err);
        bool peek_bug_high = (err == VM_OK);
        printf("    [VERIFY] PEEK bug in OP_CHECK_THRESH_HIGH present: %s\n", peek_bug_high ? "YES (CONFIRMED CRITICAL BUG)" : "NO");
        STRESS_ASSERT(!peek_bug_high, "1.15: OP_CHECK_THRESH_HIGH on empty stack must NOT return VM_OK");
    }

    /* 1.16: OP_CHECK_THRESH_LOW on empty stack */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_check_thresh_low(code, len, 100, 1);
        len = vm_emit_op(code, len, OP_HALT);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        printf("    [VERIFY] OP_CHECK_THRESH_LOW on empty stack returned: %d\n", (int)err);
        bool peek_bug_low = (err == VM_OK);
        printf("    [VERIFY] PEEK bug in OP_CHECK_THRESH_LOW present: %s\n", peek_bug_low ? "YES (CONFIRMED CRITICAL BUG)" : "NO");
        STRESS_ASSERT(!peek_bug_low, "1.16: OP_CHECK_THRESH_LOW on empty stack must NOT return VM_OK");
    }

    /* 1.17: Stack Overflow: pushing 17 items */
    {
        vm_context_init(&ctx, NULL, 0);
        uint8_t overflow_code[64];
        size_t len = 0;
        for (int i = 0; i < 17; ++i) {
            len = vm_emit_push_byte(overflow_code, len, (int8_t)i);
        }
        len = vm_emit_op(overflow_code, len, OP_HALT);
        err = vm_execute(&ctx, overflow_code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_OVERFLOW, "1.17: Pushing 17 items triggers VM_ERR_STACK_OVERFLOW");
        STRESS_ASSERT_EQ(ctx.sp, 16, "1.17: Stack pointer clamped at VM_STACK_DEPTH (16)");
    }

    /* 1.18: Stack Overflow: OP_DUP on full stack (16 items) */
    {
        vm_context_init(&ctx, NULL, 0);
        uint8_t dup_overflow_code[64];
        size_t len = 0;
        for (int i = 0; i < 16; ++i) {
            len = vm_emit_push_byte(dup_overflow_code, len, 1);
        }
        len = vm_emit_op(dup_overflow_code, len, OP_DUP);
        len = vm_emit_op(dup_overflow_code, len, OP_HALT);
        err = vm_execute(&ctx, dup_overflow_code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_OVERFLOW, "1.18: OP_DUP on full stack triggers VM_ERR_STACK_OVERFLOW");
        STRESS_ASSERT_EQ(ctx.sp, 16, "1.18: Stack pointer remains 16");
    }

    /* 1.19: Stack Overflow: 100 push loop */
    {
        vm_context_init(&ctx, NULL, 0);
        uint8_t heavy_push[256];
        size_t len = 0;
        for (int i = 0; i < 100; ++i) {
            len = vm_emit_push_byte(heavy_push, len, 1);
        }
        err = vm_execute(&ctx, heavy_push, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_STACK_OVERFLOW, "1.19: 100 pushes triggers VM_ERR_STACK_OVERFLOW");
        STRESS_ASSERT_EQ(ctx.sp, 16, "1.19: sp never exceeds 16");
    }

    /* 1.20: Empty stack at OP_HALT */
    {
        vm_context_init(&ctx, NULL, 0);
        code[0] = OP_HALT;
        err = vm_execute(&ctx, code, 1, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_EMPTY_STACK, "1.20: OP_HALT on empty stack returns VM_ERR_EMPTY_STACK");
    }

    /* 1.21: Empty bytecode stream */
    {
        vm_context_init(&ctx, NULL, 0);
        err = vm_execute(&ctx, code, 0, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_EMPTY_STACK, "1.21: Empty bytecode stream returns VM_ERR_EMPTY_STACK");
    }
}

/* ========================================================================= */
/* SUITE 2: MALICIOUS INSTRUCTION BYTECODES                                  */
/* ========================================================================= */

static void suite2_malicious_opcodes(void) {
    printf("[SUITE 2] Running Malicious Instruction Bytecode Stress...\n");

    vm_context_t ctx;
    uint8_t code[512];
    int32_t result = 0;
    vm_error_t err;

    /* 2.1: Invalid opcodes */
    const uint8_t invalid_opcodes[] = {
        0xAA, 0x03, 0x04, 0x0F, 0x16, 0x27, 0x28, 0x3C, 0x3D, 0x44, 0x53, 0x60, 0xFE, 0x77
    };
    for (size_t i = 0; i < sizeof(invalid_opcodes); ++i) {
        vm_context_init(&ctx, NULL, 0);
        code[0] = invalid_opcodes[i];
        err = vm_execute(&ctx, code, 1, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_UNKNOWN_OPCODE, "2.1: Invalid opcode triggers VM_ERR_UNKNOWN_OPCODE");
    }

    /* 2.2: Opcode 0xFF is OP_HALT */
    {
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_push_const(code, len, Q16_FROM_INT(999));
        code[len++] = 0xFF; /* OP_HALT */
        /* Trailing garbage that should NEVER execute */
        code[len++] = 0xAA; /* Unknown opcode */
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_OK, "2.2: OP_HALT (0xFF) cleanly terminates before invalid opcode");
        STRESS_ASSERT_EQ(Q16_TO_INT(result), 999, "2.2: Correct result yielded before HALT");
    }

    /* 2.3: Truncated instruction operands */
    {
        /* OP_PUSH_CONST requires 4 bytes */
        for (uint16_t clen = 1; clen <= 4; ++clen) {
            vm_context_init(&ctx, NULL, 0);
            memset(code, 0, sizeof(code));
            code[0] = OP_PUSH_CONST;
            err = vm_execute(&ctx, code, clen, &result);
            STRESS_ASSERT_EQ(err, VM_ERR_OUT_OF_BOUNDS, "2.3a: Truncated OP_PUSH_CONST returns OUT_OF_BOUNDS");
        }

        /* OP_SCALE_OFFSET requires 12 bytes */
        for (uint16_t clen = 1; clen <= 12; ++clen) {
            vm_context_init(&ctx, NULL, 0);
            code[0] = OP_SCALE_OFFSET;
            err = vm_execute(&ctx, code, clen, &result);
            STRESS_ASSERT_EQ(err, VM_ERR_OUT_OF_BOUNDS, "2.3b: Truncated OP_SCALE_OFFSET returns OUT_OF_BOUNDS");
        }

        /* OP_CHECK_RANGE requires 9 bytes */
        for (uint16_t clen = 1; clen <= 9; ++clen) {
            vm_context_init(&ctx, NULL, 0);
            code[0] = OP_CHECK_RANGE;
            err = vm_execute(&ctx, code, clen, &result);
            STRESS_ASSERT_EQ(err, VM_ERR_OUT_OF_BOUNDS, "2.3c: Truncated OP_CHECK_RANGE returns OUT_OF_BOUNDS");
        }

        /* OP_EXTRACT_BITS requires 2 bytes */
        for (uint16_t clen = 1; clen <= 2; ++clen) {
            vm_context_init(&ctx, NULL, 0);
            code[0] = OP_EXTRACT_BITS;
            err = vm_execute(&ctx, code, clen, &result);
            STRESS_ASSERT_EQ(err, VM_ERR_OUT_OF_BOUNDS, "2.3d: Truncated OP_EXTRACT_BITS returns OUT_OF_BOUNDS");
        }
    }

    /* 2.4: Raw buffer overruns */
    {
        uint8_t tiny_buf[4] = { 0x11, 0x22, 0x33, 0x44 };

        /* LOAD_RAW_U8 offset 4 (size is 4, valid are 0..3) */
        vm_context_init(&ctx, tiny_buf, sizeof(tiny_buf));
        size_t len = 0;
        len = vm_emit_load_raw_u8(code, len, 4);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_OUT_OF_BOUNDS, "2.4a: LOAD_RAW_U8 offset 4 in 4-byte buffer returns OUT_OF_BOUNDS");

        /* LOAD_RAW_U16_BE offset 3 (needs offsets 3 and 4) */
        vm_context_init(&ctx, tiny_buf, sizeof(tiny_buf));
        len = 0;
        len = vm_emit_load_raw_u16_be(code, len, 3);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_OUT_OF_BOUNDS, "2.4b: LOAD_RAW_U16_BE offset 3 in 4-byte buffer returns OUT_OF_BOUNDS");

        /* LOAD_RAW_U24_BE offset 2 (needs offsets 2, 3, 4) */
        vm_context_init(&ctx, tiny_buf, sizeof(tiny_buf));
        len = 0;
        len = vm_emit_load_raw_u24_be(code, len, 2);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_OUT_OF_BOUNDS, "2.4c: LOAD_RAW_U24_BE offset 2 in 4-byte buffer returns OUT_OF_BOUNDS");

        /* LOAD_RAW_U32_BE offset 1 (needs offsets 1, 2, 3, 4) */
        vm_context_init(&ctx, tiny_buf, sizeof(tiny_buf));
        len = 0;
        len = vm_emit_load_raw_u32_be(code, len, 1);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_OUT_OF_BOUNDS, "2.4d: LOAD_RAW_U32_BE offset 1 in 4-byte buffer returns OUT_OF_BOUNDS");

        /* NULL buffer */
        vm_context_init(&ctx, NULL, 0);
        len = 0;
        len = vm_emit_load_raw_u8(code, len, 0);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_OUT_OF_BOUNDS, "2.4e: LOAD_RAW_U8 with NULL buffer returns OUT_OF_BOUNDS");
    }

    /* 2.5: Instruction execution limit (> 256 instructions) */
    {
        /* Exactly 255 NOPs + 1 PUSH + 1 HALT = 257 instructions */
        memset(code, OP_NOP, 255);
        size_t len = 255;
        len = vm_emit_push_byte(code, len, 1);
        len = vm_emit_op(code, len, OP_HALT);

        vm_context_init(&ctx, NULL, 0);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_INSTRUCTION_LIMIT, "2.5: > 256 instructions triggers VM_ERR_INSTRUCTION_LIMIT");
        STRESS_ASSERT_EQ(ctx.instructions_executed, 256, "2.5: instructions_executed reaches 256");
    }

    /* 2.6: Malicious bit shifts (OP_SHL / OP_SHR) */
    {
        /* Negative shift */
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_push_const(code, len, Q16_FROM_INT(1));
        len = vm_emit_push_const(code, len, Q16_FROM_INT(-1));
        len = vm_emit_op(code, len, OP_SHL);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_INVALID_PARAM, "2.6a: Shift by negative value returns INVALID_PARAM");

        /* Shift by 32 */
        vm_context_init(&ctx, NULL, 0);
        len = 0;
        len = vm_emit_push_const(code, len, Q16_FROM_INT(1));
        len = vm_emit_push_const(code, len, Q16_FROM_INT(32));
        len = vm_emit_op(code, len, OP_SHL);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_INVALID_PARAM, "2.6b: Shift by 32 returns INVALID_PARAM");

        /* Shift by 100 */
        vm_context_init(&ctx, NULL, 0);
        len = 0;
        len = vm_emit_push_const(code, len, Q16_FROM_INT(1));
        len = vm_emit_push_const(code, len, Q16_FROM_INT(100));
        len = vm_emit_op(code, len, OP_SHR);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_INVALID_PARAM, "2.6c: Shift right by 100 returns INVALID_PARAM");
    }

    /* 2.7: Malicious EXTRACT_BITS parameters */
    {
        /* length = 0 */
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_push_const(code, len, Q16_FROM_INT(0x1234));
        len = vm_emit_extract_bits(code, len, 0, 0);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_INVALID_PARAM, "2.7a: EXTRACT_BITS length=0 returns INVALID_PARAM");

        /* length = 33 */
        vm_context_init(&ctx, NULL, 0);
        len = 0;
        len = vm_emit_push_const(code, len, Q16_FROM_INT(0x1234));
        len = vm_emit_extract_bits(code, len, 0, 33);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_INVALID_PARAM, "2.7b: EXTRACT_BITS length=33 returns INVALID_PARAM");

        /* start_bit = 32 */
        vm_context_init(&ctx, NULL, 0);
        len = 0;
        len = vm_emit_push_const(code, len, Q16_FROM_INT(0x1234));
        len = vm_emit_extract_bits(code, len, 32, 1);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_INVALID_PARAM, "2.7c: EXTRACT_BITS start_bit=32 returns INVALID_PARAM");
    }
}

/* ========================================================================= */
/* SUITE 3: FIXED-POINT ARITHMETIC EDGE CASES                                */
/* ========================================================================= */

static void suite3_fixed_point_edge_cases(void) {
    printf("[SUITE 3] Running Fixed-Point Arithmetic Edge Cases...\n");

    /* 3.1: Division by zero in q16_div */
    q16_t div_zero = q16_div(Q16_FROM_INT(100), 0);
    STRESS_ASSERT_EQ(div_zero, 0, "3.1: q16_div by zero returns 0 safely");

    /* 3.2: Division by zero in OP_DIV */
    {
        vm_context_t ctx;
        uint8_t code[32];
        int32_t result = 0;
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_push_const(code, len, Q16_FROM_INT(50));
        len = vm_emit_push_const(code, len, 0);
        len = vm_emit_op(code, len, OP_DIV);
        len = vm_emit_op(code, len, OP_HALT);
        vm_error_t err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_DIV_BY_ZERO, "3.2: OP_DIV by zero returns VM_ERR_DIV_BY_ZERO");
    }

    /* 3.3: OP_SCALE and OP_SCALE_OFFSET with div=0 */
    {
        vm_context_t ctx;
        uint8_t code[32];
        int32_t result = 0;
        vm_context_init(&ctx, NULL, 0);
        size_t len = 0;
        len = vm_emit_push_const(code, len, Q16_FROM_INT(50));
        len = vm_emit_scale(code, len, 1, 0);
        vm_error_t err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_DIV_BY_ZERO, "3.3a: OP_SCALE with div=0 returns VM_ERR_DIV_BY_ZERO");

        vm_context_init(&ctx, NULL, 0);
        len = 0;
        len = vm_emit_push_const(code, len, Q16_FROM_INT(50));
        len = vm_emit_scale_offset(code, len, 1, 0, 10);
        err = vm_execute(&ctx, code, (uint16_t)len, &result);
        STRESS_ASSERT_EQ(err, VM_ERR_DIV_BY_ZERO, "3.3b: OP_SCALE_OFFSET with div=0 returns VM_ERR_DIV_BY_ZERO");
    }

    /* 3.4: INT32_MIN abs behavior */
    {
        int32_t min_val = (int32_t)0x80000000; /* -2147483648 */
        int32_t abs_res = q16_abs(min_val);
        printf("    [VERIFY] q16_abs(INT32_MIN) = %ld (0x%08lX)\n", (long)abs_res, (unsigned long)abs_res);
        /* In two's complement without saturation, -INT32_MIN wraps to INT32_MIN */
        STRESS_ASSERT(abs_res == min_val, "3.4: q16_abs(INT32_MIN) evaluates without hardware trap");
    }

    /* 3.5: INT32_MAX multiplication */
    {
        int32_t max_val = 0x7FFFFFFF; /* 2147483647 */
        q16_t mul_res = q16_mul(max_val, max_val);
        printf("    [VERIFY] q16_mul(INT32_MAX, INT32_MAX) = %ld\n", (long)mul_res);
        STRESS_ASSERT_EQ(mul_res, -65536, "3.5: q16_mul(INT32_MAX, INT32_MAX) wraps deterministically to -65536");
    }

    /* 3.6: q16_div with INT32_MIN and negative divisors */
    {
        int32_t min_val = (int32_t)0x80000000;
        q16_t div_neg1 = q16_div(min_val, -1);
        printf("    [VERIFY] q16_div(INT32_MIN, -1) = %ld\n", (long)div_neg1);
        STRESS_ASSERT(div_neg1 == 0, "3.6: q16_div(INT32_MIN, -1) evaluated safely");
    }
}

/* ========================================================================= */
/* SUITE 4: CORRUPTED CONTAINER HEADER                                       */
/* ========================================================================= */

static void suite4_corrupted_container(void) {
    printf("[SUITE 4] Running Corrupted Container Header Stress...\n");

    /* Build reference valid container */
    uint8_t code[16];
    size_t code_len = 0;
    code_len = vm_emit_push_const(code, code_len, Q16_FROM_INT(75));
    code_len = vm_emit_op(code, code_len, OP_HALT);

    uint8_t container[64];
    size_t cont_len = vm_container_build(SENSOR_OIL_TEMP, 0x202F, code, (uint16_t)code_len,
                                         container, sizeof(container));
    STRESS_ASSERT(cont_len > 0, "4.0: Reference container built successfully");

    mqb_bytecode_header_t hdr = {0};
    const uint8_t *extracted_code = NULL;
    uint16_t extracted_len = 0;

    /* 4.1: NULL container pointer */
    vm_error_t err = vm_container_verify(NULL, cont_len, &hdr, &extracted_code, &extracted_len);
    STRESS_ASSERT_EQ(err, VM_ERR_OUT_OF_BOUNDS, "4.1: NULL container returns VM_ERR_OUT_OF_BOUNDS");

    /* 4.2: Container length too small (< 10 bytes) */
    err = vm_container_verify(container, 9, &hdr, &extracted_code, &extracted_len);
    STRESS_ASSERT_EQ(err, VM_ERR_OUT_OF_BOUNDS, "4.2: Length 9 (< 10) returns VM_ERR_OUT_OF_BOUNDS");

    /* 4.3: Wrong magic bytes */
    {
        uint8_t bad_magic[64];
        memcpy(bad_magic, container, cont_len);
        bad_magic[0] = 0x00;
        bad_magic[1] = 0x00;
        err = vm_container_verify(bad_magic, cont_len, &hdr, &extracted_code, &extracted_len);
        STRESS_ASSERT_EQ(err, VM_ERR_INVALID_MAGIC, "4.3a: Magic [0x00, 0x00] returns VM_ERR_INVALID_MAGIC");

        memcpy(bad_magic, container, cont_len);
        bad_magic[0] = 'Q';
        bad_magic[1] = 'M'; /* Swapped endianness */
        err = vm_container_verify(bad_magic, cont_len, &hdr, &extracted_code, &extracted_len);
        STRESS_ASSERT_EQ(err, VM_ERR_INVALID_MAGIC, "4.3b: Swapped magic 'QM' returns VM_ERR_INVALID_MAGIC");

        memcpy(bad_magic, container, cont_len);
        bad_magic[0] = 0xFF;
        bad_magic[1] = 0xFF;
        err = vm_container_verify(bad_magic, cont_len, &hdr, &extracted_code, &extracted_len);
        STRESS_ASSERT_EQ(err, VM_ERR_INVALID_MAGIC, "4.3c: Magic [0xFF, 0xFF] returns VM_ERR_INVALID_MAGIC");
    }

    /* 4.4: Code length mismatch */
    {
        uint8_t bad_len[64];
        memcpy(bad_len, container, cont_len);
        /* Tamper header code_length to 50 */
        bad_len[6] = 0x00;
        bad_len[7] = 50;
        err = vm_container_verify(bad_len, cont_len, &hdr, &extracted_code, &extracted_len);
        STRESS_ASSERT_EQ(err, VM_ERR_OUT_OF_BOUNDS, "4.4a: Code length mismatch returns VM_ERR_OUT_OF_BOUNDS");

        /* Tamper header code_length to 0 with container_len unchanged */
        bad_len[6] = 0x00;
        bad_len[7] = 0x00;
        err = vm_container_verify(bad_len, cont_len, &hdr, &extracted_code, &extracted_len);
        STRESS_ASSERT_EQ(err, VM_ERR_OUT_OF_BOUNDS, "4.4b: code_length=0 with trailing bytes returns OUT_OF_BOUNDS");

        /* Claimed code_length = 65535 */
        bad_len[6] = 0xFF;
        bad_len[7] = 0xFF;
        err = vm_container_verify(bad_len, cont_len, &hdr, &extracted_code, &extracted_len);
        STRESS_ASSERT_EQ(err, VM_ERR_OUT_OF_BOUNDS, "4.4c: code_length=65535 returns OUT_OF_BOUNDS");
    }

    /* 4.5: Corrupted CRC-16 */
    {
        uint8_t bad_crc[64];
        memcpy(bad_crc, container, cont_len);

        /* Flip 1 bit in version */
        bad_crc[2] ^= 0x01;
        err = vm_container_verify(bad_crc, cont_len, &hdr, &extracted_code, &extracted_len);
        STRESS_ASSERT_EQ(err, VM_ERR_CRC_MISMATCH, "4.5a: Tampered version triggers VM_ERR_CRC_MISMATCH");

        /* Flip 1 bit in sensor_id */
        memcpy(bad_crc, container, cont_len);
        bad_crc[3] ^= 0x01;
        err = vm_container_verify(bad_crc, cont_len, &hdr, &extracted_code, &extracted_len);
        STRESS_ASSERT_EQ(err, VM_ERR_CRC_MISMATCH, "4.5b: Tampered sensor_id triggers VM_ERR_CRC_MISMATCH");

        /* Flip 1 bit in UDS DID */
        memcpy(bad_crc, container, cont_len);
        bad_crc[4] ^= 0x01;
        err = vm_container_verify(bad_crc, cont_len, &hdr, &extracted_code, &extracted_len);
        STRESS_ASSERT_EQ(err, VM_ERR_CRC_MISMATCH, "4.5c: Tampered DID triggers VM_ERR_CRC_MISMATCH");

        /* Flip 1 bit in code stream */
        memcpy(bad_crc, container, cont_len);
        bad_crc[VM_BYTECODE_HEADER_SIZE] ^= 0x80;
        err = vm_container_verify(bad_crc, cont_len, &hdr, &extracted_code, &extracted_len);
        STRESS_ASSERT_EQ(err, VM_ERR_CRC_MISMATCH, "4.5d: Tampered code triggers VM_ERR_CRC_MISMATCH");

        /* Flip CRC field itself */
        memcpy(bad_crc, container, cont_len);
        bad_crc[cont_len - 1] ^= 0x01;
        err = vm_container_verify(bad_crc, cont_len, &hdr, &extracted_code, &extracted_len);
        STRESS_ASSERT_EQ(err, VM_ERR_CRC_MISMATCH, "4.5e: Tampered CRC checksum triggers VM_ERR_CRC_MISMATCH");
    }

    /* 4.6: Zero-instruction container */
    {
        uint8_t empty_code_cont[32];
        size_t empty_len = vm_container_build(SENSOR_OIL_TEMP, 0x202F, NULL, 0,
                                              empty_code_cont, sizeof(empty_code_cont));
        STRESS_ASSERT_EQ(empty_len, VM_BYTECODE_HEADER_SIZE + 2, "4.6a: Built 0-instruction container");

        err = vm_container_verify(empty_code_cont, empty_len, &hdr, &extracted_code, &extracted_len);
        STRESS_ASSERT_EQ(err, VM_OK, "4.6b: 0-instruction container passes CRC verification");
        STRESS_ASSERT_EQ(extracted_len, 0, "4.6c: Extracted length is 0");

        /* Executing 0-instruction container must yield EMPTY_STACK */
        vm_context_t ctx;
        vm_context_init(&ctx, NULL, 0);
        int32_t res = 0;
        err = vm_execute_container(&ctx, empty_code_cont, empty_len, &res);
        STRESS_ASSERT_EQ(err, VM_ERR_EMPTY_STACK, "4.6d: Executing 0-instruction container returns EMPTY_STACK");
    }
}

/* ========================================================================= */
/* SUITE 7: DISPLAY MAPPING ENGINE RETENTION STRESS                          */
/* ========================================================================= */

static void suite7_mapping_engine_retention(void) {
    printf("[SUITE 7] Running Display Mapping Engine Retention Stress...\n");

    display_mapping_engine_t *v_eng = vm_get_active_engine();

    /* Step 1: Execute Oil Temp DID 0x202F */
    uint8_t oil_raw[8] = { 0x05, 0x62, 0x20, 0x2F, 0x00, 135, 0x00, 0x00 }; /* 95 C */
    display_slots_t slots1;
    memset(&slots1, 0, sizeof(slots1));
    vm_engine_execute(v_eng, oil_raw, sizeof(oil_raw), &slots1);
    STRESS_ASSERT(slots1.slot_active[0], "7.1a: Slot 0 active after oil tick");
    STRESS_ASSERT_EQ(slots1.slot_values[0], 95, "7.1b: Slot 0 is 95 C");

    /* Step 2: Execute Coolant Temp DID 0xF405 with dirty stack memory */
    uint8_t coolant_raw[8] = { 0x05, 0x62, 0xF4, 0x05, 0x00, 130, 0x00, 0x00 }; /* 90 C */
    display_slots_t slots2;
    memset(&slots2, 0xCC, sizeof(slots2));
    vm_engine_execute(v_eng, coolant_raw, sizeof(coolant_raw), &slots2);

    STRESS_ASSERT(slots2.slot_active[1], "7.2a: Slot 1 active after coolant tick");
    STRESS_ASSERT_EQ(slots2.slot_values[1], 90, "7.2b: Slot 1 is 90 C");

    printf("    [VERIFY] slots2.slot_active[0] = %d\n", slots2.slot_active[0]);
    printf("    [VERIFY] slots2.slot_values[0] = %ld (expected 95 if retained!)\n", (long)slots2.slot_values[0]);
    printf("    [VERIFY] slots2.slot_decimals[0] = %d (expected 0 if retained!)\n", (int)slots2.slot_decimals[0]);

    bool retained = (slots2.slot_values[0] == 95 && slots2.slot_decimals[0] == 0);
    printf("    [VERIFY] Slot values properly retained across ticks: %s\n",
           retained ? "YES" : "NO (FAIL: values left unwritten!)");
    STRESS_ASSERT(retained, "7.2c: Slot values MUST be retained across ticks with different DIDs");
}

/* ========================================================================= */
/* MAIN ENTRY POINT                                                          */
/* ========================================================================= */

int main(void) {
    printf("=================================================================\n");
    printf(" VM EMPIRICAL ADVERSARIAL STRESS SUITE\n");
    printf(" Škoda Octavia A7 1.6 MPI CWVA | Pure C17 (-std=c17)\n");
    printf("=================================================================\n\n");

    suite1_vm_stack_attacks();
    suite2_malicious_opcodes();
    suite3_fixed_point_edge_cases();
    suite4_corrupted_container();
    suite7_mapping_engine_retention();

    printf("\n=================================================================\n");
    printf(" VM STRESS RESULTS SUMMARY:\n");
    printf("   Total Assertions Run: %d\n", g_stress_tests_run);
    printf("   Passed:               %d\n", g_stress_tests_passed);
    printf("   Failed:               %d\n", g_stress_tests_failed);
    printf("=================================================================\n");

    if (g_stress_tests_failed > 0) {
        printf("VERDICT: BUGS DISCOVERED EMPIRICALLY (Failures: %d)\n", g_stress_tests_failed);
        return 1;
    }

    printf("VERDICT: ALL VM ADVERSARIAL STRESS TESTS PASSED (EXIT CODE 0)\n");
    return 0;
}
