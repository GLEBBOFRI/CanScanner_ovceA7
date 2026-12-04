#ifndef VM_FIXED_H
#define VM_FIXED_H

#include "vm_types.h"

/* Q16.16 Fixed-Point Mathematical Foundation (int32_t with 16 fractional bits) */
#define Q16_SHIFT             16
#define Q16_ONE               ((int32_t)1 << Q16_SHIFT)          /* 65536 = 1.0 */
#define Q16_HALF              ((int32_t)1 << (Q16_SHIFT - 1))    /* 32768 = 0.5 */

/* Conversions between integer, fractional, and Q16.16 */
#define Q16_FROM_INT(x)       ((int32_t)((uint32_t)(int32_t)(x) << Q16_SHIFT))
#define Q16_TO_INT(x)         ((int32_t)((x) >> Q16_SHIFT))
#define Q16_TO_INT_ROUND(x)   ((int32_t)(((int64_t)(x) + ((int64_t)(x) >= 0 ? Q16_HALF : -Q16_HALF)) / Q16_ONE))

/* Converts Q16.16 to integer with 1 decimal digit (tenths): e.g. 12.42V -> 124 */
#define Q16_TO_TENTHS(x)      ((int32_t)((((int64_t)(x) * 10) + (((int64_t)(x) * 10) >= 0 ? Q16_HALF : -Q16_HALF)) / Q16_ONE))

/* Converts Q16.16 to integer with 2 decimal digits (hundredths): e.g. 1.25 -> 125 */
#define Q16_TO_HUNDREDTHS(x)  ((int32_t)((((int64_t)(x) * 100) + (((int64_t)(x) * 100) >= 0 ? Q16_HALF : -Q16_HALF)) / Q16_ONE))

/* Compile-time / test-only macro for floating-point constant generation */
#define Q16_FROM_FLOAT(f)     ((int32_t)((float)(f) * 65536.0f + ((float)(f) >= 0.0f ? 0.5f : -0.5f)))

/* The bytecode arithmetic wraps modulo 2^32. Keep all widening and narrowing defined in C17. */
static inline q16_t q16_wrap(int64_t value) {
    const uint32_t bits = (uint32_t)value;
    if (bits <= INT32_MAX) return (q16_t)bits;
    return INT32_MIN + (q16_t)(bits - UINT32_C(0x80000000));
}

static inline q16_t q16_add(q16_t a, q16_t b) {
    return q16_wrap((int64_t)a + b);
}

static inline q16_t q16_sub(q16_t a, q16_t b) {
    return q16_wrap((int64_t)a - b);
}

static inline q16_t q16_mul(q16_t a, q16_t b) {
    const int64_t product = (int64_t)a * b;
    return q16_wrap(product / Q16_ONE - (product % Q16_ONE < 0));
}

static inline q16_t q16_div(q16_t a, q16_t b) {
    if (b == 0) {
        return 0;
    }
    return q16_wrap((int64_t)a * Q16_ONE / b);
}

static inline q16_t q16_neg(q16_t a) {
    return q16_wrap(-(int64_t)a);
}

static inline q16_t q16_abs(q16_t a) {
    return (a < 0) ? q16_neg(a) : a;
}

static inline q16_t q16_min(q16_t a, q16_t b) {
    return (a < b) ? a : b;
}

static inline q16_t q16_max(q16_t a, q16_t b) {
    return (a > b) ? a : b;
}

static inline q16_t q16_clamp(q16_t val, q16_t min_val, q16_t max_val) {
    if (val < min_val) return min_val;
    if (val > max_val) return max_val;
    return val;
}

static inline q16_t q16_scale(q16_t a, int32_t mul, int32_t div) {
    if (div == 0) {
        return 0;
    }
    return q16_wrap((int64_t)a * mul / div);
}

static inline q16_t q16_offset(q16_t a, q16_t offset) {
    return q16_add(a, offset);
}

static inline q16_t q16_scale_offset(q16_t a, int32_t mul, int32_t div, q16_t offset) {
    if (div == 0) {
        return 0;
    }
    return q16_wrap((int64_t)a * mul / div + offset);
}

#endif /* VM_FIXED_H */
