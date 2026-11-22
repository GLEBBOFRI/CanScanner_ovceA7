/**
 * @file tm1637_font.h
 * @brief 7-Segment Font Generator and Bitmasks for TM1637 Display Subsystem
 *
 * Platform: Škoda Octavia A7 1.6 MPI CWVA (MQB Platform)
 * Standard: Pure C17 (-std=c17)
 */

#ifndef TM1637_FONT_H
#define TM1637_FONT_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * 7-Segment Layout & Hardware Bit Mapping:
 *
 *         --- A (0x01) ---
 *        |                |
 *    F (0x20)          B (0x02)
 *        |                |
 *         --- G (0x40) ---
 *        |                |
 *    E (0x10)          C (0x04)
 *        |                |
 *         --- D (0x08) ---    * DP (0x80)
 */

#define SEG_A    ((uint8_t)0x01)
#define SEG_B    ((uint8_t)0x02)
#define SEG_C    ((uint8_t)0x04)
#define SEG_D    ((uint8_t)0x08)
#define SEG_E    ((uint8_t)0x10)
#define SEG_F    ((uint8_t)0x20)
#define SEG_G    ((uint8_t)0x40)
#define SEG_DP   ((uint8_t)0x80)

/* Authoritative 0..9 Digit Segment Bitmasks */
#define SEG_DIGIT_0  ((uint8_t)(SEG_A | SEG_B | SEG_C | SEG_D | SEG_E | SEG_F))         /* 0x3F */
#define SEG_DIGIT_1  ((uint8_t)(SEG_B | SEG_C))                                         /* 0x06 */
#define SEG_DIGIT_2  ((uint8_t)(SEG_A | SEG_B | SEG_D | SEG_E | SEG_G))                 /* 0x5B */
#define SEG_DIGIT_3  ((uint8_t)(SEG_A | SEG_B | SEG_C | SEG_D | SEG_G))                 /* 0x4F */
#define SEG_DIGIT_4  ((uint8_t)(SEG_B | SEG_C | SEG_F | SEG_G))                         /* 0x66 */
#define SEG_DIGIT_5  ((uint8_t)(SEG_A | SEG_C | SEG_D | SEG_F | SEG_G))                 /* 0x6D */
#define SEG_DIGIT_6  ((uint8_t)(SEG_A | SEG_C | SEG_D | SEG_E | SEG_F | SEG_G))         /* 0x7D */
#define SEG_DIGIT_7  ((uint8_t)(SEG_A | SEG_B | SEG_C))                                 /* 0x07 */
#define SEG_DIGIT_8  ((uint8_t)(SEG_A | SEG_B | SEG_C | SEG_D | SEG_E | SEG_F | SEG_G)) /* 0x7F */
#define SEG_DIGIT_9  ((uint8_t)(SEG_A | SEG_B | SEG_C | SEG_D | SEG_F | SEG_G))         /* 0x6F */

/* Automotive Diagnostic & Status Glyphs */
#define SEG_GLYPH_BLANK   ((uint8_t)0x00)                                              /* ' ' */
#define SEG_GLYPH_MINUS   ((uint8_t)(SEG_G))                                           /* '-' = 0x40 */
#define SEG_GLYPH_DEGREE  ((uint8_t)(SEG_A | SEG_B | SEG_F | SEG_G))                  /* '°' = 0x63 */
#define SEG_GLYPH_C       ((uint8_t)(SEG_A | SEG_D | SEG_E | SEG_F))                  /* 'C' = 0x39 */
#define SEG_GLYPH_E       ((uint8_t)(SEG_A | SEG_D | SEG_E | SEG_F | SEG_G))          /* 'E' = 0x79 */
#define SEG_GLYPH_R       ((uint8_t)(SEG_E | SEG_G))                                  /* 'r' = 0x50 */
#define SEG_GLYPH_B       ((uint8_t)(SEG_C | SEG_D | SEG_E | SEG_F | SEG_G))          /* 'b' = 0x7C */
#define SEG_GLYPH_O       ((uint8_t)(SEG_C | SEG_D | SEG_E | SEG_G))                  /* 'o' = 0x5C */
#define SEG_GLYPH_F       ((uint8_t)(SEG_A | SEG_E | SEG_F | SEG_G))                  /* 'F' = 0x71 */
#define SEG_GLYPH_U       ((uint8_t)(SEG_B | SEG_C | SEG_D | SEG_E | SEG_F))          /* 'U' = 0x3E */
#define SEG_GLYPH_H       ((uint8_t)(SEG_B | SEG_C | SEG_E | SEG_F | SEG_G))          /* 'H' = 0x76 */
#define SEG_GLYPH_L       ((uint8_t)(SEG_D | SEG_E | SEG_F))                          /* 'L' = 0x38 */
#define SEG_GLYPH_I       ((uint8_t)(SEG_B | SEG_C))                                  /* 'I' = 0x06 */
#define SEG_GLYPH_P       ((uint8_t)(SEG_A | SEG_B | SEG_E | SEG_F | SEG_G))          /* 'P' = 0x73 */
#define SEG_GLYPH_A       ((uint8_t)(SEG_A | SEG_B | SEG_C | SEG_E | SEG_F | SEG_G))  /* 'A' = 0x77 */
#define SEG_GLYPH_D       ((uint8_t)(SEG_B | SEG_C | SEG_D | SEG_E | SEG_G))          /* 'd' = 0x5E */
#define SEG_GLYPH_N       ((uint8_t)(SEG_C | SEG_E | SEG_G))                          /* 'n' = 0x54 */
#define SEG_GLYPH_T       ((uint8_t)(SEG_D | SEG_E | SEG_F | SEG_G))                  /* 't' = 0x78 */
#define SEG_GLYPH_UNDERSC ((uint8_t)(SEG_D))                                           /* '_' = 0x08 */

/**
 * @brief Digit font table for 0..9.
 */
static const uint8_t tm1637_font_digits[10] = {
    SEG_DIGIT_0, SEG_DIGIT_1, SEG_DIGIT_2, SEG_DIGIT_3, SEG_DIGIT_4,
    SEG_DIGIT_5, SEG_DIGIT_6, SEG_DIGIT_7, SEG_DIGIT_8, SEG_DIGIT_9
};

/**
 * @brief Look up segment mask for numeric digit 0..9.
 * @param digit 0..9
 * @return 7-segment bitmask (0x00 for invalid digit)
 */
static inline uint8_t tm1637_font_get_digit(uint8_t digit) {
    if (digit < 10U) {
        return tm1637_font_digits[digit];
    }
    return SEG_GLYPH_BLANK;
}

/**
 * @brief Look up segment mask for common ASCII characters and automotive symbols.
 * @param c Character ('0'..'9', '-', '°', 'C', 'E', 'r', 'b', 'o', 'F', 'U', 'H', 'L', etc.)
 * @return 7-segment bitmask
 */
static inline uint8_t tm1637_font_get_ascii(char c) {
    if (c >= '0' && c <= '9') {
        return tm1637_font_digits[(uint8_t)(c - '0')];
    }
    switch (c) {
        case '-': return SEG_GLYPH_MINUS;
        case ' ': return SEG_GLYPH_BLANK;
        case '_': return SEG_GLYPH_UNDERSC;
        case 'C': case 'c': return SEG_GLYPH_C;
        case 'E': case 'e': return SEG_GLYPH_E;
        case 'r': case 'R': return SEG_GLYPH_R;
        case 'b': case 'B': return SEG_GLYPH_B;
        case 'o': case 'O': return SEG_GLYPH_O;
        case 'F': case 'f': return SEG_GLYPH_F;
        case 'U': case 'u': return SEG_GLYPH_U;
        case 'H': case 'h': return SEG_GLYPH_H;
        case 'L': case 'l': return SEG_GLYPH_L;
        case 'I': case 'i': return SEG_GLYPH_I;
        case 'P': case 'p': return SEG_GLYPH_P;
        case 'A': case 'a': return SEG_GLYPH_A;
        case 'd': case 'D': return SEG_GLYPH_D;
        case 'n': case 'N': return SEG_GLYPH_N;
        case 't': case 'T': return SEG_GLYPH_T;
        case (char)0xB0:    return SEG_GLYPH_DEGREE; /* ISO-8859-1 degree symbol */
        case '*':           return SEG_GLYPH_DEGREE; /* ASCII fallback for degree */
        default: return SEG_GLYPH_BLANK;
    }
}

/**
 * @brief Encode a signed integer into 2 display digits with optional decimal point.
 *
 * Formatting rules:
 * - 0 .. 99: Regular 2-digit number (e.g. 95 -> '9', '5').
 * - -9 .. -1: Minus sign on digit 0, value on digit 1 (e.g. -5 -> '-', '5').
 * - < -9: Underflow indicator "-E".
 * - > 99: If <= 199, shows "(val/10)%10" and "val%10" with DP on digit 0 (+100 indicator),
 *         or if decimal point specified, formats accordingly. If > 199, shows "HI".
 *
 * @param val Signed integer value
 * @param decimal_pos 0 = no DP, 1 = DP on digit 0, 2 = DP on digit 1
 * @param out_segs Output array of 2 segment bytes [digit0, digit1]
 */
static inline void tm1637_font_encode_int(int32_t val, uint8_t decimal_pos, uint8_t out_segs[2]) {
    if (out_segs == (void *)0) {
        return;
    }

    if (val >= 0 && val <= 99) {
        out_segs[0] = tm1637_font_get_digit((uint8_t)(val / 10));
        out_segs[1] = tm1637_font_get_digit((uint8_t)(val % 10));
    } else if (val < 0 && val >= -9) {
        out_segs[0] = SEG_GLYPH_MINUS;
        out_segs[1] = tm1637_font_get_digit((uint8_t)(-val));
    } else if (val < -9) {
        out_segs[0] = SEG_GLYPH_MINUS;
        out_segs[1] = SEG_GLYPH_E;
    } else if (val > 99 && val <= 199) {
        /* On a 2-digit display, values 100-199 are shown with DP on digit 0 */
        out_segs[0] = tm1637_font_get_digit((uint8_t)((val / 10) % 10)) | SEG_DP;
        out_segs[1] = tm1637_font_get_digit((uint8_t)(val % 10));
        return; /* DP already applied */
    } else {
        /* Out of range: "HI" */
        out_segs[0] = SEG_GLYPH_H;
        out_segs[1] = SEG_GLYPH_I;
    }

    if (decimal_pos == 1U) {
        out_segs[0] |= SEG_DP;
    } else if (decimal_pos == 2U) {
        out_segs[1] |= SEG_DP;
    }
}

#ifdef __cplusplus
}
#endif

#endif /* TM1637_FONT_H */
