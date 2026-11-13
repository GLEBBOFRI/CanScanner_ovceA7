#include "can_dump_parser.h"
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

static int hex_char_to_val(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static const char *skip_whitespace(const char *p) {
    while (*p && isspace((unsigned char)*p)) p++;
    return p;
}

bool can_dump_parse_line(const char *line, can_frame_t *frame) {
    if (!line || !frame) return false;

    const char *p = skip_whitespace(line);
    if (*p == '\0' || *p == '#' || *p == ';' || (*p == '/' && *(p + 1) == '/')) {
        return false; /* Empty line or comment */
    }

    uint64_t timestamp_us = 0;

    /* 1. Optional timestamp: "(1700000000.123456)" */
    if (*p == '(') {
        p++;
        char *endptr = NULL;
        unsigned long long sec = strtoull(p, &endptr, 10);
        if (endptr && *endptr == '.') {
            p = endptr + 1;
            unsigned long usec = strtoul(p, &endptr, 10);
            /* Scale usec if less than 6 digits */
            size_t usec_len = (size_t)(endptr - p);
            while (usec_len < 6) {
                usec *= 10;
                usec_len++;
            }
            timestamp_us = (sec * 1000000ULL) + usec;
            p = endptr;
        }
        while (*p && *p != ')') p++;
        if (*p == ')') p++;
        p = skip_whitespace(p);
    }

    /* 2. Optional interface name: "can0 " or "vcan0 " */
    const char *hash_pos = strchr(p, '#');
    const char *bracket_pos = strchr(p, '[');

    if (hash_pos == NULL && bracket_pos == NULL) {
        return false;
    }

    /* If there's a space before hash/bracket, the first token might be interface name */
    const char *first_space = strchr(p, ' ');
    if (first_space && ((hash_pos && first_space < hash_pos) || (bracket_pos && first_space < bracket_pos))) {
        /* Check if current token contains '#' - if not, it's interface name, skip it */
        const char *token_end = first_space;
        bool has_hash = false;
        for (const char *t = p; t < token_end; t++) {
            if (*t == '#') { has_hash = true; break; }
        }
        if (!has_hash) {
            p = skip_whitespace(first_space);
        }
    }

    /* 3. Parse CAN ID and Data */
    uint32_t can_id = 0;
    uint8_t data[CAN_MAX_DLEN] = {0};
    uint8_t dlc = 0;

    if (hash_pos != NULL && (bracket_pos == NULL || hash_pos < bracket_pos)) {
        /* SocketCAN compact format: "<ID>#<HEXDATA>" */
        char *endptr = NULL;
        unsigned long id_val = strtoul(p, &endptr, 16);
        if (endptr != hash_pos) return false;

        can_id = (uint32_t)id_val;
        p = hash_pos + 1;

        /* Parse hex pairs */
        while (*p && !isspace((unsigned char)*p) && dlc < CAN_MAX_DLEN) {
            int h1 = hex_char_to_val(*p++);
            if (h1 < 0) return false;
            if (!*p || isspace((unsigned char)*p)) return false; /* Odd number of hex chars */
            int h2 = hex_char_to_val(*p++);
            if (h2 < 0) return false;
            data[dlc++] = (uint8_t)((h1 << 4) | h2);
        }
    } else if (bracket_pos != NULL) {
        /* SocketCAN verbose format: "<ID> [<DLC>] <BYTE0> <BYTE1> ..." */
        char *endptr = NULL;
        unsigned long id_val = strtoul(p, &endptr, 16);
        p = skip_whitespace(endptr);
        if (*p != '[') return false;
        p++;

        unsigned long expected_dlc = strtoul(p, &endptr, 10);
        p = endptr;
        while (*p && *p != ']') p++;
        if (*p != ']') return false;
        p++;

        can_id = (uint32_t)id_val;

        for (uint8_t i = 0; i < (uint8_t)expected_dlc && i < CAN_MAX_DLEN; i++) {
            p = skip_whitespace(p);
            if (!*p) break;
            int h1 = hex_char_to_val(*p++);
            if (h1 < 0) break;
            int h2 = hex_char_to_val(*p++);
            if (h2 < 0) break;
            data[dlc++] = (uint8_t)((h1 << 4) | h2);
        }
    } else {
        return false;
    }

    /* Standard 11-bit CAN 2.0A mask (Low Gateway J533 architecture) */
    can_id &= CAN_SFF_MASK;

    can_frame_init(frame, can_id, data, dlc, timestamp_us);
    return true;
}

int can_dump_read_frame(FILE *stream, can_frame_t *frame) {
    if (!stream || !frame) return -1;

    char line[256];
    while (fgets(line, sizeof(line), stream)) {
        if (!strchr(line, '\n') && !feof(stream)) {
            int ch = fgetc(stream);
            if (ch != EOF && ch != '\n') {
                do {
                    ch = fgetc(stream);
                } while (ch != EOF && ch != '\n');
                continue;
            }
            if (ferror(stream)) return -1;
        }
        if (can_dump_parse_line(line, frame)) return 1;
    }
    return ferror(stream) ? -1 : 0;
}

int can_dump_load_file(const char *filepath, can_dump_buffer_t *buf) {
    if (!buf) return -1;
    buf->count = 0;
    FILE *stream = filepath ? fopen(filepath, "r") : NULL;
    if (!stream) return -1;

    can_frame_t frame;
    int status;
    while ((status = can_dump_read_frame(stream, &frame)) > 0) {
        if (buf->count == CAN_DUMP_BATCH_CAPACITY) {
            status = -2;
            break;
        }
        buf->frames[buf->count++] = frame;
    }
    if (fclose(stream) != 0 && status == 0) status = -1;
    if (status < 0) {
        buf->count = 0;
        return status;
    }
    return (int)buf->count;
}
