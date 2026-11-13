#ifndef CAN_DUMP_PARSER_H
#define CAN_DUMP_PARSER_H

#include "../bus/can_frame.h"
#include <stdio.h>
#include <stdbool.h>
#include <stddef.h>

/**
 * @brief Parse a single candump-formatted string into a can_frame_t
 * 
 * Supports:
 *   - "(1700000000.123456) can0 7E8#04410C1B58000000"
 *   - "(1700000000.123456) 7E8#04410C1B58000000"
 *   - "can0 7E8#04410C1B58000000"
 *   - "7E8#04410C1B58000000"
 *   - "(1700000000.123456) can0 7E8 [8] 04 41 0C 1B 58 00 00 00"
 * 
 * @param line Input line string
 * @param frame Output frame pointer
 * @return true if successfully parsed into a valid CAN frame, false otherwise
 */
bool can_dump_parse_line(const char *line, can_frame_t *frame);

#define CAN_DUMP_BATCH_CAPACITY 128U

/* Small bounded batch for callers that need to revisit the same frames. */
typedef struct {
    can_frame_t frames[CAN_DUMP_BATCH_CAPACITY];
    size_t count;
} can_dump_buffer_t;

/* Read the next valid frame, skipping comments and invalid lines.
 * Returns 1 for a frame, 0 at EOF, or -1 on a read error. */
int can_dump_read_frame(FILE *stream, can_frame_t *frame);

/**
 * @brief Load a small candump log into caller-owned storage.
 * @return Frame count, -1 for argument/file errors, -2 if the batch is too small.
 * The output count is zero on failure.
 */
int can_dump_load_file(const char *filepath, can_dump_buffer_t *buf);

#endif /* CAN_DUMP_PARSER_H */
