#ifndef VM_H
#define VM_H

#include "vm_types.h"
#include "vm_opcodes.h"
#include "vm_fixed.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Virtual Machine Context Initialization */
void vm_context_init(vm_context_t *ctx, const uint8_t *raw_buf, uint16_t raw_len);

/* Execute Bytecode Stream on Initialized VM Context */
vm_error_t vm_execute(vm_context_t *ctx, const uint8_t *bytecode, uint16_t code_len, int32_t *out_result);

/* CRC-16-CCITT Integrity Checksum Calculation (poly 0x1021, init 0xFFFF) */
uint16_t vm_crc16_ccitt(const uint8_t *data, size_t length);

/* Bytecode Container Serialization & Verification */
size_t vm_container_build(uint8_t sensor_id, uint16_t uds_did, const uint8_t *code, uint16_t code_len,
                          uint8_t *out_buf, size_t max_buf_len);

vm_error_t vm_container_verify(const uint8_t *container, size_t container_len,
                               mqb_bytecode_header_t *out_header,
                               const uint8_t **out_code, uint16_t *out_code_len);

vm_error_t vm_execute_container(vm_context_t *ctx, const uint8_t *container, size_t container_len,
                                int32_t *out_result);

/* Dynamic 4-Slot Display Mapping Engine Operations */
void vm_engine_init(display_mapping_engine_t *engine);
void vm_engine_init_default(display_mapping_engine_t *engine);

vm_error_t vm_engine_bind_slot(display_mapping_engine_t *engine, uint8_t slot_idx,
                               telemetry_sensor_id_t sensor_id, uint16_t uds_did,
                               slot_format_t format, const uint8_t *bytecode, uint16_t bytecode_len);

void vm_engine_execute(display_mapping_engine_t *engine, const uint8_t *raw_buf, uint16_t raw_len,
                       display_slots_t *out_slots);

void vm_set_active_engine(display_mapping_engine_t *engine);
display_mapping_engine_t *vm_get_active_engine(void);

/* Project Contract: Interface 4 Execution Tick */
void vm_execute_tick(const uint8_t *raw_uds_buf, uint16_t buf_len, display_slots_t *out_slots);

/* Bytecode Emitter Helpers (Type-Safe Assembly Generation) */
size_t vm_emit_op(uint8_t *buf, size_t offset, vm_opcode_t op);
size_t vm_emit_push_const(uint8_t *buf, size_t offset, int32_t q16_val);
size_t vm_emit_push_byte(uint8_t *buf, size_t offset, int8_t val);
size_t vm_emit_load_raw_u8(uint8_t *buf, size_t offset, uint8_t raw_offset);
size_t vm_emit_load_raw_u16_be(uint8_t *buf, size_t offset, uint8_t raw_offset);
size_t vm_emit_load_raw_u16_le(uint8_t *buf, size_t offset, uint8_t raw_offset);
size_t vm_emit_load_raw_s16_be(uint8_t *buf, size_t offset, uint8_t raw_offset);
size_t vm_emit_load_raw_u24_be(uint8_t *buf, size_t offset, uint8_t raw_offset);
size_t vm_emit_load_raw_u32_be(uint8_t *buf, size_t offset, uint8_t raw_offset);
size_t vm_emit_scale_offset(uint8_t *buf, size_t offset, int32_t mul, int32_t div, int32_t q16_offset);
size_t vm_emit_scale(uint8_t *buf, size_t offset, int32_t mul, int32_t div);
size_t vm_emit_offset(uint8_t *buf, size_t offset, int32_t q16_offset);
size_t vm_emit_check_range(uint8_t *buf, size_t offset, int32_t q16_min, int32_t q16_max, uint8_t alert_code);
size_t vm_emit_check_thresh_high(uint8_t *buf, size_t offset, int32_t q16_thresh, uint8_t alert_code);
size_t vm_emit_check_thresh_low(uint8_t *buf, size_t offset, int32_t q16_thresh, uint8_t alert_code);
size_t vm_emit_clamp(uint8_t *buf, size_t offset, int32_t q16_min, int32_t q16_max);
size_t vm_emit_extract_bits(uint8_t *buf, size_t offset, uint8_t start_bit, uint8_t length);

#ifdef __cplusplus
}
#endif

#endif /* VM_H */
