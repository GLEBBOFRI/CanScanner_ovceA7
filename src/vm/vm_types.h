#ifndef VM_TYPES_H
#define VM_TYPES_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifndef Q16_T_DEFINED
#define Q16_T_DEFINED
/* Q16.16 fixed-point signed integer type */
typedef int32_t q16_t;
#endif

/* Stack depth and execution limit constraints for zero-allocation evaluation. */
#define VM_STACK_DEPTH            16
#define VM_MAX_INSTRUCTIONS       256
#define VM_MAX_INSTRUCTION_LIMIT  VM_MAX_INSTRUCTIONS

/* Bytecode container magic and version */
#define VM_BYTECODE_MAGIC_0       0x4D /* 'M' */
#define VM_BYTECODE_MAGIC_1       0x51 /* 'Q' */
#define VM_BYTECODE_VERSION       0x01

/* Compatibility aliases for MQB specification */
#define MQB_BYTECODE_MAGIC_0      VM_BYTECODE_MAGIC_0
#define MQB_BYTECODE_MAGIC_1      VM_BYTECODE_MAGIC_1
#define MQB_BYTECODE_VERSION      VM_BYTECODE_VERSION

#define VM_BYTECODE_HEADER_SIZE 8U

/* Decoded metadata; the container itself has an explicit byte order. */
typedef struct {
    uint8_t  magic[2];        /* 0x4D, 0x51 ("MQ") */
    uint8_t  version;         /* Format version (0x01) */
    uint8_t  sensor_id;       /* Target sensor ID */
    uint16_t uds_did;         /* UDS Data Identifier in host byte order */
    uint16_t code_length;     /* Length of instruction stream in bytes */
} vm_bytecode_header_t;

typedef vm_bytecode_header_t mqb_bytecode_header_t;

/* Virtual Machine error codes */
typedef enum {
    VM_OK = 0,
    VM_ERR_INVALID_MAGIC,
    VM_ERR_CRC_MISMATCH,
    VM_ERR_STACK_OVERFLOW,
    VM_ERR_STACK_UNDERFLOW,
    VM_ERR_OUT_OF_BOUNDS,
    VM_ERR_DIV_BY_ZERO,
    VM_ERR_UNKNOWN_OPCODE,
    VM_ERR_INSTRUCTION_LIMIT,
    VM_ERR_EMPTY_STACK,
    VM_ERR_INVALID_PARAM
} vm_error_t;

/* Telemetry sensor identifiers for Škoda Octavia A7 1.6 MPI (EA211 CWVA) */
typedef enum {
    SENSOR_NONE = 0,
    SENSOR_OIL_TEMP,       /* UDS DID 0x202F */
    SENSOR_COOLANT_TEMP,   /* UDS DID 0xF405 / OBD PID 0x05 */
    SENSOR_BATTERY_VOLT,   /* UDS DID 0x2012 */
    SENSOR_INTAKE_TEMP,    /* UDS DID 0xF40F / PID 0x0F */
    SENSOR_FUEL_LEVEL,     /* UDS DID 0x229B / DID 0x028C */
    SENSOR_BOOST_PRESSURE  /* UDS DID 0xF40C */
} telemetry_sensor_id_t;

/* Physical display decimal formatting modes */
#ifndef SLOT_FORMAT_DEFINED
#define SLOT_FORMAT_DEFINED
typedef enum {
    SLOT_FORMAT_INTEGER = 0,    /* e.g. 95 (no decimal point) */
    SLOT_FORMAT_TENTHS  = 1,    /* e.g. 12.4 (1 decimal digit, integer tenths = 124) */
    SLOT_FORMAT_HUNDREDTHS = 2, /* e.g. 1.25 (2 decimal digits, integer hundredths = 125) */
    SLOT_FORMAT_RAW_HEX = 3     /* Raw hexadecimal representation */
} slot_format_t;
#endif

/* Output contract for four display slots. */
#ifndef DISPLAY_SLOTS_DEFINED
#define DISPLAY_SLOTS_DEFINED
typedef struct {
    int32_t slot_values[4];      /* Scaled integer or Q16.16 values */
    uint8_t slot_decimals[4];    /* Decimal point position (0=none, 1=X.X, 2=X.XX) */
    bool    slot_alerts[4];      /* Emergency blink trigger */
    bool    slot_active[4];      /* Slot is actively bound and receiving telemetry */
} display_slots_t;
#endif

/* Virtual Machine runtime execution context (deterministic, zero heap allocation) */
typedef struct {
    int32_t        stack[VM_STACK_DEPTH];
    uint8_t        sp;                     /* Stack pointer: next free slot index (0 = empty) */
    const uint8_t *raw_buf;                /* Pointer to incoming raw UDS/CAN buffer */
    uint16_t       raw_len;                /* Length of raw buffer */
    uint32_t       instructions_executed;  /* Execution tick counter for bounding (< 256) */
    vm_error_t     error;                  /* Current error state */
    bool           warning_active;         /* True if threshold/range condition was breached */
    uint8_t        alert_code;             /* Specific alert code triggered */
} vm_context_t;

/* Slot configuration and binding */
#define VM_SLOT_BYTECODE_MAX 64

typedef struct {
    telemetry_sensor_id_t sensor_id;
    uint16_t              uds_did;
    slot_format_t         format;
    int32_t               last_value_q16;
    bool                  has_valid_data;
    bool                  warning_active;
    uint8_t               alert_code;
    uint8_t               bytecode[VM_SLOT_BYTECODE_MAX];
    uint16_t              bytecode_len;
} display_slot_binding_t;

/* Dynamic 4-slot display mapping engine state */
typedef struct {
    display_slot_binding_t slots[4];
    uint8_t                global_brightness; /* 0..7 */
    bool                   night_mode;        /* Headlights auto-dimming active */
} display_mapping_engine_t;

#endif /* VM_TYPES_H */
