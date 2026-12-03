#ifndef VEGAPILOT_PARAMETERS_H
#define VEGAPILOT_PARAMETERS_H

#include "../common/types.h"

#define VP_PARAMETERS_MAX_COUNT 64U
#define VP_PARAMETERS_MAX_STORAGE_SIZE (14U + VP_PARAMETERS_MAX_COUNT * 8U)
#define VP_PARAMETERS_STORAGE_FORMAT_VERSION 1U

typedef enum {
    VP_PARAMETER_TYPE_FLOAT32 = 0,
    VP_PARAMETER_TYPE_INT32,
    VP_PARAMETER_TYPE_UINT32,
    VP_PARAMETER_TYPE_BOOL
} vp_parameter_type_t;

typedef union {
    float float32;
    int32_t int32;
    uint32_t uint32;
    bool boolean;
} vp_parameter_value_t;

typedef struct {
    vp_parameter_type_t type;
    vp_parameter_value_t value;
} vp_parameter_typed_value_t;

typedef enum {
    VP_PARAMETER_RUNTIME_SAFE_WHILE_ARMED = 0,
    VP_PARAMETER_RUNTIME_DISARMED_ONLY,
    VP_PARAMETER_RUNTIME_READ_ONLY
} vp_parameter_runtime_policy_t;

typedef vp_result_t (*vp_parameter_validate_fn)(
    const vp_parameter_value_t *value, void *context);

typedef struct {
    uint16_t id; /* Stable storage identifier; never derive from array position. */
    const char *name; /* Static-lifetime, unique, nonempty name. */
    vp_parameter_type_t type;
    vp_parameter_value_t default_value;
    vp_parameter_value_t minimum;
    vp_parameter_value_t maximum;
    bool bounds_enabled;
    bool persistent;
    bool safety_critical;
    vp_parameter_runtime_policy_t runtime_policy;
    vp_parameter_validate_fn validate;
    void *validate_context;
} vp_parameter_definition_t;

typedef vp_result_t (*vp_parameter_storage_read_fn)(
    void *context, uint8_t *buffer, uint16_t capacity, uint16_t *out_length);
typedef vp_result_t (*vp_parameter_storage_write_fn)(
    void *context, const uint8_t *data, uint16_t length);

typedef struct {
    void *context;
    /* read returns NOT_READY for an empty/uninitialized store. */
    vp_parameter_storage_read_fn read;
    /* write must commit the supplied snapshot as one storage transaction. */
    vp_parameter_storage_write_fn write;
} vp_parameter_storage_t;

typedef struct {
    uint16_t schema_version;
    uint64_t minimum_persist_interval_us;
} vp_parameters_config_t;

typedef struct {
    bool parameters_valid;
    bool safety_critical_invalid;
    bool storage_fault;
    bool storage_dirty;
    bool loaded_from_storage;
    bool load_attempted;
    uint16_t parameter_count;
    uint16_t persistent_count;
} vp_parameters_status_t;

typedef struct {
    vp_parameters_config_t config;
    vp_parameter_storage_t storage;
    const vp_parameter_definition_t *definitions;
    vp_parameter_value_t values[VP_PARAMETERS_MAX_COUNT];
    uint16_t count;
    bool initialized;
    bool load_attempted;
    bool storage_dirty;
    bool storage_fault;
    bool loaded_from_storage;
    bool persist_time_valid;
    uint64_t last_persist_us;
} vp_parameters_t;

vp_result_t vp_parameters_initialize(
    vp_parameters_t *parameters,
    const vp_parameter_definition_t *definitions,
    uint16_t count,
    const vp_parameters_config_t *config,
    const vp_parameter_storage_t *storage);

/* Load once at startup. Readiness remains invalid until this is attempted.
 * A corrupt snapshot leaves validated defaults active but reports a fault. */
vp_result_t vp_parameters_load(vp_parameters_t *parameters);
vp_result_t vp_parameters_get(const vp_parameters_t *parameters,
                              uint16_t id,
                              vp_parameter_typed_value_t *out_value);
vp_result_t vp_parameters_get_definition(const vp_parameters_t *parameters,
                                         uint16_t id,
                                         const vp_parameter_definition_t **out_definition);

/* Setters validate before replacing the old value and never write storage. */
vp_result_t vp_parameters_set(vp_parameters_t *parameters,
                              uint16_t id,
                              const vp_parameter_typed_value_t *value,
                              bool vehicle_armed);

/* Explicit batched persistence; allowed only while disarmed. */
vp_result_t vp_parameters_flush(vp_parameters_t *parameters,
                                bool vehicle_disarmed,
                                uint64_t now_us);
vp_result_t vp_parameters_get_status(const vp_parameters_t *parameters,
                                     vp_parameters_status_t *out_status);

#endif /* VEGAPILOT_PARAMETERS_H */
