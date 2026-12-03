#ifndef VEGAPILOT_COMMON_TYPES_H
#define VEGAPILOT_COMMON_TYPES_H

#include <stdbool.h>
#include <stdint.h>

/* Portable, fixed-width types shared by platform and application layers. */
typedef uint64_t vp_time_us_t;

typedef enum {
    VP_RESULT_OK = 0,
    VP_RESULT_NOT_READY,
    VP_RESULT_INVALID_ARGUMENT,
    VP_RESULT_IO_ERROR,
    VP_RESULT_DATA_INVALID,
    VP_RESULT_UNSUPPORTED
} vp_result_t;

typedef struct {
    float x;
    float y;
    float z;
} vp_vec3f_t;

typedef struct {
    float w;
    float x;
    float y;
    float z;
} vp_quatf_t;

#endif /* VEGAPILOT_COMMON_TYPES_H */
