#ifndef VEGAPILOT_INTERFACES_SENSORS_H
#define VEGAPILOT_INTERFACES_SENSORS_H

#include "../common/types.h"

/*
 * sample_time_us is the acquisition time supplied by the device/driver, not
 * the time at which a scheduler happened to call read(). A timestamp value
 * of zero is valid when timestamp_valid is true.
 */
typedef struct {
    vp_time_us_t sample_time_us;
    bool timestamp_valid;
} vp_sample_header_t;

enum {
    VP_IMU_HAS_GYRO = 1U << 0,
    VP_IMU_HAS_ACCEL = 1U << 1
};

typedef struct {
    vp_sample_header_t header;
    uint32_t valid_fields;
    vp_vec3f_t angular_rate_body_frd_rad_s;
    /* Specific force in body FRD, including gravity response at rest. */
    vp_vec3f_t acceleration_body_frd_m_s2;
} vp_imu_sample_t;

typedef enum {
    VP_ALTITUDE_REFERENCE_UNKNOWN = 0,
    VP_ALTITUDE_REFERENCE_MSL,
    VP_ALTITUDE_REFERENCE_WGS84_ELLIPSOID,
    VP_ALTITUDE_REFERENCE_HOME_RELATIVE,
    VP_ALTITUDE_REFERENCE_LOCAL_NED
} vp_altitude_reference_t;

enum {
    VP_BAROMETER_HAS_PRESSURE = 1U << 0,
    VP_BAROMETER_HAS_TEMPERATURE = 1U << 1,
    VP_BAROMETER_HAS_ALTITUDE = 1U << 2
};

typedef struct {
    vp_sample_header_t header;
    uint32_t valid_fields;
    float pressure_pa;
    float temperature_c;
    float altitude_m;
    vp_altitude_reference_t altitude_reference;
} vp_barometer_sample_t;

enum {
    VP_COMPASS_HAS_FIELD = 1U << 0
};

typedef struct {
    vp_sample_header_t header;
    uint32_t valid_fields;
    vp_vec3f_t magnetic_field_body_frd_u_t;
} vp_compass_sample_t;

typedef enum {
    VP_GNSS_FIX_UNKNOWN = 0,
    VP_GNSS_FIX_NONE,
    VP_GNSS_FIX_2D,
    VP_GNSS_FIX_3D,
    VP_GNSS_FIX_OTHER_VALID
} vp_gnss_fix_t;

enum {
    VP_GNSS_HAS_POSITION = 1U << 0,
    VP_GNSS_HAS_VELOCITY_NED = 1U << 1,
    VP_GNSS_HAS_ALTITUDE = 1U << 2,
    VP_GNSS_HAS_FIX = 1U << 3,
    VP_GNSS_HAS_SATELLITE_COUNT = 1U << 4,
    VP_GNSS_HAS_HORIZONTAL_ACCURACY = 1U << 5,
    VP_GNSS_HAS_VERTICAL_ACCURACY = 1U << 6
};

typedef struct {
    vp_sample_header_t header;
    uint32_t valid_fields;
    /* Geodetic coordinates in degrees; validated drivers normalize to WGS84. */
    double latitude_deg;
    double longitude_deg;
    /* Local North-East-Down velocity in m/s. */
    vp_vec3f_t velocity_ned_m_s;
    float altitude_m;
    vp_altitude_reference_t altitude_reference;
    vp_gnss_fix_t fix;
    uint8_t satellites_used;
    float horizontal_accuracy_m;
    float vertical_accuracy_m;
} vp_gnss_sample_t;

/* Each device has an independent interface and can be absent or mocked. */
typedef struct {
    void *context;
    vp_result_t (*initialize)(void *context);
    vp_result_t (*read)(void *context, vp_imu_sample_t *out_sample);
} vp_imu_interface_t;

typedef struct {
    void *context;
    vp_result_t (*initialize)(void *context);
    vp_result_t (*read)(void *context, vp_barometer_sample_t *out_sample);
} vp_barometer_interface_t;

typedef struct {
    void *context;
    vp_result_t (*initialize)(void *context);
    vp_result_t (*read)(void *context, vp_gnss_sample_t *out_sample);
} vp_gnss_interface_t;

typedef struct {
    void *context;
    vp_result_t (*initialize)(void *context);
    vp_result_t (*read)(void *context, vp_compass_sample_t *out_sample);
} vp_compass_interface_t;

/*
 * Callbacks are bounded and must not allocate dynamically. Readers clear the
 * entire output sample before filling it. VP_RESULT_OK means at least one
 * field is usable; optional unavailable fields remain unmarked. NOT_READY
 * means no new sample is available; DATA_INVALID means no field is usable.
 * Freshness, timestamp ordering, and fault arbitration belong to the later
 * sensor-health layer.
 */

#endif /* VEGAPILOT_INTERFACES_SENSORS_H */
