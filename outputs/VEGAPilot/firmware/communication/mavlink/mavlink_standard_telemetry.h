#ifndef VEGAPILOT_MAVLINK_STANDARD_TELEMETRY_H
#define VEGAPILOT_MAVLINK_STANDARD_TELEMETRY_H

#include "mavlink_telemetry_publisher.h"

#define VP_MAVLINK_STREAM_HEARTBEAT 1U
#define VP_MAVLINK_STREAM_ATTITUDE 2U
#define VP_MAVLINK_STREAM_GLOBAL_POSITION 3U
#define VP_MAVLINK_STREAM_GPS_RAW 4U
#define VP_MAVLINK_STREAM_BATTERY_STATUS 5U
#define VP_MAVLINK_STREAM_SYS_STATUS 6U

/* The producer receives snapshots; it never reads sensors or estimates state. */
typedef struct {
    bool heartbeat_valid;
    uint32_t custom_mode;
    uint8_t vehicle_type;
    uint8_t autopilot_type;
    uint8_t base_mode;
    uint8_t system_status;
    bool attitude_valid;
    uint32_t time_boot_ms;
    float roll_rad, pitch_rad, yaw_rad;
    float rollspeed_rad_s, pitchspeed_rad_s, yawspeed_rad_s;
    bool estimated_position_valid;
    int32_t latitude_e7, longitude_e7, altitude_msl_mm, altitude_relative_mm;
    int16_t velocity_north_cms, velocity_east_cms, velocity_down_cms;
    uint16_t heading_cdeg;
    bool raw_gps_valid;
    uint64_t gps_time_usec;
    int32_t gps_latitude_e7, gps_longitude_e7, gps_altitude_msl_mm;
    uint16_t gps_eph_cm, gps_epv_cm, gps_speed_cms, gps_course_cdeg;
    uint8_t gps_fix_type, gps_satellites_visible;
    bool battery_valid;
    int32_t battery_consumed_mah;
    int32_t battery_energy_consumed_hj;
    int16_t battery_temperature_cdegc;
    uint8_t battery_cell_count;
    uint16_t battery_cell_voltage_mv[10];
    int16_t battery_current_ca;
    uint8_t battery_id, battery_function, battery_type;
    int8_t battery_remaining_percent;
    bool system_status_valid;
    uint32_t sensors_present;
    uint32_t sensors_enabled;
    uint32_t sensors_health;
    uint16_t load_permille;
    uint16_t voltage_battery_mv;
    int16_t current_battery_ca;
    uint16_t communication_drop_rate_centi_percent;
    uint16_t communication_errors;
    uint16_t error_count[4];
} vp_mavlink_telemetry_snapshot_t;

typedef struct { const vp_mavlink_telemetry_snapshot_t *snapshot; } vp_mavlink_standard_telemetry_t;

vp_result_t vp_mavlink_standard_telemetry_build(void *context, uint16_t stream_id,
                                                vp_mavlink_message_t *out_message);

#endif
