#ifndef VEGAPILOT_DRIVER_ICM42688P_H
#define VEGAPILOT_DRIVER_ICM42688P_H

#include "../../common/types.h"

#define VP_ICM42688P_WHO_AM_I_REGISTER 0x75U
#define VP_ICM42688P_WHO_AM_I_VALUE 0x47U
#define VP_ICM42688P_TEMP_DATA_REGISTER 0x1DU
#define VP_ICM42688P_SAMPLE_DATA_SIZE 14U

typedef enum {
    VP_ICM42688P_ACCEL_FS_2G = 0,
    VP_ICM42688P_ACCEL_FS_4G,
    VP_ICM42688P_ACCEL_FS_8G,
    VP_ICM42688P_ACCEL_FS_16G
} vp_icm42688p_accel_fs_t;

typedef enum {
    VP_ICM42688P_GYRO_FS_15_625_DPS = 0,
    VP_ICM42688P_GYRO_FS_31_25_DPS,
    VP_ICM42688P_GYRO_FS_62_5_DPS,
    VP_ICM42688P_GYRO_FS_125_DPS,
    VP_ICM42688P_GYRO_FS_250_DPS,
    VP_ICM42688P_GYRO_FS_500_DPS,
    VP_ICM42688P_GYRO_FS_1000_DPS,
    VP_ICM42688P_GYRO_FS_2000_DPS
} vp_icm42688p_gyro_fs_t;

typedef struct {
    int16_t temperature_raw;
    int16_t accel_raw[3];
    int16_t gyro_raw[3];
} vp_icm42688p_raw_sample_t;

typedef struct {
    float temperature_c;
    vp_vec3f_t acceleration_g;
    vp_vec3f_t angular_rate_dps;
} vp_icm42688p_sample_t;

/* Validate the chip identity byte read from WHO_AM_I. */
vp_result_t vp_icm42688p_validate_identity(uint8_t who_am_i);

/* Decode the 14-byte burst beginning at TEMP_DATA1, in register order. */
vp_result_t vp_icm42688p_decode_sample(
    const uint8_t data[VP_ICM42688P_SAMPLE_DATA_SIZE],
    vp_icm42688p_raw_sample_t *out_sample);

/* Convert decoded raw values using the full-scale settings actually selected. */
vp_result_t vp_icm42688p_convert_sample(
    const vp_icm42688p_raw_sample_t *raw,
    vp_icm42688p_accel_fs_t accel_fs,
    vp_icm42688p_gyro_fs_t gyro_fs,
    vp_icm42688p_sample_t *out_sample);

#endif /* VEGAPILOT_DRIVER_ICM42688P_H */
