#include "icm42688p.h"

#define VP_ICM42688P_GRAVITY_M_S2 9.80665f
#define VP_ICM42688P_TEMP_LSB_PER_C 132.48f

static int16_t decode_i16_be(const uint8_t msb, const uint8_t lsb)
{
    const uint16_t bits = (uint16_t)(((uint16_t)msb << 8) | (uint16_t)lsb);
    const int32_t signed_value = (bits & 0x8000U) != 0U
                                     ? (int32_t)bits - 65536
                                     : (int32_t)bits;
    return (int16_t)signed_value;
}

static float accel_full_scale_g(const vp_icm42688p_accel_fs_t fs)
{
    switch (fs) {
    case VP_ICM42688P_ACCEL_FS_2G: return 2.0f;
    case VP_ICM42688P_ACCEL_FS_4G: return 4.0f;
    case VP_ICM42688P_ACCEL_FS_8G: return 8.0f;
    case VP_ICM42688P_ACCEL_FS_16G: return 16.0f;
    default: return 0.0f;
    }
}

static float gyro_sensitivity_lsb_per_dps(const vp_icm42688p_gyro_fs_t fs)
{
    switch (fs) {
    case VP_ICM42688P_GYRO_FS_15_625_DPS: return 2097.2f;
    case VP_ICM42688P_GYRO_FS_31_25_DPS: return 1048.6f;
    case VP_ICM42688P_GYRO_FS_62_5_DPS: return 524.3f;
    case VP_ICM42688P_GYRO_FS_125_DPS: return 262.0f;
    case VP_ICM42688P_GYRO_FS_250_DPS: return 131.0f;
    case VP_ICM42688P_GYRO_FS_500_DPS: return 65.5f;
    case VP_ICM42688P_GYRO_FS_1000_DPS: return 32.8f;
    case VP_ICM42688P_GYRO_FS_2000_DPS: return 16.4f;
    default: return 0.0f;
    }
}

vp_result_t vp_icm42688p_validate_identity(const uint8_t who_am_i)
{
    return who_am_i == VP_ICM42688P_WHO_AM_I_VALUE
               ? VP_RESULT_OK
               : VP_RESULT_DATA_INVALID;
}

vp_result_t vp_icm42688p_decode_sample(
    const uint8_t data[VP_ICM42688P_SAMPLE_DATA_SIZE],
    vp_icm42688p_raw_sample_t *out_sample)
{
    if (data == 0 || out_sample == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    out_sample->temperature_raw = decode_i16_be(data[0], data[1]);
    out_sample->accel_raw[0] = decode_i16_be(data[2], data[3]);
    out_sample->accel_raw[1] = decode_i16_be(data[4], data[5]);
    out_sample->accel_raw[2] = decode_i16_be(data[6], data[7]);
    out_sample->gyro_raw[0] = decode_i16_be(data[8], data[9]);
    out_sample->gyro_raw[1] = decode_i16_be(data[10], data[11]);
    out_sample->gyro_raw[2] = decode_i16_be(data[12], data[13]);
    return VP_RESULT_OK;
}

vp_result_t vp_icm42688p_convert_sample(
    const vp_icm42688p_raw_sample_t *raw,
    const vp_icm42688p_accel_fs_t accel_fs,
    const vp_icm42688p_gyro_fs_t gyro_fs,
    vp_icm42688p_sample_t *out_sample)
{
    float accel_range;
    float gyro_sensitivity;

    if (raw == 0 || out_sample == 0) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    accel_range = accel_full_scale_g(accel_fs);
    gyro_sensitivity = gyro_sensitivity_lsb_per_dps(gyro_fs);
    if (accel_range == 0.0f || gyro_sensitivity == 0.0f) {
        return VP_RESULT_INVALID_ARGUMENT;
    }

    out_sample->temperature_c = ((float)raw->temperature_raw /
                                 VP_ICM42688P_TEMP_LSB_PER_C) + 25.0f;
    out_sample->acceleration_g.x = ((float)raw->accel_raw[0] * accel_range) /
                                   32768.0f;
    out_sample->acceleration_g.y = ((float)raw->accel_raw[1] * accel_range) /
                                   32768.0f;
    out_sample->acceleration_g.z = ((float)raw->accel_raw[2] * accel_range) /
                                   32768.0f;
    out_sample->angular_rate_dps.x = (float)raw->gyro_raw[0] /
                                     gyro_sensitivity;
    out_sample->angular_rate_dps.y = (float)raw->gyro_raw[1] /
                                     gyro_sensitivity;
    out_sample->angular_rate_dps.z = (float)raw->gyro_raw[2] /
                                     gyro_sensitivity;
    return VP_RESULT_OK;
}
