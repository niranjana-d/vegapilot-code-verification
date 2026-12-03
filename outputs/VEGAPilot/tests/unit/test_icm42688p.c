#include <assert.h>
#include <math.h>
#include <stdint.h>

#include "icm42688p.h"

static void test_identity(void)
{
    assert(vp_icm42688p_validate_identity(0x47U) == VP_RESULT_OK);
    assert(vp_icm42688p_validate_identity(0x00U) == VP_RESULT_DATA_INVALID);
}

static void test_decode_register_order_and_sign(void)
{
    const uint8_t bytes[VP_ICM42688P_SAMPLE_DATA_SIZE] = {
        0x00U, 0x00U, 0x40U, 0x00U, 0xC0U, 0x00U, 0x7FU, 0xFFU,
        0x80U, 0x00U, 0x00U, 0x01U, 0xFFU, 0xFFU,
    };
    vp_icm42688p_raw_sample_t raw;

    assert(vp_icm42688p_decode_sample(bytes, &raw) == VP_RESULT_OK);
    assert(raw.temperature_raw == 0);
    assert(raw.accel_raw[0] == 16384);
    assert(raw.accel_raw[1] == -16384);
    assert(raw.accel_raw[2] == 32767);
    assert(raw.gyro_raw[0] == -32768);
    assert(raw.gyro_raw[1] == 1);
    assert(raw.gyro_raw[2] == -1);
}

static void test_conversion_and_invalid_ranges(void)
{
    vp_icm42688p_raw_sample_t raw = {0};
    vp_icm42688p_sample_t sample;

    raw.temperature_raw = 132;
    raw.accel_raw[0] = 16384;
    raw.gyro_raw[0] = 16384;
    assert(vp_icm42688p_convert_sample(&raw, VP_ICM42688P_ACCEL_FS_2G,
                                       VP_ICM42688P_GYRO_FS_2000_DPS,
                                       &sample) == VP_RESULT_OK);
    assert(fabsf(sample.temperature_c - 25.996f) < 0.01f);
    assert(fabsf(sample.acceleration_g.x - 1.0f) < 0.001f);
    assert(fabsf(sample.angular_rate_dps.x - 1000.0f) < 0.01f);
    assert(vp_icm42688p_convert_sample(&raw, (vp_icm42688p_accel_fs_t)99,
                                       VP_ICM42688P_GYRO_FS_2000_DPS,
                                       &sample) == VP_RESULT_INVALID_ARGUMENT);
}

int main(void)
{
    test_identity();
    test_decode_register_order_and_sign();
    test_conversion_and_invalid_ranges();
    return 0;
}
