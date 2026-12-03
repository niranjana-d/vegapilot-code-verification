#include "sensor_calibration.h"

#include <float.h>
#include <math.h>
#include <string.h>

#define VP_CALIBRATION_MAGIC_0 0x56U
#define VP_CALIBRATION_MAGIC_1 0x50U
#define VP_CALIBRATION_MAGIC_2 0x43U
#define VP_CALIBRATION_MAGIC_3 0x41U
#define VP_CALIBRATION_CRC_OFFSET 60U

static bool calibration_kind_valid(vp_sensor_calibration_kind_t kind)
{
    return kind == VP_SENSOR_CALIBRATION_ACCELEROMETER ||
           kind == VP_SENSOR_CALIBRATION_GYROSCOPE ||
           kind == VP_SENSOR_CALIBRATION_MAGNETOMETER;
}

static vp_result_t validation_config_check(
    const vp_sensor_calibration_validation_t *validation)
{
    if (validation == NULL || !calibration_kind_valid(validation->expected_kind) ||
        validation->expected_sensor_instance_id == 0U ||
        !isfinite(validation->maximum_absolute_bias) ||
        validation->maximum_absolute_bias <= 0.0f ||
        !isfinite(validation->maximum_absolute_matrix_coefficient) ||
        validation->maximum_absolute_matrix_coefficient <= 0.0f ||
        !isfinite(validation->minimum_matrix_determinant) ||
        !isfinite(validation->maximum_matrix_determinant) ||
        validation->minimum_matrix_determinant <= 0.0f ||
        validation->maximum_matrix_determinant <
            validation->minimum_matrix_determinant) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    return VP_RESULT_OK;
}

static float matrix_determinant(const float matrix[3][3])
{
    return matrix[0][0] *
               (matrix[1][1] * matrix[2][2] -
                matrix[1][2] * matrix[2][1]) -
           matrix[0][1] *
               (matrix[1][0] * matrix[2][2] -
                matrix[1][2] * matrix[2][0]) +
           matrix[0][2] *
               (matrix[1][0] * matrix[2][1] -
                matrix[1][1] * matrix[2][0]);
}

vp_result_t vp_sensor_calibration_validate(
    const vp_sensor_calibration_validation_t *validation,
    const vp_sensor_calibration_profile_t *profile)
{
    const float bias[3] = {profile != NULL ? profile->bias.x : 0.0f,
                           profile != NULL ? profile->bias.y : 0.0f,
                           profile != NULL ? profile->bias.z : 0.0f};
    float determinant;
    uint32_t row;
    uint32_t column;
    vp_result_t result = validation_config_check(validation);

    if (result != VP_RESULT_OK) return result;
    if (profile == NULL) return VP_RESULT_INVALID_ARGUMENT;
    if (profile->format_version != VP_SENSOR_CALIBRATION_FORMAT_VERSION) {
        return VP_RESULT_UNSUPPORTED;
    }
    if (!calibration_kind_valid(profile->kind) ||
        profile->kind != validation->expected_kind ||
        profile->sensor_instance_id !=
            validation->expected_sensor_instance_id) {
        return VP_RESULT_DATA_INVALID;
    }
    if (!profile->calibrated) return VP_RESULT_NOT_READY;

    for (row = 0U; row < 3U; ++row) {
        if (!isfinite(bias[row]) ||
            fabsf(bias[row]) > validation->maximum_absolute_bias) {
            return VP_RESULT_DATA_INVALID;
        }
        for (column = 0U; column < 3U; ++column) {
            const float coefficient = profile->correction_matrix[row][column];
            if (!isfinite(coefficient) ||
                fabsf(coefficient) >
                    validation->maximum_absolute_matrix_coefficient) {
                return VP_RESULT_DATA_INVALID;
            }
        }
    }
    determinant = matrix_determinant(profile->correction_matrix);
    if (!isfinite(determinant) ||
        determinant < validation->minimum_matrix_determinant ||
        determinant > validation->maximum_matrix_determinant) {
        return VP_RESULT_DATA_INVALID;
    }
    return VP_RESULT_OK;
}

vp_result_t vp_sensor_calibration_apply(
    const vp_sensor_calibration_validation_t *validation,
    const vp_sensor_calibration_profile_t *profile,
    const vp_vec3f_t raw,
    vp_vec3f_t *out_corrected)
{
    const float raw_axis[3] = {raw.x, raw.y, raw.z};
    const float bias[3] = {profile != NULL ? profile->bias.x : 0.0f,
                           profile != NULL ? profile->bias.y : 0.0f,
                           profile != NULL ? profile->bias.z : 0.0f};
    float corrected_axis[3] = {0.0f, 0.0f, 0.0f};
    vp_vec3f_t corrected;
    uint32_t row;
    uint32_t column;
    vp_result_t result;

    if (out_corrected == NULL) return VP_RESULT_INVALID_ARGUMENT;
    result = vp_sensor_calibration_validate(validation, profile);
    if (result != VP_RESULT_OK) return result;
    for (row = 0U; row < 3U; ++row) {
        if (!isfinite(raw_axis[row])) return VP_RESULT_DATA_INVALID;
        for (column = 0U; column < 3U; ++column) {
            corrected_axis[row] += profile->correction_matrix[row][column] *
                                   (raw_axis[column] - bias[column]);
        }
        if (!isfinite(corrected_axis[row])) return VP_RESULT_DATA_INVALID;
    }
    corrected.x = corrected_axis[0];
    corrected.y = corrected_axis[1];
    corrected.z = corrected_axis[2];
    *out_corrected = corrected;
    return VP_RESULT_OK;
}

static uint16_t read_u16_le(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static uint32_t read_u32_le(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
}

static void write_u16_le(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

static void write_u32_le(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);
}

static uint32_t crc32(const uint8_t *data, uint16_t length)
{
    uint32_t crc = 0xFFFFFFFFU;
    uint16_t index;
    for (index = 0U; index < length; ++index) {
        uint8_t bit;
        crc ^= data[index];
        for (bit = 0U; bit < 8U; ++bit) {
            crc = (crc >> 1) ^ ((crc & 1U) != 0U ? 0xEDB88320U : 0U);
        }
    }
    return ~crc;
}

static vp_result_t float_format_check(void)
{
    return sizeof(float) == 4U && FLT_RADIX == 2 && FLT_MANT_DIG == 24 &&
                   FLT_MAX_EXP == 128 && FLT_MIN_EXP == -125
        ? VP_RESULT_OK
        : VP_RESULT_UNSUPPORTED;
}

static void write_float_le(uint8_t *data, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    write_u32_le(data, bits);
}

static float read_float_le(const uint8_t *data)
{
    const uint32_t bits = read_u32_le(data);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

vp_result_t vp_sensor_calibration_encode(
    const vp_sensor_calibration_validation_t *validation,
    const vp_sensor_calibration_profile_t *profile,
    uint8_t *out_record,
    const uint16_t out_capacity,
    uint16_t *out_length)
{
    uint8_t record[VP_SENSOR_CALIBRATION_RECORD_SIZE] = {0};
    uint16_t offset = 12U;
    uint32_t row;
    uint32_t column;
    vp_result_t result;

    if (out_record == NULL || out_length == NULL ||
        out_capacity < VP_SENSOR_CALIBRATION_RECORD_SIZE) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    result = float_format_check();
    if (result != VP_RESULT_OK) return result;
    result = vp_sensor_calibration_validate(validation, profile);
    if (result != VP_RESULT_OK) return result;

    record[0] = VP_CALIBRATION_MAGIC_0;
    record[1] = VP_CALIBRATION_MAGIC_1;
    record[2] = VP_CALIBRATION_MAGIC_2;
    record[3] = VP_CALIBRATION_MAGIC_3;
    write_u16_le(&record[4], VP_SENSOR_CALIBRATION_FORMAT_VERSION);
    record[6] = (uint8_t)profile->kind;
    record[7] = 1U;
    write_u32_le(&record[8], profile->sensor_instance_id);
    write_float_le(&record[offset], profile->bias.x);
    offset += 4U;
    write_float_le(&record[offset], profile->bias.y);
    offset += 4U;
    write_float_le(&record[offset], profile->bias.z);
    offset += 4U;
    for (row = 0U; row < 3U; ++row) {
        for (column = 0U; column < 3U; ++column) {
            write_float_le(&record[offset],
                           profile->correction_matrix[row][column]);
            offset += 4U;
        }
    }
    write_u32_le(&record[VP_CALIBRATION_CRC_OFFSET],
                 crc32(record, VP_CALIBRATION_CRC_OFFSET));
    memcpy(out_record, record, sizeof(record));
    *out_length = VP_SENSOR_CALIBRATION_RECORD_SIZE;
    return VP_RESULT_OK;
}

vp_result_t vp_sensor_calibration_decode(
    const vp_sensor_calibration_validation_t *validation,
    const uint8_t *record,
    const uint16_t record_length,
    vp_sensor_calibration_profile_t *out_profile)
{
    vp_sensor_calibration_profile_t profile = {0};
    uint16_t offset = 12U;
    uint32_t row;
    uint32_t column;
    uint32_t stored_crc;
    vp_result_t result;

    if (record == NULL || out_profile == NULL ||
        record_length != VP_SENSOR_CALIBRATION_RECORD_SIZE) {
        return VP_RESULT_INVALID_ARGUMENT;
    }
    result = float_format_check();
    if (result != VP_RESULT_OK) return result;
    result = validation_config_check(validation);
    if (result != VP_RESULT_OK) return result;
    if (record[0] != VP_CALIBRATION_MAGIC_0 ||
        record[1] != VP_CALIBRATION_MAGIC_1 ||
        record[2] != VP_CALIBRATION_MAGIC_2 ||
        record[3] != VP_CALIBRATION_MAGIC_3) {
        return VP_RESULT_DATA_INVALID;
    }
    if (read_u16_le(&record[4]) != VP_SENSOR_CALIBRATION_FORMAT_VERSION) {
        return VP_RESULT_UNSUPPORTED;
    }
    if (record[7] != 1U ||
        read_u32_le(&record[VP_CALIBRATION_CRC_OFFSET]) !=
            crc32(record, VP_CALIBRATION_CRC_OFFSET)) {
        return VP_RESULT_DATA_INVALID;
    }

    profile.format_version = read_u16_le(&record[4]);
    profile.kind = (vp_sensor_calibration_kind_t)record[6];
    profile.calibrated = true;
    profile.sensor_instance_id = read_u32_le(&record[8]);
    profile.bias.x = read_float_le(&record[offset]);
    offset += 4U;
    profile.bias.y = read_float_le(&record[offset]);
    offset += 4U;
    profile.bias.z = read_float_le(&record[offset]);
    offset += 4U;
    for (row = 0U; row < 3U; ++row) {
        for (column = 0U; column < 3U; ++column) {
            profile.correction_matrix[row][column] =
                read_float_le(&record[offset]);
            offset += 4U;
        }
    }
    result = vp_sensor_calibration_validate(validation, &profile);
    if (result != VP_RESULT_OK) return result;
    *out_profile = profile;
    return VP_RESULT_OK;
}
