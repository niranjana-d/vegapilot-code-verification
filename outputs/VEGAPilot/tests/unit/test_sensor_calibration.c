#include <assert.h>
#include <math.h>
#include <string.h>

#include "sensor_calibration.h"

static vp_sensor_calibration_validation_t make_validation(void)
{
    vp_sensor_calibration_validation_t validation = {0};
    validation.expected_kind = VP_SENSOR_CALIBRATION_ACCELEROMETER;
    validation.expected_sensor_instance_id = 7U;
    validation.maximum_absolute_bias = 10.0f;
    validation.maximum_absolute_matrix_coefficient = 4.0f;
    validation.minimum_matrix_determinant = 0.1f;
    validation.maximum_matrix_determinant = 10.0f;
    return validation;
}

static vp_sensor_calibration_profile_t make_profile(void)
{
    vp_sensor_calibration_profile_t profile = {0};
    profile.format_version = VP_SENSOR_CALIBRATION_FORMAT_VERSION;
    profile.kind = VP_SENSOR_CALIBRATION_ACCELEROMETER;
    profile.sensor_instance_id = 7U;
    profile.calibrated = true;
    profile.bias = (vp_vec3f_t){0.1f, 0.2f, 0.3f};
    profile.correction_matrix[0][0] = 2.0f;
    profile.correction_matrix[1][1] = 3.0f;
    profile.correction_matrix[2][2] = 0.5f;
    return profile;
}

static void test_validate_apply_and_round_trip(void)
{
    const vp_sensor_calibration_validation_t validation = make_validation();
    const vp_sensor_calibration_profile_t profile = make_profile();
    const vp_vec3f_t raw = {1.0f, 2.0f, 3.0f};
    vp_vec3f_t corrected = {99.0f, 99.0f, 99.0f};
    vp_sensor_calibration_profile_t decoded = {0};
    uint8_t record[VP_SENSOR_CALIBRATION_RECORD_SIZE];
    uint16_t record_length = 0U;

    assert(vp_sensor_calibration_validate(&validation, &profile) ==
           VP_RESULT_OK);
    assert(vp_sensor_calibration_apply(&validation, &profile, raw,
                                       &corrected) == VP_RESULT_OK);
    assert(fabsf(corrected.x - 1.8f) < 0.00001f);
    assert(fabsf(corrected.y - 5.4f) < 0.00001f);
    assert(fabsf(corrected.z - 1.35f) < 0.00001f);

    assert(vp_sensor_calibration_encode(&validation, &profile, record,
                                        sizeof(record), &record_length) ==
           VP_RESULT_OK);
    assert(record_length == VP_SENSOR_CALIBRATION_RECORD_SIZE);
    assert(vp_sensor_calibration_decode(&validation, record, record_length,
                                        &decoded) == VP_RESULT_OK);
    assert(decoded.format_version == profile.format_version);
    assert(decoded.kind == profile.kind);
    assert(decoded.sensor_instance_id == profile.sensor_instance_id);
    assert(decoded.calibrated);
    assert(decoded.bias.x == profile.bias.x);
    assert(decoded.correction_matrix[2][2] ==
           profile.correction_matrix[2][2]);
}

static void test_invalid_profiles_and_samples_preserve_outputs(void)
{
    const vp_sensor_calibration_validation_t validation = make_validation();
    vp_sensor_calibration_profile_t profile = make_profile();
    vp_sensor_calibration_profile_t sentinel = make_profile();
    vp_vec3f_t corrected = {11.0f, 12.0f, 13.0f};
    const vp_vec3f_t nonfinite_raw = {NAN, 2.0f, 3.0f};
    uint8_t record[VP_SENSOR_CALIBRATION_RECORD_SIZE];
    uint16_t record_length = 0U;

    assert(vp_sensor_calibration_apply(&validation, &profile, nonfinite_raw,
                                       &corrected) == VP_RESULT_DATA_INVALID);
    assert(corrected.x == 11.0f && corrected.y == 12.0f &&
           corrected.z == 13.0f);

    profile.correction_matrix[0][0] = 0.0f;
    assert(vp_sensor_calibration_validate(&validation, &profile) ==
           VP_RESULT_DATA_INVALID);
    profile = make_profile();
    profile.sensor_instance_id++;
    assert(vp_sensor_calibration_validate(&validation, &profile) ==
           VP_RESULT_DATA_INVALID);
    profile = make_profile();
    profile.format_version++;
    assert(vp_sensor_calibration_validate(&validation, &profile) ==
           VP_RESULT_UNSUPPORTED);
    profile = make_profile();
    profile.bias.x = 10.1f;
    assert(vp_sensor_calibration_validate(&validation, &profile) ==
           VP_RESULT_DATA_INVALID);
    profile = make_profile();
    profile.calibrated = false;
    assert(vp_sensor_calibration_validate(&validation, &profile) ==
           VP_RESULT_NOT_READY);

    profile = make_profile();
    assert(vp_sensor_calibration_encode(&validation, &profile, record,
                                        sizeof(record), &record_length) ==
           VP_RESULT_OK);
    record[16] ^= 0x01U;
    assert(vp_sensor_calibration_decode(&validation, record, record_length,
                                        &sentinel) == VP_RESULT_DATA_INVALID);
    assert(sentinel.sensor_instance_id == 7U);
}

int main(void)
{
    test_validate_apply_and_round_trip();
    test_invalid_profiles_and_samples_preserve_outputs();
    return 0;
}
