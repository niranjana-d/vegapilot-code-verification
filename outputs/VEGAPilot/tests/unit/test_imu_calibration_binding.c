#include "imu_calibration_binding.h"

#include <assert.h>
#include <string.h>

static vp_sensor_calibration_profile_t profile(vp_sensor_calibration_kind_t kind,
                                                uint32_t id, vp_vec3f_t bias)
{
    vp_sensor_calibration_profile_t p;
    memset(&p, 0, sizeof(p));
    p.format_version = VP_SENSOR_CALIBRATION_FORMAT_VERSION;
    p.kind = kind; p.sensor_instance_id = id; p.calibrated = true;
    p.bias = bias;
    p.correction_matrix[0][0] = 1.0f;
    p.correction_matrix[1][1] = 1.0f;
    p.correction_matrix[2][2] = 1.0f;
    return p;
}

int main(void)
{
    vp_sensor_calibration_validation_t av = {
        VP_SENSOR_CALIBRATION_ACCELEROMETER, 1U, 20.0f, 4.0f, 0.01f, 100.0f
    };
    vp_sensor_calibration_validation_t gv = {
        VP_SENSOR_CALIBRATION_GYROSCOPE, 2U, 20.0f, 4.0f, 0.01f, 100.0f
    };
    vp_sensor_calibration_profile_t ap = profile(VP_SENSOR_CALIBRATION_ACCELEROMETER,
                                                  1U, (vp_vec3f_t){1.0f, 2.0f, 3.0f});
    vp_sensor_calibration_profile_t gp = profile(VP_SENSOR_CALIBRATION_GYROSCOPE,
                                                  2U, (vp_vec3f_t){0.1f, 0.2f, 0.3f});
    vp_imu_sample_t raw, output, before;
    memset(&raw, 0, sizeof(raw));
    raw.header.timestamp_valid = true; raw.header.sample_time_us = 1234U;
    raw.valid_fields = VP_IMU_HAS_GYRO | VP_IMU_HAS_ACCEL;
    raw.acceleration_body_frd_m_s2 = (vp_vec3f_t){4.0f, 5.0f, 6.0f};
    raw.angular_rate_body_frd_rad_s = (vp_vec3f_t){1.0f, 1.0f, 1.0f};
    memset(&output, 0xA5, sizeof(output));
    assert(vp_imu_calibration_apply_sample(&raw, &av, &ap, &gv, &gp, &output) == VP_RESULT_OK);
    assert(output.header.sample_time_us == raw.header.sample_time_us);
    assert(output.acceleration_body_frd_m_s2.x == 3.0f &&
           output.acceleration_body_frd_m_s2.y == 3.0f &&
           output.angular_rate_body_frd_rad_s.z == 0.7f);

    before = output;
    assert(vp_imu_calibration_apply_sample(&raw, &av, &ap, &gv, NULL, &output) == VP_RESULT_NOT_READY);
    assert(memcmp(&output, &before, sizeof(output)) == 0);
    raw.valid_fields = VP_IMU_HAS_ACCEL;
    assert(vp_imu_calibration_apply_sample(&raw, &av, &ap, NULL, NULL, &output) == VP_RESULT_OK);
    assert(output.angular_rate_body_frd_rad_s.x == 0.0f &&
           output.acceleration_body_frd_m_s2.z == 3.0f);
    return 0;
}
