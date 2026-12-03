#include "compass_heading.h"

#include <assert.h>
#include <string.h>

int main(void)
{
    vp_sensor_calibration_validation_t validation = {
        VP_SENSOR_CALIBRATION_MAGNETOMETER, 31U, 200.0f, 4.0f, 0.01f, 100.0f
    };
    vp_sensor_calibration_profile_t profile;
    vp_compass_heading_config_t config, before;
    memset(&profile, 0, sizeof(profile));
    profile.format_version = VP_SENSOR_CALIBRATION_FORMAT_VERSION;
    profile.kind = VP_SENSOR_CALIBRATION_MAGNETOMETER;
    profile.sensor_instance_id = 31U; profile.calibrated = true;
    profile.bias = (vp_vec3f_t){2.0f, -3.0f, 1.0f};
    profile.correction_matrix[0][0] = 1.0f;
    profile.correction_matrix[1][1] = 1.0f;
    profile.correction_matrix[2][2] = 1.0f;
    memset(&config, 0xA5, sizeof(config));
    assert(vp_compass_heading_config_from_profile(&validation, &profile, 0.1f,
        1.0f, 100.0f, &config) == VP_RESULT_OK);
    assert(config.hard_iron_offset_u_t.y == -3.0f &&
           config.soft_iron_matrix[1][1] == 1.0f && config.declination_rad == 0.1f);

    before = config;
    profile.calibrated = false;
    assert(vp_compass_heading_config_from_profile(&validation, &profile, 0.1f,
        1.0f, 100.0f, &config) == VP_RESULT_NOT_READY);
    assert(memcmp(&config, &before, sizeof(config)) == 0);
    profile.calibrated = true;
    assert(vp_compass_heading_config_from_profile(&validation, &profile, 0.1f,
        200.0f, 100.0f, &config) == VP_RESULT_DATA_INVALID);
    assert(memcmp(&config, &before, sizeof(config)) == 0);
    return 0;
}
