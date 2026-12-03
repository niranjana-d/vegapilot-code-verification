#include "sbus_receiver.h"

#include <assert.h>
#include <string.h>

int main(void)
{
    vp_receiver_calibration_validation_t validation = {9U, VP_SBUS_CHANNELS, 2047U};
    vp_receiver_calibration_profile_t profile;
    vp_sbus_receiver_config_t config, before;
    vp_sbus_receiver_t receiver;
    memset(&profile, 0, sizeof(profile));
    profile.format_version = VP_RECEIVER_CALIBRATION_FORMAT_VERSION;
    profile.receiver_instance_id = 9U;
    profile.calibrated = true;
    profile.channel_count = VP_SBUS_CHANNELS;
    profile.roll_channel = 0U; profile.pitch_channel = 1U;
    profile.yaw_channel = 2U; profile.throttle_channel = 3U;
    profile.roll.minimum = 200U; profile.roll.center = 1000U; profile.roll.maximum = 1800U;
    profile.pitch = profile.roll; profile.yaw = profile.roll;
    profile.throttle_minimum = 200U; profile.throttle_maximum = 1800U;
    profile.auxiliary_count = 1U;
    profile.auxiliary_channels[0] = 4U;
    profile.auxiliary_minimum[0] = 300U; profile.auxiliary_maximum[0] = 1700U;

    memset(&config, 0xA5, sizeof(config));
    assert(vp_sbus_receiver_config_from_calibration(&validation, &profile, &config) == VP_RESULT_OK);
    assert(config.roll_channel == profile.roll_channel &&
           config.roll_calibration.center == profile.roll.center &&
           config.auxiliary_channels[0] == profile.auxiliary_channels[0]);
    assert(vp_sbus_receiver_initialize(&config, &receiver) == VP_RESULT_OK);

    before = config;
    profile.pitch_channel = profile.roll_channel;
    assert(vp_sbus_receiver_config_from_calibration(&validation, &profile, &config) == VP_RESULT_DATA_INVALID);
    assert(memcmp(&config, &before, sizeof(config)) == 0);
    validation.maximum_raw_value = 2048U;
    assert(vp_sbus_receiver_config_from_calibration(&validation, &profile, &config) == VP_RESULT_INVALID_ARGUMENT);
    assert(memcmp(&config, &before, sizeof(config)) == 0);
    return 0;
}
