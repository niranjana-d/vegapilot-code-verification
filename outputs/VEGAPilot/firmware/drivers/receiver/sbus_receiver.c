#include "sbus_receiver.h"

#include <string.h>

#define VP_SBUS_HEADER 0x0FU
#define VP_SBUS_FLAG_FRAME_LOST 0x04U
#define VP_SBUS_FLAG_FAILSAFE 0x08U

static bool axis_calibration_valid(const vp_sbus_axis_calibration_t *c)
{
    return c->minimum < c->center && c->center < c->maximum && c->maximum <= 2047U;
}

static bool add_channel(uint32_t *used_mask, uint8_t channel, uint8_t channel_count)
{
    uint32_t bit;
    if (channel >= channel_count || channel >= VP_SBUS_CHANNELS) return false;
    bit=1UL << channel;
    if ((*used_mask & bit) != 0U) return false;
    *used_mask |= bit;
    return true;
}

vp_result_t vp_sbus_receiver_config_from_calibration(
    const vp_receiver_calibration_validation_t *validation,
    const vp_receiver_calibration_profile_t *profile,
    vp_sbus_receiver_config_t *out_config)
{
    vp_sbus_receiver_config_t candidate;
    vp_sbus_receiver_t receiver_check;
    vp_result_t result;
    uint8_t i;
    if (validation == NULL || profile == NULL || out_config == NULL)
        return VP_RESULT_INVALID_ARGUMENT;
    if (validation->maximum_channel_count > VP_SBUS_CHANNELS ||
        validation->maximum_raw_value > 2047U)
        return VP_RESULT_INVALID_ARGUMENT;
    result = vp_receiver_calibration_validate(validation, profile);
    if (result != VP_RESULT_OK) return result;
    memset(&candidate, 0, sizeof(candidate));
    candidate.channel_count = profile->channel_count;
    candidate.roll_channel = profile->roll_channel;
    candidate.pitch_channel = profile->pitch_channel;
    candidate.yaw_channel = profile->yaw_channel;
    candidate.throttle_channel = profile->throttle_channel;
    candidate.roll_calibration.minimum = profile->roll.minimum;
    candidate.roll_calibration.center = profile->roll.center;
    candidate.roll_calibration.maximum = profile->roll.maximum;
    candidate.pitch_calibration.minimum = profile->pitch.minimum;
    candidate.pitch_calibration.center = profile->pitch.center;
    candidate.pitch_calibration.maximum = profile->pitch.maximum;
    candidate.yaw_calibration.minimum = profile->yaw.minimum;
    candidate.yaw_calibration.center = profile->yaw.center;
    candidate.yaw_calibration.maximum = profile->yaw.maximum;
    candidate.throttle_minimum = profile->throttle_minimum;
    candidate.throttle_maximum = profile->throttle_maximum;
    candidate.auxiliary_count = profile->auxiliary_count;
    for (i = 0U; i < VP_RECEIVER_AUX_COUNT; ++i) {
        candidate.auxiliary_channels[i] = profile->auxiliary_channels[i];
        candidate.auxiliary_minimum[i] = profile->auxiliary_minimum[i];
        candidate.auxiliary_maximum[i] = profile->auxiliary_maximum[i];
    }
    result = vp_sbus_receiver_initialize(&candidate, &receiver_check);
    if (result != VP_RESULT_OK) return VP_RESULT_DATA_INVALID;
    *out_config = candidate;
    return VP_RESULT_OK;
}

vp_result_t vp_sbus_receiver_initialize(const vp_sbus_receiver_config_t *config,
                                        vp_sbus_receiver_t *receiver)
{
    uint32_t used = 0U; uint8_t i;
    if(config==NULL || receiver==NULL || config->channel_count==0U ||
       config->channel_count>VP_SBUS_CHANNELS || config->auxiliary_count>VP_RECEIVER_AUX_COUNT ||
       !axis_calibration_valid(&config->roll_calibration) ||
       !axis_calibration_valid(&config->pitch_calibration) ||
       !axis_calibration_valid(&config->yaw_calibration) ||
       config->throttle_minimum>=config->throttle_maximum || config->throttle_maximum>2047U ||
       !add_channel(&used,config->roll_channel,config->channel_count) ||
       !add_channel(&used,config->pitch_channel,config->channel_count) ||
       !add_channel(&used,config->yaw_channel,config->channel_count) ||
       !add_channel(&used,config->throttle_channel,config->channel_count)) return VP_RESULT_INVALID_ARGUMENT;
    for(i=0U;i<config->auxiliary_count;i++) {
        if(config->auxiliary_minimum[i]>=config->auxiliary_maximum[i] ||
           config->auxiliary_maximum[i]>2047U ||
           !add_channel(&used,config->auxiliary_channels[i],config->channel_count)) return VP_RESULT_INVALID_ARGUMENT;
    }
    memset(receiver,0,sizeof(*receiver)); receiver->config=*config; return VP_RESULT_OK;
}

void vp_sbus_receiver_reset(vp_sbus_receiver_t *receiver)
{
    if(receiver!=NULL) receiver->bytes_used=0U;
}

static uint16_t unpack_channel(const uint8_t *frame,uint8_t channel)
{
    const uint16_t bit_offset=(uint16_t)channel*11U; uint16_t raw=0U; uint8_t bit;
    for(bit=0U;bit<11U;bit++) {
        const uint16_t source_bit=(uint16_t)(bit_offset+bit);
        const uint8_t value=(uint8_t)((frame[1U+source_bit/8U]>>(source_bit%8U))&1U);
        raw|=(uint16_t)value<<bit;
    }
    return raw;
}

static float map_axis(uint16_t raw,const vp_sbus_axis_calibration_t *c)
{
    float value;
    if(raw>=c->center) value=(float)(raw-c->center)/(float)(c->maximum-c->center);
    else value=-(float)(c->center-raw)/(float)(c->center-c->minimum);
    if(value>1.0f) value=1.0f; if(value< -1.0f) value= -1.0f; return value;
}

static float map_positive(uint16_t raw,uint16_t minimum,uint16_t maximum)
{
    float value;
    if(raw<=minimum) return 0.0f; if(raw>=maximum) return 1.0f;
    value=(float)(raw-minimum)/(float)(maximum-minimum); return value;
}

static bool footer_valid(uint8_t footer)
{
    return footer==0x00U || footer==0x04U || footer==0x08U || footer==0x14U ||
           footer==0x24U || footer==0x34U;
}

static void resync(vp_sbus_receiver_t *receiver)
{
    uint8_t i;
    for(i=1U;i<VP_SBUS_FRAME_SIZE;i++) {
        if(receiver->frame[i]==VP_SBUS_HEADER) {
            uint8_t remaining=(uint8_t)(VP_SBUS_FRAME_SIZE-i);
            memmove(receiver->frame,&receiver->frame[i],remaining);
            receiver->bytes_used=remaining;
            return;
        }
    }
    receiver->bytes_used=0U;
}

vp_result_t vp_sbus_receiver_feed(vp_sbus_receiver_t *receiver,uint8_t byte,
                                  vp_time_us_t sample_time_us,
                                  vp_receiver_sample_t *out_sample,
                                  bool *out_ready)
{
    uint8_t flags; vp_receiver_sample_t sample; uint8_t i;
    if(receiver==NULL || out_sample==NULL || out_ready==NULL) return VP_RESULT_INVALID_ARGUMENT;
    *out_ready=false;
    if(receiver->bytes_used>=VP_SBUS_FRAME_SIZE) {
        receiver->bytes_used=0U; receiver->invalid_frames++;
        return VP_RESULT_DATA_INVALID;
    }
    if(receiver->bytes_used==0U) {
        if(byte!=VP_SBUS_HEADER) return VP_RESULT_NOT_READY;
        receiver->frame[0]=byte; receiver->bytes_used=1U; return VP_RESULT_NOT_READY;
    }
    receiver->frame[receiver->bytes_used++]=byte;
    if(receiver->bytes_used<VP_SBUS_FRAME_SIZE) return VP_RESULT_NOT_READY;
    if(receiver->frame[0]!=VP_SBUS_HEADER || !footer_valid(receiver->frame[24])) {
        receiver->invalid_frames++; resync(receiver); return VP_RESULT_DATA_INVALID;
    }
    memset(&sample,0,sizeof(sample)); flags=receiver->frame[23];
    sample.sample_time_us=sample_time_us; sample.timestamp_valid=true;
    sample.valid_fields=VP_RC_HAS_ROLL|VP_RC_HAS_PITCH|VP_RC_HAS_YAW|VP_RC_HAS_THROTTLE;
    sample.roll=map_axis(unpack_channel(receiver->frame,receiver->config.roll_channel),&receiver->config.roll_calibration);
    sample.pitch=map_axis(unpack_channel(receiver->frame,receiver->config.pitch_channel),&receiver->config.pitch_calibration);
    sample.yaw=map_axis(unpack_channel(receiver->frame,receiver->config.yaw_channel),&receiver->config.yaw_calibration);
    sample.throttle=map_positive(unpack_channel(receiver->frame,receiver->config.throttle_channel),receiver->config.throttle_minimum,receiver->config.throttle_maximum);
    sample.auxiliary_count=receiver->config.auxiliary_count;
    for(i=0U;i<sample.auxiliary_count;i++) sample.auxiliary[i]=map_positive(
        unpack_channel(receiver->frame,receiver->config.auxiliary_channels[i]),
        receiver->config.auxiliary_minimum[i],receiver->config.auxiliary_maximum[i]);
    sample.source_valid=(flags&VP_SBUS_FLAG_FRAME_LOST)==0U;
    sample.receiver_failsafe_valid=true; sample.receiver_failsafe=(flags&VP_SBUS_FLAG_FAILSAFE)!=0U;
    *out_sample=sample; *out_ready=true; receiver->decoded_frames++; receiver->bytes_used=0U;
    return VP_RESULT_OK;
}
