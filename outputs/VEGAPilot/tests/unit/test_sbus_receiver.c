#include "sbus_receiver.h"
#include <assert.h>
#include <string.h>

static void set_channel(uint8_t frame[VP_SBUS_FRAME_SIZE],uint8_t channel,uint16_t value)
{
    uint16_t bit; uint16_t offset=(uint16_t)channel*11U;
    for(bit=0U;bit<11U;bit++) if((value&(1U<<bit))!=0U) {
        uint16_t at=(uint16_t)(offset+bit); frame[1U+at/8U]|=(uint8_t)(1U<<(at%8U));
    }
}

static vp_result_t feed_frame(vp_sbus_receiver_t *decoder,const uint8_t frame[VP_SBUS_FRAME_SIZE],vp_receiver_sample_t *sample)
{
    uint8_t i; bool ready=false; vp_result_t result=VP_RESULT_NOT_READY;
    for(i=0U;i<VP_SBUS_FRAME_SIZE;i++) {
        result=vp_sbus_receiver_feed(decoder,frame[i],123456U,sample,&ready);
        if(i<VP_SBUS_FRAME_SIZE-1U) assert(!ready && result==VP_RESULT_NOT_READY);
    }
    assert(ready); return result;
}

int main(void)
{
    vp_sbus_receiver_config_t config; vp_sbus_receiver_t decoder; vp_receiver_sample_t sample;
    uint8_t frame[VP_SBUS_FRAME_SIZE];
    memset(&config,0,sizeof(config)); config.channel_count=8U;
    config.roll_channel=0U; config.pitch_channel=1U; config.yaw_channel=2U; config.throttle_channel=3U;
    config.roll_calibration=(vp_sbus_axis_calibration_t){100U,1000U,1900U};
    config.pitch_calibration=config.roll_calibration; config.yaw_calibration=config.roll_calibration;
    config.throttle_minimum=200U; config.throttle_maximum=1800U;
    config.auxiliary_count=1U; config.auxiliary_channels[0]=4U; config.auxiliary_minimum[0]=200U; config.auxiliary_maximum[0]=1800U;
    assert(vp_sbus_receiver_initialize(&config,&decoder)==VP_RESULT_OK);
    memset(frame,0,sizeof(frame)); frame[0]=0x0FU; frame[24]=0x00U;
    set_channel(frame,0U,1000U); set_channel(frame,1U,550U); set_channel(frame,2U,1450U); set_channel(frame,3U,1000U); set_channel(frame,4U,1800U);
    memset(&sample,0,sizeof(sample));
    assert(feed_frame(&decoder,frame,&sample)==VP_RESULT_OK);
    assert(sample.timestamp_valid && sample.sample_time_us==123456U && sample.source_valid && sample.receiver_failsafe_valid);
    assert(sample.roll==0.0f && sample.pitch < -0.49f && sample.pitch > -0.51f);
    assert(sample.yaw > 0.49f && sample.yaw < 0.51f && sample.throttle > 0.49f && sample.throttle < 0.51f);
    assert(sample.auxiliary_count==1U && sample.auxiliary[0]==1.0f && decoder.decoded_frames==1U);
    frame[23]=0x04U; assert(feed_frame(&decoder,frame,&sample)==VP_RESULT_OK && !sample.source_valid && !sample.receiver_failsafe);
    frame[23]=0x08U; assert(feed_frame(&decoder,frame,&sample)==VP_RESULT_OK && sample.source_valid && sample.receiver_failsafe);
    frame[23]=0U; frame[24]=0x34U; assert(feed_frame(&decoder,frame,&sample)==VP_RESULT_OK && sample.source_valid);
    frame[23]=0U; frame[24]=0x55U;
    { uint8_t i; bool ready=false; for(i=0U;i<VP_SBUS_FRAME_SIZE-1U;i++) assert(vp_sbus_receiver_feed(&decoder,frame[i],123456U,&sample,&ready)==VP_RESULT_NOT_READY);
      assert(vp_sbus_receiver_feed(&decoder,frame[24],123456U,&sample,&ready)==VP_RESULT_DATA_INVALID && !ready && decoder.invalid_frames==1U); }
    vp_sbus_receiver_reset(&decoder); assert(decoder.bytes_used==0U);
    decoder.bytes_used=VP_SBUS_FRAME_SIZE;
    { bool ready=true; assert(vp_sbus_receiver_feed(&decoder,0U,123456U,&sample,&ready)==VP_RESULT_DATA_INVALID && !ready); }
    config.throttle_channel=config.roll_channel;
    assert(vp_sbus_receiver_initialize(&config,&decoder)==VP_RESULT_INVALID_ARGUMENT);
    return 0;
}
