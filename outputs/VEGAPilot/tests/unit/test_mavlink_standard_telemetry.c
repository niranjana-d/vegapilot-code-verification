#include "mavlink_standard_telemetry.h"
#include <assert.h>
#include <string.h>

static uint32_t u32(const uint8_t *p) { return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24); }
static uint16_t u16(const uint8_t *p) { return (uint16_t)p[0]|((uint16_t)p[1]<<8); }
int main(void)
{
    vp_mavlink_telemetry_snapshot_t s; vp_mavlink_standard_telemetry_t p;
    vp_mavlink_message_t m;
    memset(&s,0,sizeof(s)); p.snapshot=&s;
    assert(vp_mavlink_standard_telemetry_build(&p,VP_MAVLINK_STREAM_ATTITUDE,&m)==VP_RESULT_NOT_READY);
    s.heartbeat_valid=true; s.custom_mode=0x12345678U; s.vehicle_type=2; s.autopilot_type=3; s.base_mode=4; s.system_status=5;
    assert(vp_mavlink_standard_telemetry_build(&p,VP_MAVLINK_STREAM_HEARTBEAT,&m)==VP_RESULT_OK);
    assert(m.message_id==0U && m.payload_length==9U && u32(m.payload)==0x12345678U && m.payload[8]==3U);
    s.attitude_valid=true; s.roll_rad=1.0f;
    assert(vp_mavlink_standard_telemetry_build(&p,VP_MAVLINK_STREAM_ATTITUDE,&m)==VP_RESULT_OK);
    assert(m.message_id==30U && m.payload_length==28U);
    s.estimated_position_valid=true; s.latitude_e7=123456789; s.longitude_e7=-456789012; s.heading_cdeg=35999;
    assert(vp_mavlink_standard_telemetry_build(&p,VP_MAVLINK_STREAM_GLOBAL_POSITION,&m)==VP_RESULT_OK);
    assert(m.message_id==33U && m.payload_length==28U && u32(m.payload+4)==(uint32_t)123456789);
    s.raw_gps_valid=true; s.gps_latitude_e7=234567890; s.gps_longitude_e7=987654321; s.gps_fix_type=3; s.gps_course_cdeg=1234;
    assert(vp_mavlink_standard_telemetry_build(&p,VP_MAVLINK_STREAM_GPS_RAW,&m)==VP_RESULT_OK);
    assert(m.message_id==24U && m.payload_length==30U && u32(m.payload+8)==(uint32_t)234567890);
    s.gps_fix_type=7U; assert(vp_mavlink_standard_telemetry_build(&p,VP_MAVLINK_STREAM_GPS_RAW,&m)==VP_RESULT_DATA_INVALID);
    s.battery_valid=true; s.battery_cell_count=3U; s.battery_cell_voltage_mv[0]=4100U; s.battery_cell_voltage_mv[1]=4090U; s.battery_cell_voltage_mv[2]=4080U; s.battery_remaining_percent=75;
    assert(vp_mavlink_standard_telemetry_build(&p,VP_MAVLINK_STREAM_BATTERY_STATUS,&m)==VP_RESULT_OK);
    assert(m.message_id==147U && m.payload_length==36U && u16(m.payload+10)==4100U && u16(m.payload+16)==UINT16_MAX && m.payload[35]==75U);
    s.battery_cell_count=11U; assert(vp_mavlink_standard_telemetry_build(&p,VP_MAVLINK_STREAM_BATTERY_STATUS,&m)==VP_RESULT_DATA_INVALID);
    s.system_status_valid=true; s.sensors_present=0x1234U; s.sensors_enabled=0x1200U;
    s.sensors_health=0x1000U; s.load_permille=125U; s.voltage_battery_mv=UINT16_MAX;
    s.current_battery_ca=-1; s.communication_drop_rate_centi_percent=25U;
    s.communication_errors=2U; s.error_count[2]=7U; s.battery_remaining_percent=50;
    assert(vp_mavlink_standard_telemetry_build(&p,VP_MAVLINK_STREAM_SYS_STATUS,&m)==VP_RESULT_OK);
    assert(m.message_id==1U && m.payload_length==31U && u32(m.payload)==0x1234U &&
           u32(m.payload+8)==0x1000U && u16(m.payload+14)==UINT16_MAX &&
           (int16_t)u16(m.payload+16)==-1 && u16(m.payload+26)==7U && m.payload[30]==50U);
    s.load_permille=1001U;
    assert(vp_mavlink_standard_telemetry_build(&p,VP_MAVLINK_STREAM_SYS_STATUS,&m)==VP_RESULT_DATA_INVALID);
    assert(vp_mavlink_standard_telemetry_build(&p,99U,&m)==VP_RESULT_UNSUPPORTED);
    return 0;
}
