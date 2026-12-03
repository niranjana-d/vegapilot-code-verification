#include "mavlink_standard_telemetry.h"

#include <math.h>
#include <string.h>

static void put_u16(uint8_t *p, uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static void put_u32(uint8_t *p, uint32_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24); }
static void put_u64(uint8_t *p, uint64_t v) { put_u32(p,(uint32_t)v); put_u32(p+4,(uint32_t)(v>>32)); }
static void put_f32(uint8_t *p, float v) { uint32_t u; memcpy(&u,&v,sizeof(u)); put_u32(p,u); }
static bool finite6(float a,float b,float c,float d,float e,float f) { return isfinite(a)&&isfinite(b)&&isfinite(c)&&isfinite(d)&&isfinite(e)&&isfinite(f); }
static bool coords_ok(int32_t lat,int32_t lon) { return lat >= -900000000 && lat <= 900000000 && lon >= -1800000000 && lon <= 1800000000; }

vp_result_t vp_mavlink_standard_telemetry_build(void *context, uint16_t stream_id,
                                                vp_mavlink_message_t *out)
{
    vp_mavlink_standard_telemetry_t *producer=(vp_mavlink_standard_telemetry_t *)context;
    const vp_mavlink_telemetry_snapshot_t *s;
    if (producer==NULL || producer->snapshot==NULL || out==NULL) return VP_RESULT_INVALID_ARGUMENT;
    s=producer->snapshot;
    memset(out,0,sizeof(*out));
    switch(stream_id) {
    case VP_MAVLINK_STREAM_HEARTBEAT:
        if(!s->heartbeat_valid) return VP_RESULT_NOT_READY;
        out->message_id=0U; out->payload_length=9U;
        put_u32(out->payload,s->custom_mode); out->payload[4]=s->vehicle_type;
        out->payload[5]=s->autopilot_type; out->payload[6]=s->base_mode;
        out->payload[7]=s->system_status; out->payload[8]=3U; return VP_RESULT_OK;
    case VP_MAVLINK_STREAM_ATTITUDE:
        if(!s->attitude_valid) return VP_RESULT_NOT_READY;
        if(!finite6(s->roll_rad,s->pitch_rad,s->yaw_rad,s->rollspeed_rad_s,s->pitchspeed_rad_s,s->yawspeed_rad_s)) return VP_RESULT_DATA_INVALID;
        out->message_id=30U; out->payload_length=28U; put_u32(out->payload,s->time_boot_ms);
        put_f32(out->payload+4,s->roll_rad); put_f32(out->payload+8,s->pitch_rad); put_f32(out->payload+12,s->yaw_rad);
        put_f32(out->payload+16,s->rollspeed_rad_s); put_f32(out->payload+20,s->pitchspeed_rad_s); put_f32(out->payload+24,s->yawspeed_rad_s); return VP_RESULT_OK;
    case VP_MAVLINK_STREAM_GLOBAL_POSITION:
        if(!s->estimated_position_valid) return VP_RESULT_NOT_READY;
        if(!coords_ok(s->latitude_e7,s->longitude_e7) ||
           (s->heading_cdeg>35999U && s->heading_cdeg!=UINT16_MAX)) return VP_RESULT_DATA_INVALID;
        out->message_id=33U; out->payload_length=28U; put_u32(out->payload,s->time_boot_ms);
        put_u32(out->payload+4,(uint32_t)s->latitude_e7); put_u32(out->payload+8,(uint32_t)s->longitude_e7);
        put_u32(out->payload+12,(uint32_t)s->altitude_msl_mm); put_u32(out->payload+16,(uint32_t)s->altitude_relative_mm);
        put_u16(out->payload+20,(uint16_t)s->velocity_north_cms); put_u16(out->payload+22,(uint16_t)s->velocity_east_cms);
        put_u16(out->payload+24,(uint16_t)s->velocity_down_cms); put_u16(out->payload+26,s->heading_cdeg); return VP_RESULT_OK;
    case VP_MAVLINK_STREAM_GPS_RAW:
        if(!s->raw_gps_valid) return VP_RESULT_NOT_READY;
        if(!coords_ok(s->gps_latitude_e7,s->gps_longitude_e7) || s->gps_fix_type>6U ||
           (s->gps_course_cdeg>35999U && s->gps_course_cdeg!=UINT16_MAX)) return VP_RESULT_DATA_INVALID;
        out->message_id=24U; out->payload_length=30U; put_u64(out->payload,s->gps_time_usec);
        put_u32(out->payload+8,(uint32_t)s->gps_latitude_e7); put_u32(out->payload+12,(uint32_t)s->gps_longitude_e7);
        put_u32(out->payload+16,(uint32_t)s->gps_altitude_msl_mm); put_u16(out->payload+20,s->gps_eph_cm);
        put_u16(out->payload+22,s->gps_epv_cm); put_u16(out->payload+24,s->gps_speed_cms);
        put_u16(out->payload+26,s->gps_course_cdeg); out->payload[28]=s->gps_fix_type; out->payload[29]=s->gps_satellites_visible; return VP_RESULT_OK;
    case VP_MAVLINK_STREAM_BATTERY_STATUS:
        if(!s->battery_valid) return VP_RESULT_NOT_READY;
        if(s->battery_cell_count>10U || s->battery_remaining_percent>100 || s->battery_remaining_percent < -1) return VP_RESULT_DATA_INVALID;
        out->message_id=147U; out->payload_length=36U;
        put_u32(out->payload,(uint32_t)s->battery_consumed_mah);
        put_u32(out->payload+4,(uint32_t)s->battery_energy_consumed_hj);
        put_u16(out->payload+8,(uint16_t)s->battery_temperature_cdegc);
        {
            uint8_t i;
            for(i=0U;i<10U;i++) put_u16(out->payload+10U+(uint16_t)i*2U,
                i<s->battery_cell_count?s->battery_cell_voltage_mv[i]:UINT16_MAX);
        }
        put_u16(out->payload+30,(uint16_t)s->battery_current_ca);
        out->payload[32]=s->battery_id; out->payload[33]=s->battery_function;
        out->payload[34]=s->battery_type; out->payload[35]=(uint8_t)s->battery_remaining_percent;
        return VP_RESULT_OK;
    case VP_MAVLINK_STREAM_SYS_STATUS:
        if(!s->system_status_valid) return VP_RESULT_NOT_READY;
        if(s->load_permille>1000U || s->current_battery_ca < -1 ||
           s->communication_drop_rate_centi_percent>10000U ||
           s->battery_remaining_percent>100 || s->battery_remaining_percent < -1)
            return VP_RESULT_DATA_INVALID;
        out->message_id=1U; out->payload_length=31U;
        put_u32(out->payload,s->sensors_present);
        put_u32(out->payload+4,s->sensors_enabled);
        put_u32(out->payload+8,s->sensors_health);
        put_u16(out->payload+12,s->load_permille);
        put_u16(out->payload+14,s->voltage_battery_mv);
        put_u16(out->payload+16,(uint16_t)s->current_battery_ca);
        put_u16(out->payload+18,s->communication_drop_rate_centi_percent);
        put_u16(out->payload+20,s->communication_errors);
        put_u16(out->payload+22,s->error_count[0]);
        put_u16(out->payload+24,s->error_count[1]);
        put_u16(out->payload+26,s->error_count[2]);
        put_u16(out->payload+28,s->error_count[3]);
        out->payload[30]=(uint8_t)s->battery_remaining_percent;
        return VP_RESULT_OK;
    default: return VP_RESULT_UNSUPPORTED;
    }
}
