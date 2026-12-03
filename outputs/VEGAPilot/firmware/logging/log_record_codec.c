#include "log_record_codec.h"

#include <string.h>

static void put_u16(uint8_t *p, uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static uint16_t get_u16(const uint8_t *p) { return (uint16_t)p[0]|((uint16_t)p[1]<<8); }
static void put_u32(uint8_t *p, uint32_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24); }
static uint32_t get_u32(const uint8_t *p) { return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24); }
static void put_u64(uint8_t *p, uint64_t v) { put_u32(p,(uint32_t)v); put_u32(p+4,(uint32_t)(v>>32)); }
static uint64_t get_u64(const uint8_t *p) { return (uint64_t)get_u32(p)|((uint64_t)get_u32(p+4)<<32); }

static uint32_t crc32(const uint8_t *data, uint16_t length)
{
    uint32_t crc=0xFFFFFFFFUL; uint16_t i;
    for(i=0U;i<length;i++) { uint8_t bit; crc^=data[i]; for(bit=0U;bit<8U;bit++) crc=(crc&1U)?(crc>>1)^0xEDB88320UL:crc>>1; }
    return ~crc;
}

static bool record_valid(const vp_log_record_t *r)
{
    return r!=NULL && r->type>=VP_LOG_RECORD_EVENT && r->type<=VP_LOG_RECORD_TIMING_DIAGNOSTIC &&
        r->priority<VP_LOG_PRIORITY_COUNT && r->payload_length<=VP_LOGGING_MAX_PAYLOAD;
}

vp_result_t vp_log_record_encode(const vp_log_record_t *record,uint8_t *out,uint16_t capacity,uint16_t *out_length)
{
    uint16_t length; uint32_t crc;
    if(!record_valid(record) || out==NULL || out_length==NULL) return VP_RESULT_INVALID_ARGUMENT;
    length=(uint16_t)(VP_LOG_RECORD_CODEC_HEADER_SIZE+record->payload_length+VP_LOG_RECORD_CODEC_CRC_SIZE);
    if(capacity<length) return VP_RESULT_INVALID_ARGUMENT;
    out[0]='V'; out[1]='P'; out[2]='L'; out[3]='G'; out[4]=VP_LOG_RECORD_CODEC_VERSION;
    out[5]=record->type; out[6]=record->priority; out[7]=record->payload_length;
    put_u64(out+8,record->timestamp_us); put_u16(out+16,record->event_id);
    if(record->payload_length>0U) memcpy(out+VP_LOG_RECORD_CODEC_HEADER_SIZE,record->payload,record->payload_length);
    crc=crc32(out,(uint16_t)(length-VP_LOG_RECORD_CODEC_CRC_SIZE)); put_u32(out+length-VP_LOG_RECORD_CODEC_CRC_SIZE,crc);
    *out_length=length; return VP_RESULT_OK;
}

vp_result_t vp_log_record_decode(const uint8_t *bytes,uint16_t length,vp_log_record_t *out_record)
{
    vp_log_record_t decoded; uint8_t payload_length; uint32_t received_crc;
    if(bytes==NULL || out_record==NULL) return VP_RESULT_INVALID_ARGUMENT;
    if(length<VP_LOG_RECORD_CODEC_HEADER_SIZE+VP_LOG_RECORD_CODEC_CRC_SIZE ||
       bytes[0]!='V' || bytes[1]!='P' || bytes[2]!='L' || bytes[3]!='G' || bytes[4]!=VP_LOG_RECORD_CODEC_VERSION) return VP_RESULT_DATA_INVALID;
    payload_length=bytes[7];
    if(payload_length>VP_LOGGING_MAX_PAYLOAD || length!=(uint16_t)(VP_LOG_RECORD_CODEC_HEADER_SIZE+payload_length+VP_LOG_RECORD_CODEC_CRC_SIZE)) return VP_RESULT_DATA_INVALID;
    received_crc=get_u32(bytes+length-VP_LOG_RECORD_CODEC_CRC_SIZE);
    if(crc32(bytes,(uint16_t)(length-VP_LOG_RECORD_CODEC_CRC_SIZE))!=received_crc) return VP_RESULT_DATA_INVALID;
    memset(&decoded,0,sizeof(decoded)); decoded.type=bytes[5]; decoded.priority=bytes[6]; decoded.payload_length=payload_length;
    if(!record_valid(&decoded)) return VP_RESULT_DATA_INVALID;
    decoded.timestamp_us=get_u64(bytes+8); decoded.event_id=get_u16(bytes+16);
    if(payload_length>0U) memcpy(decoded.payload,bytes+VP_LOG_RECORD_CODEC_HEADER_SIZE,payload_length);
    *out_record=decoded; return VP_RESULT_OK;
}

static vp_result_t codec_sink_write(void *context,const vp_log_record_t *record)
{
    vp_log_record_codec_sink_t *sink=(vp_log_record_codec_sink_t *)context;
    uint8_t bytes[VP_LOG_RECORD_CODEC_MAX_SIZE]; uint16_t length=0U; vp_result_t result;
    if(sink==NULL || sink->append_record==NULL) return VP_RESULT_INVALID_ARGUMENT;
    result=vp_log_record_encode(record,bytes,sizeof(bytes),&length);
    if(result!=VP_RESULT_OK) return result;
    return sink->append_record(sink->append_context,bytes,length);
}

vp_result_t vp_log_record_codec_sink_initialize(vp_log_record_codec_sink_t *codec_sink,
    vp_log_encoded_append_fn append_record,void *append_context,vp_logging_sink_t *out_sink)
{
    if(codec_sink==NULL || append_record==NULL || out_sink==NULL) return VP_RESULT_INVALID_ARGUMENT;
    codec_sink->append_context=append_context; codec_sink->append_record=append_record;
    out_sink->context=codec_sink; out_sink->write_record=codec_sink_write; return VP_RESULT_OK;
}
