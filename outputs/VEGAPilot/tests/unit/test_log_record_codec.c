#include "log_record_codec.h"
#include <assert.h>
#include <string.h>

typedef struct { bool locked; uint8_t bytes[VP_LOG_RECORD_CODEC_MAX_SIZE]; uint16_t length; } fake_store_t;
static bool try_lock(void *ctx) { fake_store_t *s=(fake_store_t *)ctx; if(s->locked) return false; s->locked=true; return true; }
static void unlock(void *ctx) { ((fake_store_t *)ctx)->locked=false; }
static vp_result_t append_record(void *ctx,const uint8_t *bytes,uint16_t length)
{ fake_store_t *s=(fake_store_t *)ctx; if(length>sizeof(s->bytes)) return VP_RESULT_INVALID_ARGUMENT; memcpy(s->bytes,bytes,length); s->length=length; return VP_RESULT_OK; }

int main(void)
{
    vp_log_record_t input,output; uint8_t bytes[VP_LOG_RECORD_CODEC_MAX_SIZE]; uint16_t length;
    uint8_t i;
    memset(&input,0,sizeof(input)); input.timestamp_us=0x123456789ABCDEF0ULL; input.event_id=0xCAFEU;
    input.type=VP_LOG_RECORD_HEALTH; input.priority=VP_LOG_PRIORITY_SAFETY; input.payload_length=VP_LOGGING_MAX_PAYLOAD;
    for(i=0U;i<VP_LOGGING_MAX_PAYLOAD;i++) input.payload[i]=(uint8_t)(i^0xA5U);
    assert(vp_log_record_encode(&input,bytes,sizeof(bytes),&length)==VP_RESULT_OK);
    assert(length==VP_LOG_RECORD_CODEC_MAX_SIZE);
    assert(vp_log_record_decode(bytes,length,&output)==VP_RESULT_OK);
    assert(output.timestamp_us==input.timestamp_us && output.event_id==input.event_id && output.type==input.type && output.priority==input.priority);
    assert(output.payload_length==input.payload_length && memcmp(output.payload,input.payload,input.payload_length)==0);
    bytes[25]^=0x01U; assert(vp_log_record_decode(bytes,length,&output)==VP_RESULT_DATA_INVALID);
    bytes[25]^=0x01U; assert(vp_log_record_decode(bytes,(uint16_t)(length-1U),&output)==VP_RESULT_DATA_INVALID);
    {
        fake_store_t store={0}; vp_logging_t logger; vp_logging_sink_t sink; vp_log_record_codec_sink_t codec_sink;
        const vp_logging_config_t cfg={2U,&store,try_lock,unlock}; vp_log_record_t queued={0};
        assert(vp_log_record_codec_sink_initialize(&codec_sink,append_record,&store,&sink)==VP_RESULT_OK);
        assert(vp_logging_initialize(&logger,&cfg,&sink)==VP_RESULT_OK);
        queued.timestamp_us=77U; queued.event_id=9U; queued.type=VP_LOG_RECORD_EVENT; queued.priority=VP_LOG_PRIORITY_SAFETY; queued.payload_length=1U; queued.payload[0]=0x5AU;
        assert(vp_logging_emit(&logger,&queued)==VP_RESULT_OK && store.length==0U);
        assert(vp_logging_drain_one(&logger)==VP_RESULT_OK && store.length>0U);
        assert(vp_log_record_decode(store.bytes,store.length,&output)==VP_RESULT_OK);
        assert(output.timestamp_us==77U && output.event_id==9U && output.payload[0]==0x5AU);
    }
    input.type=0U; assert(vp_log_record_encode(&input,bytes,sizeof(bytes),&length)==VP_RESULT_INVALID_ARGUMENT);
    return 0;
}
