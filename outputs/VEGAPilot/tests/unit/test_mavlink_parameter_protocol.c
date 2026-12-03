#include "mavlink_parameter_protocol.h"
#include <assert.h>
#include <string.h>

static bool armed(void *ctx) { (void)ctx; return false; }
static vp_result_t authorize(void *ctx,const vp_parameter_definition_t *def,const vp_parameter_typed_value_t *value,bool is_armed)
{ (void)def; (void)value; assert(!is_armed); return *(bool *)ctx ? VP_RESULT_OK : VP_RESULT_UNSUPPORTED; }
static vp_result_t crc(void *ctx,uint32_t id,uint8_t *extra) { (void)ctx; (void)id; *extra=0U; return VP_RESULT_OK; }
int main(void)
{
    const vp_parameter_definition_t def={1U,"gain",VP_PARAMETER_TYPE_FLOAT32,{.float32=0.5f},{.float32=0.0f},{.float32=1.0f},true,false,false,VP_PARAMETER_RUNTIME_SAFE_WHILE_ARMED,NULL,NULL};
    const vp_parameters_config_t cfg={1U,0U}; vp_parameters_t params; vp_mavlink_identity_t id={1U,1U,255U,190U,2U}; bool allow_write=true;
    vp_mavlink_tx_queue_t q; vp_mavlink_parameter_protocol_t p; vp_mavlink_message_t msg; vp_parameter_typed_value_t readback;
    vp_mavlink_tx_queue_initialize(&q);
    assert(vp_parameters_initialize(&params,&def,1U,&cfg,NULL)==VP_RESULT_OK);
    assert(vp_parameters_load(&params)==VP_RESULT_OK);
    assert(vp_mavlink_parameter_protocol_initialize(&p,&params,&q,&id,crc,NULL,armed,NULL,authorize,&allow_write)==VP_RESULT_OK);
    memset(&msg,0,sizeof(msg)); msg.message_id=VP_MAVLINK_MSG_ID_PARAM_REQUEST_LIST; msg.payload_length=2U; msg.payload[0]=1U; msg.payload[1]=1U;
    assert(vp_mavlink_parameter_protocol_handle(&p,&msg)==VP_RESULT_OK);
    assert(vp_mavlink_parameter_protocol_poll(&p)==VP_RESULT_OK && q.count==1U && !p.list_active);
    memset(&msg,0,sizeof(msg)); msg.message_id=VP_MAVLINK_MSG_ID_PARAM_SET; msg.payload_length=23U;
    { uint32_t bits; float next=0.75f; memcpy(&bits,&next,4U); msg.payload[0]=(uint8_t)bits; msg.payload[1]=(uint8_t)(bits>>8); msg.payload[2]=(uint8_t)(bits>>16); msg.payload[3]=(uint8_t)(bits>>24); }
    msg.payload[6]='g'; msg.payload[7]='a'; msg.payload[8]='i'; msg.payload[9]='n'; msg.payload[10]=1U; msg.payload[22]=9U;
    assert(vp_mavlink_parameter_protocol_handle(&p,&msg)==VP_RESULT_OK);
    assert(vp_parameters_get(&params,1U,&readback)==VP_RESULT_OK && readback.value.float32==0.75f);
    assert(q.count==2U && p.queued_values==2U && p.set_failures==0U);
    allow_write=false;
    { uint32_t bits; float denied_value=0.25f; memcpy(&bits,&denied_value,4U); msg.payload[0]=(uint8_t)bits; msg.payload[1]=(uint8_t)(bits>>8); msg.payload[2]=(uint8_t)(bits>>16); msg.payload[3]=(uint8_t)(bits>>24); }
    assert(vp_mavlink_parameter_protocol_handle(&p,&msg)==VP_RESULT_OK);
    assert(vp_parameters_get(&params,1U,&readback)==VP_RESULT_OK && readback.value.float32==0.75f);
    assert(q.count==3U && p.set_failures==1U);
    return 0;
}
