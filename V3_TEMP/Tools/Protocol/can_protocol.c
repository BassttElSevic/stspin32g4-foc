#include "can_protocol.h"
#include <math.h>
static uint16_t read_be16(const uint8_t *p)
{ return (uint16_t)(((uint16_t)p[0]<<8)|p[1]); }
static int32_t signed_word(uint16_t value)
{ return (value&0x8000u)?(int32_t)value-65536:(int32_t)value; }
static void write_be16(uint8_t *p,uint16_t value)
{ p[0]=(uint8_t)(value>>8); p[1]=(uint8_t)value; }
uint16_t CanProtocol_CommandId(uint16_t node)
{ return node && node<=CAN_PROTOCOL_MAX_NODE?(uint16_t)(0x200u-(node-1u)/4u):0xffffu; }
uint16_t CanProtocol_FeedbackId(uint16_t node)
{ return node && node<=CAN_PROTOCOL_MAX_NODE?(uint16_t)(0x200u+node):0xffffu; }
CanCommandStatus_t CanProtocol_Decode(const CanFrame_t *f,uint16_t node,float limit,CanRequest_t *out)
{
    uint16_t group=CanProtocol_CommandId(node);
    if (!f || !out || f->remote_frame || f->standard_id>0x7ffu || f->length!=8 || group==0xffffu)
        return CAN_COMMAND_BAD_FRAME;
    if (f->standard_id==CAN_PROTOCOL_SERVICE_ID) {
        if (read_be16(f->data)!=node) return CAN_COMMAND_NOT_FOR_US;
        uint16_t value=read_be16(f->data+4);
        if (f->data[6] || f->data[7]) return CAN_COMMAND_BAD_FRAME;
        CanRequestKind_t kind=(CanRequestKind_t)f->data[2];
        if (kind==CAN_REQUEST_START) {
            if (!MotorCommand_SupportsAngle((MotorAngleSource_t)f->data[3])) return CAN_COMMAND_OUT_OF_RANGE;
        } else if (f->data[3]) return CAN_COMMAND_BAD_FRAME;
        if (kind==CAN_REQUEST_SPEED) {
            *out=(CanRequest_t){.kind=kind,
                .command={.mode=MOTOR_SPEED,.speed_rad_s=signed_word(value)*0.10471975512f}};
            return CAN_COMMAND_OK;
        }
        if (kind==CAN_REQUEST_FEEDBACK_PERIOD) {
            if (value>CAN_PROTOCOL_MAX_FEEDBACK_PERIOD_MS) return CAN_COMMAND_OUT_OF_RANGE;
        } else if (kind==CAN_REQUEST_START || kind==CAN_REQUEST_STOP || kind==CAN_REQUEST_CLEAR_FAULT) {
            if (value) return CAN_COMMAND_BAD_FRAME;
        } else return CAN_COMMAND_BAD_FRAME;
        *out=(CanRequest_t){.kind=kind,.angle_source=(MotorAngleSource_t)f->data[3],.feedback_period_ms=value}; return CAN_COMMAND_OK;
    }
    if (f->standard_id!=group) return CAN_COMMAND_NOT_FOR_US;
    if (!isfinite(limit) || limit<=0) return CAN_COMMAND_OUT_OF_RANGE;
    uint16_t raw=read_be16(f->data+2u*((node-1u)%4u));
    int32_t signed_raw=signed_word(raw);
    if (signed_raw>16384) signed_raw=16384;
    if (signed_raw<-16384) signed_raw=-16384;
    float current=signed_raw*(20.0f/16384.0f);
    if (current>limit) current=limit;
    if (current<-limit) current=-limit;
    *out=(CanRequest_t){.kind=CAN_REQUEST_CURRENT,.command={.mode=MOTOR_CURRENT,.iq_a=current}};
    return CAN_COMMAND_OK;
}
static uint16_t scaled_signed(float value,float scale)
{
    float scaled=value*scale;
    if (scaled>32767.0f) scaled=32767.0f;
    if (scaled<-32767.0f) scaled=-32767.0f;
    int32_t rounded=(int32_t)(scaled+(scaled>=0?0.5f:-0.5f));
    return (uint16_t)rounded;
}
bool CanProtocol_EncodeFeedback(uint16_t node,const CanFeedback_t *s,CanFrame_t *f)
{
    uint16_t id=CanProtocol_FeedbackId(node);
    if (!s || !f || id==0xffffu || s->state>6u) return false;
    *f=(CanFrame_t){.standard_id=id,.length=8,
        .data={0xff,0xff,0x80,0x00,0x80,0x00,0xff,s->state}};
    if (s->command_valid) f->data[7]|=CAN_FEEDBACK_COMMAND_VALID;
    if (s->angle_valid && s->counts_per_turn && s->angle_count<s->counts_per_turn) {
        uint16_t angle=(uint16_t)((uint32_t)s->angle_count*8192u/s->counts_per_turn);
        if (s->angle_electrical) angle|=CAN_ELECTRICAL_ANGLE_WORD_FLAG;
        write_be16(f->data,angle);
        f->data[7]|=CAN_FEEDBACK_ANGLE_VALID;
    }
    if (s->speed_valid && isfinite(s->speed_rad_s)) {
        write_be16(f->data+2,scaled_signed(s->speed_rad_s,60.0f/6.28318530718f));
        f->data[7]|=CAN_FEEDBACK_SPEED_VALID;
    }
    if (s->current_valid && isfinite(s->iq_a)) {
        write_be16(f->data+4,scaled_signed(s->iq_a,16384.0f/20.0f));
        f->data[7]|=CAN_FEEDBACK_CURRENT_VALID;
    }
    return true;
}

void CanProtocol_SetElectricalAngle(CanFeedback_t *sample, float angle_rad, bool valid)
{
    sample->angle_valid = valid && angle_rad >= 0.0f && angle_rad < 6.28318530718f;
    sample->speed_valid = sample->speed_valid && sample->angle_valid;
    sample->current_valid = sample->current_valid && sample->angle_valid;
    if (sample->angle_valid) {
        sample->angle_count = (uint16_t)fminf(8191.0f, angle_rad * (8192.0f / 6.28318530718f));
        sample->counts_per_turn = 8192u;
        sample->angle_electrical = true;
    }
}
