#ifndef CAN_PROTOCOL_H
#define CAN_PROTOCOL_H
#include "can_frame.h"
#include "motor_command.h"
typedef enum { CAN_COMMAND_OK,CAN_COMMAND_NOT_FOR_US,CAN_COMMAND_BAD_FRAME,CAN_COMMAND_OUT_OF_RANGE } CanCommandStatus_t;
#define CAN_PROTOCOL_MAX_NODE 1024u
#define CAN_PROTOCOL_SERVICE_ID 0x080u
#define CAN_PROTOCOL_MAX_FEEDBACK_PERIOD_MS 60000u
#define CAN_FEEDBACK_COMMAND_VALID 0x08u
#define CAN_FEEDBACK_ANGLE_VALID 0x10u
#define CAN_FEEDBACK_SPEED_VALID 0x20u
#define CAN_FEEDBACK_CURRENT_VALID 0x40u
#define CAN_ELECTRICAL_ANGLE_WORD_FLAG 0x8000u
/* Byte 7 bits 0..2: INIT, CALIBRATING, IDLE, ALIGNING, RUNNING, FAULT (0..5).
 * Bit 7 is temperature-valid, currently always clear: there is no sensor. */
typedef enum {
    CAN_REQUEST_CURRENT=0, CAN_REQUEST_START=1, CAN_REQUEST_STOP=2,
    CAN_REQUEST_CLEAR_FAULT=3, CAN_REQUEST_FEEDBACK_PERIOD=0x10, CAN_REQUEST_SPEED=0x11
} CanRequestKind_t;
typedef struct {
    CanRequestKind_t kind;
    MotorAngleSource_t angle_source; /* START byte 3: 3 I/f+HSO, 4 HFI+HSO, 5 continuous HFI if built. */
    MotorCommand_t command;          /* A for current, mechanical rad/s for speed. */
    uint16_t feedback_period_ms;     /* 0 disables; otherwise 1..60000 ms. */
} CanRequest_t;
typedef struct {
    uint16_t angle_count,counts_per_turn;
    float speed_rad_s,iq_a;
    uint8_t state;
    bool command_valid,angle_valid,speed_valid,current_valid;
    bool angle_electrical;
} CanFeedback_t;
/* Node 1..1024; invalid node returns 0xffff. Four currents per command ID. */
uint16_t CanProtocol_CommandId(uint16_t node_id);
uint16_t CanProtocol_FeedbackId(uint16_t node_id);
/* Standard DATA, DLC 8. Group currents: signed BE, 16384 = 20 A.
 * Service 0x080: node BE16, opcode, START angle source, value BE16, zero, zero.
 * Speed opcode 0x11: byte 3 zero, value signed mechanical RPM.
 * Pure decoder; no state changes. Output is assigned only on success. */
CanCommandStatus_t CanProtocol_Decode(const CanFrame_t *frame,uint16_t node_id,
                                    float maximum_current_a,CanRequest_t *request);
/* Qualify and encode a sampled electrical angle (rad) in the feedback fields. */
void CanProtocol_SetElectricalAngle(CanFeedback_t *sample, float angle_rad, bool valid);
/* Feedback is 8 bytes, BE: angle/8192 turn, RPM, Iq*16384/20, 0xff temp,
 * status. Invalid angle=0xffff, speed/current=0x8000; flags are authoritative.
 * Finite speed/current values saturate to -32767..32767 before packing. */
bool CanProtocol_EncodeFeedback(uint16_t node_id,const CanFeedback_t *sample,CanFrame_t *frame);
#endif
