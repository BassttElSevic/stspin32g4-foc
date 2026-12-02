#ifndef MOTOR_COMMAND_H
#define MOTOR_COMMAND_H
#include <stdbool.h>
#include <stdint.h>
typedef enum { MOTOR_CURRENT,MOTOR_SPEED,MOTOR_POSITION } MotorMode_t;
typedef enum { ANGLE_ENCODER,ANGLE_STO_PLL,ANGLE_STO_CORDIC,ANGLE_HSO,ANGLE_ROTATING_HFI,
               ANGLE_HFI_CONTINUOUS } MotorAngleSource_t;
typedef struct {MotorMode_t mode;float id_a,iq_a,speed_rad_s,position_rad; uint32_t command_tick,sequence;} MotorCommand_t;
/* Validate a current or speed command against caller-supplied phase-peak A
 * and mechanical rad/s limits. */
bool MotorCommand_WithinLimits(const MotorCommand_t *command, float max_current_a, float max_speed_rad_s);
/* 3 = I/f to HSO. Bench extends 4 = HFI to HSO, 5 = continuous HFI. */
static inline bool MotorCommand_SupportsAngle(MotorAngleSource_t source)
{
#ifdef ROTATING_HFI
    if(source==ANGLE_ROTATING_HFI)return true;
#endif
#ifdef CONTINUOUS_HFI
    if(source==ANGLE_HFI_CONTINUOUS)return true;
#endif
#ifdef MOTOR_ENABLE_HSO
    return source==ANGLE_HSO;
#else
    (void)source; return false;
#endif
}
#endif
