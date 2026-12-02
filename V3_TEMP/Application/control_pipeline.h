#ifndef CONTROL_PIPELINE_H
#define CONTROL_PIPELINE_H
#include "adc_driver.h"
#include "motor_supervisor.h"
bool Pipeline_ObservationPending(const MotorControl_t *motor);
void Pipeline_Reset(void);
void Pipeline_UpdatePlan(const MotorControl_t *motor);
const ControlPlan_t *Pipeline_CurrentPlan(void);
MotorStatus_t FastControlTask(MotorControl_t *motor,
                            const AdcFrame_t *frame,const CurrentADCData_t *raw,MotorOutput_t *out);
/* Returns true on publication of a new observer group. */
bool Pipeline_Capture(const ControlPlan_t *plan,const AdcFrame_t *frame);
MotorStatus_t ObserverTask(MotorControl_t *motor);
#endif
