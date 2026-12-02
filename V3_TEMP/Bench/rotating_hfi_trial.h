#pragma once
#include "adc_driver.h"
#include "math_tool.h"
#define RHFI_TRIAL_POSITION_HOLD 10u
#define RHFI_TRIAL_SPEED_HFI_ONLY 11u
#define RHFI_TRIAL_LOADED_HFI 12u
#define RHFI_TRIAL_ADAPTIVE_HFI 13u
#ifdef HFI_FW_TRIAL
#include "motor_types.h"
#define RHFI_TRIAL_SHARED_RUN 14u
#define RHFI_TRIAL_LAST RHFI_TRIAL_SHARED_RUN
bool RotatingHfiTrial_PublishRun(const ControlPlan_t *plan);
#else
#define RHFI_TRIAL_LAST RHFI_TRIAL_ADAPTIVE_HFI
#endif
void RotatingHfiTrial_Poll(void);
bool RotatingHfiTrial_CaptureProbe(void);
void RotatingHfiTrial_OffSample(const AdcFrame_t *frame);
void RotatingHfiTrial_DrivenSample(const AdcFrame_t *frame,AlphaBeta_t current,float angle);
MotorStatus_t RotatingHfiTrial_Control(SpeedController_t *speed,const MotorControlConfig_t *config,
                                       const MotorCommand_t *command,float measured_iq,float dt_s);
