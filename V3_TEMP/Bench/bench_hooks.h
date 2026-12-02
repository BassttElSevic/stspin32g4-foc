#pragma once
#include "adc_driver.h"
#include "motor_modules.h"
#ifdef ROTATING_HFI
void Bench_Poll(void);
void Bench_OffSample(const AdcFrame_t *frame);
void Bench_Driven(const AdcFrame_t *frame,const StartupFastInput_t *input,const ActuationRequest_t *request,
                  const MotorOutput_t *output,const MotorControlConfig_t *config);
bool Bench_AcceptPlan(const ControlPlan_t *plan);
MotorStatus_t Bench_StartupMedium(SpeedController_t *speed,const MotorControlConfig_t *config,
                                  const MotorCommand_t *command,float measured_iq,float dt_s);
#else
#define Bench_Poll() ((void)0)
#define Bench_OffSample(frame) ((void)0)
#define Bench_Driven(frame,input,request,out,config) ((void)0)
#define Bench_AcceptPlan(plan) (true)
#define Bench_StartupMedium(speed,config,command,iq,dt) (MC_OK)
#endif
