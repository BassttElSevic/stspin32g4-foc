#ifndef APP_H
#define APP_H
#include "motor_types.h"
typedef enum { APP_BOOT=0,APP_CALIBRATING=1,APP_IDLE=2,APP_ACTIVE=4,APP_FAULT=5 } AppState_t;
typedef enum { APP_FAULT_NONE,APP_FAULT_CONFIG,APP_FAULT_GATE,APP_FAULT_ADC,APP_FAULT_ENCODER,
    APP_FAULT_BUS,APP_FAULT_CONTROL,APP_FAULT_PWM,APP_FAULT_TIMEOUT } AppFault_t;
typedef struct {
    bool command_changed,start;
    volatile bool stop; /* Read by ADC while the medium task performs STOP. */
    bool command_from_can;
    uint32_t command_tick;
    MotorCommand_t command;
    MotorAngleSource_t angle_source;
} AppRequests_t;
void App_Poll(void);
bool App_SubmitCommand(const MotorCommand_t *command);
bool App_SubmitCanCommand(const MotorCommand_t *command,uint32_t received_tick);
bool App_RequestStartMode(MotorAngleSource_t source);
void App_RequestStop(void);
bool App_RequestFaultClear(void);
AppState_t App_GetState(void);
AppFault_t App_GetFault(uint32_t *detail);
/* System tasks report these lifecycle events. Command producers use the API above. */
void App_Initialize(void);
/* Medium task consumes START; an armed zero command waits for a setpoint. */
bool App_StartupReady(const AppRequests_t *requests,const MotorCommand_t *command);
MotorAngleSource_t App_StartupSource(void);
bool App_IsArmed(void);
bool App_OutputsEnabled(void);
void App_ControlStarted(void);
void App_ControlStopped(void);
/* ADC confirms bridge readiness only after checking the first current pair. */
void App_ConfirmOutputsReady(void);
#ifdef M3508_AXIS_PROBE
void App_ConfirmOutputsDisabled(void);
#endif
void App_CalibrationComplete(void);
/* Foreground owns gate polling and fault-clear retries. True requests one
 * bridge-off ADC calibration; now_ms is the monotonic board millisecond tick. */
void App_BeginGateWait(uint32_t now_ms);
void App_PollGate(uint32_t now_ms);
bool App_CalibrationDue(uint32_t now_ms,bool motor_stopped);
void App_LatchFault(AppFault_t fault,uint32_t detail);
void App_ConsumeRequests(AppRequests_t *out);
void App_BeginCalibration(void);
bool App_CanContinueControl(void); /* System checks inside its enable critical section. */
#endif
