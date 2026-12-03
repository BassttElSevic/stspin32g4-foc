#include "app.h"
#include "board.h"
#include "board_config.h"
#include "pwm_driver.h"
#include "gate_driver.h"
#include "motor_config.h"
#include "system_config.h"
#include "startup_config.h"
#include <string.h>
static volatile AppState_t app_state;
static volatile AppFault_t app_fault;
static volatile uint32_t fault_detail;
static AppRequests_t requests;
static uint32_t command_sequence;
static bool clear_requested;
static volatile bool armed,outputs_enabled;
static MotorAngleSource_t selected_source;
static uint32_t init_ms,clear_ms,last_gate_poll_ms;
static bool clear_pending,clear_in_progress;
static PlatformStatus_t gate_service_result;
/* Serialized application state owner. A preempting hardware fault stays latched
 * until App_BeginCalibration clears the recorded cause. */
static void publish_state(AppState_t next)
{
    uint32_t key=Board_EnterCritical();
    if (app_fault==APP_FAULT_NONE || next==APP_FAULT) app_state=next;
    Board_ExitCritical(key);
}
void App_Initialize(void)
{
    app_fault=APP_FAULT_NONE;
    publish_state(APP_BOOT);
    fault_detail=0;
    memset(&requests,0,sizeof(requests));
    clear_requested=clear_pending=clear_in_progress=false;
    init_ms=clear_ms=last_gate_poll_ms=0;
    gate_service_result=PLATFORM_BUSY;
    armed=outputs_enabled=false;
    selected_source=ANGLE_HSO;
}
AppState_t App_GetState(void) { return app_state; }
bool App_CanContinueControl(void)
{ return app_state==APP_ACTIVE && !requests.stop; }
bool App_StartupReady(const AppRequests_t *r,const MotorCommand_t *command)
{
    if (app_state!=APP_IDLE || requests.stop) return false;
    if (r->start) {
        armed=true;
        selected_source=r->angle_source;
    }
    return armed && (command->mode==MOTOR_SPEED ? command->speed_rad_s!=0.0f :
                     command->iq_a!=0.0f || command->id_a!=0.0f);
}
MotorAngleSource_t App_StartupSource(void) { return selected_source; }
bool App_IsArmed(void) { return armed; }
bool App_OutputsEnabled(void) { return outputs_enabled; }
void App_ControlStarted(void) { publish_state(APP_ACTIVE); }
void App_ConfirmOutputsReady(void) { outputs_enabled=true; }
#ifdef M3508_AXIS_PROBE
void App_ConfirmOutputsDisabled(void) { outputs_enabled=false; }
#endif
void App_ControlStopped(void)
{
    uint32_t key=Board_EnterCritical();
    armed=outputs_enabled=false;
    if (app_state==APP_ACTIVE && app_fault==APP_FAULT_NONE) app_state=APP_IDLE;
    requests.stop=false;
    Board_ExitCritical(key);
}
void App_CalibrationComplete(void) { publish_state(APP_IDLE); }
void App_BeginGateWait(uint32_t now_ms) { init_ms=now_ms; }
AppFault_t App_GetFault(uint32_t *detail)
{
    uint32_t key=Board_EnterCritical(); AppFault_t result=app_fault;
    if (detail) *detail=fault_detail;
    Board_ExitCritical(key); return result;
}
void App_LatchFault(AppFault_t f,uint32_t detail)
{
    uint32_t key=Board_EnterCritical();
    Pwm_Disable();
    if (app_fault==APP_FAULT_NONE) { app_fault=f; fault_detail=detail; }
    publish_state(APP_FAULT); requests.start=false; requests.stop=true; Board_ExitCritical(key);
}
bool App_SubmitCommand(const MotorCommand_t *c)
{
    if (!MotorCommand_WithinLimits(c,MOTOR_CURRENT_LIMIT_A,MOTOR_SPEED_LIMIT_RAD_S)) return false;
    uint32_t key=Board_EnterCritical();
    if (requests.stop) {Board_ExitCritical(key);return false;}
    requests.command=*c; requests.command.command_tick=Board_NowTicks();requests.command.sequence=++command_sequence;
    requests.command_changed=true;
    requests.command_from_can=false; Board_ExitCritical(key);
    return true;
}
bool App_SubmitCanCommand(const MotorCommand_t *c,uint32_t received_tick)
{
    if (!MotorCommand_WithinLimits(c,MOTOR_CURRENT_LIMIT_A,MOTOR_SPEED_LIMIT_RAD_S) || (c->mode!=MOTOR_CURRENT && c->mode!=MOTOR_SPEED)) return false;
    uint32_t key=Board_EnterCritical();
    if (requests.stop) {Board_ExitCritical(key);return false;}
    requests.command=*c; requests.command.command_tick=Board_NowTicks();requests.command.sequence=++command_sequence;
    requests.command_changed=true;
    requests.command_from_can=true; requests.command_tick=received_tick;
    Board_ExitCritical(key); return true;
}
bool App_RequestStartMode(MotorAngleSource_t source)
{
    if (!MotorCommand_SupportsAngle(source)) return false;
    uint32_t key=Board_EnterCritical();
    bool ok=app_state==APP_IDLE && !requests.stop && !Pwm_IsHardwareFaultActive();
    if (ok) { requests.start=true; requests.angle_source=source; }
    Board_ExitCritical(key); return ok;
}
void App_RequestStop(void)
{
    /* Publish Stop and disable outputs before a pending control IRQ can run. */
    uint32_t key=Board_EnterCritical();
    Pwm_Disable(); requests.stop=true; requests.start=false; Board_ExitCritical(key);
}
bool App_RequestFaultClear(void)
{
    uint32_t key=Board_EnterCritical(); bool ok=app_state==APP_FAULT;
    if (ok) clear_requested=true;
    Board_ExitCritical(key); return ok;
}
static bool take_clear_request(void)
{
    uint32_t key=Board_EnterCritical(); bool result=clear_requested; clear_requested=false;
    Board_ExitCritical(key); return result;
}
void App_ConsumeRequests(AppRequests_t *out)
{
    uint32_t key=Board_EnterCritical(); *out=requests;
    /* STOP spans both receipt and cleanup. An ADC IRQ may preempt the medium
     * task immediately after it takes this snapshot. */
    requests.start=requests.command_changed=false;
    Board_ExitCritical(key);
}
void App_BeginCalibration(void)
{
    uint32_t key=Board_EnterCritical(); app_fault=APP_FAULT_NONE; fault_detail=0;
    memset(&requests,0,sizeof(requests)); publish_state(APP_CALIBRATING); Board_ExitCritical(key);
}

void App_PollGate(uint32_t now)
{
    /* One foreground owner polls the gate and services its fault-clear requests. */
    if(now!=last_gate_poll_ms){
        last_gate_poll_ms=now;
        gate_service_result=Gate_Poll(now);
    }
    PlatformStatus_t gate_result=gate_service_result;
    if (gate_result==PLATFORM_IO_ERROR) App_LatchFault(APP_FAULT_GATE,3);
    if (take_clear_request()) {clear_pending=true;clear_ms=now;}
    if (clear_pending) {
        /* Serialize the gate driver's reinitialization with its medium task. */
        uint32_t key=Board_EnterControlCritical();
        PlatformStatus_t result=Gate_ClearFault();
        if(result==PLATFORM_OK)gate_service_result=PLATFORM_BUSY;
        Board_ExitControlCritical(key);
        if (result==PLATFORM_OK) {clear_pending=false;clear_in_progress=true;}
        else if (result!=PLATFORM_BUSY || (uint32_t)(now-clear_ms)>50u) clear_pending=false;
    }
}
bool App_CalibrationDue(uint32_t now,bool motor_stopped)
{
    const PlatformStatus_t gate_result=gate_service_result;
    if (App_GetState()==APP_BOOT && gate_result==PLATFORM_NO_DATA) init_ms=now;
    if (App_GetState()==APP_BOOT || clear_in_progress) {
        if (gate_result==PLATFORM_OK && !clear_pending && !outputs_enabled && motor_stopped) {
            clear_in_progress=false;
            return true;
        } else if ((uint32_t)(now-(clear_in_progress?clear_ms:init_ms))>SYSTEM_INIT_TIMEOUT_MS) {
            clear_in_progress=false;App_LatchFault(APP_FAULT_TIMEOUT,0);
        }
    }
    return false;
}
