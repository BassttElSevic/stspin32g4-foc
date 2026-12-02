#include "system.h"
#include "bench_hooks.h"
#include "failure_config.h"
#ifdef SWD_BENCH
#include <swd_debug.h>
#endif
#include "app.h"
#include "scheduler.h"
#include "control_tasks.h"
#include "system_config.h"
#include "sampling_config.h"
#include "control_config.h"
#include "startup_config.h"
#include "motor_config.h"
#include "board.h"
#include "board_config.h"
#include "adc_driver.h"
#include "pwm_driver.h"
#include "gate_driver.h"
#include "can_driver.h"
#include "uart_driver.h"
#include "telemetry_protocol.h"
#include "can_protocol.h"
#include "control_pipeline.h"
#include "control_timing.h"
#ifdef RAW_UVW_TRACE
#include <raw_uvw_trace.h>
#endif
#include <math.h>
#include <string.h>
static MotorControl_t motor;
static BoardTiming_t timing;
static SystemDiagnostics_t diagnostic;
static uint32_t last_led_ms,last_telemetry_ms,can_command_tick,last_can_feedback_ms;
static uint16_t can_feedback_period_ms;
static volatile bool initialized;
static bool samples_started,can_command_active;
static float applied_iq;
void System_ReadDiagnostics(SystemDiagnostics_t *out)
{
    if (!out) return;
    uint32_t key=Board_EnterCritical(); *out=diagnostic; Board_ExitCritical(key);
    out->available_voltage_v=fminf(CONTROL_VOLTAGE_LIMIT_V,Voltage_PhasePeakLimit(out->bus_voltage_v,timing.modulation_limit));
    (void)Adc_ReadPhaseVoltage(&out->phase_voltage);
}
static bool gate_status_fresh(void)
{
    return Gate_StatusFreshAt(Board_NowTicks(),timing.tick_hz/10u);
}
__attribute__((optimize("Os"),noinline)) static bool accept_can_request(const CanRequest_t *r,uint32_t received,uint32_t now)
{
    if (r->kind!=CAN_REQUEST_STOP && (uint32_t)(Board_NowTicks()-received)>=
        (timing.tick_hz/1000u)*SYSTEM_CAN_CURRENT_TIMEOUT_MS) return false;
    switch (r->kind) {
    case CAN_REQUEST_CURRENT:
    case CAN_REQUEST_SPEED:return App_SubmitCanCommand(&r->command,received);
    case CAN_REQUEST_START:return App_RequestStartMode(r->angle_source);
    case CAN_REQUEST_STOP:App_RequestStop();return true;
    case CAN_REQUEST_CLEAR_FAULT:return App_RequestFaultClear();
    case CAN_REQUEST_FEEDBACK_PERIOD:
        can_feedback_period_ms=r->feedback_period_ms;
        last_can_feedback_ms=can_feedback_period_ms?now-(can_feedback_period_ms-SYSTEM_CAN_NODE_ID%can_feedback_period_ms):now;
        return true;
    default:return false;
    }
}
__attribute__((optimize("Os"),noinline)) static void send_can_feedback(void)
{
    SystemDiagnostics_t d;System_ReadDiagnostics(&d);
    uint32_t key=Board_EnterCritical(),now=Board_NowTicks();
    AppState_t state=App_GetState();
    bool command_valid=state!=APP_FAULT && can_command_active &&
        (uint32_t)(now-can_command_tick)<(timing.tick_hz/1000u)*SYSTEM_CAN_CURRENT_TIMEOUT_MS;
    Board_ExitCritical(key);
    bool fresh=d.control_feedback_valid && (uint32_t)(now-d.control_feedback_tick)<timing.tick_hz/1000u;
    CanFeedback_t sample={.angle_count=0,.counts_per_turn=8192u,
        .speed_rad_s=d.speed_rad_s,.iq_a=d.iq_a,.state=(uint8_t)state,.command_valid=command_valid,
        .angle_valid=false,
        .speed_valid=fresh && (state==APP_ACTIVE),
        .current_valid=fresh && state==APP_ACTIVE};
    if (d.electrical_angle_valid && state==APP_ACTIVE) {
        CanProtocol_SetElectricalAngle(&sample,d.electrical_angle_rad,fresh && d.electrical_angle_valid);
    }
    CanFrame_t frame;
    if (!CanProtocol_EncodeFeedback(SYSTEM_CAN_NODE_ID,&sample,&frame) || Can_TryWrite(&frame)!=PLATFORM_OK)
        ++diagnostic.dropped_can_feedback;
}

static void stop_control(void)
{
    uint32_t key=Board_EnterControlCritical();
    Pwm_Disable();
    Adc_SetPhaseVoltageSweep(false);
    applied_iq=0;
    can_command_active=false;
    diagnostic.armed=false;diagnostic.control_feedback_valid=false;diagnostic.electrical_angle_valid=false;
    diagnostic.motor_phase=MC_STOPPED;
    Pipeline_Reset();
    MotorSupervisor_Stop(&motor);
    MotorSupervisor_SetCommand(&motor,&(MotorCommand_t){.mode=MOTOR_CURRENT},0.0f);
    App_ControlStopped();
    Board_ExitControlCritical(key);
}

static bool control_result(MotorStatus_t status)
{
    if(status==MC_OK)return true;
    if(status==MC_STOP_COAST)App_RequestStop();
    else App_LatchFault(APP_FAULT_CONTROL,status);
    return false;
}

bool ControlTasks_ServiceObserver(void)
{
    if(App_OutputsEnabled() && App_CanContinueControl() && Pipeline_ObservationPending(&motor)){
        MotorStatus_t status=ObserverTask(&motor);
        if(!control_result(status))return false;
    }
    return true;
}
bool ControlTasks_Active(void){return App_OutputsEnabled();}
void ControlTasks_Overrun(void){App_LatchFault(APP_FAULT_TIMEOUT,PLATFORM_DEADLINE_MISSED);}

void ControlTasks_RunMedium(void)
{
    if(!initialized || !samples_started)return;
    uint32_t start=Board_NowTicks();
    AppRequests_t r;App_ConsumeRequests(&r);
    if(r.stop){stop_control();return;}
    if(App_GetState()==APP_FAULT)return;
    if(r.command_changed){
        if(!control_result(MotorSupervisor_SetCommand(&motor,&r.command,applied_iq)))return;
        can_command_active=r.command_from_can;can_command_tick=r.command_tick;
    }
    if(can_command_active && start-can_command_tick>=(timing.tick_hz/1000u)*SYSTEM_CAN_CURRENT_TIMEOUT_MS){
        stop_control();return;
    }
    if(App_StartupReady(&r,&motor.command)){
        MotorSelectionConfig_t selection;
        MotorStatus_t status=MotorRegistry_FromWire(App_StartupSource(),&selection)?
            MotorSupervisor_Start(&motor,&selection):MC_COMMAND_INVALID;
        if(!control_result(status))return;
        Pipeline_Reset();Pipeline_UpdatePlan(&motor);
        App_ControlStarted();
    }
    if(!App_CanContinueControl())return;
    if(!App_OutputsEnabled()){
        uint32_t key=Board_EnterCritical();
        PlatformStatus_t result=App_CanContinueControl()?Pwm_Prepare():PLATFORM_BUSY;
        Board_ExitCritical(key);
        if(result!=PLATFORM_OK && result!=PLATFORM_BUSY)App_LatchFault(APP_FAULT_PWM,result);
    }else{
        uint32_t key=Board_EnterControlCritical();
        float iq=diagnostic.iq_a,applied=applied_iq;
        Board_ExitControlCritical(key);
        MotorStatus_t status=Bench_StartupMedium(&motor.run.speed,&motor.config,&motor.command,iq,SYSTEM_MEDIUM_PERIOD_S);
        if(status==MC_OK)status=MotorSupervisor_MediumStep(&motor,iq,applied,SYSTEM_MEDIUM_PERIOD_S,start);
        if(!control_result(status))return;
        Pipeline_UpdatePlan(&motor);
        if(!Bench_AcceptPlan(Pipeline_CurrentPlan()))control_result(MotorSupervisor_SoftOverspeed(&motor,start));
    }
    diagnostic.armed=App_IsArmed();diagnostic.angle_source=App_StartupSource();diagnostic.motor_phase=MotorSupervisor_GetPhase(&motor);
    ControlTiming_Record(CT_MEDIUM,Board_NowTicks()-start,MotorSupervisor_GetPhase(&motor));
}
static void process_frame(const AdcFrame_t *frame)
{
    if (App_GetState()==APP_FAULT){if(frame->sampling_window_valid)Bench_OffSample(frame);return;}
    if (Pwm_HasTimingFault()) {App_LatchFault(APP_FAULT_PWM,PLATFORM_DEADLINE_MISSED);return;}
    if (Pwm_IsHardwareFaultActive()) {App_LatchFault(APP_FAULT_GATE,1);return;}
    if ((frame->valid_rank_mask&ADC_PHASE_RANK_MASK)!=ADC_PHASE_RANK_MASK || !frame->sampling_window_valid) {
        App_LatchFault(APP_FAULT_ADC,CURRENT_INVALID_FRAME);return;
    }
    ++diagnostic.adc_frames;
    memcpy(diagnostic.raw_adc,frame->raw,sizeof(diagnostic.raw_adc));diagnostic.bus_voltage_v=frame->bus_voltage_v;
    if (!frame->bus_valid || !isfinite(frame->bus_voltage_v) ||
        !Protection_CheckBusVoltage(frame->bus_voltage_v,SYSTEM_BUS_MIN_V,SYSTEM_BUS_MAX_V)) {
        App_LatchFault(APP_FAULT_BUS,0);return;
    }
    CurrentADCData_t raw={.valid_channel_mask=7,.sequence=frame->frame_seq,.sampling_window_valid=true};
    for (unsigned i=0;i<3;i++) raw.counts[i]=frame->raw[i+1];
    if (App_GetState()==APP_CALIBRATING) {
        bool done=false;
        CurrentStatus_t status=Pwm_BridgeIsOff()?CurrentSensing_AccumulateCalibration(&motor.current_sensing,&raw,&done):CURRENT_INVALID_FRAME;
        if(status!=CURRENT_OK)App_LatchFault(APP_FAULT_ADC,status);
        else if(done)App_CalibrationComplete();
        return;
    }
    if(!App_CanContinueControl()){
        Bench_OffSample(frame);
        diagnostic.current_valid=CurrentSensing_Update(&motor.current_sensing,&raw,&diagnostic.current_a)==CURRENT_OK;
        return;
    }
    if(!gate_status_fresh()){App_LatchFault(APP_FAULT_GATE,2);return;}
    if(!App_OutputsEnabled()){
        PhaseCurrent_t current;
#if BOARD_SELECT_CURRENT_PAIR
        CurrentStatus_t status=CurrentSensing_UpdatePair(&motor.current_sensing,&raw,frame->current_pair_vw?0u:1u,&current);
#else
        CurrentStatus_t status=CurrentSensing_Update(&motor.current_sensing,&raw,&current);
#endif
        if(status!=CURRENT_OK){App_LatchFault(APP_FAULT_ADC,status);return;}
        if(!Protection_CheckPhaseCurrent(current,motor.config.protection.phase_trip_a)){App_LatchFault(APP_FAULT_CONTROL,MC_CURRENT_LIMIT);return;}
        if(Pwm_OutputsReady())App_ConfirmOutputsReady();
        return;
    }
    MotorOutput_t out;
    MotorStatus_t status=FastControlTask(&motor,frame,&raw,&out);
    diagnostic.motor_status=status;
    if(status!=MC_OK){
        if(App_CanContinueControl()){
            if(status==MC_TEST_TIMEOUT)App_LatchFault(APP_FAULT_TIMEOUT,status);
            else if(status==MC_PWM_DEADLINE || status==MC_PWM_INVALID_DUTY || status==MC_PWM_UNAVAILABLE)
                App_LatchFault(APP_FAULT_PWM,status);
            else control_result(status);
        }
        return;
    }
    if(Pipeline_Capture(Pipeline_CurrentPlan(),frame) || MotorSupervisor_AuxPending(&motor))Scheduler_NotifyObserverReady();
    diagnostic.current_a=out.current_a;diagnostic.speed_rad_s=out.mechanical_speed_rad_s;
    applied_iq=out.applied_reference_a.q;
    diagnostic.id_a=out.foc.current_dq_a.d;diagnostic.iq_a=out.foc.current_dq_a.q;
    diagnostic.electrical_angle_rad=out.electrical_angle_rad;
    diagnostic.electrical_angle_valid=out.electrical_angle_valid;
    diagnostic.control_feedback_tick=frame->reference_tick;
    diagnostic.current_valid=diagnostic.control_feedback_valid=true;
    diagnostic.speed_reference_rad_s=out.speed_reference_rad_s;
    ++diagnostic.control_steps;
}
static void control_frame(const AdcFrame_t *frame,void *ctx)
{
    (void)ctx;
    if(frame->carrier_complete){
        if(!App_OutputsEnabled() || !App_CanContinueControl() || Pipeline_CurrentPlan()->auxiliary_sampling)return;
        if(!frame->sampling_window_valid || !frame->bus_valid){
            ControlTiming_DmaError();App_LatchFault(APP_FAULT_ADC,CURRENT_INVALID_FRAME);return;
        }
        if(!Protection_CheckBusVoltage(frame->bus_voltage_v,SYSTEM_BUS_MIN_V,SYSTEM_BUS_MAX_V)){
            App_LatchFault(APP_FAULT_BUS,0);return;
        }
        if(Pipeline_Capture(Pipeline_CurrentPlan(),frame))Scheduler_NotifyObserverReady();
        return;
    }
#ifdef RAW_UVW_TRACE
    RawUvwTrace_Record(frame,&motor.current_sensing,
        Pwm_MainOutputEnabled(),(uint8_t)MotorSupervisor_GetPhase(&motor));
#endif
    process_frame(frame);
}
__attribute__((optimize("Os"),noinline)) static bool start_samples(void)
{
    Pwm_Disable();
    if(!Pwm_BridgeIsOff())return false;
    if (samples_started) Adc_Stop();
    samples_started=false;diagnostic.current_valid=false;
    if (CurrentSensing_BeginCalibration(&motor.current_sensing,SAMPLING_CALIBRATION_FRAMES)!=CURRENT_OK ||
        Adc_CalibrateHardware()!=PLATFORM_OK || Board_ClearEmergency()!=PLATFORM_OK) return false;
    App_BeginCalibration();
    PlatformStatus_t pwm=Pwm_StartTimebase();
    if ((pwm!=PLATFORM_OK && pwm!=PLATFORM_BUSY) || Adc_Start()!=PLATFORM_OK) return false;
    samples_started=true;return true;
}
__attribute__((cold,optimize("Os"))) bool System_Init(void)
{
    Board_EmergencyDisable();App_Initialize();
    MotorControlConfig_t config;
    TimingStatus_t solve_status;
    const PlatformStatus_t configured=ProjectConfig_Configure(&timing,&config,&solve_status);
    diagnostic.timing_status=solve_status;
    if (configured!=PLATFORM_OK || MotorSupervisor_Init(&motor,&config,ProjectConfig_FailurePolicy(timing.tick_hz,config.protection.loss_s))!=MC_OK ||
        Can_Init(CanProtocol_CommandId(SYSTEM_CAN_NODE_ID),CAN_PROTOCOL_SERVICE_ID)!=PLATFORM_OK ||
        Adc_Subscribe(control_frame,NULL)!=PLATFORM_OK || Gate_BeginInit()!=PLATFORM_OK) {
        App_LatchFault(APP_FAULT_CONFIG,0);return false;
    }
    const uint32_t init_ms=Board_NowMs();
    App_BeginGateWait(init_ms);
    can_feedback_period_ms=SYSTEM_CAN_FEEDBACK_PERIOD_MS;
    last_can_feedback_ms=can_feedback_period_ms?init_ms-(can_feedback_period_ms-SYSTEM_CAN_NODE_ID%can_feedback_period_ms):init_ms;
    diagnostic.effective_modulation=timing.modulation_limit;
    diagnostic.pwm_hz=1.0f/timing.pwm_period_s;diagnostic.current_loop_hz=1.0f/timing.sample_period_s;
    diagnostic.hso_hz=1.0f/timing.driven_observer.period_s;
    diagnostic.current_trigger_ticks=(uint16_t)timing.phase_trigger_ticks;
    diagnostic.voltage_first_ticks=(uint16_t)timing.terminal_first_ticks;
    diagnostic.voltage_stride_ticks=(uint16_t)timing.terminal_stride_ticks;
    diagnostic.control_carriers=(uint8_t)timing.control_divider;
    diagnostic.hso_frames=timing.driven_observer.stride;
    diagnostic.voltage_scans=timing.terminal_scans_per_control;
#ifdef SWD_BENCH
    SwdDebug_Init();
#ifdef RAW_UVW_TRACE
    RawUvwTrace_Init(timing.tick_hz);
#endif
#endif
    initialized=true;return true;
}

__attribute__((optimize("Os"))) void App_Poll(void)
{
    if (!initialized) return;
    uint32_t now=Board_NowMs();
    Bench_Poll();
#ifdef SWD_BENCH
    SwdDebug_Poll(&motor);
#endif
    App_PollGate(now);
    if (App_CalibrationDue(now,motor.state==STOPPED) && !start_samples())
        App_LatchFault(APP_FAULT_ADC,3);
    if (samples_started && Board_IsEmergencyLatched()) {
        if (Pwm_HasTimingFault()) App_LatchFault(APP_FAULT_PWM,PLATFORM_DEADLINE_MISSED);
        else App_LatchFault(APP_FAULT_GATE,4);
    }
    for (unsigned i=0;i<4;i++) {
        CanFrame_t frame;CanRequest_t request;
        if (Can_TryRead(&frame)!=PLATFORM_OK) break;
        CanCommandStatus_t status=CanProtocol_Decode(&frame,SYSTEM_CAN_NODE_ID,MOTOR_CURRENT_LIMIT_A,&request);
        if (status==CAN_COMMAND_NOT_FOR_US) continue;
        if (status!=CAN_COMMAND_OK || !accept_can_request(&request,frame.received_tick,now)) ++diagnostic.rejected_can_commands;
    }
    if (Scheduler_Due(now,can_feedback_period_ms,&last_can_feedback_ms)) send_can_feedback();
    uint32_t led_period=App_GetState()==APP_FAULT?100u:500u;
    if (App_GetState()==APP_IDLE && !App_OutputsEnabled() && gate_status_fresh()) {
        Board_SetLed(true);
    } else if (Scheduler_Due(now,led_period,&last_led_ms)) {
        Board_SetLed((now/led_period)%2u!=0);
    }
    if (Scheduler_Due(now,SYSTEM_TELEMETRY_PERIOD_MS,&last_telemetry_ms)) {
        SystemDiagnostics_t d;System_ReadDiagnostics(&d);
#ifdef SWD_BENCH
        SwdDebug_Publish(&motor,&d,now);
#endif
        bool valid=d.current_valid && App_GetState()!=APP_FAULT;
        uint8_t frame[TELEMETRY_FRAME_BYTES];
        Telemetry_Encode(frame,d.current_a,valid,d.speed_reference_rad_s,d.speed_rad_s);
        (void)Uart_TryWrite(frame,sizeof(frame));
    }
}
