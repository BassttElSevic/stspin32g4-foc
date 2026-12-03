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
#ifdef CURRENT_SWEEP
#include "current_sweep.h"
#ifdef M3508_AXIS_PROBE
#include "axis_placement.h"
#include "axis_coast_voltage.h"
#include "encoder.h"
#endif
#endif
#ifdef M3508_BENCH
#include "stm32g4xx.h"
#endif
#ifdef M3508_WINDING
#include "winding_bus_diag.h"
#include "bench_packet.h"
#endif
#ifdef M3508_ADC_AUDIT
#include "adc_audit.h"
#endif
#ifdef COMMISSION_ADC
#include "commission_pads.h"
#endif
#ifdef RAW_UVW_TRACE
#include <raw_uvw_trace.h>
#endif
#include <math.h>
#include <stddef.h>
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
#ifdef SWEEP_SWD
/* One foreground transaction at a time. The host publishes its command by
 * writing request_seq last. It must wait for ack_seq before reusing the slot.
 * This transport must be used with the CPU running, including during reads. */
typedef struct {
    uint32_t magic, request_seq, ack_seq;
    char command[8];
    uint32_t response_len;
    uint8_t response[64];
} SweepSwdMailbox;
_Static_assert(offsetof(SweepSwdMailbox,command)==12 &&
               offsetof(SweepSwdMailbox,response)==24 && sizeof(SweepSwdMailbox)==88,
               "SWD1 mailbox layout");
volatile SweepSwdMailbox g_sweep_swd_mailbox __attribute__((used,externally_visible))={
    .magic=0x31445753u
};
static bool swd_dispatching;
static PlatformStatus_t test_reply(const uint8_t *data,uint16_t size)
{
    if (!swd_dispatching) return Uart_TryWrite(data,size);
    if (!data || !size || size>sizeof(g_sweep_swd_mailbox.response)) return PLATFORM_BAD_CONFIG;
    for (uint16_t i=0;i<size;++i) g_sweep_swd_mailbox.response[i]=data[i];
    g_sweep_swd_mailbox.response_len=size;
    return PLATFORM_OK;
}
#else
#define test_reply Uart_TryWrite
#endif
#ifdef UART_JOG
/* A power cycle allows one explicitly requested 1.2 s jog. KEEP uses the
 * same 200 ms command watchdog as CAN. Never refresh it from a local timer. */
static volatile bool jog_active;
static bool jog_used;
static uint32_t jog_start_ms;
static const MotorCommand_t jog_command={.mode=MOTOR_CURRENT,.iq_a=0.8f};

static void jog_status(void)
{
    uint8_t reply[20]={'J','O','G','1'};
    uint32_t detail;
    uint32_t key=Board_EnterCritical();
    reply[4]=(uint8_t)App_GetState();
    reply[5]=(uint8_t)App_GetFault(&detail);
    reply[6]=(uint8_t)diagnostic.motor_phase;
    reply[7]=(jog_used?1u:0u)|(jog_active?2u:0u)|
             (diagnostic.electrical_angle_valid && diagnostic.control_feedback_valid?4u:0u)|
             (App_OutputsEnabled()?8u:0u);
    memcpy(reply+8,&diagnostic.bus_voltage_v,4);
    memcpy(reply+12,&diagnostic.speed_rad_s,4);
    memcpy(reply+16,&detail,4);
    Board_ExitCritical(key);
    (void)Uart_TryWrite(reply,sizeof(reply));
}

static void jog_request(const char *command)
{
    if (!strcmp(command,"?")) { jog_status(); return; }
    uint32_t key=Board_EnterCritical();
    if (!strcmp(command,"STOP")) {
        if (jog_active) App_RequestStop();
    } else if (!strcmp(command,"KEEP")) {
        if (jog_active && App_GetState()==APP_ACTIVE)
            (void)App_SubmitCanCommand(&jog_command,Board_NowTicks());
    } else if (!strcmp(command,"JOG") && !jog_used && !App_IsArmed() &&
               App_GetState()==APP_IDLE && gate_status_fresh() &&
               Protection_CheckBusVoltage(diagnostic.bus_voltage_v,SYSTEM_BUS_MIN_V,SYSTEM_BUS_MAX_V)) {
        if (App_RequestStartMode(ANGLE_HSO)) {
            if (App_SubmitCanCommand(&jog_command,Board_NowTicks())) {
                jog_start_ms=Board_NowMs();
                jog_used=true;
                jog_active=true;
            } else App_RequestStop();
        }
    }
    Board_ExitCritical(key);
}

#endif

#if defined(COMMISSION_ADC) || defined(CURRENT_SWEEP)
/* JDR logical order: VM, U, V, W. Store first calibration aperture, aperture
 * that latched the acquisition fault, and most recent aperture independently. */
typedef struct {
    uint32_t sequence;
    uint16_t raw[4];
} CommissionSample;
_Static_assert(sizeof(CommissionSample)==12,"ADC1 sample layout");
static CommissionSample first_sample,fault_sample,latest_sample;
static uint8_t first_flags,fault_flags,latest_flags;
static float latest_bus_v;
#ifdef SWEEP_CENTERED_CURRENT
/* Published once by control_frame, after protection has already disabled PWM.
 * Rank order: early U/W, center V/W, late U. Gains are in U/V/W order. */
typedef struct {
    char tag[4];
    uint32_t sequence;
    uint8_t flags,calibrated;
    uint16_t raw[5];
    float zero[5],amps_per_count[3];
} CenteredFaultSample;
_Static_assert(sizeof(CenteredFaultSample)==52 && offsetof(CenteredFaultSample,zero)==20,
               "CUR1 sample layout");
static CenteredFaultSample centered_fault;

static void capture_centered_fault(const AdcFrame_t *frame)
{
    const CurrentSensing_t *s=&motor.current_sensing;
    const float *zero=s->config.zero_offset_counts;
    centered_fault=(CenteredFaultSample){
        .tag={'C','U','R','1'},.sequence=frame->frame_seq,
        .flags=fault_flags,.calibrated=s->calibrated,
        .raw={frame->raw[1],frame->early_w_counts,frame->raw[2],frame->raw[3],frame->late_u_counts},
        .zero={zero[0],s->early_w_zero,zero[1],zero[2],s->late_u_zero},
        .amps_per_count={s->amps_per_count[0],s->amps_per_count[1],s->amps_per_count[2]}};
}
#endif
#ifdef COMMISSION_ADC
static uint16_t w_pads[4];
static bool w_pads_valid;

static void report_wpads(void)
{
    uint8_t reply[13]={'P','A','D','1',w_pads_valid};
    memcpy(reply+5,w_pads,sizeof(w_pads));
    (void)Uart_TryWrite(reply,sizeof(reply));
}
#endif

static void report_adc(void)
{
    uint8_t reply[64]={'A','D','C','1'};
    uint32_t detail;
    uint32_t key=Board_EnterCritical();
    reply[4]=(uint8_t)App_GetState();
    reply[5]=(uint8_t)App_GetFault(&detail);
    reply[6]=first_flags;
    reply[7]=fault_flags;
    reply[8]=latest_flags;
    reply[9]=(uint8_t)Pwm_BridgeIsOff();
    uint16_t margin=motor.current_sensing.config.adc_rail_margin_counts;
    memcpy(reply+10,&margin,2);
    memcpy(reply+12,&detail,4);
    memcpy(reply+16,&motor.current_sensing.calibration_count,4);
    memcpy(reply+20,&motor.current_sensing.calibration_target,4);
    memcpy(reply+24,&latest_bus_v,4);
    memcpy(reply+28,&first_sample,12);
    memcpy(reply+40,&fault_sample,12);
    memcpy(reply+52,&latest_sample,12);
    Board_ExitCritical(key);
    (void)test_reply(reply,sizeof(reply));
}
#endif

#ifdef CURRENT_SWEEP
enum { SWEEP_FRESH,SWEEP_RUNNING,SWEEP_FINISHED,SWEEP_ABORTED };
static volatile uint8_t sweep_stage;
static volatile uint32_t sweep_start_tick,sweep_keep_tick,sweep_sample_tick;
static uint32_t sweep_limit_ticks;
#ifdef M3508_AXIS_PROBE
static volatile bool placement_field,placement_coast;
static volatile uint32_t placement_release_tick,prepare_start_tick;
#endif
#ifndef M3508_BENCH
static unsigned next_bin;
#endif

static void end_sweep(bool complete)
{
    uint32_t key=Board_EnterCritical();
    Pwm_Disable();
    if (sweep_stage==SWEEP_RUNNING) {
        if (!complete) CurrentSweep_Abort();
        sweep_stage=complete?SWEEP_FINISHED:SWEEP_ABORTED;
    }
    App_ControlStopped();
    Board_ExitCritical(key);
}

static bool sweep_ready(void)
{
#ifdef M3508_WINDING
    if (WindingBus_Active()) return false;
#endif
    return sweep_stage==SWEEP_FRESH && App_GetState()==APP_IDLE &&
           Pwm_BridgeIsOff() && !Pwm_IsHardwareFaultActive() && gate_status_fresh() &&
           CurrentSensing_IsCalibrated(&motor.current_sensing) && diagnostic.current_valid &&
           Board_NowTicks()-sweep_sample_tick<timing.tick_hz/100u &&
           Protection_CheckBusVoltage(diagnostic.bus_voltage_v,SYSTEM_BUS_MIN_V,SYSTEM_BUS_MAX_V);
}

#ifdef M3508_BENCH
static void send_bench_reply(uint8_t *reply,size_t length,size_t capacity)
{
    if (!length || length>capacity) return;
#ifdef M3508_WINDING
    length=Bench_AppendCRC(reply,length,capacity);
    if (!length) return;
#endif
    (void)test_reply(reply,(uint16_t)length);
}
#endif

static void sweep_request(const char *command)
{
#ifdef M3508_AXIS_PROBE
    int placement_index=AxisPlacement_CommandIndex(command);
    bool start_requested=!strcmp(command,"SWP") || placement_index>=0;
#else
    bool start_requested=!strcmp(command,"SWP");
#endif
    if (!strcmp(command,"?")) {
        uint8_t reply[20]={'S','W','P','1'};
        uint32_t detail;
        uint32_t key=Board_EnterCritical();
        reply[4]=(uint8_t)App_GetState();
        reply[5]=(uint8_t)App_GetFault(&detail);
        reply[6]=sweep_stage;
        reply[7]=(gate_status_fresh()?1u:0u)|(Pwm_BridgeIsOff()?0u:2u)|
                 (CurrentSensing_IsCalibrated(&motor.current_sensing)?4u:0u);
        float progress=CurrentSweep_Progress();
        memcpy(reply+8,&diagnostic.bus_voltage_v,4);
        memcpy(reply+12,&progress,4);
        memcpy(reply+16,&detail,4);
        Board_ExitCritical(key);
        (void)test_reply(reply,sizeof(reply));
    } else if (start_requested && sweep_ready()) {
#ifdef M3508_AXIS_PROBE
        if (placement_index>=0 && !AxisPlacement_Begin((unsigned)placement_index,command[0]=='T',
                                                       timing.sample_period_s)) return;
        if (placement_index>=0) AxisCoast_Prepare(&timing);
#endif
        if (!CurrentSweep_Begin(timing.sample_period_s,timing.tick_hz)) return;
        uint32_t key=Board_EnterCritical();
        AppRequests_t r;App_ConsumeRequests(&r);
        if (!r.stop && sweep_ready()) {
            sweep_start_tick=Board_NowTicks();
            sweep_keep_tick=sweep_start_tick;
            /* Includes bridge preparation, IRQ jitter, and the final shutdown. */
            float limit_s=CURRENT_SWEEP_DRIVE_SAMPLES*timing.sample_period_s+0.35f;
#ifdef M3508_AXIS_PROBE
            placement_field=placement_index>=0;
            placement_coast=false;
            prepare_start_tick=sweep_start_tick;
            if (placement_field) limit_s+=AxisPlacement_Allowance();
#endif
            sweep_limit_ticks=(uint32_t)(limit_s*timing.tick_hz);
            sweep_stage=SWEEP_RUNNING;
            App_ControlStarted();
        } else {
            CurrentSweep_Abort();
            sweep_stage=SWEEP_ABORTED;
        }
        Board_ExitCritical(key);
    } else if (!strcmp(command,"KEEP") && sweep_stage==SWEEP_RUNNING) {
        uint32_t now=Board_NowTicks();
        if (now-sweep_keep_tick<timing.tick_hz/5u) sweep_keep_tick=now;
    } else if (!strcmp(command,"STOP") && sweep_stage==SWEEP_RUNNING) {
        end_sweep(false);
#ifdef M3508_BENCH
#ifdef M3508_AXIS_PROBE
    } else if (!strcmp(command,"ENC") && sweep_stage!=SWEEP_RUNNING && Pwm_BridgeIsOff()) {
        uint8_t reply[32];
        size_t n=Encoder_ProbeRecord(reply,sizeof(reply));
        send_bench_reply(reply,n,sizeof(reply));
    } else if (!strcmp(command,"PRM") && (sweep_stage==SWEEP_FINISHED || sweep_stage==SWEEP_ABORTED) &&
               Pwm_BridgeIsOff()) {
        uint8_t reply[48];
        size_t n=AxisPlacement_Record(reply,sizeof(reply));
        send_bench_reply(reply,n,sizeof(reply));
    } else if (command[0]=='Q' && strlen(command)==3u && command[1]>='0' && command[1]<='9' &&
               command[2]>='0' && command[2]<='9' && Pwm_BridgeIsOff() &&
               (sweep_stage==SWEEP_FINISHED || sweep_stage==SWEEP_ABORTED)) {
        unsigned index=10u*(unsigned)(command[1]-'0')+(unsigned)(command[2]-'0');
        uint8_t reply[64];
        size_t n=AxisCoast_Record(index,reply,sizeof(reply));
        send_bench_reply(reply,n,sizeof(reply));
#endif
    } else if (!strcmp(command,"RST") && sweep_stage!=SWEEP_RUNNING && Pwm_BridgeIsOff()
#ifdef M3508_WINDING
               && !WindingBus_Active()
#endif
               ) {
        Board_EmergencyDisable();
        NVIC_SystemReset();
    } else if (!strcmp(command,"CAP")) {
        uint8_t reply[64];
        size_t n=CurrentSweep_Capabilities(reply,sizeof(reply));
        send_bench_reply(reply,n,sizeof(reply));
#ifdef M3508_ADC_AUDIT
    } else if (command[0]=='A' && (sweep_stage==SWEEP_FINISHED || sweep_stage==SWEEP_ABORTED) &&
               Pwm_BridgeIsOff()) {
        uint8_t reply[64];
        size_t n=AdcAudit_Read(command,&motor.current_sensing,reply,sizeof(reply));
        if (n) (void)test_reply(reply,(uint16_t)n);
#endif
#ifdef M3508_WINDING
    } else if (!strcmp(command,"VMP") && sweep_stage!=SWEEP_RUNNING && Pwm_BridgeIsOff() &&
               (App_GetState()==APP_IDLE || App_GetState()==APP_FAULT)) {
        if (WindingBus_Begin()) {
            uint8_t reply[6]={'M','W','G','1'};
            send_bench_reply(reply,4,sizeof(reply));
        }
    } else if (command[0]=='V' && strlen(command)==3u &&
               command[1]>='0' && command[1]<='9' && command[2]>='0' && command[2]<='9' &&
               Pwm_BridgeIsOff() && !WindingBus_Active()) {
        unsigned index=10u*(unsigned)(command[1]-'0')+(unsigned)(command[2]-'0');
        uint8_t reply[64];
        size_t n=WindingBus_Result(index,reply,sizeof(reply));
        send_bench_reply(reply,n,sizeof(reply));
#endif
    } else if ((sweep_stage==SWEEP_FINISHED || sweep_stage==SWEEP_ABORTED) && Pwm_BridgeIsOff() &&
               (command[0]=='M' || command[0]=='R' || command[0]=='C' || command[0]=='E')) {
        if (strlen(command)!=3u || command[1]<'0' || command[1]>'9' ||
            command[2]<'0' || command[2]>'9') return;
        unsigned index=10u*(unsigned)(command[1]-'0')+(unsigned)(command[2]-'0');
        uint8_t reply[64];
#ifdef M3508_AXIS_PROBE
        if (command[0]=='C' && index==32u) {
            size_t n=CurrentSweep_AxisCalibration(&motor.current_sensing,reply,sizeof(reply));
            send_bench_reply(reply,n,sizeof(reply));
            return;
        }
#endif
        size_t n=CurrentSweep_BenchResult(command[0],index,reply,sizeof(reply));
        send_bench_reply(reply,n,sizeof(reply));
#else
    } else if (sweep_stage==SWEEP_FINISHED && command[0]=='B') {
        bool sequential=!strcmp(command,"BIN");
        unsigned index=next_bin;
        if (!sequential) {
            if (strlen(command)!=3u || command[1]<'0' || command[1]>'9' ||
                command[2]<'0' || command[2]>'9') return;
            index=10u*(unsigned)(command[1]-'0')+(unsigned)(command[2]-'0');
        }
        uint8_t reply[64];
        size_t n=CurrentSweep_Bin(index,reply,sizeof(reply));
        if (n && n<=sizeof(reply) && Uart_TryWrite(reply,(uint16_t)n)==PLATFORM_OK && sequential)
            ++next_bin;
#endif
    }
}

static void sweep_medium(void)
{
    if (sweep_stage!=SWEEP_RUNNING) return;
    uint32_t now=Board_NowTicks();
    if (!App_CanContinueControl() || now-sweep_keep_tick>=timing.tick_hz/5u) {
        end_sweep(false);
        return;
    }
    /* Independent of the ADC IRQ, so a live host cannot keep stale duty on. A
     * preempting fresh ADC sample may have a timestamp later than a cached now. */
    uint32_t last_sample=sweep_sample_tick;
    now=Board_NowTicks();
    if (now-last_sample>=timing.tick_hz/200u || now-sweep_start_tick>=sweep_limit_ticks) {
        App_LatchFault(APP_FAULT_TIMEOUT,PLATFORM_TIMEOUT);end_sweep(false);return;
    }
    if (!gate_status_fresh()) { App_LatchFault(APP_FAULT_GATE,2);end_sweep(false);return; }
    uint32_t key=Board_EnterCritical();
    /* The final ADC frame can finish the sweep while the medium task is running. */
    if (sweep_stage!=SWEEP_RUNNING || !App_CanContinueControl()) {
        Board_ExitCritical(key);
        return;
    }
    uint32_t prepare_tick=sweep_start_tick;
#ifdef M3508_AXIS_PROBE
    now=Board_NowTicks();
    if (placement_coast) {
        if (now-placement_release_tick<(timing.tick_hz/1000u)*AXIS_PLACEMENT_COAST_MS) {
            Board_ExitCritical(key);
            return;
        }
        placement_coast=false;
        prepare_start_tick=now;
    }
    prepare_tick=prepare_start_tick;
#endif
    if (!App_OutputsEnabled() && now-prepare_tick>=timing.tick_hz/5u) {
        Board_ExitCritical(key);
        App_LatchFault(APP_FAULT_TIMEOUT,PLATFORM_TIMEOUT);end_sweep(false);return;
    }
    PlatformStatus_t status=PLATFORM_OK;
    if (!App_OutputsEnabled()) status=Pwm_Prepare();
    Board_ExitCritical(key);
    if (status!=PLATFORM_OK && status!=PLATFORM_BUSY) {
        App_LatchFault(APP_FAULT_PWM,status);
        end_sweep(false);
    }
}

static void sweep_frame(const CurrentADCData_t *raw,const AdcFrame_t *frame)
{
    PhaseCurrent_t current;
    CurrentStatus_t status;
#ifdef SWEEP_CENTERED_CURRENT
    float trip=motor.current_sensing.config.phase_trip_a;
#ifndef M3508_RESISTANCE
    if (sweep_stage==SWEEP_RUNNING) trip=fminf(trip,1.5f);
#endif
    status=CurrentSensing_UpdateCentered(&motor.current_sensing,raw,frame->early_w_counts,
                                         frame->late_u_counts,trip,&current);
    if (status==CURRENT_OVER_LIMIT) {
        diagnostic.current_valid=false;
        App_LatchFault(APP_FAULT_CONTROL,MC_CURRENT_LIMIT);
        return;
    }
#else
#if BOARD_SELECT_CURRENT_PAIR
    if (Pwm_OutputsReady())
        status=CurrentSensing_UpdatePair(&motor.current_sensing,raw,frame->current_pair_vw?0u:1u,&current);
    else
#endif
        status=CurrentSensing_Update(&motor.current_sensing,raw,&current);
#endif
    diagnostic.current_valid=status==CURRENT_OK;
    if (status!=CURRENT_OK) { App_LatchFault(APP_FAULT_ADC,status);return; }
    diagnostic.current_a=current;
    sweep_sample_tick=Board_NowTicks();
#ifdef M3508_ADC_AUDIT
    if (sweep_stage==SWEEP_FRESH && App_GetState()==APP_IDLE && Pwm_BridgeIsOff())
        AdcAudit_OffFrame(frame);
#endif
#ifndef SWEEP_CENTERED_CURRENT
    if (!Protection_CheckPhaseCurrent(current,motor.current_sensing.config.phase_trip_a) ||
        (sweep_stage==SWEEP_RUNNING && !Protection_CheckPhaseCurrent(current,1.5f))) {
        App_LatchFault(APP_FAULT_CONTROL,MC_CURRENT_LIMIT);return;
    }
#endif
    if (sweep_stage!=SWEEP_RUNNING || !App_CanContinueControl() || !Pwm_OutputsReady()) return;
    if (sweep_sample_tick-sweep_keep_tick>=timing.tick_hz/5u) { end_sweep(false);return; }
    App_ConfirmOutputsReady();
    PwmCommand_t duty;
#ifdef M3508_BENCH
#ifdef M3508_AXIS_PROBE
    SweepStep_t step;
    if (placement_field) {
        step=AxisPlacement_Step(current,frame,&duty);
        if (step==SWEEP_COMPLETE) {
            Pwm_Disable();
            App_ConfirmOutputsDisabled();
            placement_release_tick=Board_NowTicks();
            placement_coast=true;
            placement_field=false;
            return;
        }
    } else {
        step=CurrentSweep_Step(current,frame,&duty);
    }
#else
    SweepStep_t step=CurrentSweep_Step(current,frame,&duty);
#endif
#else
    SweepStep_t step=CurrentSweep_Step(current,frame->bus_voltage_v,frame->reference_tick,
                                       frame->next_latch_tick,&duty);
#endif
    if (step==SWEEP_VOLTAGE_INVALID) App_LatchFault(APP_FAULT_CONTROL,MC_PHASE_VOLTAGE_INVALID);
    if (step==SWEEP_INVALID) App_LatchFault(APP_FAULT_CONTROL,MC_MATH_ERROR);
    if (step!=SWEEP_DRIVE) { end_sweep(step==SWEEP_COMPLETE);return; }
    PlatformStatus_t committed=Pwm_Commit(&duty);
    if (committed!=PLATFORM_OK) { App_LatchFault(APP_FAULT_PWM,committed);end_sweep(false); }
}
#endif

#if defined(UART_JOG) || defined(COMMISSION_ADC) || defined(CURRENT_SWEEP)
static void dispatch_test_command(const char *line)
{
#if defined(COMMISSION_ADC) || defined(CURRENT_SWEEP)
    if (!strcmp(line,"ADC")) { report_adc(); return; }
#endif
#ifdef SWEEP_CENTERED_CURRENT
    if (!strcmp(line,"CUR")) {
        if (fault_flags && Pwm_BridgeIsOff())
            (void)test_reply((const uint8_t *)&centered_fault,sizeof(centered_fault));
        return;
    }
#endif
#ifdef COMMISSION_ADC
    if (!strcmp(line,"PAD")) { report_wpads(); return; }
#endif
#ifdef CURRENT_SWEEP
    sweep_request(line);
#elif defined(UART_JOG)
    jog_request(line);
#endif
}

static void poll_test_commands(void)
{
    const char *uart_line=Uart_ReadTestCommand();
    if (uart_line) dispatch_test_command(uart_line);
#ifdef SWEEP_SWD
    uint32_t request=g_sweep_swd_mailbox.request_seq;
    if (request==g_sweep_swd_mailbox.ack_seq) return;
    __DMB();
    char command[sizeof(g_sweep_swd_mailbox.command)];
    for (unsigned i=0;i<sizeof(command);++i) command[i]=g_sweep_swd_mailbox.command[i];
    g_sweep_swd_mailbox.response_len=0;
    if (request && memchr(command,'\0',sizeof(command))) {
        swd_dispatching=true;
        dispatch_test_command(command);
        swd_dispatching=false;
    }
    __DMB();
    g_sweep_swd_mailbox.ack_seq=request;
#endif
}
#endif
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
#ifdef UART_JOG
    jog_active=false;
#endif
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
#if defined(COMMISSION_ADC) || defined(CURRENT_SWEEP)
    return true;
#endif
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
#ifdef COMMISSION_ADC
    /* The commissioning build never consumes a torque command or calls
     * Pwm_Prepare, even if another producer attempts to queue a start. */
    return;
#elif defined(CURRENT_SWEEP)
    sweep_medium();
    return;
#endif
    if(!initialized || !samples_started)return;
    uint32_t start=Board_NowTicks();
#ifdef UART_JOG
    if (jog_active && (Board_NowMs()-jog_start_ms>=1200u ||
        (diagnostic.electrical_angle_valid && fabsf(diagnostic.speed_rad_s)>12.0f))) {
        App_RequestStop();
    }
#endif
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
#ifdef M3508_WINDING
    const bool winding_bus_ok = sweep_stage!=SWEEP_RUNNING || CurrentSweep_CheckWindingBus(frame);
#endif
    if (!frame->bus_valid || !isfinite(frame->bus_voltage_v) ||
        !Protection_CheckBusVoltage(frame->bus_voltage_v,SYSTEM_BUS_MIN_V,SYSTEM_BUS_MAX_V)) {
        App_LatchFault(APP_FAULT_BUS,0);return;
    }
#ifdef M3508_WINDING
    if (!winding_bus_ok) {App_LatchFault(APP_FAULT_CONTROL,MC_PHASE_VOLTAGE_INVALID);return;}
#endif
#ifdef M3508_AXIS_PROBE
    if (sweep_stage==SWEEP_RUNNING && placement_coast && Pwm_BridgeIsOff())
        AxisCoast_Sample(frame,placement_release_tick);
#endif
    CurrentADCData_t raw={.valid_channel_mask=frame->valid_rank_mask>>1,.sequence=frame->frame_seq,
                          .sampling_window_valid=true};
    for (unsigned i=0;i<3;i++) raw.counts[i]=frame->raw[i+1];
    if (App_GetState()==APP_CALIBRATING) {
        bool done=false;
        CurrentStatus_t status=CURRENT_INVALID_FRAME;
        if (Pwm_BridgeIsOff()) {
#ifdef SWEEP_CENTERED_CURRENT
            status=CurrentSensing_AccumulateCenteredCalibration(&motor.current_sensing,&raw,
                                                         frame->early_w_counts,frame->late_u_counts,&done);
#else
            status=CurrentSensing_AccumulateCalibration(&motor.current_sensing,&raw,&done);
#endif
        }
        if(status!=CURRENT_OK)App_LatchFault(APP_FAULT_ADC,status);
        else if(done)App_CalibrationComplete();
        return;
    }
#ifdef COMMISSION_ADC
    return;
#elif defined(CURRENT_SWEEP)
    sweep_frame(&raw,frame);
    return;
#endif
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
#if defined(COMMISSION_ADC) || defined(CURRENT_SWEEP)
    if (frame->carrier_complete) return;
#ifdef M3508_WINDING
    if (WindingBus_Active()) WindingBus_Frame(frame);
#endif
    AppState_t previous=App_GetState();
    latest_sample.sequence=frame->frame_seq;
    memcpy(latest_sample.raw,frame->raw,sizeof(latest_sample.raw));
    latest_bus_v=frame->bus_voltage_v;
    latest_flags=0x40u | frame->valid_rank_mask |
                 (frame->sampling_window_valid?0x10u:0u) | (frame->bus_valid?0x20u:0u);
    if (!first_flags && previous==APP_CALIBRATING) {
        first_sample=latest_sample;
        first_flags=latest_flags;
    }
    process_frame(frame);
    if (!fault_flags && previous!=APP_FAULT && App_GetState()==APP_FAULT) {
        fault_sample=latest_sample;
        fault_flags=latest_flags;
#ifdef SWEEP_CENTERED_CURRENT
        capture_centered_fault(frame);
#endif
    }
#ifdef CURRENT_SWEEP
    if (sweep_stage==SWEEP_RUNNING && !App_CanContinueControl()) end_sweep(false);
#endif
    return;
#endif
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
        Adc_CalibrateHardware()!=PLATFORM_OK) return false;
#ifdef COMMISSION_ADC
    w_pads_valid=Commission_ReadWPads(w_pads);
#endif
    if (Board_ClearEmergency()!=PLATFORM_OK) return false;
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
    if (configured!=PLATFORM_OK ||
#if defined(COMMISSION_ADC) || defined(CURRENT_SWEEP)
        CurrentSensing_Init(&motor.current_sensing,&config.sampling)!=CURRENT_OK ||
#else
        MotorSupervisor_Init(&motor,&config,ProjectConfig_FailurePolicy(timing.tick_hz,config.protection.loss_s))!=MC_OK ||
        Can_Init(CanProtocol_CommandId(SYSTEM_CAN_NODE_ID),CAN_PROTOCOL_SERVICE_ID)!=PLATFORM_OK ||
#endif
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
#if defined(UART_JOG) || defined(COMMISSION_ADC) || defined(CURRENT_SWEEP)
    poll_test_commands();
#endif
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
    /* COMMISSION_ADC does not start FDCAN. Keep UART solely request/response
     * and leave the ADC/timer running after a fault with bridge outputs off. */
#if defined(COMMISSION_ADC) || defined(CURRENT_SWEEP)
    Board_SetLed(App_GetState()==APP_FAULT?((now/100u)%2u!=0):App_GetState()==APP_IDLE);
    return;
#endif
    for (unsigned i=0;i<4;i++) {
        CanFrame_t frame;CanRequest_t request;
        if (Can_TryRead(&frame)!=PLATFORM_OK) break;
        CanCommandStatus_t status=CanProtocol_Decode(&frame,SYSTEM_CAN_NODE_ID,MOTOR_CURRENT_LIMIT_A,&request);
        if (status==CAN_COMMAND_NOT_FOR_US) continue;
#ifdef UART_JOG
        if (jog_active && status==CAN_COMMAND_OK && request.kind!=CAN_REQUEST_STOP) continue;
#endif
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
