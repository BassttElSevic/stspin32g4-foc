#include "system.h"
#include "app.h"
#include "control_tasks.h"
#include "gate_driver.h"
#include "motor_3508_config.h"
#include "pwm_driver.h"
#include "system_config.h"
#include "uart_driver.h"
#include <string.h>

enum { UNAVAILABLE, READY, PRECHARGE, ALIGN, RAMP, COMPLETE, STOPPED_BY_HOST, FAULT };
enum { OK, SETUP_ERROR, GATE_ERROR, BUS_ERROR, HEARTBEAT_LOST, OUTPUT_ERROR, HOST_STOP, TIMEOUT };
enum { HEARTBEAT_MS=200, PRECHARGE_LIMIT_MS=80, ALIGN_MS=160, RAMP_MS=1000,
       HOLD_MS=650, RUN_LIMIT_MS=1900, FIRST_STEP_MS=60, LAST_STEP_MS=8 };

/* U+ V-, U+ W-, V+ W-, V+ U-, W+ U-, W+ V-. */
static const uint8_t pairs[][2]={{0,1},{0,2},{1,2},{1,0},{2,0},{2,1}};
static BoardTiming_t timing;
static volatile float bus_v;
static volatile uint32_t bus_tick;
static volatile bool bus_sample_ok, sampling_started, gate_failed, scheduler_overrun;
static volatile uint8_t mode,reason,sector=UINT8_MAX;
static volatile bool start_requested,run_used;
static volatile uint32_t keep_ms,commutations;
static uint32_t run_ms,stage_ms,next_step_ms;
static volatile uint32_t step_ms;
static uint8_t queued_sector;
static bool awaiting_sector;
static volatile bool setup_ok;

static bool active(void)
{
    return mode>=PRECHARGE && mode<=RAMP;
}

static bool gate_fresh(void)
{
    return Gate_StatusFreshAt(Board_NowTicks(),timing.tick_hz/20u);
}

static bool bus_safe(void)
{
    uint32_t key=Board_EnterCritical();
    bool safe=bus_sample_ok && Board_NowTicks()-bus_tick<timing.tick_hz/200u &&
              bus_v>=18.0f && bus_v<=SYSTEM_BUS_MAX_V;
    Board_ExitCritical(key);
    return safe;
}

static void capture_bus(const AdcFrame_t *frame,void *context)
{
    (void)context;
    if (frame->carrier_complete) return;
    bus_v=frame->bus_voltage_v;
    bus_tick=frame->irq_tick;
    bus_sample_ok=frame->bus_valid && frame->sampling_window_valid;
}

static void finish(uint8_t next_mode,uint8_t cause)
{
    uint32_t key=Board_EnterCritical();
    Pwm_Disable();
    start_requested=false;
    awaiting_sector=false;
    sector=UINT8_MAX;
    step_ms=0;
    reason=cause;
    mode=next_mode;
    Board_ExitCritical(key);
}

static void queue_sector(uint8_t index,uint16_t duty)
{
    if (Pwm_SixStepSelect(pairs[index][0],pairs[index][1],duty)!=PLATFORM_OK) {
        finish(FAULT,OUTPUT_ERROR);
        return;
    }
    queued_sector=index;
    sector=UINT8_MAX;
    awaiting_sector=true;
}

bool ControlTasks_ServiceObserver(void) { return true; }
bool ControlTasks_Active(void) { return active(); }
void ControlTasks_Overrun(void)
{
    Board_EmergencyDisable();
    scheduler_overrun=true;
}

void ControlTasks_RunMedium(void)
{
    if (!setup_ok || mode==FAULT) return;
    if (scheduler_overrun) { finish(FAULT,TIMEOUT); return; }
    if (gate_failed || (sampling_started && Pwm_IsHardwareFaultActive())) {
        finish(FAULT,GATE_ERROR);
        return;
    }
    if (Pwm_HasTimingFault()) {
        finish(FAULT,OUTPUT_ERROR);
        return;
    }
    uint32_t now=Board_NowMs();
    bool gate_ok=sampling_started && gate_fresh();
    bool bus_ok=bus_safe();
    if (mode==UNAVAILABLE || mode==READY) {
        mode=gate_ok && bus_ok && Pwm_BridgeIsOff()?READY:UNAVAILABLE;
        if (mode==READY && start_requested && !run_used) {
            run_used=true;
            run_ms=now;
            mode=PRECHARGE;
        }
        start_requested=false;
    }
    if (!active()) return;
    if (!gate_ok) { finish(FAULT,GATE_ERROR); return; }
    if (!bus_ok) { finish(FAULT,BUS_ERROR); return; }
    if (now-keep_ms>=HEARTBEAT_MS) { finish(FAULT,HEARTBEAT_LOST); return; }
    if (now-run_ms>=RUN_LIMIT_MS) { finish(FAULT,TIMEOUT); return; }

    if (mode==PRECHARGE) {
        PlatformStatus_t status=Pwm_Prepare();
        if (status==PLATFORM_BUSY && now-run_ms<PRECHARGE_LIMIT_MS) return;
        if (status!=PLATFORM_OK) { finish(FAULT,OUTPUT_ERROR); return; }
        stage_ms=now;
        mode=ALIGN;
        queue_sector(0,PWM_SIX_STEP_MIN_DUTY);
        return;
    }

    if (awaiting_sector && Pwm_SixStepIsActive()) {
        sector=queued_sector;
        awaiting_sector=false;
        if (mode==RAMP) ++commutations;
    }
    if (mode==ALIGN) {
        if (now-stage_ms<ALIGN_MS) return;
        if (awaiting_sector) { finish(FAULT,OUTPUT_ERROR); return; }
        stage_ms=next_step_ms=now;
        mode=RAMP;
    }

    uint32_t elapsed=now-stage_ms;
    if (elapsed>=RAMP_MS+HOLD_MS) { finish(COMPLETE,OK); return; }
    if ((int32_t)(now-next_step_ms)<0) return;
    if (awaiting_sector || !Pwm_SixStepIsActive()) { finish(FAULT,OUTPUT_ERROR); return; }
    uint32_t ramp=elapsed<RAMP_MS?elapsed:RAMP_MS;
    step_ms=FIRST_STEP_MS-(FIRST_STEP_MS-LAST_STEP_MS)*ramp/RAMP_MS;
    uint16_t duty=34u+(PWM_SIX_STEP_MAX_DUTY-34u)*ramp/RAMP_MS;
    next_step_ms=now+step_ms;
    queue_sector((uint8_t)((sector+1u)%6u),duty);
}

static void report(void)
{
    uint8_t reply[20]={'S','I','X','1'};
    uint32_t key=Board_EnterCritical();
    reply[4]=mode;
    reply[5]=reason;
    reply[6]=Pwm_SixStepIsActive()?sector:UINT8_MAX;
    reply[7]=(gate_fresh()?1u:0u)|(Pwm_BridgeIsOff()?0u:2u)|
             (bus_safe()?4u:0u)|(run_used?8u:0u);
    float voltage=bus_v;
    float output_rpm=step_ms?60000.0f/(6.0f*MOTOR_POLE_PAIRS*MOTOR_GEAR_RATIO*step_ms):0.0f;
    uint32_t count=commutations;
    Board_ExitCritical(key);
    memcpy(reply+8,&voltage,4);
    memcpy(reply+12,&output_rpm,4);
    memcpy(reply+16,&count,4);
    (void)Uart_TryWrite(reply,sizeof(reply));
}

bool System_Init(void)
{
    Board_EmergencyDisable();
    MotorControlConfig_t config;
    TimingStatus_t status;
    setup_ok=ProjectConfig_Configure(&timing,&config,&status)==PLATFORM_OK &&
             Adc_Subscribe(capture_bus,NULL)==PLATFORM_OK && Gate_BeginInit()==PLATFORM_OK;
    if (!setup_ok) finish(FAULT,SETUP_ERROR);
    return true; /* Leave the UART available to report a setup failure. */
}

void App_Poll(void)
{
    static uint32_t last_gate_ms;
    uint32_t now=Board_NowMs();
    if (setup_ok && !gate_failed && now!=last_gate_ms) {
        last_gate_ms=now;
        PlatformStatus_t gate=Gate_Poll(now);
        if (gate==PLATFORM_IO_ERROR) gate_failed=true;
        if (gate==PLATFORM_OK && !sampling_started && mode!=FAULT) {
            if (Adc_CalibrateHardware()==PLATFORM_OK && Board_ClearEmergency()==PLATFORM_OK &&
                Pwm_StartTimebase()==PLATFORM_OK && Adc_Start()==PLATFORM_OK) sampling_started=true;
            else finish(FAULT,SETUP_ERROR);
        }
    }

    const char *command=Uart_ReadTestCommand();
    if (command) {
        if (!strcmp(command,"?")) report();
        else {
            uint32_t key=Board_EnterCritical();
            if (!strcmp(command,"STOP")) {
                if (active()) finish(STOPPED_BY_HOST,HOST_STOP);
                start_requested=false;
            } else if (!strcmp(command,"SIX") && mode==READY && !run_used) {
                keep_ms=Board_NowMs();
                start_requested=true;
            } else if (!strcmp(command,"KEEP") && active() && Board_NowMs()-keep_ms<HEARTBEAT_MS) {
                keep_ms=Board_NowMs();
            }
            Board_ExitCritical(key);
        }
    }
    Board_SetLed(mode==FAULT?(now/100u)%2u:(mode==READY || active()));
}
