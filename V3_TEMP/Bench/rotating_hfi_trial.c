#include "rotating_hfi_trial.h"
#include "start_hfi.h"
#include "hfi_startup.h"
#include "rotating_hfi_config.h"
#include "app.h"
#include "pwm_driver.h"
#include <math.h>
#ifdef HFI_FW_TRIAL
#include "hfi_trial_config.h"
volatile uint32_t rotating_hfi_reversal_stage;
static uint32_t shared_run_start_ms;
static uint32_t plateau_start_ms;
static volatile struct {float speed_rpm,reference_rpm,id_a,iq_a;} rotating_hfi_fw;
#endif
/* SWD one-shot: 1 acquires at zero torque, 2 acquires then commutates.
   Both runs expire locally. No command is retained across reset. */
volatile uint32_t rotating_hfi_request;
volatile struct {
    uint32_t state,kind,start_ms,stop_ms,off_rows;
    float zero[3],scale;
    struct {uint32_t tick;uint16_t u,v,w,n;} row[112];
} rotating_hfi_trial;
#ifdef HFI_FW_TRIAL
bool RotatingHfiTrial_PublishRun(const ControlPlan_t *plan)
{
    if(rotating_hfi_trial.state!=1 || rotating_hfi_trial.kind!=RHFI_TRIAL_SHARED_RUN ||
       plan->phase!=MC_RUN)return true;
    const float to_rpm=9.549296586f;
    rotating_hfi_fw=(typeof(rotating_hfi_fw)){
        plan->mechanical_speed_rad_s*to_rpm,plan->speed_reference_rad_s*to_rpm,
        plan->reference.reference_a.d,plan->reference.reference_a.q};
    return fabsf(rotating_hfi_fw.speed_rpm)<=FW_TRIAL_MAX_RPM;
}

static bool at_trial_speed(float target_rpm)
{
    const uint32_t key=Board_EnterControlCritical();
    const bool reached=fabsf(rotating_hfi_fw.reference_rpm-target_rpm)<1.0f &&
        fabsf(rotating_hfi_fw.speed_rpm-target_rpm)<=FW_TRIAL_PLATFORM_TOLERANCE_RPM;
    Board_ExitControlCritical(key);
    return reached;
}
#endif
volatile struct {
    uint32_t count;
    struct {uint32_t tick;int16_t va,vb,ia,ib;uint16_t theta,valid;} rows[96];
} rotating_hfi_witness;
static struct {unsigned n,valid;float va,vb,ia,ib,angle;uint32_t tick;} avg;
static volatile bool speed_trial_over_limit;
static unsigned high_emf_windows;
static unsigned speed_trial_reference_rpm;
/* The HFI startup supplies only carrier-derived feedback and accepts an
 * external current reference. All experiment control and context live here. */
static PIDController_t fixture_position;
static HfiStartup fixture_launch;
static bool fixture_started,fixture_speed_entered;
static const HfiStartupConfig fixture_launch_config={
    .initial_a=RHFI_ADAPT_INITIAL_A,.hold_s=RHFI_ADAPT_INITIAL_HOLD_S,
    .ramp_a_per_s=RHFI_ADAPT_RAMP_A_PER_S,.limit_a=RHFI_ADAPT_LIMIT_A,
    .limit_hold_s=RHFI_ADAPT_LIMIT_HOLD_S,.timeout_s=RHFI_ADAPT_TIMEOUT_S,
    .confirmation_s=RHFI_ADAPT_CONFIRM_S
};
volatile struct {unsigned result;float age_s,iq_a,speed_rpm;} rotating_hfi_startup;

static bool external_reference_test(unsigned kind)
{
    return kind==RHFI_TRIAL_POSITION_HOLD || kind==RHFI_TRIAL_SPEED_HFI_ONLY ||
           kind==RHFI_TRIAL_LOADED_HFI || kind==RHFI_TRIAL_ADAPTIVE_HFI;
}

MotorStatus_t RotatingHfiTrial_Control(SpeedController_t *speed,const MotorControlConfig_t *c,
                                       const MotorCommand_t *cmd,float iq_measured,float dt)
{
    unsigned kind=rotating_hfi_trial.kind;
    HfiFixtureFeedback_t h;
    if(rotating_hfi_trial.state!=1 || !external_reference_test(kind))return MC_OK;
    uint32_t key=Board_EnterControlCritical();
    bool tracking=StartHfi_ReadFixture(&h);
    Board_ExitControlCritical(key);
    if(!tracking)return MC_OK;

    if(!fixture_started){
        SpeedController_Reset(speed,0);
        if(kind==RHFI_TRIAL_POSITION_HOLD){
            const PIDConfig_t cfg={
                .pi={.kp=RHFI_HOLD_KP_A_PER_RAD,.ki_per_s=RHFI_HOLD_KI_A_PER_RAD_S,.dt_s=0.001f,
                     .output_min=-RHFI_HOLD_IQ_A,.output_max=RHFI_HOLD_IQ_A},
                .kd_s=RHFI_HOLD_KD_A_S_PER_RAD,.derivative_filter_tau_s=RHFI_HOLD_D_FILTER_S};
            if(!PID_Init(&fixture_position,&cfg))return MC_BAD_CONFIG;
            PID_Reset(&fixture_position,0,0);
        }
        fixture_started=true;
    }

    float iq=cmd->iq_a;
    const float mechanical_speed=h.speed_e_rad_s/c->motor.pole_pairs;
    const float run_limit=cmd->mode==MOTOR_SPEED?c->motor.maximum_current_a:RHFI_MAX_IQ_A;
    float limit=run_limit;
    if(kind==RHFI_TRIAL_POSITION_HOLD){
        const float displacement=Math_SignedArc(h.angle_rad-h.initial_angle_rad)/c->motor.pole_pairs;
        iq=PID_Update(&fixture_position,0,displacement,dt);
    }else if(kind==RHFI_TRIAL_ADAPTIVE_HFI && cmd->mode==MOTOR_SPEED && !fixture_speed_entered){
        if(!HfiStartup_ConfigValid(&fixture_launch_config) ||
           !(hypotf(RHFI_TRACK_BIAS_A,fixture_launch_config.limit_a) <
             fminf(c->protection.phase_trip_a,c->sampling.phase_trip_a)))return MC_BAD_CONFIG;
        const float age=h.window_period_s*h.windows;
        const float direction=copysignf(1.0f,cmd->speed_rad_s);
        bool motion=direction*mechanical_speed>=RHFI_ADAPT_MIN_RPM*0.10471975512f &&
            h.motion_window && h.window_period_s*(h.windows-h.motion_window)<=RHFI_ADAPT_EMF_MAX_AGE_S;
        HfiStartupStatus status=HfiStartup_Step(&fixture_launch,&fixture_launch_config,age,dt,h.angle_valid,motion);
        iq=direction*fixture_launch.current_a;
        if(status==HFI_STARTING)limit=fixture_launch_config.limit_a;
        else{
            rotating_hfi_startup=(typeof(rotating_hfi_startup)){status,age,iq,mechanical_speed*9.549296586f};
            if(status==HFI_START_TIMEOUT)return MC_OBSERVER_NOT_CONVERGED;
            fixture_speed_entered=true;
            SpeedController_TrackAppliedOutput(speed,Math_Clamp(h.reference_a.q,-run_limit,run_limit));
            iq=SpeedController_Step(speed,cmd->speed_rad_s,mechanical_speed,iq_measured,dt);
        }
    }else if(cmd->mode==MOTOR_SPEED){
        if(!fixture_speed_entered && fabsf(cmd->speed_rad_s)>0 &&
           h.window_period_s*h.windows<RHFI_SPEED_START_MAX_S)
            iq=copysignf(cmd->id_a>0?RHFI_LOAD_START_IQ_A:RHFI_SPEED_START_IQ_A,cmd->speed_rad_s);
        else{
            fixture_speed_entered=true;
            iq=SpeedController_Step(speed,cmd->speed_rad_s,mechanical_speed,iq_measured,dt);
        }
    }
    if(!isfinite(iq))return MC_MATH_ERROR;
    DQ_t reference={Math_Clamp(cmd->id_a,-RHFI_TRACK_BIAS_A,RHFI_TRACK_BIAS_A),Math_Clamp(iq,-limit,limit)};
    key=Board_EnterControlCritical();
    StartHfi_SetFixtureReference(reference);
    Board_ExitControlCritical(key);
    SpeedController_TrackAppliedOutput(speed,reference.q);
    return MC_OK;
}
bool RotatingHfiTrial_CaptureProbe(void){return rotating_hfi_trial.state==1 && rotating_hfi_trial.kind==1;}
static void check_free_shaft_speed(uint32_t tick)
{
    AlphaBeta_t emf;
    if(rotating_hfi_trial.kind<2u || rotating_hfi_trial.kind>RHFI_TRIAL_LAST ||
       !StartHfi_ReadEmf(tick,&emf))return;
    const float limit=rotating_hfi_trial.kind==RHFI_TRIAL_POSITION_HOLD?.27f:.80f;
    high_emf_windows=emf.alpha*emf.alpha+emf.beta*emf.beta>limit*limit?high_emf_windows+1u:0u;
    if(high_emf_windows>=2u)speed_trial_over_limit=true;
}
volatile struct {uint32_t windows,quiet_windows,blocks;float rms_v,noise_v;} rotating_hfi_quiet;
static struct {unsigned count; float u,v,m2;} quiet_window;

static void observe_rest(AlphaBeta_t volts)
{
    ++quiet_window.count;
    float du=volts.alpha-quiet_window.u, dv=volts.beta-quiet_window.v;
    quiet_window.u+=du/quiet_window.count;
    quiet_window.v+=dv/quiet_window.count;
    quiet_window.m2+=du*(volts.alpha-quiet_window.u)+dv*(volts.beta-quiet_window.v);
    if(quiet_window.count<192u)return;
    float rms=sqrtf(fmaxf(0.0f,quiet_window.m2/quiet_window.count));
    rotating_hfi_quiet.rms_v=rms;
    ++rotating_hfi_quiet.windows;
    if(rotating_hfi_trial.state==0){
        if(rotating_hfi_quiet.blocks==0 || rms<rotating_hfi_quiet.noise_v)
            rotating_hfi_quiet.noise_v=rms;
        ++rotating_hfi_quiet.blocks;
    }
    float threshold=fminf(0.040f,fmaxf(0.012f,2.5f*rotating_hfi_quiet.noise_v));
    if(rms<threshold)++rotating_hfi_quiet.quiet_windows;
    else rotating_hfi_quiet.quiet_windows=0;
    quiet_window=(typeof(quiet_window)){0};
}
void RotatingHfiTrial_DrivenSample(const AdcFrame_t *f,AlphaBeta_t current,float angle)
{
    unsigned index=rotating_hfi_witness.count;
    unsigned slot=index%(sizeof(rotating_hfi_witness.rows)/sizeof(rotating_hfi_witness.rows[0]));
    AdcPhaseInterval v;
    if(Adc_ReadPhaseInterval(f->control_epoch-1u,&v)==PLATFORM_OK && v.scans){
        float k=Board_Timing()->terminal_volts_per_count/v.scans;
        float u=v.phase_sum[0]*k,mid=v.phase_sum[1]*k,w=v.phase_sum[2]*k;
        avg.va+=(2*u-mid-w)/3;avg.vb+=(mid-w)*0.577350269f;
        avg.ia+=current.alpha;avg.ib+=current.beta;++avg.valid;
    }
    check_free_shaft_speed(f->reference_tick);
    if(avg.n==24u){avg.tick=f->reference_tick;avg.angle=Math_WrapNearbyRadians(angle);}
    if(++avg.n<48u)return;
    float k=avg.valid?1000.0f/avg.valid:0;
    rotating_hfi_witness.rows[slot]=(typeof(rotating_hfi_witness.rows[0])){avg.tick,avg.va*k,avg.vb*k,
        avg.ia*k,avg.ib*k,avg.angle*10000.0f,avg.valid};
    rotating_hfi_witness.count=index+1;avg=(typeof(avg)){0};
}
void RotatingHfiTrial_Poll(void)
{
    unsigned request=rotating_hfi_request;
    if(request){
        rotating_hfi_request=0;
        bool kick=request>=100u && request<164u;
        const bool hold=request==RHFI_TRIAL_POSITION_HOLD;
        const bool adaptive=request==RHFI_TRIAL_ADAPTIVE_HFI;
        const bool hfi_only=request==RHFI_TRIAL_SPEED_HFI_ONLY || request==RHFI_TRIAL_LOADED_HFI;
        if(((request>=1 && request<=RHFI_TRIAL_LAST) || kick) && rotating_hfi_trial.state!=1 &&
           rotating_hfi_quiet.quiet_windows>=3u &&
           App_GetState()==APP_IDLE && Pwm_BridgeIsOff()){
            MotorCommand_t cmd={.mode=MOTOR_CURRENT,.id_a=(request==4 || request==5)?RHFI_TRACK_BIAS_A:0.0f,
                .iq_a=request==1?1e-7f:((request&1u)?-RHFI_BENCH_IQ_A:RHFI_BENCH_IQ_A)};
            if(request==6 || hfi_only)cmd=(MotorCommand_t){.mode=MOTOR_SPEED,
                .speed_rad_s=(hfi_only?20.0f:50.0f)*0.10471975512f};
            if(request==RHFI_TRIAL_LOADED_HFI || adaptive)cmd=(MotorCommand_t){.mode=MOTOR_SPEED,
                .id_a=RHFI_TRACK_BIAS_A,.speed_rad_s=150.0f*0.10471975512f};
            if(request>=7 && request<=9)cmd.iq_a=2.0f*(request-6u);
            if(kick || hold)cmd=(MotorCommand_t){.mode=MOTOR_CURRENT,.iq_a=1e-7f};
#ifdef HFI_FW_TRIAL
            if(request==RHFI_TRIAL_SHARED_RUN)cmd=(MotorCommand_t){.mode=MOTOR_SPEED,
                .speed_rad_s=FW_TRIAL_TARGET_RPM*0.10471975512f};
#endif
            uint32_t key=Board_EnterControlCritical();
            if(App_SubmitCommand(&cmd) && App_RequestStartMode(ANGLE_ROTATING_HFI)){
                StartHfi_SetFixture((HfiFixtureInput_t){.external_reference=external_reference_test(request),
                    .pulse=kick,.pulse_angle_rad=kick?(request-100u)*0.09817477f:0});
                fixture_started=fixture_speed_entered=false;
                fixture_launch=(HfiStartup){0};
                rotating_hfi_startup=(typeof(rotating_hfi_startup)){0};
#ifdef HFI_FW_TRIAL
                if(request==RHFI_TRIAL_SHARED_RUN){
                    /* The selected startup hands off through the common supervisor. */
                    rotating_hfi_reversal_stage=0;
                    rotating_hfi_fw=(typeof(rotating_hfi_fw)){0};
                    shared_run_start_ms=0;
                    plateau_start_ms=0;
                }
#endif
                avg=(typeof(avg)){0};rotating_hfi_witness.count=0;
                high_emf_windows=0;speed_trial_over_limit=false;
                speed_trial_reference_rpm=50u;
                quiet_window=(typeof(quiet_window)){0};
                rotating_hfi_quiet.quiet_windows=0;
                rotating_hfi_trial.kind=request;rotating_hfi_trial.off_rows=0;
                rotating_hfi_trial.start_ms=Board_NowMs();rotating_hfi_trial.state=1;
            }
            Board_ExitControlCritical(key);
        }
    }
    if(rotating_hfi_trial.state==1){
        unsigned age=Board_NowMs()-rotating_hfi_trial.start_ms;
        unsigned kind=rotating_hfi_trial.kind;
        /* Give HSO time to settle at 50 rpm, then descend to 20 rpm in 5 rpm steps. */
        if(kind==6 && age>=1450u && speed_trial_reference_rpm>20u && App_GetState()==APP_ACTIVE){
            unsigned steps=(age-1450u)/150u;
            unsigned target_rpm=steps<6u?50u-5u*steps:20u;
            if(target_rpm!=speed_trial_reference_rpm){
                MotorCommand_t speed={.mode=MOTOR_SPEED,.speed_rad_s=target_rpm*0.10471975512f};
                if(App_SubmitCommand(&speed))speed_trial_reference_rpm=target_rpm;
            }
        }
        unsigned limit=225u+RHFI_BENCH_DRIVE_MS;
        if(kind>=2 && kind<=5)limit=350u;
        if(kind==4)limit=715u;
        if(kind==6 || kind==RHFI_TRIAL_SPEED_HFI_ONLY ||
           kind==RHFI_TRIAL_LOADED_HFI || kind==RHFI_TRIAL_ADAPTIVE_HFI)limit=6265u;
        if(kind>=7 && kind<=9)limit=271u;
        if(kind==RHFI_TRIAL_POSITION_HOLD)limit=RHFI_HOLD_TEST_MS;
        if(kind>=100)limit=95u;
#ifdef HFI_FW_TRIAL
        if(kind==RHFI_TRIAL_SHARED_RUN){
            limit=FW_TRIAL_START_MAX_MS;
            if(App_GetState()==APP_ACTIVE && rotating_hfi_record.carrier_off_tick){
                const uint32_t now=rotating_hfi_trial.start_ms+age;
                if(!shared_run_start_ms)shared_run_start_ms=now;
                limit=shared_run_start_ms-rotating_hfi_trial.start_ms+FW_TRIAL_RUN_MS;
                const float target=(rotating_hfi_reversal_stage&1u)?-FW_TRIAL_TARGET_RPM:FW_TRIAL_TARGET_RPM;
                if(!at_trial_speed(target))plateau_start_ms=0;
                else if(!plateau_start_ms)plateau_start_ms=now;
                else if(age<limit && now-plateau_start_ms>=FW_TRIAL_PLATEAU_MS){
                    MotorCommand_t cmd={.mode=MOTOR_SPEED,.speed_rad_s=-target*0.10471975512f};
                    if(App_SubmitCommand(&cmd)){
                        ++rotating_hfi_reversal_stage;
                        plateau_start_ms=0;
                    }
                }
            }
        }
#endif
        if(App_GetState()==APP_FAULT || age>limit || speed_trial_over_limit ||
           (kind==1 && age>30 && rotating_hfi_record.polarized)){
            App_RequestStop();rotating_hfi_record.stop_tick=Board_NowTicks();
            rotating_hfi_trial.stop_ms=Board_NowMs();rotating_hfi_trial.state=2;
        }
    }
}
void RotatingHfiTrial_OffSample(const AdcFrame_t *f)
{
    unsigned k=rotating_hfi_trial.off_rows;
    unsigned stride=8u;
#ifdef HFI_FW_TRIAL
    if(rotating_hfi_trial.kind==RHFI_TRIAL_SHARED_RUN && k<40u)stride=2u;
#endif
    if(f->control_epoch%stride || !Pwm_BridgeIsOff())return;
    if(rotating_hfi_trial.state==1)return;
    AdcPhaseInterval v;
    if(Adc_ReadPhaseInterval(f->control_epoch-1u,&v)!=PLATFORM_OK || !v.scans)return;
    float scale=Board_Timing()->terminal_volts_per_count/v.scans;
    float u=v.phase_sum[0]*scale,mid=v.phase_sum[1]*scale,w=v.phase_sum[2]*scale;
    observe_rest((AlphaBeta_t){(2*u-mid-w)/3,(mid-w)*0.577350269f});
    if(rotating_hfi_trial.state==2 && k>=112)return;
    if(rotating_hfi_trial.state==0){
        rotating_hfi_trial.scale=Board_Timing()->terminal_volts_per_count;
        for(unsigned j=0;j<3;++j)rotating_hfi_trial.zero[j]+=0.035f*((float)v.phase_sum[j]/v.scans-rotating_hfi_trial.zero[j]);
    }else if((int32_t)(v.tick-rotating_hfi_record.stop_tick)>0){
        /* Keep early high-speed EMF and the final rest baseline in the same RAM. */
        if((k>=40 && k<80 && f->control_epoch%32u) ||
           (k>=80 && f->control_epoch%128u))return;
        rotating_hfi_trial.row[k]=(typeof(rotating_hfi_trial.row[0])){v.tick,v.phase_sum[0],v.phase_sum[1],v.phase_sum[2],v.scans};
        rotating_hfi_trial.off_rows=k+1;
    }
}
