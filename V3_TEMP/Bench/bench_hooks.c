#include "bench_hooks.h"
#include "rotating_hfi_trial.h"
#include "start_hfi.h"
#include <math.h>
void Bench_Poll(void){RotatingHfiTrial_Poll();}
MotorStatus_t Bench_StartupMedium(SpeedController_t *speed,const MotorControlConfig_t *config,
                                  const MotorCommand_t *command,float measured_iq,float dt_s)
{
    return RotatingHfiTrial_Control(speed,config,command,measured_iq,dt_s);
}
void Bench_OffSample(const AdcFrame_t *f){RotatingHfiTrial_OffSample(f);}
bool Bench_AcceptPlan(const ControlPlan_t *p){return RotatingHfiTrial_PublishRun(p);}
volatile struct {float phase_trip_a,adc_headroom_check_a;uint32_t timer_hz,control_ticks,aperture_ticks,deadline_ticks;} rotating_hfi_profile;
volatile struct {uint32_t tick,slot;float ia,ib,va,vb;} rotating_hfi_wave[128];
#ifdef HFI_PEAK_CAPTURE
/* One bank retains the greatest run-current peak, one records the next block.
 * Use the higher peak to decode the trace after stop, including a partial block. */
volatile struct {unsigned active,count[2];float peak[2];} rotating_hfi_bank;
static unsigned peak_trace_index(unsigned frame,float peak)
{
    if(frame==0)rotating_hfi_bank=(typeof(rotating_hfi_bank)){0};
    unsigned bank=rotating_hfi_bank.active;
    if(!rotating_hfi_record.polarized || (!rotating_hfi_bank.count[0] && (frame&3u)))return 128u;
    if(rotating_hfi_bank.count[bank]==64u){
        unsigned other=bank^1u;
        if(!rotating_hfi_bank.count[other] || rotating_hfi_bank.peak[bank]>rotating_hfi_bank.peak[other])
            bank=other;
        rotating_hfi_bank.active=bank;
        rotating_hfi_bank.count[bank]=0;
        rotating_hfi_bank.peak[bank]=0;
    }
    if(peak>rotating_hfi_bank.peak[bank])rotating_hfi_bank.peak[bank]=peak;
    return 64u*bank+rotating_hfi_bank.count[bank]++;
}
#endif

void Bench_Driven(const AdcFrame_t *f,const StartupFastInput_t *input,const ActuationRequest_t *request,
                  const MotorOutput_t *out,const MotorControlConfig_t *cfg)
{
    const unsigned n=rotating_hfi_record.frames-1u;
    const PhaseCurrent_t i=input->current;
    const float peak=fmaxf(fabsf(i.ia),fmaxf(fabsf(i.ib),fabsf(i.ic)));
    if(peak>rotating_hfi_record.peak_a)rotating_hfi_record.peak_a=peak;
    if(n==0){
        const BoardTiming_t *t=Board_Timing();
        rotating_hfi_profile=(typeof(rotating_hfi_profile)){cfg->protection.phase_trip_a,
            cfg->sampling.phase_trip_a,t->tick_hz,t->control_ticks,t->current_reference_ticks,t->commit_deadline_ticks};
    }
    const AlphaBeta_t ab=Math_Clarke(i);
#ifdef HFI_PEAK_CAPTURE
    const unsigned row=peak_trace_index(n,peak);
    if(row<128){
#else
    const unsigned row=n;
    if(n<128 && input->aperture.scans){
#endif
        float u=input->aperture.phase_v[0],mid=input->aperture.phase_v[1],w=input->aperture.phase_v[2];
        rotating_hfi_wave[row]=(typeof(rotating_hfi_wave[0])){f->reference_tick,
            request->carrier_slot,ab.alpha,ab.beta,input->aperture.scans?(2*u-mid-w)/3:NAN,
            input->aperture.scans?(mid-w)*0.577350269f:NAN};
    }
    if(out->electrical_angle_valid || RotatingHfiTrial_CaptureProbe())
        RotatingHfiTrial_DrivenSample(f,ab,out->electrical_angle_rad);
}
