#include "hfi_carrier.h"
#ifdef CONTINUOUS_HFI
#include "rotating_hfi_config.h"
#endif
#include <math.h>
#include <string.h>

static Phasor scale(Phasor a,float k){return (Phasor){k*a.real,k*a.imag};}
static Phasor sum(Phasor a, Phasor b){return (Phasor){a.real+b.real,a.imag+b.imag};}
static Phasor conjp(Phasor a){return (Phasor){a.real,-a.imag};}
static Phasor times_j(Phasor a){return (Phasor){-a.imag,a.real};}
static Phasor component(float a,float b,float c,float d){return (Phasor){(a-c)*0.5f,(d-b)*0.5f};}
static void sequences(Phasor a,Phasor b,Phasor *positive,Phasor *negative)
{
    *positive=scale(sum(a,times_j(b)),0.5f);
    *negative=scale(conjp(Phasor_Subtract(a,times_j(b))),0.5f);
}

AlphaBeta_t HfiCarrier_Vector(unsigned slot,float volts)
{
    static const AlphaBeta_t axis[4]={{1,-1},{1,1},{-1,1},{-1,-1}};
    float k=0.70710678f*volts;
    return (AlphaBeta_t){k*axis[slot].alpha,k*axis[slot].beta};
}

HfiCarrierResult HfiCarrier_Sample(HfiCarrier *c,unsigned slot,PhaseCurrent_t current,
                                   const HfiVoltageAperture *v,float dt,float resistance,bool demodulate)
{
    HfiCarrierResult r={0};
    if(slot==0)c->mask=0;
    c->current[slot]=current;
    if(!v || !v->scans)return r;
    const float w=1.570796327f/dt;
    if(!demodulate)c->lag_s=v->lag_s;
    else if(c->scans!=v->scans || fabsf(v->lag_s-c->lag_s)>1e-6f){
        c->scans=v->scans;c->lag_s=v->lag_s;c->mask=0;
        float z=0.5f*w*v->stride_s;
        float bank=fabsf(z)>1e-5f?sinf(v->scans*z)/(v->scans*sinf(z)):1;
        if(fabsf(bank)<0.25f){c->scans=0;return r;}
        for(unsigned j=0;j<2;j++){
            float sn,cs,delay=v->lag_s+(j?2.0f:-1.0f)*v->rank_s/3.0f;
            Math_FastSinCos(-w*delay,&sn,&cs);
            c->correction[j]=scale(Phasor_Multiply((Phasor){cs,sn},(Phasor){1,w*v->tau_s}),1/bank);
        }
    }
    memcpy(c->volts[slot],v->phase_v,sizeof(v->phase_v));
    c->mask|=1u<<slot;
    if(!demodulate || slot!=3 || c->mask!=15u)return r;
    Phasor phase[3];
    for(unsigned j=0;j<3;j++){
        phase[j]=Phasor_Multiply(c->correction[j==1],component(c->volts[0][j],c->volts[1][j],c->volts[2][j],c->volts[3][j]));
    }
    Phasor va=scale(Phasor_Subtract(scale(phase[0],2),sum(phase[1],phase[2])),1.0f/3);
    Phasor vb=scale(Phasor_Subtract(phase[1],phase[2]),0.577350269f);
    AlphaBeta_t i[4];
    for(unsigned j=0;j<4;j++)i[j]=Math_Clarke(c->current[j]);
    Phasor ia=component(i[0].alpha,i[1].alpha,i[2].alpha,i[3].alpha);
    Phasor ib=component(i[0].beta,i[1].beta,i[2].beta,i[3].beta);
    Phasor ip,im,vp,vm;
    sequences(ia,ib,&ip,&im);sequences(va,vb,&vp,&vm);
    r.voltage_peak_v=sqrtf(Phasor_Energy(vp)+Phasor_Energy(vm));
    r.ripple_peak_a=sqrtf(Phasor_Energy(ip)+Phasor_Energy(im));
    /* w times the positive and negative stator-flux sequences. */
    Phasor fp=scale(times_j(Phasor_Subtract(vp,scale(ip,resistance))),-1);
    Phasor fm=times_j(Phasor_Subtract(vm,scale(im,resistance)));
    float det=Phasor_Energy(fp)-Phasor_Energy(fm);
    if(det<0.003f || det<0.18f*(Phasor_Energy(fp)+Phasor_Energy(fm)))return r;
    Phasor trace=Phasor_Subtract(Phasor_Multiply(ip,conjp(fp)),Phasor_Multiply(im,conjp(fm)));
    Phasor asym=Phasor_Subtract(Phasor_Multiply(fp,im),Phasor_Multiply(fm,ip));
    float norm=Phasor_Energy(trace);
    if(norm<1e-8f)return r;
    r.contrast=scale(Phasor_Multiply(asym,trace),1/norm);
    r.mean_inverse_h=w*sqrtf(norm)/det;
    r.valid=isfinite(r.mean_inverse_h) && isfinite(r.contrast.real) && isfinite(r.contrast.imag);
    return r;
}

float HfiCarrier_DirectionGain(const HfiCarrierResult *s,float axis)
{
    float sn,cs;Math_FastSinCos(2*axis,&sn,&cs);
    return s->mean_inverse_h*(1+s->contrast.real*cs+s->contrast.imag*sn);
}

static HfiTracking_t tracking;

HfiTracking_t *HfiTracking_Instance(void){return &tracking;}

void HfiTracking_Reset(HfiTracking_t *state,float initial_v)
{
    *state=(HfiTracking_t){.drive=initial_v};
}

bool HfiTracking_AcceptFrame(HfiTracking_t *state,uint32_t epoch)
{
    if(state->frame && epoch!=state->epoch+1u)return false;
    state->epoch=epoch;
    return true;
}

void HfiTracking_AdjustDrive(HfiTracking_t *state,float ripple_a)
{
    if(ripple_a>0.15f)
        state->drive=Math_Clamp(state->drive+0.018f*(1.15f-ripple_a),0.30f,1.60f);
}

#ifdef CONTINUOUS_HFI
PhaseCurrent_t HfiTracking_Mean(const HfiTracking_t *state,PhaseCurrent_t newest)
{
    /* The three previously committed physical slots and this aperture. */
    const unsigned slot=state->frame&3u;
    PhaseCurrent_t mean=newest;
    for(unsigned age=1;age<=3;age++){
        const PhaseCurrent_t i=state->probe.current[(slot-age)&3u];
        mean.ia+=i.ia;mean.ib+=i.ib;mean.ic+=i.ic;
    }
    return (PhaseCurrent_t){0.25f*mean.ia,0.25f*mean.ib,0.25f*mean.ic};
}

void HfiTracking_Publish(HfiTracking_t *state,uint32_t tick,uint32_t sequence,bool valid)
{
    if(!valid)state->valid_streak=0;
    else if(state->valid_streak<RHFI_RUN_QUALIFY_WINDOWS)++state->valid_streak;
    const unsigned next=state->published+1u;
    state->samples[next&1u]=(HfiTrackSample_t){tick,sequence,state->track.angle,state->track.omega,
        state->valid_streak>=RHFI_RUN_QUALIFY_WINDOWS};
    __atomic_store_n(&state->published,next,__ATOMIC_RELEASE);
}

bool HfiTracking_Read(const HfiTracking_t *state,HfiTrackSample_t *sample)
{
    unsigned n=__atomic_load_n(&state->published,__ATOMIC_ACQUIRE);
    if(!n)return false;
    *sample=state->samples[n&1u];
    return __atomic_load_n(&state->published,__ATOMIC_ACQUIRE)==n;
}
#endif

bool HfiCarrier_ReferenceBias(HfiCarrierTrack *t,Phasor biased,float reference)
{
    if(!t || !isfinite(reference) || !isfinite(biased.real) || !isfinite(biased.imag) ||
       Phasor_Energy(biased)<0.0004f)return false;
    t->axis_offset=remainderf(0.5f*atan2f(biased.imag,biased.real)-reference,1.570796327f);
    t->mean=biased;
    return true;
}

bool HfiCarrier_Track(HfiCarrierTrack *t, Phasor measurement, float dt, float bandwidth)
{
    t->angle=Math_WrapNearbyRadians(t->angle+t->omega*dt);
    float sn,cs;
    Math_FastSinCos(2*t->omega*dt,&sn,&cs);
    Phasor predicted=Phasor_Multiply(t->mean,(Phasor){cs,sn});
    float k=dt/(0.004f+dt);
    t->mean=sum(predicted,scale(Phasor_Subtract(measurement,predicted),k));
    Math_FastSinCos(2*(t->angle+t->axis_offset),&sn,&cs);
    Phasor relative=Phasor_Multiply(t->mean,(Phasor){cs,-sn});
    /* Sign follows the current operating point. Around an isotropic crossing
     * there is no measured axis; hold the last angular velocity for that sample. */
    if(fabsf(relative.real)<0.020f)return false;
    t->sign=relative.real>0?1:-1;
    float error=0.5f*atanf(relative.imag/relative.real);
    t->omega+=dt*bandwidth*bandwidth*error;
    t->angle=Math_WrapNearbyRadians(t->angle+dt*1.41421356f*bandwidth*error);
    return true;
}

bool HfiCarrier_UpdateTrack(HfiCarrierTrack *track,HfiCarrierResult sample,float dt,float bandwidth)
{
    if(sample.valid)return HfiCarrier_Track(track,sample.contrast,dt,bandwidth);
    track->angle=Math_WrapNearbyRadians(track->angle+dt*track->omega);
    return false;
}
