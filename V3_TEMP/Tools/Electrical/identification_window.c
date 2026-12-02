#include "identification_window.h"
#include <math.h>
#include <string.h>
#define TWO_PI_F 6.28318530718f
/* Coherent terminal-voltage/current measurement. The excitation period of 23
 * control frames is coprime to 32 PWM sample slots. Each of the two blocks
 * covers every (excitation phase, carrier slot) pair exactly once. */
static const float ac_cos[IDENTIFICATION_AC_PERIOD]={1.000000000f, 0.962917287f, 0.854419405f, 0.682553143f, 0.460065038f, 0.203456013f, -0.068242413f, -0.334879612f, -0.576680322f, -0.775711291f, -0.917211302f, -0.990685946f, -0.990685946f, -0.917211302f, -0.775711291f, -0.576680322f, -0.334879612f, -0.068242413f, 0.203456013f, 0.460065038f, 0.682553143f, 0.854419405f, 0.962917287f};
static const float ac_sin[IDENTIFICATION_AC_PERIOD]={0.000000000f, 0.269796771f, 0.519583950f, 0.730835964f, 0.887885218f, 0.979084088f, 0.997668769f, 0.942260922f, 0.816969893f, 0.631087944f, 0.398401090f, 0.136166649f, -0.136166649f, -0.398401090f, -0.631087944f, -0.816969893f, -0.942260922f, -0.997668769f, -0.979084088f, -0.887885218f, -0.730835964f, -0.519583950f, -0.269796771f};

void Identification_AcReference(uint32_t frame,float *cosine,float *sine)
{
    const unsigned k=frame%IDENTIFICATION_AC_PERIOD;
    *cosine=ac_cos[k];*sine=ac_sin[k];
}
IdentificationWindowStatus Identification_DcSample(IdentificationDcWindow *w,uint32_t slots,uint32_t slot,
    const uint16_t raw[3],const float volts[3],float current,IdentificationPlateau_t *full)
{
    if(!slots || slots>UINT32_MAX/8u)return ID_WINDOW_BAD_SAMPLE;
    if(!w->samples && slot!=0)return ID_WINDOW_COLLECTING;
    if(slot!=w->samples%slots)return ID_WINDOW_BAD_SAMPLE;
    for(unsigned k=0;k<3;++k)if(raw[k]<4 || raw[k]>4091)return ID_WINDOW_BAD_SAMPLE;
    const uint32_t frames=8u*slots;
    w->sum.voltage_v+=(2.0f*volts[0]-volts[1]-volts[2])/3.0f;
    w->sum.current_a+=current;
    if(++w->samples==frames/2u)w->first_half=(IdentificationPlateau_t){w->sum.current_a/(frames/2u),w->sum.voltage_v/(frames/2u)};
    if(w->samples!=frames)return ID_WINDOW_COLLECTING;
    *full=(IdentificationPlateau_t){w->sum.current_a/frames,w->sum.voltage_v/frames};
    return ID_WINDOW_READY;
}
IdentificationWindowStatus Identification_AcSample(IdentificationAcWindow *w,bool q,uint32_t frame,
    unsigned slots,float dt_s,uint32_t tick_hz,uint32_t rank_ticks,int32_t voltage_delay,
    const MathBackend_t *math,AlphaBeta_t amps,const float volts[3],float tau_s,float lsb_v,
    IdentificationAcResult_t *mean)
{
    const uint32_t settle=4u*IDENTIFICATION_AC_PERIOD,block=slots*IDENTIFICATION_AC_PERIOD;
    if(!block || !tick_hz || !(dt_s>0))return ID_WINDOW_BAD_SAMPLE;
    if(frame<=settle)return ID_WINDOW_COLLECTING;
    unsigned k=frame%IDENTIFICATION_AC_PERIOD;
    float omega=TWO_PI_F/(dt_s*IDENTIFICATION_AC_PERIOD);
    float current=q?amps.beta:amps.alpha;
    w->sum.ic+=current*ac_cos[k]; w->sum.is-=current*ac_sin[k];
    for(unsigned rank=0;rank<3;++rank){
        float weight=q?(rank==1?0.5773502692f:rank==2?-0.5773502692f:0.0f):
                       (rank==0?2.0f/3.0f:-1.0f/3.0f);
        int32_t ticks=voltage_delay+(rank==1?(int32_t)rank_ticks:0)-(int32_t)(rank_ticks/3u);
        float sine,cosine;
        if(!Math_SinCos(math,TWO_PI_F*k/IDENTIFICATION_AC_PERIOD+omega*ticks/tick_hz,&sine,&cosine))return ID_WINDOW_BAD_SAMPLE;
        w->sum.vc+=weight*volts[rank]*cosine;w->sum.vs-=weight*volts[rank]*sine;
    }
    uint32_t measured=frame-settle;
    if(measured%block)return ID_WINDOW_COLLECTING;
    IdentificationAcResult_t estimate;
    if(!Identification_AcImpedance(w->sum,block,omega,tau_s,&estimate) ||
       estimate.current_a<0.06f || estimate.voltage_v<2*lsb_v ||
       estimate.resistance_ohm<=0 || estimate.inductance_h<=0)return ID_WINDOW_BAD_FIT;
    w->sum=(IdentificationAcSum_t){0};
    if(measured==block){w->first=estimate;return ID_WINDOW_COLLECTING;}
    *mean=(IdentificationAcResult_t){.resistance_ohm=0.5f*(w->first.resistance_ohm+estimate.resistance_ohm),
                                     .inductance_h=0.5f*(w->first.inductance_h+estimate.inductance_h)};
    return fabsf(w->first.inductance_h-estimate.inductance_h)>0.25f*mean->inductance_h?ID_WINDOW_BAD_FIT:ID_WINDOW_READY;
}

bool Identification_CoastFluxSample(IdentificationCoastWindow *w,const float volts[3],
    const uint16_t raw[3],uint32_t tick,float bus,float peak_a,uint32_t hz,unsigned poles,
    float max_rad_s,float lsb_v,float tau_s,float *result_flux,float *high_rpm,float *low_rpm)
{
    if(!poles || !hz)return false;
    bool usable=peak_a<0.25f;
    for(unsigned k=0;k<3u;++k)
        usable=usable && volts[k]>0.04f && volts[k]<bus-0.15f && raw[k]<4091u;
    if(!usable){memset(w->lines,0,sizeof(w->lines));return false;}
    for(unsigned k=0;k<3u;++k){
        float flux,half;
        float line=volts[k]-volts[(k+1u)%3u];
        if(!Identification_CoastHalf(&w->lines[k],line,tick,hz,
                                      fmaxf(0.15f,32.0f*lsb_v),&flux,&half))continue;
        float rpm=30.0f/(half*poles);
        if(rpm>max_rad_s*9.54929659f)continue;
        /* Undo the small sinusoidal attenuation of the terminal input RC. */
        flux*=hypotf(1.0f,3.14159265f*tau_s/half);
        if(!w->first_flux){
            w->first_flux=flux;w->first_rpm=rpm;w->first_line=(uint8_t)k;continue;
        }
        if(k==w->first_line || rpm>=0.95f*w->first_rpm)continue;
        if(fabsf(flux-w->first_flux)>0.15f*w->first_flux)continue;
        *result_flux=0.5f*(flux+w->first_flux);
        *high_rpm=w->first_rpm;*low_rpm=rpm;
        return true;
    }
    return false;
}
