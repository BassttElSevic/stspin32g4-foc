#include "motor_identification.h"
#include <math.h>

bool Identification_Resistance(const IdentificationPlateau_t points[IDENTIFICATION_RS_POINTS],
                               float minimum_step_a, float *resistance_ohm)
{
    if (!points || !resistance_ohm || !isfinite(minimum_step_a) || minimum_step_a<=0) return false;
    float i_mean=0, v_mean=0;
    for (unsigned k=0;k<IDENTIFICATION_RS_POINTS;++k) {
        if (!isfinite(points[k].current_a) || !isfinite(points[k].voltage_v)) return false;
        if (k && (points[k].current_a-points[k-1].current_a<minimum_step_a ||
                  points[k].voltage_v<=points[k-1].voltage_v)) return false;
        i_mean+=points[k].current_a/IDENTIFICATION_RS_POINTS;
        v_mean+=points[k].voltage_v/IDENTIFICATION_RS_POINTS;
    }
    float ii=0, iv=0;
    for (unsigned k=0;k<IDENTIFICATION_RS_POINTS;++k) {
        float di=points[k].current_a-i_mean;
        ii+=di*di;
        iv+=di*(points[k].voltage_v-v_mean);
    }
    float r=iv/ii;
    if (!isfinite(r) || r<=0) return false;
    *resistance_ohm=r;
    return true;
}

bool Identification_AcImpedance(IdentificationAcSum_t sum,unsigned count,float omega,
                                float terminal_tau_s,IdentificationAcResult_t *out)
{
    if (!out || !count || !isfinite(omega) || omega<=0 ||
        !isfinite(terminal_tau_s) || terminal_tau_s<0) return false;
    float scale=2.0f/count;
    float ir=scale*sum.ic, ii=scale*sum.is;
    float vr=scale*sum.vc, vi=scale*sum.vs;
    float rc=omega*terminal_tau_s;
    float corrected_real=vr-rc*vi, corrected_imag=vi+rc*vr;
    float i2=ir*ir+ii*ii;
    if (!(i2>1e-8f)) return false;
    IdentificationAcResult_t result={
        .current_a=sqrtf(i2),
        .voltage_v=hypotf(corrected_real,corrected_imag),
        .resistance_ohm=(corrected_real*ir+corrected_imag*ii)/i2,
        .inductance_h=(corrected_imag*ir-corrected_real*ii)/(i2*omega)
    };
    if (!isfinite(result.current_a) || !isfinite(result.voltage_v) ||
        !isfinite(result.resistance_ohm) || !isfinite(result.inductance_h)) return false;
    *out=result;
    return true;
}

bool Identification_CoastHalf(CoastHalfWave_t *s,float v,uint32_t tick,
    uint32_t hz,float min_peak,float *flux,float *seconds)
{
    if(!s || !hz || !flux || !seconds || !isfinite(v))return false;
    float magnitude=fabsf(v);
    if(!s->initialized || tick-s->last_tick>hz/500u){
        *s=(CoastHalfWave_t){.initialized=true,.last_tick=tick,.last_v=v,.peak=magnitude};
        return false;
    }
    uint32_t ticks=tick-s->last_tick;
    float dt=(float)ticks/hz;
    if((s->last_v<=0 && v>0) || (s->last_v>=0 && v<0)){
        float fraction=-s->last_v/(v-s->last_v);
        s->candidate_tick=s->last_tick+(uint32_t)(fraction*ticks);
        s->candidate_integral=s->integral+0.5f*fraction*dt*s->last_v;
        s->candidate_direction=v>0?1:-1;
    }
    s->integral+=0.5f*(s->last_v+v)*dt;
    s->last_tick=tick;s->last_v=v;s->peak=fmaxf(s->peak,magnitude);
    int side=v>0.06f?1:v< -0.06f?-1:0;
    if(!side || side==s->side)return false;
    bool crossing=s->side!=0 && s->candidate_direction==side;
    s->side=side;
    if(!crossing)return false;
    float span=(float)(s->candidate_tick-s->boundary_tick)/hz;
    float area=fabsf(s->candidate_integral-s->boundary_integral);
    float peak=s->peak;
    bool useful=s->have_boundary && peak>=min_peak && span>=0.006f && span<=0.065f &&
                area>=0.45f*peak*span && area<=0.83f*peak*span;
    s->have_boundary=true;s->boundary_tick=s->candidate_tick;
    s->boundary_integral=s->candidate_integral;s->peak=magnitude;
    if(!useful)return false;
    *seconds=span;*flux=area*0.288675134595f;
    return true;
}

bool Identification_ResistanceBlocks(const IdentificationPlateau_t full[IDENTIFICATION_RS_POINTS],
    const IdentificationPlateau_t first[IDENTIFICATION_RS_POINTS],float min_step_a,
    float voltage_lsb_v,float *rs_ohm)
{
    if (!full || !first || !rs_ohm ||
        full[IDENTIFICATION_RS_POINTS-1].voltage_v-full[0].voltage_v<voltage_lsb_v)return false;
    IdentificationPlateau_t second[IDENTIFICATION_RS_POINTS];
    for (unsigned k=0;k<IDENTIFICATION_RS_POINTS;++k)
        second[k]=(IdentificationPlateau_t){2*full[k].current_a-first[k].current_a,
                                            2*full[k].voltage_v-first[k].voltage_v};
    float r1,r2,rs;
    if (!Identification_Resistance(first,min_step_a,&r1) ||
        !Identification_Resistance(second,min_step_a,&r2) ||
        !Identification_Resistance(full,min_step_a,&rs) || fabsf(r1-r2)>0.25f*rs)return false;
    *rs_ohm=rs;
    return true;
}
