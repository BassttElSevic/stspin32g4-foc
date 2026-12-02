#include "bandwidth_fit.h"
#include "phasor.h"
#include <math.h>
static const float two_pi=6.28318530718f;
static bool valid_bin(const BandwidthBin *b,bool q,unsigned block_size,uint32_t period,uint32_t guard)
{
    const Phasor i=q?(Phasor){b->iq_s,b->iq_c}:(Phasor){b->id_s,b->id_c};
    const float minimum=0.001f*b->count; /* At least 2 mA peak response. */
    const uint32_t expected=(block_size-1u)*period;
    const uint32_t actual=b->last_tick-b->first_tick;
    const uint32_t drift=actual>expected?actual-expected:expected-actual;
    return b->count==block_size && b->clipped==0 &&
           drift<=guard && Phasor_Energy(i)>minimum*minimum;
}

bool Bandwidth_Fit(const unsigned *tones,unsigned length,const volatile BandwidthBin *db,const volatile BandwidthBin *qb,unsigned block_size,uint32_t period,uint32_t guard,float seconds_per_tick,float dt,const uint32_t delay_ticks[2],float rs,float *resistance_d,float *resistance_q,BandwidthFit_t *out)
{
    if(!length || !block_size || !period || !(dt>0) || !(seconds_per_tick>0))return false;
    unsigned count=0;
    if(!delay_ticks[0] || !delay_ticks[1] ||
       delay_ticks[0]>period || delay_ticks[1]>period)return false;
    for(unsigned k=0;k<length;k++){
        if(tones[k]<200u || tones[k]>1200u)continue;
        const BandwidthBin d=db[k],q=qb[k];
        if(!valid_bin(&d,false,block_size,period,guard) || !valid_bin(&q,true,block_size,period,guard))continue;
        const Phasor idd={d.id_s,d.id_c},iqd={d.iq_s,d.iq_c};
        const Phasor idq={q.id_s,q.id_c},iqq={q.iq_s,q.iq_c};
        const Phasor det=Phasor_Subtract(Phasor_Multiply(idd,iqq),Phasor_Multiply(idq,iqd));
        const float det2=Phasor_Energy(det);
        const float column_power=(Phasor_Energy(idd)+Phasor_Energy(iqd))*(Phasor_Energy(idq)+Phasor_Energy(iqq));
        if(!(det2>0.01f*column_power))continue;
        /* Command k is sampled with current k, then loaded at its PWM latch.
         * Rotate the command to the centre of the held voltage interval. */
        const float duration=block_size*dt;
        const float omega=two_pi*roundf(tones[k]*duration)/duration;
        const float half_step=0.5f*omega*dt;
        const float hold=sinf(half_step)/half_step;
        const float phase_d=half_step+omega*delay_ticks[0]*seconds_per_tick;
        const float phase_q=half_step+omega*delay_ticks[1]*seconds_per_tick;
        const Phasor align_d={hold*cosf(phase_d),-hold*sinf(phase_d)};
        const Phasor align_q={hold*cosf(phase_q),-hold*sinf(phase_q)};
        const Phasor udd=Phasor_Multiply((Phasor){d.ud_s,d.ud_c},align_d);
        const Phasor udq=Phasor_Multiply((Phasor){q.ud_s,q.ud_c},align_q);
        const Phasor uqd=Phasor_Multiply((Phasor){d.uq_s,d.uq_c},align_d);
        const Phasor uqq=Phasor_Multiply((Phasor){q.uq_s,q.uq_c},align_q);
        /* Diagonal of U*inv(I). Each column is one excitation. */
        const float rd=Phasor_RealRatio(Phasor_Subtract(Phasor_Multiply(udd,iqq),Phasor_Multiply(udq,iqd)),det,det2);
        const float rq=Phasor_RealRatio(Phasor_Subtract(Phasor_Multiply(uqq,idd),Phasor_Multiply(uqd,idq)),det,det2);
        if(!isfinite(rd) || !isfinite(rq) || rd<=0 || rq<=0)continue;
        resistance_d[count]=rd;resistance_q[count++]=rq;
    }
    if(count<5u)return false;
    out->d_ohm=Math_MedianInPlace(resistance_d,count)-rs;
    out->q_ohm=Math_MedianInPlace(resistance_q,count)-rs;
    return true;
}

bool Bandwidth_Verify(const unsigned *tones,unsigned length,const volatile BandwidthBin *db,const volatile BandwidthBin *qb,unsigned block_size,uint32_t period,uint32_t guard,unsigned design_hz)
{
    if(!length || !block_size || !period)return false;
    for(unsigned k=0;k<length;k++){
        const BandwidthBin d=db[k],q=qb[k];
        if(!valid_bin(&d,false,block_size,period,guard) || !valid_bin(&q,true,block_size,period,guard))return false;
        if(tones[k]>design_hz)continue;
        const float d_ref=Phasor_Energy((Phasor){d.ref_s,d.ref_c}),q_ref=Phasor_Energy((Phasor){q.ref_s,q.ref_c});
        /* Check that tracking stays at or above -3 dB up to the target. */
        if(!(d_ref>0 && q_ref>0 && Phasor_Energy((Phasor){d.id_s,d.id_c})>=0.5f*d_ref &&
                                  Phasor_Energy((Phasor){q.iq_s,q.iq_c})>=0.5f*q_ref))return false;
    }
    return true;
}
