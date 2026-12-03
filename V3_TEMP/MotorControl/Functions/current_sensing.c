#include "current_sensing.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

CurrentStatus_t CurrentSensing_Init(CurrentSensing_t *s, const CurrentSamplingConfig_t *c)
{
    if (!s || !c) return CURRENT_BAD_CONFIG;
    if (c->channel_count==1) return CURRENT_UNSUPPORTED;
    if (c->channel_count<2 || c->channel_count>3 || c->location<=SENSE_LOCATION_UNKNOWN ||
        c->location>SENSE_PHASE_INLINE || c->adc_resolution_bits<8 || c->adc_resolution_bits>16 ||
        !isfinite(c->adc_reference_v) || c->adc_reference_v<=0 || !isfinite(c->phase_trip_a) || c->phase_trip_a<=0 ||
        !isfinite(c->max_common_offset_a) || c->max_common_offset_a<0.0f ||
        (c->max_common_offset_a>0.0f && (c->channel_count!=3 || c->location!=SENSE_PHASE_INLINE)))
        return CURRENT_BAD_CONFIG;
    uint32_t full=(1u<<c->adc_resolution_bits)-1u;
    if (c->adc_rail_margin_counts*2u>=full) return CURRENT_BAD_CONFIG;
    uint8_t phases=0;
    for (unsigned i=0;i<c->channel_count;i++) {
        if ((unsigned)c->phase_for_channel[i]>(unsigned)PHASE_C || (phases&(1u<<c->phase_for_channel[i])) ||
            !isfinite(c->shunt_ohm[i]) || c->shunt_ohm[i]<=0 ||
            !isfinite(c->amplifier_gain[i]) || c->amplifier_gain[i]<=0 ||
            (c->polarity[i]!=1 && c->polarity[i]!=-1)) return CURRENT_BAD_CONFIG;
        phases|=(uint8_t)(1u<<c->phase_for_channel[i]);
    }
    memset(s,0,sizeof(*s)); s->config=*c;
    for (unsigned i=0;i<c->channel_count;i++)
        s->amps_per_count[i]=c->polarity[i]*c->adc_reference_v/
            (full*c->shunt_ohm[i]*c->amplifier_gain[i]);
    return CURRENT_OK;
}
static bool at_rail(const CurrentSensing_t *s,uint16_t value)
{
    uint32_t full=(1u<<s->config.adc_resolution_bits)-1u;
    return value<=s->config.adc_rail_margin_counts || value>=full-s->config.adc_rail_margin_counts;
}

static CurrentStatus_t check(const CurrentSensing_t *s,const CurrentADCData_t *r,unsigned channels)
{
    if (!s || !r || !r->sampling_window_valid ||
        (r->valid_channel_mask & channels)!=channels)
        return CURRENT_INVALID_FRAME;
    for (unsigned i=0;i<s->config.channel_count;i++) {
        if (!(channels&(1u<<i))) continue;
        if (at_rail(s,r->counts[i])) return CURRENT_ADC_SATURATED;
    }
    return CURRENT_OK;
}
CurrentStatus_t CurrentSensing_BeginCalibration(CurrentSensing_t *s,uint32_t count)
{
    if (!s || count<2 || count>65535) return CURRENT_BAD_CONFIG;
    memset(s->calibration_sum,0,sizeof(s->calibration_sum));
#ifdef SWEEP_CENTERED_CURRENT
    s->centered_count=0;
    s->early_w_sum=0;
    s->late_u_sum=0;
#endif
    s->calibration_count=0; s->calibration_target=count; s->calibrated=false; return CURRENT_OK;
}
CurrentStatus_t CurrentSensing_AccumulateCalibration(CurrentSensing_t *s,const CurrentADCData_t *r,bool *done)
{
    if (!done) return CURRENT_BAD_CONFIG;
    *done=false;
    CurrentStatus_t status=check(s,r,s?(1u<<s->config.channel_count)-1u:0u);
    if (status!=CURRENT_OK) return status;
    if (!s->calibration_target || s->calibration_count>=s->calibration_target) return CURRENT_BAD_CONFIG;
    if (s->calibration_count && r->sequence==s->last_calibration_sequence) return CURRENT_INVALID_FRAME;
    for (unsigned i=0;i<s->config.channel_count;i++) s->calibration_sum[i]+=r->counts[i];
    s->last_calibration_sequence=r->sequence;
    if (++s->calibration_count==s->calibration_target) {
        for (unsigned i=0;i<s->config.channel_count;i++) {
            s->config.zero_offset_counts[i]=(float)s->calibration_sum[i]/s->calibration_target;
            float zero=s->config.zero_offset_counts[i],full=(float)((1u<<s->config.adc_resolution_bits)-1u);
            float headroom=(fminf(zero,full-zero)-s->config.adc_rail_margin_counts)*fabsf(s->amps_per_count[i]);
            if (headroom<s->config.phase_trip_a) return CURRENT_BAD_CONFIG;
        }
        s->calibrated=true; *done=true;
    }
    return CURRENT_OK;
}
static CurrentStatus_t update(const CurrentSensing_t *s,const CurrentADCData_t *r,
                              unsigned channels,PhaseCurrent_t *out)
{
    if (!out) return CURRENT_BAD_CONFIG;
    *out=(PhaseCurrent_t){NAN,NAN,NAN};
    CurrentStatus_t status=check(s,r,channels);
    if (status!=CURRENT_OK) return status;
    if (!s->calibrated) return CURRENT_NOT_CALIBRATED;
    float current[3]={0}; uint8_t mapped=0;
    for (unsigned i=0;i<s->config.channel_count;i++) {
        if (!(channels&(1u<<i))) continue;
        unsigned phase=s->config.phase_for_channel[i]; mapped|=(uint8_t)(1u<<phase);
        current[phase]=(r->counts[i]-s->config.zero_offset_counts[i])*s->amps_per_count[i];
        if (!isfinite(current[phase])) return CURRENT_BAD_CONFIG;
    }
    if (mapped!=7u) {
        float sum=current[0]+current[1]+current[2];
        for (unsigned p=0;p<3;p++) if (!(mapped&(1u<<p))) {
            current[p]=-sum;
        }
    }
    if (s->config.max_common_offset_a>0.0f) {
        /* Valid simultaneous-window measurements of a three-wire load sum to zero. */
        float common=(current[0]+current[1]+current[2])/3.0f;
        if (fabsf(common)>s->config.max_common_offset_a) return CURRENT_INVALID_FRAME;
        for (unsigned phase=0;phase<3;phase++){
            current[phase]-=common;
        }
    }
    *out=(PhaseCurrent_t){current[0],current[1],current[2]}; return CURRENT_OK;
}

CurrentStatus_t CurrentSensing_Update(const CurrentSensing_t *s,const CurrentADCData_t *r,
                                      PhaseCurrent_t *out)
{
    return update(s,r,s?(1u<<s->config.channel_count)-1u:0u,out);
}

CurrentStatus_t CurrentSensing_UpdatePair(const CurrentSensing_t *s,const CurrentADCData_t *r,
                                          unsigned omitted_channel,PhaseCurrent_t *out)
{
    if (!s || s->config.channel_count!=3u || omitted_channel>=3u) return CURRENT_BAD_CONFIG;
    return update(s,r,7u&~(1u<<omitted_channel),out);
}

#ifdef SWEEP_CENTERED_CURRENT
static CurrentStatus_t check_centered(const CurrentSensing_t *s,const CurrentADCData_t *raw,
                                      uint16_t early_w,uint16_t late_u)
{
    if (!s || s->config.channel_count!=3u || s->config.location!=SENSE_LOW_SIDE ||
        s->config.phase_for_channel[0]!=PHASE_A || s->config.phase_for_channel[1]!=PHASE_B ||
        s->config.phase_for_channel[2]!=PHASE_C) return CURRENT_BAD_CONFIG;
    CurrentStatus_t status=check(s,raw,7u);
    if (status!=CURRENT_OK) return status;
    return at_rail(s,early_w) || at_rail(s,late_u) ? CURRENT_ADC_SATURATED : CURRENT_OK;
}

CurrentStatus_t CurrentSensing_AccumulateCenteredCalibration(CurrentSensing_t *s,
    const CurrentADCData_t *raw,uint16_t early_w,uint16_t late_u,bool *finished)
{
    if (!finished) return CURRENT_BAD_CONFIG;
    *finished=false;
    CurrentStatus_t status=check_centered(s,raw,early_w,late_u);
    if (status!=CURRENT_OK) return status;
    if (s->centered_count!=s->calibration_count) return CURRENT_INVALID_FRAME;
    status=CurrentSensing_AccumulateCalibration(s,raw,finished);
    if (status!=CURRENT_OK) return status;
    /* A maximum of 65535 accepted frames of at most 65535 counts fits uint32_t. */
    s->early_w_sum+=early_w;
    s->late_u_sum+=late_u;
    ++s->centered_count;
    if (*finished) {
        s->early_w_zero=(float)s->early_w_sum/s->centered_count;
        s->late_u_zero=(float)s->late_u_sum/s->centered_count;
        const float full=(float)((1u<<s->config.adc_resolution_bits)-1u);
        const float margin=s->config.adc_rail_margin_counts;
        float w_range=fminf(s->early_w_zero,full-s->early_w_zero)-margin;
        float u_range=fminf(s->late_u_zero,full-s->late_u_zero)-margin;
        if (w_range*fabsf(s->amps_per_count[2])<s->config.phase_trip_a ||
            u_range*fabsf(s->amps_per_count[0])<s->config.phase_trip_a) {
            s->calibrated=false;
            *finished=false;
            return CURRENT_BAD_CONFIG;
        }
    }
    return CURRENT_OK;
}

CurrentStatus_t CurrentSensing_UpdateCentered(const CurrentSensing_t *s,
    const CurrentADCData_t *raw,uint16_t early_w,uint16_t late_u,float trip_a,PhaseCurrent_t *out)
{
    if (!out || !isfinite(trip_a) || trip_a<=0.0f) return CURRENT_BAD_CONFIG;
    *out=(PhaseCurrent_t){NAN,NAN,NAN};
    CurrentStatus_t status=check_centered(s,raw,early_w,late_u);
    if (status!=CURRENT_OK) return status;
    if (!s->calibrated || !s->centered_count || s->centered_count!=s->calibration_target)
        return CURRENT_NOT_CALIBRATED;
    const float *zero=s->config.zero_offset_counts,*scale=s->amps_per_count;
    float u1=(raw->counts[0]-zero[0])*scale[0], u3=(late_u-s->late_u_zero)*scale[0];
    float v2=(raw->counts[1]-zero[1])*scale[1], w2=(raw->counts[2]-zero[2])*scale[2];
    float w1=(early_w-s->early_w_zero)*scale[2];
    if (!isfinite(u1) || !isfinite(u3) || !isfinite(v2) || !isfinite(w2) || !isfinite(w1))
        return CURRENT_BAD_CONFIG;
    if (fabsf(u1)>=trip_a || fabsf(u3)>=trip_a || fabsf(v2)>=trip_a ||
        fabsf(w2)>=trip_a || fabsf(w1)>=trip_a) return CURRENT_OVER_LIMIT;
    /* U1 and U3 bracket the V2/W2 aperture at equal time offsets. */
    *out=(PhaseCurrent_t){0.5f*(u1+u3),v2,w2};
    return CURRENT_OK;
}
#endif

void CurrentSensing_ReadScale(const CurrentSensing_t *s,float zero[3],float amps_per_count[3])
{
    for(unsigned i=0;i<3u;++i){
        zero[i]=s->config.zero_offset_counts[i];
        amps_per_count[i]=s->amps_per_count[i];
    }
}
