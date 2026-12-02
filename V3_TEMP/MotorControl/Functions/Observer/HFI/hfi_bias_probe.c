#include "hfi_bias_probe.h"
#include <math.h>
#include <string.h>
enum { NEUTRAL=24, ACTIVE=64, LEG=NEUTRAL+ACTIVE };
float HfiBias_Score(const HfiBiasProbe *p,const HfiBiasResult *a,const HfiBiasResult *b,
                    const HfiBiasCalibration *cal)
{
    float c3=p->cs*p->cs2-p->sn*p->sn2,s3=p->sn*p->cs2+p->cs*p->sn2;
    float offset=cal->stator[0]*p->cs+cal->stator[1]*p->sn+cal->stator[2]*c3+cal->stator[3]*s3;
    return .5f*(a->gd+b->gd+cal->q_weight*(a->gq+b->gq)+cal->cross_weight*(a->gdq+b->gdq))-offset;
}
void HfiBias_Reset(HfiBiasProbe *p){memset(p,0,sizeof(*p));}
void HfiBias_SetAxis(HfiBiasProbe *p,float angle,float bias_a)
{
    p->target=bias_a;
    Math_FastSinCos(angle,&p->sn,&p->cs);
    Math_FastSinCos(2*angle,&p->sn2,&p->cs2);
}
static void sample(HfiBiasBin *b,float id,float iq,float gd,float gq,float cross)
{
    b->id+=id;b->iq+=iq;b->gd+=gd;b->gq+=gq;b->gdq+=cross;++b->n;
}
bool HfiBias_Step(HfiBiasProbe *p,HfiCarrierResult s,AlphaBeta_t i,float *next_id)
{
    static const int sign[4]={1,-1,-1,1};
    unsigned leg=p->step/LEG,k=p->step%LEG;
    if(k<NEUTRAL){
        if(k>=NEUTRAL/2 && s.valid){
            p->neutral[leg].real+=s.contrast.real;
            p->neutral[leg].imag+=s.contrast.imag;
        }
    }else if(leg<4 && s.valid){
        const unsigned j=k-NEUTRAL;
        const float id=i.alpha*p->cs+i.beta*p->sn,iq=i.beta*p->cs-i.alpha*p->sn;
        const float c=s.contrast.real*p->cs2+s.contrast.imag*p->sn2;
        const float gd=s.mean_inverse_h*(1+c),gq=s.mean_inverse_h*(1-c);
        const float cross=s.mean_inverse_h*(s.contrast.imag*p->cs2-s.contrast.real*p->sn2);
        sample(&p->trace[leg][j/4],id,iq,gd,gq,cross);
        float relative=sign[leg]*id-p->target;
        if(j>=12 && relative>=-.25f && relative<.25f){
            unsigned bin=(unsigned)((relative+.25f)*10.0f);
            if(bin<5)sample(&p->bins[leg/2][sign[leg]<0][bin],id,iq,gd,gq,cross);
        }
    }
    ++p->step;
    if(p->step==4*LEG+NEUTRAL){*next_id=0;return true;}
    leg=p->step/LEG;k=p->step%LEG;
    *next_id=(leg<4 && k>=NEUTRAL)?sign[leg]*p->target:0.0f;
    return false;
}
bool HfiBias_CompletedPair(const HfiBiasProbe *p,unsigned *pair)
{
    if(p->step==2u*LEG){*pair=0;return true;}
    if(p->step==4u*LEG){*pair=1;return true;}
    return false;
}
HfiBiasResult HfiBias_Solve(const HfiBiasProbe *p,unsigned pair)
{
    HfiBiasResult r={0};
    for(unsigned j=0;j<5;j++){
        const HfiBiasBin *a=&p->bins[pair][0][j],*b=&p->bins[pair][1][j];
        if(!a->n || !b->n)continue;
        float w=(float)(a->n<b->n?a->n:b->n),u=w/a->n,v=w/b->n;
        r.positive_a+=u*a->id;r.negative_a+=v*b->id;
        r.positive_q+=u*a->iq;r.negative_q+=v*b->iq;
        r.gd+=u*a->gd-v*b->gd;r.gq+=u*a->gq-v*b->gq;
        r.gdq+=u*a->gdq-v*b->gdq;r.paired+=w;
    }
    if(r.paired>0){
        float k=1/r.paired;
        r.positive_a*=k;r.negative_a*=k;r.positive_q*=k;r.negative_q*=k;
        r.gd*=k;r.gq*=k;r.gdq*=k;
    }
    return r;
}
