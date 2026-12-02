#include "hfi_polarity.h"
#include <math.h>
#include <string.h>

static const float cosine[16]={1,.92387953f,.70710678f,.38268343f,0,-.38268343f,-.70710678f,-.92387953f,
    -1,-.92387953f,-.70710678f,-.38268343f,0,.38268343f,.70710678f,.92387953f};
enum {SETTLE=16, PERIODS=8, REPEATS=4};
static Phasor add(Phasor a,Phasor b){return (Phasor){a.real+b.real,a.imag+b.imag};}
static Phasor times(Phasor a,float k){return (Phasor){a.real*k,a.imag*k};}
static Phasor conjugate(Phasor a){return (Phasor){a.real,-a.imag};}
static Phasor jtimes(Phasor a){return (Phasor){-a.imag,a.real};}
static Phasor divide(Phasor a,Phasor b){return times(Phasor_Multiply(a,conjugate(b)),1/Phasor_Energy(b));}
static Phasor cross(Phasor ax,Phasor ay,Phasor bx,Phasor by){
    return Phasor_Subtract(Phasor_Multiply(ax,by),Phasor_Multiply(ay,bx));
}
static unsigned condition(unsigned period){
    if(period<SETTLE)return 0;
    unsigned block=(period-SETTLE)/PERIODS, idx=block%5;
    return (block/5)&1u?4-idx:idx;
}
void HfiPole_Init(HfiPoleProbe *p){memset(p,0,sizeof(*p));p->drive=0.72f;}
bool HfiPole_Step(HfiPoleProbe *p,PhaseCurrent_t current,const HfiVoltageAperture *v,float dt,AlphaBeta_t *next)
{
    unsigned n=p->frame++%16u,group=condition(p->cycles);
    float c=cosine[n],s=cosine[(n+12u)&15u],c2=cosine[(2*n)&15u],s2=cosine[(2*n+12)&15u];
    *next=(AlphaBeta_t){p->drive*c,p->drive*s};
    if(group==1 || group==2)next->alpha+=(group==1?0.17f:-0.17f)*c2;
    if(group==3 || group==4)next->beta+=(group==3?0.17f:-0.17f)*c2;
    if(n==0){p->good=0;memset(p->block,0,sizeof(p->block));}
    if(v && v->scans){
        if(v->scans!=p->scans || fabsf(v->lag_s-p->lag)>1e-6f){
            p->scans=v->scans;p->lag=v->lag_s;
            float w=0.7853981634f/dt,z=.5f*w*v->stride_s;
            float bank=fabsf(z)>1e-6f?sinf(v->scans*z)/(v->scans*sinf(z)):1;
            for(unsigned j=0;j<2;j++){
                float sn,cs;Math_FastSinCos(-w*(p->lag+(j?2:-1)*v->rank_s/3),&sn,&cs);
                p->correction[j]=times(Phasor_Multiply((Phasor){cs,sn},(Phasor){1,w*v->tau_s}),1/bank);
            }
        }
        AlphaBeta_t i=Math_Clarke(current);
        float value[7]={i.alpha,i.beta,i.alpha,i.beta,v->phase_v[0],v->phase_v[1],v->phase_v[2]};
        for(unsigned k=0;k<7;k++)Phasor_Accumulate(&p->block[k],value[k],k<2?c:c2,k<2?-s:-s2);
        ++p->good;
    }
    if(n!=15)return false;
    if(p->good==16){
        for(unsigned k=0;k<7;k++)p->block[k]=times(p->block[k],.125f);
        p->ripple=.5f*sqrtf(Phasor_Energy(add(p->block[0],jtimes(p->block[1]))));
        if(p->cycles<SETTLE)p->drive=Math_Clamp(p->drive+.22f*(1.30f-p->ripple),.23f,1.65f);
        else if((p->cycles-SETTLE)%PERIODS>=2){
            HfiPoleGroup *dst=&p->group[((p->cycles-SETTLE)/(5u*PERIODS))&1u][group];
            for(unsigned k=0;k<7;k++){
                Phasor h=p->block[k];
                if(k>=4)h=Phasor_Multiply(h,p->correction[k==5]);
                dst->values[k]=add(dst->values[k],h);
            }
            ++dst->count;
        }
    }
    return ++p->cycles==SETTLE+REPEATS*PERIODS*5;
}
HfiPoleResult HfiPole_Solve(const HfiPoleProbe *p,unsigned half)
{
    Phasor i[5][2],v[5][2],fund={0};
    HfiPoleResult r={.drive=p->drive,.ripple=p->ripple};
    for(unsigned k=0;k<5;k++){
        const HfiPoleGroup *g=&p->group[half][k];
        if(g->count<8)return r;
        float n=1.0f/g->count;
        if(k==0)fund=times(add(g->values[0],jtimes(g->values[1])),.5f*n);
        i[k][0]=times(g->values[2],n);i[k][1]=times(g->values[3],n);
        v[k][0]=times(Phasor_Subtract(times(g->values[4],2),add(g->values[5],g->values[6])),n/3);
        v[k][1]=times(Phasor_Subtract(g->values[5],g->values[6]),.577350269f*n);
    }
    Phasor ax=Phasor_Subtract(i[1][0],i[2][0]),ay=Phasor_Subtract(i[1][1],i[2][1]);
    Phasor bx=Phasor_Subtract(i[3][0],i[4][0]),by=Phasor_Subtract(i[3][1],i[4][1]);
    Phasor det=cross(ax,ay,bx,by);
    float denom=(Phasor_Energy(ax)+Phasor_Energy(ay))*(Phasor_Energy(bx)+Phasor_Energy(by));
    if(denom<1e-8f)return r;
    r.pilot_condition=sqrtf(Phasor_Energy(det)/denom);
    if(r.pilot_condition<.20f)return r;
    Phasor u=divide(cross(i[0][0],i[0][1],bx,by),det);
    Phasor w=divide(cross(ax,ay,i[0][0],i[0][1]),det);
    for(unsigned j=0;j<2;j++){
        Phasor pred=add(Phasor_Multiply(u,Phasor_Subtract(v[1][j],v[2][j])),
                       Phasor_Multiply(w,Phasor_Subtract(v[3][j],v[4][j])));
        r.residual[j]=Phasor_Subtract(v[0][j],pred);
    }
    Phasor plus=times(add(r.residual[0],jtimes(r.residual[1])),.5f);
    r.residual_v=sqrtf(Phasor_Energy(plus));r.fundamental=fund;
    /* Negative second derivative of flux on +D. Convert V2 to flux via -j,
     * then undo the temporal phase of the squared positive current sequence. */
    Phasor signed_axis=Phasor_Multiply(Phasor_Multiply(fund,fund),conjugate(jtimes(plus)));
    r.angle=atan2f(signed_axis.imag,signed_axis.real);r.valid=isfinite(r.angle)&&r.residual_v>0;
    return r;
}
