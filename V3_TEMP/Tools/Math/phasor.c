#include "phasor.h"
#include <math.h>
Phasor Phasor_Multiply(Phasor a,Phasor b)
{
    return (Phasor){a.real*b.real-a.imag*b.imag,a.real*b.imag+a.imag*b.real};
}
Phasor Phasor_Subtract(Phasor a,Phasor b)
{
    return (Phasor){a.real-b.real,a.imag-b.imag};
}
float Phasor_Energy(Phasor a){return a.real*a.real+a.imag*a.imag;}
float Phasor_RealRatio(Phasor a,Phasor b,float b2)
{
    return (a.real*b.real+a.imag*b.imag)/b2;
}

float Math_MedianInPlace(float *values,unsigned count)
{
    if(!values || !count)return NAN;
    for(unsigned i=1;i<count;i++){
        float value=values[i];
        unsigned j=i;
        while(j && values[j-1u]>value){values[j]=values[j-1u];--j;}
        values[j]=value;
    }
    return 0.5f*(values[(count-1u)/2u]+values[count/2u]);
}

Phasor Phasor_Fundamental8(const float x[8],float scale)
{
    const float c=0.70710678f;
    return (Phasor){
        (x[0]-x[4]+c*(x[1]-x[3]-x[5]+x[7]))*scale,
        (x[2]-x[6]+c*(x[1]+x[3]-x[5]-x[7]))*scale
    };
}

void Phasor_Accumulate(Phasor *sum,float sample,float sine,float cosine)
{
    sum->real+=sample*sine; sum->imag+=sample*cosine;
}

int Phasor_SecondHarmonicAxis12(const float response[12],float minimum_squared,float *axis_rad)
{
    static const Phasor weights[6]={{1,0},{0.5f,0.8660254f},{-0.5f,0.8660254f},
                                    {-1,0},{-0.5f,-0.8660254f},{0.5f,-0.8660254f}};
    Phasor sum={0};
    for(unsigned i=0;i<12u;++i)
        Phasor_Accumulate(&sum,response[i],weights[i%6u].real,weights[i%6u].imag);
    float sine=sum.imag*(2.0f/12.0f),cosine=sum.real*(2.0f/12.0f);
    if(!(sine*sine+cosine*cosine>=minimum_squared))return 0;
    *axis_rad=0.5f*atan2f(-cosine,sine);
    return 1;
}
