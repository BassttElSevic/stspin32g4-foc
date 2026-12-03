/* Offline M3508 measurements. Build and CSV schemas: identify_motor --help. */
#include "Electrical/motor_identification.h"
#include <ctype.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const double two_pi=6.2831853071795864769;
typedef struct { double v[4]; } Row;

static void fail(const char *why)
{
    fprintf(stderr,"identify_motor: %s\n",why);
    exit(EXIT_FAILURE);
}

static double number_arg(const char *s)
{
    char *end;
    double x=strtod(s,&end);
    if(end==s || *end || !isfinite(x))fail("invalid numeric argument");
    return x;
}

/* Instrument export: one header and plain decimal data, comma separator. */
static Row *read_csv(const char *path,const char *header,unsigned columns,size_t *count)
{
    FILE *f=fopen(path,"rb");
    if(!f)fail("cannot open measurement file");
    char line[1024];
    if(!fgets(line,sizeof(line),f))fail("empty CSV");
    line[strcspn(line,"\r\n")]=0;
    const char *h=line;
    if(!strncmp(h,"\xef\xbb\xbf",3))h+=3;
    if(strcmp(h,header)){fprintf(stderr,"expected header: %s\n",header);exit(EXIT_FAILURE);}
    size_t n=0,capacity=0;
    Row *rows=NULL;
    while(fgets(line,sizeof(line),f)){
        char *s=line;
        while(isspace((unsigned char)*s))s++;
        if(!*s)continue;
        Row row={{0}};
        for(unsigned j=0;j<columns;j++){
            char *end;
            row.v[j]=strtod(s,&end);
            if(end==s || !isfinite(row.v[j]))fail("missing or non-finite CSV measurement");
            while(isspace((unsigned char)*end))end++;
            if(j+1<columns && *end!=',')fail("too few CSV columns");
            if(j+1==columns && *end)fail("unexpected trailing CSV field");
            s=end+(*end==',');
        }
        if(n==capacity){
            capacity=capacity?2*capacity:256;
            Row *next=realloc(rows,capacity*sizeof(*rows));
            if(!next)fail("cannot allocate measurement buffer");
            rows=next;
        }
        rows[n++]=row;
    }
    if(ferror(f))fail("error reading measurement file");
    fclose(f);
    if(!n)fail("CSV has no measurements");
    *count=n;
    return rows;
}

static void resistance(const Row *rows,size_t n,double step,double lsb)
{
    if(n!=IDENTIFICATION_RS_POINTS || step<=0 || lsb<=0)
        fail("Rs needs three ascending settled plateaus and positive step/voltage resolution");
    IdentificationPlateau_t first[IDENTIFICATION_RS_POINTS],full[IDENTIFICATION_RS_POINTS];
    for(unsigned k=0;k<IDENTIFICATION_RS_POINTS;k++){
        const double *v=rows[k].v;
        first[k]=(IdentificationPlateau_t){v[0],v[1]};
        full[k]=(IdentificationPlateau_t){(v[0]+v[2])/2,(v[1]+v[3])/2};
    }
    float r;
    if(!Identification_ResistanceBlocks(full,first,(float)step,(float)lsb,&r))
        fail("Rs fit rejected: check ordering, resolution and first/second half repeatability");
    printf("Rs_phase_ohm=%.9g\n",(double)r);
}

static IdentificationAcResult_t ac_block(const Row *r,size_t n,double omega,double tau,
                                        double lsb,double *worst_residual)
{
    double cosine[2]={0},minus_sine[2]={0},mean[2]={0},residual[2]={0};
    for(size_t j=0;j<n;j++){
        double angle=omega*(r[j].v[0]-r[0].v[0]);
        for(unsigned k=0;k<2;k++){
            double x=r[j].v[k+1];
            cosine[k]+=x*cos(angle);
            minus_sine[k]-=x*sin(angle);
            mean[k]+=x/n;
        }
    }
    for(size_t j=0;j<n;j++){
        double angle=omega*(r[j].v[0]-r[0].v[0]);
        for(unsigned k=0;k<2;k++){
            double fit=mean[k]+2.0/n*(cosine[k]*cos(angle)-minus_sine[k]*sin(angle));
            double error=r[j].v[k+1]-fit;
            residual[k]+=error*error;
        }
    }
    for(unsigned k=0;k<2;k++){
        double amplitude=2.0/n*hypot(cosine[k],minus_sine[k]);
        if(amplitude<(k==0?0.06:2*lsb))fail("AC current or measured voltage fundamental too small");
        double ratio=sqrt(2*residual[k]/n)/amplitude;
        if(ratio>*worst_residual)*worst_residual=ratio;
        if(ratio>0.20)fail("AC residual exceeds 20% of fundamental RMS; check clipping, PWM filtering, alignment and frequency");
    }
    /* Identification_AcImpedance accepts unnormalized sums. Use the
     * measured-terminal RC time constant only on the voltage projection. */
    IdentificationAcSum_t sums={cosine[0],minus_sine[0],cosine[1],minus_sine[1]};
    IdentificationAcResult_t result;
    if(!Identification_AcImpedance(sums,(unsigned)n,(float)omega,(float)tau,&result) ||
       result.resistance_ohm<=0 || result.inductance_h<=0)
        fail("non-passive impedance; check voltage/current polarity, alignment and timing");
    return result;
}

static void inductance(const Row *r,size_t n,double f,double tau,double lsb,const char *axis)
{
    if(f<=0 || tau<0 || lsb<=0 || n<24 || n%2 || n/2>4294967295u)fail("invalid AC records or options");
    double dt=(r[n-1].v[0]-r[0].v[0])/(n-1);
    if(!(dt>0) || f*dt>1.0/12.0)fail("need at least twelve samples per cycle");
    for(size_t j=1;j<n;j++){
        if(fabs(r[j].v[0]-r[j-1].v[0]-dt)>0.02*dt ||
           fabs((r[j].v[0]-r[0].v[0])-j*dt)>0.05*dt)
            fail("timestamps must form a uniform gap-free grid");
    }
    size_t half=n/2;
    double cycles=half*dt*f;
    if(round(cycles)<1 || fabs(cycles-round(cycles))>0.001)
        fail("each half-record must cover an integer number of cycles, without a duplicate endpoint");
    double residual=0;
    IdentificationAcResult_t a=ac_block(r,half,two_pi*f,tau,lsb,&residual);
    IdentificationAcResult_t b=ac_block(r+half,half,two_pi*f,tau,lsb,&residual);
    double l=0.5*((double)a.inductance_h+b.inductance_h);
    if(fabs(a.inductance_h-b.inductance_h)>0.25*l)fail("inductance differs by more than 25% between halves");
    printf("L%s_H=%.9g\nR_ac_effective_ohm=%.9g\nmax_residual_fraction=%.5g\n",
           axis,l,0.5*((double)a.resistance_ohm+b.resistance_ohm),residual);
}

static void flux(const Row *r,size_t n,double min_peak)
{
    const uint32_t hz=1000000u;
    CoastHalfWave_t state={0};
    unsigned accepted=0;
    double mean=0,m2=0;
    if(min_peak<=0.06)fail("minimum peak must exceed the 0.06 V zero-crossing hysteresis");
    uint32_t previous_tick=0;
    for(size_t j=0;j<n;j++){
        double us=(r[j].v[0]-r[0].v[0])*hz;
        if(!(us>=0 && us<=4294967295.0))fail("invalid coast time span");
        uint32_t tick=(uint32_t)llround(us);
        if(j && (tick<=previous_tick || tick-previous_tick>hz/500u))
            fail("coast timestamps must increase with no gaps over 2 ms");
        previous_tick=tick;
        float value,seconds;
        if(Identification_CoastHalf(&state,(float)r[j].v[1],tick,hz,(float)min_peak,&value,&seconds)){
            accepted++;
            double delta=value-mean;
            mean+=delta/accepted;
            m2+=delta*(value-mean);
        }
    }
    if(accepted<4)fail("need at least four valid coast half waves; check polarity, amplitude, speed and waveform");
    double variation=sqrt(m2/(accepted-1))/mean;
    if(variation>0.15)fail("coast flux varies by over 15%; check offset, load current and clipping");
    printf("phase_peak_flux_Wb=%.9g\naccepted_half_waves=%u\nrelative_sd=%.5g\n",mean,accepted,variation);
}

static void help(void)
{
    puts("Offline analysis, CSV header names are case sensitive.\n"
         "  identify_motor rs FILE MIN_STEP_A VOLTAGE_LSB_V\n"
         "    i_first_a,v_first_v,i_second_a,v_second_v (two equal settled half-window means per plateau)\n"
         "  identify_motor ld|lq FILE FREQUENCY_HZ VOLTAGE_RC_TAU_S VOLTAGE_LSB_V\n"
         "    time_s,current_a,voltage_v (same-axis, synchronized phase-equivalent terminal samples)\n"
         "  identify_motor flux FILE MIN_LINE_PEAK_V\n"
         "    time_s,line_emf_v (open-circuit signed line-to-line EMF, calibrated offset removed)");
}

int main(int argc,char **argv)
{
    if(argc==2 && !strcmp(argv[1],"--help")){help();return 0;}
    if(argc<3){help();return 1;}
    size_t n;
    Row *data;
    if(!strcmp(argv[1],"rs") && argc==5){
        data=read_csv(argv[2],"i_first_a,v_first_v,i_second_a,v_second_v",4,&n);
        resistance(data,n,number_arg(argv[3]),number_arg(argv[4]));
    }else if((!strcmp(argv[1],"ld") || !strcmp(argv[1],"lq")) && argc==6){
        data=read_csv(argv[2],"time_s,current_a,voltage_v",3,&n);
        inductance(data,n,number_arg(argv[3]),number_arg(argv[4]),number_arg(argv[5]),argv[1]+1);
    }else if(!strcmp(argv[1],"flux") && argc==4){
        data=read_csv(argv[2],"time_s,line_emf_v",2,&n);
        flux(data,n,number_arg(argv[3]));
    }else{help();return 1;}
    free(data);
    return 0;
}
