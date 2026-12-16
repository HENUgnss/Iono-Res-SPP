#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "ionospp_observation_metadata.h"

void ionospp_metadata_write(FILE *f,const obsd_t *obs,int n) {
    int i,k,w;double tow;
    for(i=0;i<n;i++)for(k=0;k<NFREQ+NEXOBS;k++)if(obs[i].P[k]&&obs[i].code[k]) {
        const obsd_t *o=obs+i;const ionospp_raw_bias_t *b=o->bias+k;
        if(!b->metadata)continue;
        tow=time2gpst(o->time,&w);
        fprintf(f,"%d %.17g %u %u %.17g %.17g %.9g %u %u %.9g %.9g %u %.17g %.17g %.17g %.17g %d %d %.17g %.17g %d %016llx %.17g %.17g %d\n",
            w,tow,o->sat,o->code[k],o->P[k],o->L[k],o->D[k],o->SNR[k],o->Pstd_state[k],
            o->Pstd[k],o->alignment_std[k],b->present,b->full,b->full_sigma,b->satellite,b->satellite_sigma,
            b->ref_sys,b->ref_code,b->ref_hz,b->signal_hz,b->segment,b->profile,b->raw_time_offset_ns,b->raw_rate_mps,b->alignment_flags);
    }
}

static int match(const obs_t *obs,gtime_t t,int sat,int code,double p,double l,double d,int snr,int *row,int *slot) {
    int lo=0,hi=obs->n,i,k,found=0;
    while(lo<hi){int mid=lo+(hi-lo)/2;if(timediff(obs->data[mid].time,t)<-1e-6)lo=mid+1;else hi=mid;}
    for(i=lo;i<obs->n&&fabs(timediff(obs->data[i].time,t))<1e-6;i++)if(obs->data[i].sat==sat)
        for(k=0;k<NFREQ+NEXOBS;k++)if(obs->data[i].code[k]==code&&obs->data[i].P[k]!=0) {
            const obsd_t *o=obs->data+i;
            if(fabs(o->P[k]-p)>.000501||fabs(o->L[k]-l)>.000501||fabs(o->D[k]-d)>.001||o->SNR[k]!=snr)return 0;
            *row=i;*slot=k;found++;
        }
    return found==1;
}

int ionospp_metadata_load(const char *path,obs_t *obs) {
    FILE *f;char line[2048];int pass,count=0,expected=0,ok=0;unsigned char *seen=NULL;
    if(!path||!*path)return 1;
    if(!obs||obs->n<=0||!(f=fopen(path,"r")))return 0;
    if(!fgets(line,sizeof(line),f)||strcmp(line,"#IONOSPP_IF_METADATA 1\n"))goto done;
    sortobs(obs);
    for(int i=0;i<obs->n;i++)for(int k=0;k<NFREQ+NEXOBS;k++)
        if(obs->data[i].P[k]&&obs->data[i].code[k])expected++;
    if((size_t)obs->n>SIZE_MAX/(NFREQ+NEXOBS))goto done;
    seen=(unsigned char*)calloc((size_t)obs->n,NFREQ+NEXOBS);if(!seen)goto done;
    for(pass=0;pass<2;pass++) {
        rewind(f);if(!fgets(line,sizeof(line),f))goto done;count=0;
        while(fgets(line,sizeof(line),f)) {
            int w,sat,code,snr,state,row=0,slot=0,consumed=0;double tow,p,l,d,sigma,align;
            ionospp_raw_bias_t b={0};
            if(line[0]=='#'){if(strncmp(line,"#SHA256 ",8))goto done;break;}
            if(sscanf(line,"%d %lf %d %d %lf %lf %lf %d %d %lf %lf %u %lf %lf %lf %lf %d %d %lf %lf %d %llx %lf %lf %d %n",
                &w,&tow,&sat,&code,&p,&l,&d,&snr,&state,&sigma,&align,&b.present,&b.full,&b.full_sigma,
                &b.satellite,&b.satellite_sigma,&b.ref_sys,&b.ref_code,&b.ref_hz,&b.signal_hz,&b.segment,&b.profile,
                &b.raw_time_offset_ns,&b.raw_rate_mps,&b.alignment_flags,&consumed)!=25||!consumed||line[consumed]!=0||
                w<0||w>65535||!isfinite(tow)||tow<0||tow>=604800||sat<1||sat>MAXSAT||code<1||code>MAXCODE||
                !isfinite(p)||!isfinite(l)||!isfinite(d)||snr<0||snr>255||state<0||state>3||b.present>15||
                !isfinite(align)||align<0||
                !match(obs,gpst2time(w,tow),sat,code,p,l,d,snr,&row,&slot))goto done;
            if(!pass){if(seen[(size_t)row*(NFREQ+NEXOBS)+slot]++)goto done;}
            else {
                obsd_t *o=obs->data+row;
                o->time=gpst2time(w,tow);o->P[slot]=p;o->L[slot]=l;o->D[slot]=(float)d;o->Pstd[slot]=(float)sigma;
                o->Pstd_state[slot]=(unsigned char)state;o->alignment_std[slot]=(float)align;
                b.metadata=1;b.realtime_device_only=1;b.pstd_state=state;b.pstd=(float)sigma;b.alignment_std=(float)align;
                o->bias[slot]=b;
            }
            count++;
        }
        if(ferror(f)||count==0||count!=expected)goto done;
    }
    ok=1;
done:free(seen);fclose(f);return ok;
}
