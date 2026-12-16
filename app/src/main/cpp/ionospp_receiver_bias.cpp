#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <pthread.h>
#include "ionospp_receiver_bias.h"
#include "ionospp_iflc.h"
#include "ionospp_observation.h"
#define LIMIT 4096
static pthread_mutex_t mu=PTHREAD_MUTEX_INITIALIZER;
static ionospp_receiver_bias_t *models;
static int count;
static unsigned long long model_id;
unsigned long long ionospp_bias_profile(const char *s){
    unsigned long long h=14695981039346656037ULL;
    if(!s||!*s)return 0;while(*s){h^=(unsigned char)*s++;h*=1099511628211ULL;}return h;
}
static int qualified_signal(int sys,int code,double hz){
    int band=ionospp_signal_band(sys,(unsigned char)code);double f;
    if(code<=0||code>MAXCODE||!getcodepri(sys,(unsigned char)code,NULL)||band<0||!isfinite(hz))return 0;
    if(sys==SYS_GLO){int k;for(k=-7;k<=6;k++)if(fabs(hz-((band==0?FREQ1_GLO:FREQ2_GLO)+k*(band==0?DFRQ1_GLO:DFRQ2_GLO)))<1000)return 1;return 0;}
    /* Native band 1 stores BeiDou B1I (RINEX C2*, 1561.098 MHz).
     * B2I is band 4 (C7*, 1207.14 MHz); RINEX digit 2 is not BDS B2. */
    f=band==0?FREQ1:band==1?(sys==SYS_CMP?FREQ1_CMP:FREQ2):band==2?FREQ5:band==3?FREQ3_CMP:FREQ7;
    return fabs(f-hz)<1000;
}
static int r0(int sys,int code,double hz){return sys==SYS_GPS&&code==CODE_L1C&&fabs(hz-FREQ1)<1000;}
/* First qualified reference set, exercised as distinct code identities.
 * Other references remain unavailable until their vectors are registered. */
static int reference_supported(int sys,int code,double hz){
    if(!qualified_signal(sys,code,hz))return 0;
    if(sys==SYS_GPS)return code==CODE_L1C||code==CODE_L1P||code==CODE_L2C||code==CODE_L5Q;
    if(sys==SYS_GAL)return code==CODE_L1C||code==CODE_L5Q||code==CODE_L7Q;
    if(sys==SYS_CMP)return code==CODE_L2I||code==CODE_L1P||code==CODE_L5P||code==CODE_L6I;
    if(sys==SYS_GLO)return code==CODE_L1C||code==CODE_L2C;
    if(sys==SYS_QZS)return code==CODE_L1C||code==CODE_L2L||code==CODE_L5Q;
    return 0;
}
void ionospp_receiver_bias_clear(void){pthread_mutex_lock(&mu);free(models);models=NULL;count=0;model_id=0;pthread_mutex_unlock(&mu);}
void ionospp_receiver_bias_summary(char *out,int size){pthread_mutex_lock(&mu);
    if(out&&size>0){if(count)snprintf(out,size,"Loaded %d receiver/bridge records; model_id=%016llx (session only).",count,model_id);
        else snprintf(out,size,"No receiver-bias model loaded (session only).");}pthread_mutex_unlock(&mu);}
int ionospp_receiver_bias_load(const char *path,char *error,int size){
    FILE *f;char line[1024],extra;int n=0,ln=0,i,ok=0;unsigned long long file_id=14695981039346656037ULL;ionospp_receiver_bias_t *a=(ionospp_receiver_bias_t*)calloc(LIMIT,sizeof(*a));
    if(!a||!path||!(f=fopen(path,"r"))){free(a);if(error&&size)snprintf(error,size,"cannot open receiver-bias model");return 0;}
    while(fgets(line,sizeof(line),f)){
        ionospp_receiver_bias_t r={0};const unsigned char *byte=(const unsigned char*)line;
        while(*byte){file_id^=*byte++;file_id*=1099511628211ULL;}
        ln++;if(line[0]=='#'||line[0]=='\n'||line[0]=='\r')continue;
        if(n==LIMIT||sscanf(line,"%d,%llx,%d,%d,%d,%lf,%d,%d,%lf,%lf,%lf,%lf,%lf,%lf %c",
           &r.kind,&r.profile,&r.segment,&r.sys,&r.code,&r.hz,&r.ref_sys,&r.ref_code,&r.ref_hz,
           &r.start,&r.end,&r.bias,&r.sigma,&r.covariance,&extra)!=14)goto done;
        if((r.kind!=1&&r.kind!=2)||!r.profile||r.segment<0||!qualified_signal(r.sys,r.code,r.hz)||
           !reference_supported(r.ref_sys,r.ref_code,r.ref_hz)||(r.kind==2&&!reference_supported(r.sys,r.code,r.hz))||!isfinite(r.start)||!isfinite(r.end)||r.start>=r.end||
           !isfinite(r.bias)||fabs(r.bias)>1e-3||!isfinite(r.sigma)||r.sigma<0||r.sigma>100e-9||
           (!isnan(r.covariance)&&(!isfinite(r.covariance)||fabs(r.covariance)>r.sigma*100e-9))||
           (r.kind==2&&!r0(r.ref_sys,r.ref_code,r.ref_hz)))goto done;
        for(i=0;i<n;i++)if(a[i].kind==r.kind&&a[i].profile==r.profile&&a[i].segment==r.segment&&
           a[i].sys==r.sys&&a[i].code==r.code&&fabs(a[i].hz-r.hz)<1&&a[i].ref_sys==r.ref_sys&&
           a[i].ref_code==r.ref_code&&fabs(a[i].ref_hz-r.ref_hz)<1&&r.start<a[i].end&&a[i].start<r.end)goto done;
        a[n++]=r;
    }
    if(ferror(f)||!n)goto done;
    pthread_mutex_lock(&mu);free(models);models=a;count=n;model_id=file_id;pthread_mutex_unlock(&mu);a=NULL;ok=n;
done:
    fclose(f);free(a);if(error&&size)snprintf(error,size,ok?"loaded %d receiver/bridge records":"invalid/overlapping receiver-bias model at line %d",ok?ok:ln);return ok;
}
static const ionospp_receiver_bias_t *find(int kind,const ionospp_raw_bias_t *b,int sys,int code,double epoch){
    int i;for(i=0;i<count;i++){
        const ionospp_receiver_bias_t *r=models+i;
        if(r->kind!=kind||r->profile!=b->profile||r->segment!=b->segment||epoch<r->start||epoch>=r->end)continue;
        if(kind==1){if(r->sys!=sys||r->code!=code||fabs(r->hz-b->signal_hz)>=1000||r->ref_sys!=b->ref_sys||r->ref_code!=b->ref_code||fabs(r->ref_hz-b->ref_hz)>=1000)continue;}
        else if(r->sys!=b->ref_sys||r->code!=b->ref_code||fabs(r->hz-b->ref_hz)>=1000)continue;
        return r;
    }return NULL;
}
static int compose(double *v,double sigma,double covariance){
    double bound=sqrt(*v)*sigma;
    if(isnan(covariance)){*v=pow(sqrt(*v)+sigma,2);return 1;}
    if(fabs(covariance)>bound+1e-30)return 0;
    *v+=sigma*sigma+2*covariance;if(*v<0&&*v> -1e-30)*v=0;return *v>=0;
}
int ionospp_composite_bias(const obsd_t *o,int slot,double *seconds,double *variance,unsigned *source){
    const ionospp_raw_bias_t *b;const ionospp_receiver_bias_t *r;double v=0,x=0,epoch;
    int sys,ok=0;unsigned src=IONOSPP_BIAS_SRC_ANDROID_ISB;
    if(!o||slot<0||slot>=NFREQ+NEXOBS)return 0;b=o->bias+slot;
    /* V3 is an explicit legacy caller contract: qualified Full referenced to
     * GPS L1 C/A. New metadata never falls back to that ambiguous storage. */
    if(!b->metadata){if(o->sat_isb_ref_sys!=SYS_GPS||!o->sat_isb_valid[slot]||!isfinite(o->sat_isb[slot])||
        !isfinite(o->sat_isb_std[slot])||o->sat_isb_std[slot]<0||o->sat_isb_std[slot]>100e-9)return 0;
        x=o->sat_isb[slot];v=o->sat_isb_std[slot]*o->sat_isb_std[slot];ok=1;goto result;}
    sys=satsys(o->sat,NULL);
    if(!reference_supported(b->ref_sys,b->ref_code,b->ref_hz)||!qualified_signal(sys,o->code[slot],b->signal_hz))return 0;
    epoch=timediff(o->time,gpst2time(0,0));
    /* Realtime accepts the already qualified device Full ISB only. A
     * satellite-only value or a noncanonical reference cannot be completed
     * by a process-global CSV loaded by an old/research caller. */
    if(b->realtime_device_only){
        if(!r0(b->ref_sys,b->ref_code,b->ref_hz)||!(b->present&1)||
           !isfinite(b->full)||fabs(b->full)>1e-3)return 0;
        if(b->present&2){
            if(!isfinite(b->full_sigma)||b->full_sigma<0||b->full_sigma>100e-9)return 0;
            v=b->full_sigma*b->full_sigma;
        }else if(sys==SYS_QZS){
            /* Explicit engineering prior, not a fabricated HAL sigma. */
            v=20e-9*20e-9;src|=IONOSPP_BIAS_SRC_SIGMA_PRIOR;
        }else return 0;
        x=b->full;ok=1;goto result;
    }
    pthread_mutex_lock(&mu);
    if((b->present&3)==3&&isfinite(b->full)&&isfinite(b->full_sigma)&&b->full_sigma>=0&&b->full_sigma<=100e-9){x=b->full;v=b->full_sigma*b->full_sigma;}
    else if((b->present&12)==12&&isfinite(b->satellite)&&isfinite(b->satellite_sigma)&&b->satellite_sigma>=0&&b->satellite_sigma<=100e-9&&
            (r=find(1,b,sys,o->code[slot],epoch))){
        x=b->satellite+r->bias;v=b->satellite_sigma*b->satellite_sigma;
        if(!compose(&v,r->sigma,r->covariance))goto unlock;src|=IONOSPP_BIAS_SRC_RECEIVER_MODEL;
    }else goto unlock;
    if(!r0(b->ref_sys,b->ref_code,b->ref_hz)){
        r=find(2,b,sys,o->code[slot],epoch);if(!r||!compose(&v,r->sigma,r->covariance))goto unlock;
        x+=r->bias;src|=IONOSPP_BIAS_SRC_REFERENCE_BRIDGE;
    }
    ok=isfinite(x)&&fabs(x)<=1e-3&&isfinite(v)&&sqrt(v)<=100e-9;
unlock: pthread_mutex_unlock(&mu);
result: if(!ok)return 0;if(seconds)*seconds=x;if(variance)*variance=v;if(source)*source=src;return 1;
}


