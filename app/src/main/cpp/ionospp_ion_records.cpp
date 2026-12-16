/* RINEX 3 Table A5 and RINEX4.02 A35-A37. BDS headers retain complete
 * source/hour candidates. An hour mark is never fabricated into a dated epoch. */
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <pthread.h>
#include "ionospp_ion_records.h"
#include "bds_b1i.h"
#include "ionospp_qzss.h"
#include "ntcmg.h"
#include <stdio.h>
#include <time.h>
static pthread_mutex_t live_mutex=PTHREAD_MUTEX_INITIALIZER;
static nav_t live;
static int parameter_count(int model){return model==ION_RECORD_GAL?4:model==ION_RECORD_BDGIM?9:8;}
int ionospp_gal_parameters_valid(const double p[4]) {
    return ntcmg_parameters_valid(p)&&isfinite(p[3])&&p[3]>=0&&p[3]<=31&&floor(p[3])==p[3];
}
static double lifetime(int model){
    bds_b1i_policy_t p;
    if(model==ION_RECORD_BDSK){bds_b1i_get_policy(&p);return p.max_hold_s;}
    return model==ION_RECORD_BDGIM?7200.:86400.;
}
static int validate(const ionospp_ion_record_t *r) {
    int i,n;if(!r||!r->transmit.time||!isfinite(r->transmit.sec)||r->sat<0||r->sat>MAXSAT)return 0;
    if(!((r->model==ION_RECORD_KLOB&&(r->sys==SYS_GPS||r->sys==SYS_QZS))||
       (r->model==ION_RECORD_BDSK&&r->sys==SYS_CMP)||
       (r->model==ION_RECORD_GAL&&r->sys==SYS_GAL)||
       (r->model==ION_RECORD_BDGIM&&r->sys==SYS_CMP)))return 0;
    if(r->sys==SYS_QZS&&(r->region!=ION_REGION_JAPAN&&r->region!=ION_REGION_WIDE))return 0;
    if(r->sys!=SYS_QZS&&r->region!=ION_REGION_GLOBAL)return 0;
    if(r->sat&&satsys(r->sat,NULL)!=r->sys)return 0;
    if(!memchr(r->family,0,sizeof(r->family)))return 0;
    if((r->model==ION_RECORD_KLOB&&strcmp(r->family,"LNAV")&&strcmp(r->family,"CNVX"))||
       (r->model==ION_RECORD_BDSK&&strcmp(r->family,"D1D2"))||
       (r->model==ION_RECORD_GAL&&strcmp(r->family,"IFNV"))||
       (r->model==ION_RECORD_BDGIM&&strcmp(r->family,"CNVX")))return 0;
    n=parameter_count(r->model);if((r->present&((1U<<n)-1))!=((1U<<n)-1))return 0;
    for(i=0;i<n;i++)if(!isfinite(r->p[i]))return 0;
    if(r->model==ION_RECORD_BDSK&&!bds_b1i_parameters_valid(r->p))return 0;
    if(r->model==ION_RECORD_GAL&&!ionospp_gal_parameters_valid(r->p))return 0;
    return 1;
}
int ionospp_ion_add(nav_t *nav,const ionospp_ion_record_t *r) {
    int i,lo=0,hi;ionospp_ion_record_t *p;if(!nav||!validate(r))return 0;
    hi=nav->nion;
    while(lo<hi){int mid=lo+(hi-lo)/2;if(timediff(nav->ion_records[mid].transmit,r->transmit)<=1e-6)lo=mid+1;else hi=mid;}
    for(i=lo-1;i>=0&&fabs(timediff(nav->ion_records[i].transmit,r->transmit))<1e-6;i--){
        const ionospp_ion_record_t *a=nav->ion_records+i;
        if(a->sys==r->sys&&a->model==r->model&&a->region==r->region&&a->sat==r->sat&&
           !strcmp(a->family,r->family)&&fabs(timediff(a->transmit,r->transmit))<1e-6){
            long long first=a->received_utc_ms;nav->ion_records[i]=*r;
            if(first&&(!r->received_utc_ms||first<r->received_utc_ms))nav->ion_records[i].received_utc_ms=first;
            return 1;}
    }
    if(nav->nion==nav->nionmax){
        int cap=nav->nionmax?nav->nionmax*2:32;
        if(cap<0||cap>1000000)return 0;
        p=(ionospp_ion_record_t*)realloc(nav->ion_records,(size_t)cap*sizeof(*p));if(!p)return 0;
        nav->ion_records=p;nav->nionmax=cap;
    }
    memmove(nav->ion_records+lo+1,nav->ion_records+lo,(size_t)(nav->nion-lo)*sizeof(*p));
    nav->ion_records[lo]=*r;nav->nion++;return 1;
}
int ionospp_ion_clone(nav_t *dst,const nav_t *src){
    if(!dst||!src)return 0;dst->ion_records=NULL;dst->nion=dst->nionmax=0;
    dst->bds_ion_headers=NULL;dst->nbds_ion_headers=dst->nbds_ion_headers_max=0;
    dst->gal_ion_headers=NULL;dst->ngal_ion_headers=dst->ngal_ion_headers_max=0;
    if(src->nion){
        dst->ion_records=(ionospp_ion_record_t*)malloc((size_t)src->nion*sizeof(*dst->ion_records));if(!dst->ion_records)return 0;
        memcpy(dst->ion_records,src->ion_records,(size_t)src->nion*sizeof(*dst->ion_records));
        dst->nion=dst->nionmax=src->nion;
    }
    if(src->nbds_ion_headers){
        dst->bds_ion_headers=(ionospp_bds_header_t*)malloc((size_t)src->nbds_ion_headers*sizeof(*dst->bds_ion_headers));
        if(!dst->bds_ion_headers){free(dst->ion_records);dst->ion_records=NULL;dst->nion=dst->nionmax=0;return 0;}
        memcpy(dst->bds_ion_headers,src->bds_ion_headers,(size_t)src->nbds_ion_headers*sizeof(*dst->bds_ion_headers));
        dst->nbds_ion_headers=dst->nbds_ion_headers_max=src->nbds_ion_headers;
    }
    if(src->ngal_ion_headers){
        dst->gal_ion_headers=(ionospp_gal_header_t*)malloc((size_t)src->ngal_ion_headers*sizeof(*dst->gal_ion_headers));
        if(!dst->gal_ion_headers){
            free(dst->ion_records);dst->ion_records=NULL;dst->nion=dst->nionmax=0;
            free(dst->bds_ion_headers);dst->bds_ion_headers=NULL;dst->nbds_ion_headers=dst->nbds_ion_headers_max=0;
            return 0;
        }
        memcpy(dst->gal_ion_headers,src->gal_ion_headers,(size_t)src->ngal_ion_headers*sizeof(*dst->gal_ion_headers));
        dst->ngal_ion_headers=dst->ngal_ion_headers_max=src->ngal_ion_headers;
    }
    return 1;
}
int ionospp_gal_header_add(nav_t *nav,const ionospp_gal_header_t *c){
    ionospp_gal_header_t *p;int cap;
    if(!nav||!c||(c->present&7)!=7||(c->present&~15U)||c->hour< -1||c->hour>23||
       (c->sat&&satsys(c->sat,NULL)!=SYS_GAL)||!ionospp_gal_parameters_valid(c->p))return 0;
    if(nav->ngal_ion_headers==nav->ngal_ion_headers_max){
        cap=nav->ngal_ion_headers_max?nav->ngal_ion_headers_max*2:16;
        if(cap>65536||(p=(ionospp_gal_header_t*)realloc(nav->gal_ion_headers,(size_t)cap*sizeof(*p)))==NULL)return 0;
        nav->gal_ion_headers=p;nav->ngal_ion_headers_max=cap;
    }
    nav->gal_ion_headers[nav->ngal_ion_headers++]=*c;
    memcpy(nav->ion_gal,c->p,sizeof(c->p));nav->ion_gal_valid=1;
    return 1;
}
int ionospp_bds_header_add(nav_t *nav,const ionospp_bds_header_t *c){
    ionospp_bds_header_t *p;int cap;
    if(!nav||!c||c->hour< -1||c->hour>23||c->sat<0||c->sat>MAXSAT||
       (c->sat&&satsys(c->sat,NULL)!=SYS_CMP)||!bds_b1i_parameters_valid(c->p))return 0;
    if(nav->nbds_ion_headers==nav->nbds_ion_headers_max){
        cap=nav->nbds_ion_headers_max?nav->nbds_ion_headers_max*2:16;
        if(cap>65536||(p=(ionospp_bds_header_t*)realloc(nav->bds_ion_headers,(size_t)cap*sizeof(*p)))==NULL)return 0;
        nav->bds_ion_headers=p;nav->nbds_ion_headers_max=cap;
    }
    nav->bds_ion_headers[nav->nbds_ion_headers++]=*c;return 1;
}
static int orbit_rank(int type){return type>=BDS_ORBIT_GEO&&type<=BDS_ORBIT_MEO?type:4;}
static int find_limit(const nav_t *nav,int sys,int model,int region,gtime_t epoch,double max_age,ionospp_ion_record_t *out){
    int i,seen=0,best=-1,best_rank=5;double age_best=1e100;
    if(!nav||!epoch.time)return 0;
    for(i=nav->nion-1;i>=0;i--){
        const ionospp_ion_record_t *r=nav->ion_records+i;double age;int rank=0;
        if(model!=ION_RECORD_BDSK&&best>=0&&timediff(epoch,r->transmit)>age_best+1e-6)break;
        if(r->sys!=sys||r->model!=model||r->region!=region)continue;
        seen=1;age=timediff(epoch,r->transmit);
        if(age<(model==ION_RECORD_BDSK?0.0:-1e-6)||age>max_age||!validate(r))continue;
        if(model==ION_RECORD_BDSK)rank=orbit_rank(bds_b1i_source_orbit(nav,r->sat,epoch,r->source_detail));
        int earlier_tie=best>=0&&fabs(age-age_best)<1e-6&&
           (r->sat<nav->ion_records[best].sat||(r->sat==nav->ion_records[best].sat&&strcmp(r->family,nav->ion_records[best].family)<0));
        if(rank<best_rank||(rank==best_rank&&(age<age_best-1e-6||earlier_tie))){
            best=i;age_best=age;best_rank=rank;
        }
    }
    if(best<0)return seen?-1:0;if(out)*out=nav->ion_records[best];return 1;
}
int ionospp_ion_find(const nav_t *nav,int sys,int model,int region,gtime_t epoch,ionospp_ion_record_t *out){
    return find_limit(nav,sys,model,region,epoch,lifetime(model),out);
}
/* Hour-only metadata is a coarse preference, never an inferred calendar date
   or age. Prefer a marked hour no later than the current hour; if none exists,
   a static header tuple is still usable in permissive postprocessing. */
static int hour_class(int hour,int current){return hour<0?2:hour<=current?0:1;}
static int hour_preferred(int a,int b,int current){
    int ca=hour_class(a,current),cb=hour_class(b,current);
    if(ca!=cb)return ca<cb;
    return ca==0?a>b:ca==1?a<b:0;
}
static const ionospp_gal_header_t *gal_header_select(const nav_t *nav,gtime_t epoch){
    int best=-1,current=(int)(fmod(time2gpst(epoch,NULL),86400.)/3600.);
    for(int i=0;i<nav->ngal_ion_headers;i++){
        const ionospp_gal_header_t *c=nav->gal_ion_headers+i;
        if((c->present&7)!=7||!ionospp_gal_parameters_valid(c->p))continue;
        if(best<0||hour_preferred(c->hour,nav->gal_ion_headers[best].hour,current)||
           c->hour==nav->gal_ion_headers[best].hour)best=i;
    }
    return best<0?NULL:nav->gal_ion_headers+best;
}
static void select_undated_header(const nav_t *nav,gtime_t epoch,const bds_b1i_policy_t *policy,bds_b1i_selection_t *s)
{
    int i,best=-1,rank_best=5,prn_best=1000;
    int current=(int)(fmod(time2bdt(gpst2bdt(epoch),NULL),86400.)/3600.);
    s->candidate_count=nav->nbds_ion_headers;
    s->eligible_count=0;s->status=BDSK_INVALID;
    for(i=0;i<nav->nbds_ion_headers;i++){
        const ionospp_bds_header_t *c=nav->bds_ion_headers+i;
        int rank=orbit_rank(c->orbit_type),prn=0,better;
        if(!bds_b1i_parameters_valid(c->p))continue;
        if(!policy->require_time)s->eligible_count++;
        if(c->sat)satsys(c->sat,&prn);else prn=1000;
        const ionospp_bds_header_t *old=best>=0?nav->bds_ion_headers+best:NULL;
        better=!old||rank<rank_best;
        if(old&&rank==rank_best){
            better=hour_preferred(c->hour,old->hour,current);
            if(c->hour==old->hour){
                int file=strcmp(c->source_file,old->source_file);
                better=prn<prn_best||(prn==prn_best&&(file<0||
                    (file==0&&MAX(c->alpha_line,c->beta_line)>MAX(old->alpha_line,old->beta_line))));
            }
        }
        if(better){
            best=i;rank_best=rank;prn_best=prn;
        }
    }
    if(best<0)return;
    const ionospp_bds_header_t *c=nav->bds_ion_headers+best;
    memcpy(s->p,c->p,sizeof(c->p));s->present_mask=255;s->source_satellite=c->sat;
    s->source_orbit=c->orbit_type;s->coarse_hour=c->hour;
    s->alpha_line=c->alpha_line;s->beta_line=c->beta_line;
    s->quality_flags|=BDSK_Q_TIME_UNKNOWN;
    if(c->hour>=0)s->quality_flags|=BDSK_Q_TIME_COARSE;
    s->source_kind=BDS_IONO_SOURCE_RINEX;strcpy(s->source,"RINEX_HEADER");strcpy(s->family,"D1D2");
    snprintf(s->source_file,sizeof(s->source_file),"%s",c->source_file);
    /* The RINEX tuple remains valid without a date. Only explicit strict
       replay rejects it; default postprocessing marks TIME_UNKNOWN. */
    s->status=policy->require_time?BDSK_TIME_REQUIRED:BDSK_SELECTED;
}
int bds_b1i_select(const nav_t *nav,gtime_t epoch,const double *pos,
                  const bds_b1i_policy_t *given,bds_b1i_selection_t *s)
{
    bds_b1i_policy_t policy;ionospp_ion_record_t r={0};int result,i;double youngest=1e100,future=1e100;
    if(!s)return 0;memset(s,0,sizeof(*s));s->age_s=-1;s->coarse_hour=-1;
    if(given)policy=*given;else bds_b1i_get_policy(&policy);
    s->max_hold_s=policy.max_hold_s;
    if(!nav||!epoch.time||!isfinite(epoch.sec)||!isfinite(policy.max_hold_s)||policy.max_hold_s<=0||policy.max_hold_s>86400||
       (policy.require_time!=0&&policy.require_time!=1)||(policy.require_service!=0&&policy.require_service!=1)||
       (policy.trace_detail!=0&&policy.trace_detail!=1)){s->status=BDSK_INVALID;return 0;}
    for(i=0;i<nav->nion;i++)if(nav->ion_records[i].sys==SYS_CMP&&nav->ion_records[i].model==ION_RECORD_BDSK){
        double age=timediff(epoch,nav->ion_records[i].transmit);s->candidate_count++;
        if(age>=0&&age<=policy.max_hold_s&&validate(nav->ion_records+i))s->eligible_count++;
    }
    result=find_limit(nav,SYS_CMP,ION_RECORD_BDSK,0,epoch,policy.max_hold_s,&r);
    if(result<0){
        for(i=0;i<nav->nion;i++)if(nav->ion_records[i].sys==SYS_CMP&&nav->ion_records[i].model==ION_RECORD_BDSK){
            double age=timediff(epoch,nav->ion_records[i].transmit);
            if(age>=0&&age<youngest){youngest=age;r=nav->ion_records[i];}
            else if(age<0&&youngest==1e100&&-age<future){future=-age;r=nav->ion_records[i];}
        }
        s->age_s=youngest==1e100?-1:youngest;
        s->status=youngest==1e100?BDSK_FUTURE:youngest>policy.max_hold_s?BDSK_POLICY_EXPIRED:BDSK_INVALID;
        memcpy(s->p,r.p,sizeof(s->p));s->present_mask=r.present;s->transmit=r.transmit;
        s->received_utc_ms=r.received_utc_ms;s->source_satellite=r.sat;
        s->source_orbit=bds_b1i_source_orbit(nav,r.sat,epoch,r.source_detail);
        memcpy(s->family,r.family,sizeof(s->family));
        snprintf(s->source,sizeof(s->source),"%s",r.source==ION_SOURCE_RINEX?"RINEX4_ION":"ANDROID_D1D2");
        snprintf(s->source_file,sizeof(s->source_file),"%s",r.source_file);
        return 0; /* History exists: never fall through to a header/last-value set. */
    }
    if(result==1){
        memcpy(s->p,r.p,sizeof(s->p));s->present_mask=r.present;s->transmit=r.transmit;
        s->received_utc_ms=r.received_utc_ms;s->source_satellite=r.sat;
        s->source_orbit=bds_b1i_source_orbit(nav,r.sat,epoch,r.source_detail);
        s->age_s=timediff(epoch,r.transmit);memcpy(s->family,r.family,sizeof(s->family));
        snprintf(s->source_file,sizeof(s->source_file),"%s",r.source_file);
        s->source_kind=r.source==ION_SOURCE_ANDROID?r.source_detail:6;
        snprintf(s->source,sizeof(s->source),"%s",r.source==ION_SOURCE_ANDROID?
            (r.source_detail==BDS_IONO_SOURCE_ANDROID_D1?"ANDROID_D1":
             r.source_detail==BDS_IONO_SOURCE_ANDROID_D2?"ANDROID_D2":"ANDROID_D1D2"):"RINEX4_ION");
    }else if(nav->nbds_ion_headers&&
             !(nav->ion_cmp_valid==BDS_IONO_VALID_ALL&&nav->ion_cmp_time.time)){
        select_undated_header(nav,epoch,&policy,s);
        if(s->status!=BDSK_SELECTED)return 0;
    }else {
        if(nav->ion_cmp_valid!=BDS_IONO_VALID_ALL){s->status=nav->ion_cmp_header_status==2?BDSK_INVALID:BDSK_MISSING;return 0;}
        memcpy(s->p,nav->ion_cmp,8*sizeof(double));s->present_mask=255;
        s->transmit=nav->ion_cmp_time;s->source_satellite=nav->ion_cmp_source_sat;
        s->source_kind=nav->ion_cmp_source;strcpy(s->family,"D1D2");
        s->candidate_count=1;s->eligible_count=0;
        s->source_orbit=bds_b1i_source_orbit(nav,s->source_satellite,epoch,s->source_kind);
        snprintf(s->source_file,sizeof(s->source_file),"%s",nav->ion_cmp_file);
        snprintf(s->source,sizeof(s->source),"%s",s->transmit.time?
            (s->source_kind==BDS_IONO_SOURCE_ANDROID_D1?"ANDROID_D1":
             s->source_kind==BDS_IONO_SOURCE_ANDROID_D2?"ANDROID_D2":"DATED_FALLBACK"):"RINEX_HEADER");
        if(s->transmit.time){
            if(!isfinite(s->transmit.sec)){s->status=BDSK_INVALID;return 0;}
            s->age_s=timediff(epoch,s->transmit);
            if(s->age_s<0){s->status=BDSK_FUTURE;return 0;}
            if(s->age_s>policy.max_hold_s){s->status=BDSK_POLICY_EXPIRED;return 0;}
            s->eligible_count=1;
        }else{
            s->quality_flags|=BDSK_Q_TIME_UNKNOWN;
            if(policy.require_time){s->status=BDSK_TIME_REQUIRED;return 0;}
            s->eligible_count=1;
        }
    }
    if(!bds_b1i_parameters_valid(s->p)){s->status=BDSK_INVALID;return 0;}
    s->quality_flags|=bds_b1i_parameter_quality(s->p);
    if(s->age_s>3600)s->quality_flags|=BDSK_Q_HELD;
    if(policy.require_time&&(s->quality_flags&BDSK_Q_TIME_UNKNOWN)){s->status=BDSK_TIME_REQUIRED;return 0;}
    if(pos){
        if(!isfinite(pos[0])||!isfinite(pos[1])||fabs(pos[0])>PI/2||fabs(pos[1])>2*PI){s->status=BDSK_BAD_GEOMETRY;return 0;}
        if(!bds_b1i_in_service(pos)){
            s->quality_flags|=BDSK_Q_OUTSIDE_SERVICE;
            if(policy.require_service){s->status=BDSK_OUTSIDE_SERVICE;return 0;}
        }
    }
    s->status=BDSK_SELECTED;return 1;
}
void bds_b1i_describe(const nav_t *nav,gtime_t epoch,const double *pos,char *out,int size)
{
    bds_b1i_selection_t s;bds_b1i_policy_t p;int n,i;char id[8]="UNKNOWN",stamp[32]="UNKNOWN";
    if(!out||size<=0)return;
    bds_b1i_get_policy(&p);bds_b1i_select(nav,epoch,pos,&p,&s);
    if(s.source_satellite)satno2id(s.source_satellite,id);
    if(s.transmit.time)time2str(s.transmit,stamp,3);
    n=snprintf(out,size,"state=%s source=%s family=%s sat=%d present=0x%02X age_s=%.3f max_hold_s=%.3f require_time=%d require_service=%d detail=%d quality=%s%s%s%s%s transmit=%.3f received_utc_ms=%lld file=%s source_sv=%s source_orbit=%s coarse_bdt_hour=%d time_basis=%s time_policy=%s transmit_gpst=%s candidates=%d eligible=%d alpha_line=%d beta_line=%d p=[",
        bds_b1i_status_name(s.status),s.source,s.family,s.source_satellite,s.present_mask,s.age_s,p.max_hold_s,
        p.require_time,p.require_service,p.trace_detail,
        s.quality_flags&BDSK_Q_TIME_UNKNOWN?"TIME_UNKNOWN|":"",s.quality_flags&BDSK_Q_HELD?"HELD|":"",
        s.quality_flags&BDSK_Q_OUTSIDE_SERVICE?"OUTSIDE_SERVICE|":"",s.quality_flags&BDSK_Q_SUSPICIOUS_PATTERN?"SUSPICIOUS_PATTERN|":"",
        s.quality_flags&BDSK_Q_TIME_COARSE?"TIME_COARSE|":"",
        s.transmit.time?time2gpst(s.transmit,NULL):-1,s.received_utc_ms,s.source_file,id,bds_b1i_orbit_name(s.source_orbit),
        s.coarse_hour,s.transmit.time?"EPOCH":s.coarse_hour>=0?"HOUR_ONLY_DATE_UNKNOWN":"UNKNOWN",
        p.require_time?"STRICT_REPLAY":"PERMISSIVE_HEADER",stamp,
        s.candidate_count,s.eligible_count,s.alpha_line,s.beta_line);
    for(i=0;i<8&&n>=0&&n<size;i++)n+=snprintf(out+n,size-n,"%s%.12g",i?",":"",s.p[i]);
    if(n>=0&&n<size)snprintf(out+n,size-n,"]");
}
int ionospp_ion_parameters(const nav_t *nav,int sys,int model,int region,gtime_t epoch,double p[9]){
    ionospp_ion_record_t r;int i,result;
    if(!nav||!p||!epoch.time)return 0;
    if(model==ION_RECORD_BDSK&&sys==SYS_CMP){
        bds_b1i_selection_t s;
        if(!bds_b1i_select(nav,epoch,NULL,NULL,&s))return 0;
        memcpy(p,s.p,9*sizeof(double));return 1;
    }
    result=ionospp_ion_find(nav,sys,model,region,epoch,&r);
    if(result==1){memcpy(p,r.p,9*sizeof(double));return 1;}
    if(result<0||!nav||!p)return 0;memset(p,0,9*sizeof(double));
    if(model==ION_RECORD_KLOB&&sys==SYS_GPS&&(nav->ion_gps_valid==3||norm(nav->ion_gps,8)>0))memcpy(p,nav->ion_gps,8*sizeof(double));
    else if(model==ION_RECORD_KLOB&&sys==SYS_QZS&&region==ION_REGION_JAPAN&&nav->ion_qzs_japan_valid==3)
        memcpy(p,nav->ion_qzs_japan,8*sizeof(double));
    else if(model==ION_RECORD_KLOB&&sys==SYS_QZS&&region==ION_REGION_WIDE&&nav->ion_qzs_wide_valid==3&&
            timediff(epoch,nav->ion_qzs_wide_time)>=0&&timediff(epoch,nav->ion_qzs_wide_time)<=86400)memcpy(p,nav->ion_qzs_wide,8*sizeof(double));
    else if(model==ION_RECORD_KLOB&&sys==SYS_QZS&&region==ION_REGION_WIDE&&
            (nav->ion_qzs_valid==3||norm(nav->ion_qzs,8)>0))memcpy(p,nav->ion_qzs,8*sizeof(double));
    else if(model==ION_RECORD_GAL){
        const ionospp_gal_header_t *c=gal_header_select(nav,epoch);
        if(c)memcpy(p,c->p,4*sizeof(double));
        else if(nav->ion_gal_valid&&ionospp_gal_parameters_valid(nav->ion_gal))memcpy(p,nav->ion_gal,4*sizeof(double));
        else return 0;
    }
    else if(model==ION_RECORD_BDGIM&&nav->bdgim_valid&&timediff(epoch,nav->bdgim_time)>=0&&
            timediff(epoch,nav->bdgim_time)<=7200)memcpy(p,nav->bdgim,9*sizeof(double));
    else return 0;
    for(i=0;i<parameter_count(model);i++)if(!isfinite(p[i]))return 0;
    if(model==ION_RECORD_BDSK&&!bds_b1i_parameters_valid(p))return 0;
    if(model==ION_RECORD_GAL&&!ionospp_gal_parameters_valid(p))return 0;
    return 1;
}
int ionospp_klobuchar_parameters(const nav_t *nav,int sys,gtime_t epoch,const double *pos,double p[9]) {
    if(sys==SYS_QZS&&pos) {
        if(ionospp_qzss_iono_in_japan(pos)&&ionospp_ion_parameters(nav,SYS_QZS,ION_RECORD_KLOB,ION_REGION_JAPAN,epoch,p))return 1;
        if(ionospp_qzss_iono_in_area(pos)&&ionospp_ion_parameters(nav,SYS_QZS,ION_RECORD_KLOB,ION_REGION_WIDE,epoch,p))return 1;
    }
    return ionospp_ion_parameters(nav,SYS_GPS,ION_RECORD_KLOB,0,epoch,p);
}
int ionospp_klobuchar_input_ready(const nav_t *nav,const obsd_t *obs,int n,int navsys,const double *rr) {
    double p[9],pos[3];int i;
    if(!nav||!obs||n<=0)return 0;
    if(ionospp_ion_parameters(nav,SYS_GPS,ION_RECORD_KLOB,0,obs[0].time,p))return 1;
    if(!rr||norm(rr,3)<6E6||norm(rr,3)>7E6)return 0;
    ecef2pos(rr,pos);
    for(i=0;i<n;i++)if(satsys(obs[i].sat,NULL)==SYS_QZS&&(navsys&SYS_QZS)&&
            ionospp_klobuchar_parameters(nav,SYS_QZS,obs[i].time,pos,p))return 1;
    return 0;
}
void ionospp_ion_describe(const nav_t *nav,int sys,int model,int region,gtime_t epoch,char *out,int size) {
    ionospp_ion_record_t r={0};double p[9],newest_age=1E100;int i,seen=0;const char *state="MISSING";
    if(!out||size<=0)return;
    if(model==ION_RECORD_BDSK&&sys==SYS_CMP){bds_b1i_describe(nav,epoch,NULL,out,size);return;}
    if(ionospp_ion_parameters(nav,sys,model,region,epoch,p)) {
        if(model==ION_RECORD_GAL){
            const ionospp_gal_header_t *h=NULL;char id[8]="UNKNOWN",stamp[32]="UNKNOWN";
            int dated=ionospp_ion_find(nav,sys,model,region,epoch,&r)==1;
            if(!dated)h=gal_header_select(nav,epoch);
            int sat=dated?r.sat:h?h->sat:0;
            if(sat)satno2id(sat,id);
            if(dated)time2str(r.transmit,stamp,3);
            snprintf(out,size,"state=VALID model=GAL source=%s family=IFNV source_sv=%s file=%s line=%d present=0x%02X quality=%s time_basis=%s coarse_gst_hour=%d transmit_gpst=%s age_s=%.3f candidates=%d header_rejected=%u p=[%.12g,%.12g,%.12g,%.12g]",
                dated?(r.source==ION_SOURCE_RINEX?"RINEX4_ION":"DECODED_ION"):h?"RINEX_HEADER":"LEGACY_SNAPSHOT",id,
                dated?r.source_file:h?h->source_file:"UNKNOWN",h?h->line:0,
                dated?r.present:h?h->present:7,dated?"TIME_KNOWN":"TIME_UNKNOWN",
                dated?"EPOCH":h&&h->hour>=0?"HOUR_ONLY_DATE_UNKNOWN":"UNKNOWN",h?h->hour:-1,stamp,
                dated?timediff(epoch,r.transmit):-1.,dated?nav->nion:nav->ngal_ion_headers,nav->gal_ion_header_rejected,
                p[0],p[1],p[2],p[3]);
            return;
        }
        if(ionospp_ion_find(nav,sys,model,region,epoch,&r)!=1) {
            snprintf(out,size,"state=VALID source=RINEX_HEADER transmit=UNKNOWN epoch=%.3f",time2gpst(epoch,NULL));return;
        }
        {char id[8]="unknown";if(r.sat)satno2id(r.sat,id);
        snprintf(out,size,"state=VALID source=%d family=%s satellite=%s transmit=%.3f age_s=%.3f received_utc_ms=%lld epoch=%.3f",
                r.source,r.family,id,time2gpst(r.transmit,NULL),timediff(epoch,r.transmit),r.received_utc_ms,time2gpst(epoch,NULL));}return;
    }
    for(i=0;nav&&i<nav->nion;i++)if(nav->ion_records[i].sys==sys&&nav->ion_records[i].model==model&&nav->ion_records[i].region==region) {
        double age=timediff(epoch,nav->ion_records[i].transmit);seen=1;
        if(age>=0&&age<newest_age)newest_age=age;
    }
    if(seen)state=newest_age==1E100?"FUTURE":newest_age>lifetime(model)?"EXPIRED":"INVALID";
    if(model==ION_RECORD_GAL){
        if(!seen&&(nav->gal_ion_header_rejected||nav->ion_gal_valid))state="INVALID";
        snprintf(out,size,"state=%s model=GAL candidates=%d header_rejected=%u epoch=%.3f",
                 state,nav->ngal_ion_headers,nav->gal_ion_header_rejected,time2gpst(epoch,NULL));return;
    }
    snprintf(out,size,"state=%s epoch=%.3f",state,time2gpst(epoch,NULL));
}
int ionospp_ion_publish_ex(int sys,int model,int region,const char *family,int svid,gtime_t t,const double *p,int n,int detail){
    ionospp_ion_record_t r={0};int ok,i,oldest=0;
    if(!p||n!=parameter_count(model)||!family||strlen(family)>4)return 0;
    r.sys=sys;r.model=model;r.region=region;r.sat=svid?satno(sys,svid):0;r.source=ION_SOURCE_ANDROID;
    r.source_detail=detail;
    if(svid&&!r.sat)return 0;
    strcpy(r.family,family);r.transmit=t;r.present=(1U<<n)-1;memcpy(r.p,p,n*sizeof(double));
    {struct timespec ts;if(!clock_gettime(CLOCK_REALTIME,&ts))r.received_utc_ms=(long long)ts.tv_sec*1000+ts.tv_nsec/1000000;}
    if(!validate(&r))return 0;
    pthread_mutex_lock(&live_mutex);
    /* Only the live cache is bounded; offline files retain complete history.
     * Every valid update is still exported even after a live cache eviction. */
    ok=ionospp_ion_add(&live,&r);
    if(live.nion>8192){for(i=1;i<live.nion;i++)if(timediff(live.ion_records[i].transmit,live.ion_records[oldest].transmit)<0)oldest=i;
        memmove(live.ion_records+oldest,live.ion_records+oldest+1,(size_t)(live.nion-oldest-1)*sizeof(*live.ion_records));live.nion--;}
    pthread_mutex_unlock(&live_mutex);
    if(ok)ionospp_android_rinex_ion(&r);return ok;
}
int ionospp_ion_publish(int sys,int model,int region,const char *family,int svid,gtime_t t,const double *p,int n){
    return ionospp_ion_publish_ex(sys,model,region,family,svid,t,p,n,0);
}
void ionospp_ion_live_merge(nav_t *nav){int i;if(!nav)return;pthread_mutex_lock(&live_mutex);
    for(i=0;i<live.nion;i++)ionospp_ion_add(nav,live.ion_records+i);pthread_mutex_unlock(&live_mutex);}
int ionospp_ion_write(FILE *f,const ionospp_ion_record_t *r){
    int i,n,prn=0;double ep[6];char id[4],sub[6]="";gtime_t t;
    if(!f||!validate(r)||fabs(r->transmit.sec)>1e-6)return 0;
    /* Table 25 defines JAPN only for CNVX. Never relabel an LNAV page as a
     * different source family merely to make it exportable. */
    if(r->sys==SYS_QZS&&r->region==ION_REGION_JAPAN&&strcmp(r->family,"CNVX"))return 0;
    id[0]=r->sys==SYS_GPS?'G':r->sys==SYS_QZS?'J':r->sys==SYS_GAL?'E':'C';id[1]=id[2]=' ';id[3]=0;
    if(r->sat){satsys(r->sat,&prn);if(r->sys==SYS_QZS)prn-=192;snprintf(id+1,3,"%02d",prn);}
    if(r->sys==SYS_QZS&&!strcmp(r->family,"CNVX"))strcpy(sub,r->region==ION_REGION_WIDE?" WIDE":" JAPN");
    fprintf(f,"> ION %s %s%s\n",id,r->family,sub);
    t=r->sys==SYS_CMP?gpst2bdt(r->transmit):r->transmit;time2epoch(t,ep);
    fprintf(f,"    %04d %02d %02d %02d %02d %02d",(int)ep[0],(int)ep[1],(int)ep[2],(int)ep[3],(int)ep[4],(int)ep[5]);
    n=parameter_count(r->model);
    for(i=0;i<n;i++){if(i>=3&&(i-3)%4==0)fprintf(f,"    ");fprintf(f,"%19.12E",r->p[i]);
        if(i==2||(i>=3&&(i-3)%4==3)||i==n-1)fputc('\n',f);}
    return !ferror(f);
}
void ionospp_ion_snapshot(FILE *f,gtime_t epoch){int i;pthread_mutex_lock(&live_mutex);
    for(i=0;i<live.nion;i++){double age=timediff(epoch,live.ion_records[i].transmit);
        if(age>=0&&age<=lifetime(live.ion_records[i].model))ionospp_ion_write(f,live.ion_records+i);}
    pthread_mutex_unlock(&live_mutex);}
