#ifndef IONOSPP_REALTIME_SELECTION_H
#define IONOSPP_REALTIME_SELECTION_H
/* Shared realtime-only hysteresis. Scores are m^2 engineering estimates;
 * this does not certify statistical integrity. Call once per distinct epoch. */
#include "ionospp_gnss.h"
typedef struct {
    int pair,code1,code2,route;
    unsigned long long reference;
    int count;
    double score;
    int datum_priority;
} ionospp_rt_choice_t;
typedef struct {
    int initialized,epochs;
    ionospp_rt_choice_t current,challenger;
    gtime_t last,since;
} ionospp_rt_selector_t;
static inline int ionospp_rt_same(const ionospp_rt_choice_t *a,const ionospp_rt_choice_t *b)
{return a->pair==b->pair&&a->code1==b->code1&&a->code2==b->code2&&
        a->route==b->route&&a->reference==b->reference;}
/* reasons: 1 init/reset, 2 held, 3 sustained quality, 4 availability,
 * 5 invalid old identity, 6 forced observability, 7 bounded hold expiry. */
static inline int ionospp_rt_select_policy(ionospp_rt_selector_t *s,const ionospp_rt_choice_t *a,
        int n,int best,gtime_t time,int force,int *reason,int stable_single)
{
    int i,current=-1,required=0;double dt=s->initialized?timediff(time,s->last):0;
    if(best<0||best>=n)return -1;
    if(!s->initialized||dt< -0.5||dt>300){
        memset(s,0,sizeof(*s));s->initialized=1;s->current=a[best];s->since=s->last=time;*reason=1;return best;
    }
    for(i=0;i<n;i++)if(ionospp_rt_same(a+i,&s->current)){current=i;break;}
    if(current<0||force){*reason=force?6:5;goto commit;}
    s->last=time;
    if(current==best){s->epochs=0;*reason=2;return current;}
    if(dt<=1E-6){*reason=2;return current;}
    /* Single-frequency performance changes need confirmation even for a
     * large count/variance gain. A 3/5 dead band around the ranker's 4x
     * count-versus-variance boundary prevents opposite rules from undoing
     * each other on adjacent epochs. Missing identities and forced geometry
     * recovery above remain immediate. IF retains its established policy. */
    if(stable_single){
        if(a[best].count==a[current].count&&a[best].code1==a[current].code1&&
           a[best].datum_priority>a[current].datum_priority)required=3;
        else if(a[best].count>a[current].count){
            if(a[current].count<2||a[best].score<=3*fmax(.01,a[current].score))required=2;
        }
        else if(a[best].count<a[current].count){
            if(a[best].count>=2&&a[current].score>5*fmax(.01,a[best].score))required=3;
        }
        else if(a[best].score<=.8*a[current].score)required=3;
        else if(a[best].score<a[current].score*.99&&timediff(time,s->since)>=60)required=3;
    }
    else {
    if(a[best].count==a[current].count&&a[best].code1==a[current].code1&&
       a[best].code2==a[current].code2&&a[best].pair==a[current].pair&&
       a[best].datum_priority>a[current].datum_priority)required=3;
    else if(a[best].count>=a[current].count+2||a[current].score>4*fmax(.01,a[best].score)){
        *reason=4;goto commit;
    }
    else if(a[best].count==a[current].count+1)required=2;
    else if(a[best].count==a[current].count&&a[best].score<=.8*a[current].score)required=3;
    else if(a[best].score<a[current].score*.99&&timediff(time,s->since)>=60){*reason=7;goto commit;}
    }
    if(!required){s->epochs=0;*reason=2;return current;}
    if(s->epochs&&ionospp_rt_same(&s->challenger,a+best))s->epochs++;
    else{s->challenger=a[best];s->epochs=1;}
    if(s->epochs<required){*reason=2;return current;}
    *reason=3;
commit:
    s->current=a[best];s->epochs=0;s->last=s->since=time;return best;
}
static inline int ionospp_rt_select(ionospp_rt_selector_t *s,const ionospp_rt_choice_t *a,
        int n,int best,gtime_t time,int force,int *reason)
{return ionospp_rt_select_policy(s,a,n,best,time,force,reason,0);}
static inline int ionospp_rt_select_single(ionospp_rt_selector_t *s,const ionospp_rt_choice_t *a,
        int n,int best,gtime_t time,int force,int *reason)
{return ionospp_rt_select_policy(s,a,n,best,time,force,reason,1);}
#endif
