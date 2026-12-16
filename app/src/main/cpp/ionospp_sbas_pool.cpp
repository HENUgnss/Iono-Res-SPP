/* Per-stream/GEO realtime SBAS state; postprocessing never uses this pool. */
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "ionospp_gnss.h"
#include "ionospp_sbas_pool.h"
#define SOURCES 16
#define BLOCKS 14
#define MASK_AGE 1200.0
#define MT10_AGE 360.0
/* The legacy timed API is caller-validated; Android stream 1 checks full CRC. */
typedef struct {
 int valid;gtime_t time;long long elapsed;unsigned long long sequence;unsigned char bytes[29];
} update_t;
typedef struct {
 int prn,stream,kind,flags,mt10_valid,rss,test_state;
 double uncertainty,step,interval,ramp;
 gtime_t alarm_until,last_time,mt10_time;
 gtime_t generation_time[MAXBAND+1];
 long long generation_ns[MAXBAND+1],last_ns;
 unsigned long long generation_seq[MAXBAND+1],last_seq;
 update_t mask[MAXBAND+1],block[MAXBAND+1][BLOCKS],mt10,alarm;
 sbsion_t ion[MAXBAND+1];
} source_t;
static pthread_mutex_t mu=PTHREAD_MUTEX_INITIALIZER;
static source_t *sources[SOURCES];
static int selected=-1,allow_test,require_mt10;
static int challenger=-1,challenger_epochs;
static gtime_t selection_time,selection_since;
static unsigned long long total,accepted,rejected,ignored,older,duplicates,conflicts;
static unsigned long long mt18,mt26,mt0,mt10_count,crc_reject,evicted;
static int frame_ok(const unsigned char *d){
 unsigned char f[29];int i;
 if(d[0]!=0x53&&d[0]!=0x9A&&d[0]!=0xC6)return 0;
 /* 226 bits left-padded by six zeros (RTKLIB sbsdecodemsg convention). */
 f[0]=d[0]>>6;
 for(i=1;i<29;i++)f[i]=(unsigned char)((d[i]>>6)|(d[i-1]<<2));
 return rtk_crc24q(f,29)==getbitu(d,226,24);
}
static int find_source(int prn,int stream,gtime_t t){
 int i,slot=-1,oldest=-1;
 for(i=0;i<SOURCES;i++){
  if(sources[i]&&sources[i]->prn==prn&&sources[i]->stream==stream)return i;
  if(!sources[i])slot=i;
  else if(oldest<0||timediff(sources[i]->last_time,sources[oldest]->last_time)<0)oldest=i;
 }
 if(slot<0){
  if(oldest<0||timediff(t,sources[oldest]->last_time)<=MASK_AGE)return -1;
  slot=oldest;free(sources[slot]);sources[slot]=NULL;evicted++;if(selected==slot)selected=-1;
 }
 sources[slot]=(source_t*)calloc(1,sizeof(source_t));if(!sources[slot])return -1;
 sources[slot]->prn=prn;sources[slot]->stream=stream;return slot;
}
/* Identical events are idempotent; identical content later may be rebroadcast. */
static int order(const source_t *s,const update_t *u,gtime_t t,long long ns,
 unsigned long long seq,const unsigned char *d){
 double dt;if(!u->valid)return 1;dt=timediff(t,u->time);
 if(s->kind==IONOSPP_SBAS_TIME_RECEPTION){
  if((seq&&u->sequence&&seq<u->sequence)||ns<u->elapsed){older++;return 0;}
  if((seq&&seq==u->sequence)||ns==u->elapsed){
   if(!memcmp(u->bytes,d,28)&&((u->bytes[28]^d[28])&0xC0)==0){duplicates++;return 2;}
   conflicts++;return 0;
  }
 }else{
  if(dt< -1E-6){older++;return 0;}
  if(fabs(dt)<=1E-6){
   if(!memcmp(u->bytes,d,28)&&((u->bytes[28]^d[28])&0xC0)==0){duplicates++;return 2;}
   conflicts++;return 0;
  }
 }
 return 1;
}
static void save(update_t *u,gtime_t t,long long ns,unsigned long long seq,const unsigned char *d){
 u->valid=1;u->time=t;u->elapsed=ns;u->sequence=seq;memcpy(u->bytes,d,29);u->bytes[28]&=0xC0;
}
static double margin(const source_t *s){
 /* Frame+flight 1.2s. Unknown HAL alignment adds a flagged 10s engineering
  * prior, NOT a proven bound on vendor buffering latency. */
 return s->kind==IONOSPP_SBAS_TIME_RECEPTION?1.2+(s->uncertainty<0?10.0:s->uncertainty):0;
}
static int usable_mt10(const source_t *s,gtime_t t){
 double a=timediff(t,s->mt10_time);
 return s->mt10_valid&&a>=-MAXSBSIONFUTURE&&a+margin(s)<=MT10_AGE;
}
static gtime_t mask_at_epoch(const source_t *s,int band,gtime_t t){
 /* A future repeat of an identical mask cannot make its already-known
  * generation disappear, nor retroactively renew its lifetime. */
 return timediff(s->mask[band].time,t)>MAXSBSIONFUTURE?
        s->generation_time[band]:s->mask[band].time;
}
static void recover_service(source_t *s,gtime_t t){
 if(!s->test_state||timediff(t,s->alarm_until)<0||
    (require_mt10&&(!usable_mt10(s,t)||timediff(s->mt10_time,s->alarm_until)<0)))return;
 int fresh=0;
 for(int b=0;b<=MAXBAND;b++)if(s->mask[b].valid&&timediff(s->mask[b].time,s->alarm_until)>=0)
  for(int i=0;i<s->ion[b].nigp;i++){
   const sbsigp_t *p=s->ion[b].igp+i;double a=timediff(t,p->t0);
   if(p->give>0&&p->give<=15&&p->t0.time&&timediff(p->t0,s->alarm_until)>=0&&
      a>=-MAXSBSIONFUTURE&&a+margin(s)<=MAXSBSIONAGE)fresh++;
  }
 if(fresh<3)return;
 /* No pre-alarm test grid or degradation may be promoted with a partially
  * reacquired operational band. */
 for(int b=0;b<=MAXBAND;b++){
  if(!s->mask[b].valid||timediff(s->mask[b].time,s->alarm_until)<0){memset(s->ion+b,0,sizeof(s->ion[b]));continue;}
  for(int i=0;i<s->ion[b].nigp;i++)if(timediff(s->ion[b].igp[i].t0,s->alarm_until)<0){
   s->ion[b].igp[i].give=0;s->ion[b].igp[i].t0=(gtime_t){0};
  }
 }
 if(timediff(s->mt10_time,s->alarm_until)<0)s->mt10_valid=0;
 s->test_state=0;
}
static int source_fresh(const source_t *s,gtime_t t,double age,int *bands){
 int b,i,n=0,nb=0;double extra=margin(s);
 if(!allow_test&&s->test_state)return 0;
 if(require_mt10&&!usable_mt10(s,t))return 0;
 for(b=0;b<=MAXBAND;b++){
  int seen=0;double ma=timediff(t,mask_at_epoch(s,b,t));
  if(!s->mask[b].valid||ma< -MAXSBSIONFUTURE||ma+extra>MASK_AGE)continue;
  for(i=0;i<s->ion[b].nigp;i++){
   const sbsigp_t *p=s->ion[b].igp+i;double a=timediff(t,p->t0);
   if(p->t0.time&&p->give>0&&p->give<=15&&a>=-MAXSBSIONFUTURE&&a+extra<=age){n++;seen=1;}
  }
  nb+=seen;
 }
 if(bands)*bands=nb;return n;
}
int ionospp_sbas_pool_feed_ex(int prn,int status,int reported,const unsigned char *d,int len,
 int week,double tow,long long ns,unsigned long long seq,int stream,int kind,double sigma){
 int type,idx,b=-1,k=-1,ord,result=IONOSPP_SBAS_FEED_ACCEPTED;
 source_t *s;update_t *u;gtime_t t;sbsmsg_t msg;double next_uncertainty;
 pthread_mutex_lock(&mu);total++;
 if(!d||len!=32||prn<1||prn>200||week<=0||!isfinite(tow)||tow<0||tow>=604800||
  (status!=1&&status!=2)||stream<0||kind<0||kind>1||!isfinite(sigma)||sigma>3600||ns<0)goto fail;
 if(stream==1&&!((prn>=120&&prn<=151)||(prn>=183&&prn<=192)))goto fail;
 type=(int)getbitu(d,8,6);
 if(stream!=0&&!frame_ok(d)){crc_reject++;goto fail;}
 /* Only a valid embedded alarm may override bad vendor type metadata. */
 if((reported<0||reported>63||type!=reported)&&type!=0)goto fail;
 t=gpst2time(week,tow);idx=find_source(prn,stream,t);if(idx<0)goto fail;s=sources[idx];
 if(s->last_time.time&&s->kind!=kind)goto fail;
 s->kind=kind;
 next_uncertainty=!s->last_time.time?sigma:
     s->uncertainty>=0&&sigma>=0?fmax(s->uncertainty,sigma):-1;
 if(type!=0&&type!=10&&type!=18&&type!=26){ignored++;accepted++;pthread_mutex_unlock(&mu);return result|IONOSPP_SBAS_FEED_IGNORED_TYPE;}
 if(type==18){b=(int)getbitu(d,18,4);if(b>MAXBAND)goto fail;u=&s->mask[b];}
 else if(type==26){b=(int)getbitu(d,14,4);k=(int)getbitu(d,18,4);if(b>MAXBAND||k>=BLOCKS)goto fail;u=&s->block[b][k];}
 else u=type==0?&s->alarm:&s->mt10;
 ord=order(s,u,t,ns,seq,d);if(!ord)goto fail;
 if(ord==2){accepted++;pthread_mutex_unlock(&mu);return result;}
 if(type==0){
  if(s->last_time.time&&((kind==0&&timediff(t,s->last_time)<-1E-6)||
     (kind==1&&((seq&&s->last_seq&&seq<s->last_seq)||ns<s->last_ns))))goto fail;
  double incoming_margin=kind?1.2+(next_uncertainty<0?10:next_uncertainty):0;
  save(u,t,ns,seq,d);s->alarm_until=timeadd(t,60+incoming_margin);s->test_state=1;mt0++;
  if(!allow_test){memset(s->ion,0,sizeof(s->ion));memset(s->mask,0,sizeof(s->mask));
   memset(s->block,0,sizeof(s->block));s->mt10_valid=0;memset(&s->mt10,0,sizeof(s->mt10));}
  result|=IONOSPP_SBAS_FEED_MT0;
 }else{
  if(!allow_test&&s->alarm_until.time&&timediff(t,s->alarm_until)<0)goto fail;
  if(type==10){
   double interval=getbitu(d,117,9);if(interval<=0)goto fail;
   s->step=getbitu(d,107,10)*0.001;s->interval=interval;
   s->ramp=getbitu(d,126,10)*0.000005;s->rss=(int)getbitu(d,137,1);
   s->mt10_valid=1;s->mt10_time=t;save(u,t,ns,seq,d);mt10_count++;result|=IONOSPP_SBAS_FEED_MT10;
  }else{
   if(type==26){
    if(!s->mask[b].valid||getbitu(d,217,2)!=(unsigned)s->ion[b].iodi)goto fail;
    if((kind==0&&timediff(t,s->generation_time[b])<-1E-6)||
     (kind==1&&((seq&&s->generation_seq[b]&&seq<s->generation_seq[b])||ns<s->generation_ns[b])))goto fail;
   }
   memset(&msg,0,sizeof(msg));msg.prn=prn;msg.week=week;msg.tow=(int)floor(tow);
   memcpy(msg.msg,d,sizeof(msg.msg));msg.msg[28]&=0xC0;
   if(type==18){
    sbsion_t previous=s->ion[b];if(ionospp_sbas_update_ion(&msg,s->ion)!=18)goto fail;
    if(!s->mask[b].valid||previous.iodi!=s->ion[b].iodi||previous.nigp!=s->ion[b].nigp||
     memcmp(previous.igp,s->ion[b].igp,sizeof(previous.igp))){
     for(int j=0;j<BLOCKS;j++)if(s->block[b][j].valid&&
        ((kind==0&&timediff(t,s->block[b][j].time)<-1E-6)||
         (kind==1&&ns<s->block[b][j].elapsed))){s->ion[b]=previous;goto fail;}
     memset(s->block[b],0,sizeof(s->block[b]));
     s->generation_time[b]=t;s->generation_ns[b]=ns;s->generation_seq[b]=seq;
    }
    mt18++;result|=IONOSPP_SBAS_FEED_MT18_UPDATED;
   }else{
    if(ionospp_sbas_update_ion(&msg,s->ion)!=26)goto fail;
    for(int j=k*15;j<s->ion[b].nigp&&j<k*15+15;j++)s->ion[b].igp[j].t0=t;
    mt26++;result|=IONOSPP_SBAS_FEED_MT26_UPDATED;
   }
   save(u,t,ns,seq,d);
  }
 }
 /* Test/isolated status is sticky until fresh post-isolation mask + MT26
  * reacquisition. Merely waiting a minute does not promote old test data. */
 s->uncertainty=next_uncertainty;
 s->flags=(kind?IONOSPP_SBAS_Q_ESTIMATED:0)|(s->uncertainty<0?IONOSPP_SBAS_Q_UNKNOWN_TIME:0);
 if(type!=0)recover_service(s,t);
 if(!s->last_time.time||timediff(t,s->last_time)>0)s->last_time=t;
 if(ns>s->last_ns)s->last_ns=ns;if(seq>s->last_seq)s->last_seq=seq;
 accepted++;pthread_mutex_unlock(&mu);return result|(status==2?IONOSPP_SBAS_FEED_PARITY_REBUILT:0);
fail:rejected++;pthread_mutex_unlock(&mu);return 0;
}
int ionospp_sbas_pool_feed(int prn,int status,int type,const unsigned char *d,int len,int week,int tow,long long ns){
 return ionospp_sbas_pool_feed_ex(prn,status,type,d,len,week,tow,ns,0,0,0,0);
}
static void copy_source(nav_t *nav,const source_t *s,gtime_t t,double age){
 int b,i;double extra=margin(s);memcpy(nav->sbsion,s->ion,sizeof(nav->sbsion));
 memset(&nav->realtime_sbas,0,sizeof(nav->realtime_sbas));
 ionospp_sbas_realtime_t *m=&nav->realtime_sbas;m->enabled=1;m->prn=s->prn;m->stream=s->stream;
 m->flags=s->flags;m->age_margin=extra;m->mt10_valid=usable_mt10(s,t);
 m->step=s->step;m->interval=s->interval;m->ramp=s->ramp;m->rss=s->rss;m->mt10_time=s->mt10_time;
 if(!m->mt10_valid)m->flags|=IONOSPP_SBAS_Q_NO_MT10;
 if(s->test_state)m->flags|=IONOSPP_SBAS_Q_TEST;
 for(b=0;b<=MAXBAND;b++){
  gtime_t effective=mask_at_epoch(s,b,t);double ma=timediff(t,effective);m->mask_time[b]=effective;
  for(i=0;i<nav->sbsion[b].nigp;i++){
   sbsigp_t *p=nav->sbsion[b].igp+i;double a=timediff(t,p->t0);
   if(!s->mask[b].valid||ma< -MAXSBSIONFUTURE||ma+extra>MASK_AGE||!p->t0.time||
    p->give<1||p->give>15||a< -MAXSBSIONFUTURE||a+extra>age){p->t0=(gtime_t){0};p->give=0;p->delay=0;}
  }
 }
}
int ionospp_sbas_pool_merge_geometry(nav_t *nav,gtime_t t,double age,const obsd_t *obs,int n,const double *rr,double elmask){
 double pos[3],az[MAXOBS][2],rs[6],dts[2],var,e[3],sum,best_sum=1E99,current_sum=1E99;
 int rays=0,i,j,best=-1,best_n=0,best_r=-1,best_test=2,current_r=-1,current_n=0;
 if(!nav||!t.time)return 0;if(age<=0||age>MAXSBSIONAGE)age=MAXSBSIONAGE;
 if(rr&&norm(rr,3)>6E6&&norm(rr,3)<7E6){
  ecef2pos(rr,pos);
  for(i=0;obs&&i<n&&rays<MAXOBS;i++){
   int health=0;double a[2];
   if(!satpos(t,t,obs[i].sat,EPHOPT_BRDC,nav,rs,dts,&var,&health)||health||geodist(rs,rr,e)<=0)continue;
   if(satazel(pos,e,a)>=elmask){az[rays][0]=a[0];az[rays++][1]=a[1];}
  }
 }
 pthread_mutex_lock(&mu);
 for(i=0;i<SOURCES;i++)if(sources[i]){
  int fresh=source_fresh(sources[i],t,age,NULL),ok=0;
  int test=sources[i]->test_state;
  if(fresh<3)continue;copy_source(nav,sources[i],t,age);sum=0;
  for(j=0;j<rays;j++){double d,v;if(sbsioncorr(t,nav,pos,az[j],&d,&v)){ok++;sum+=v;}}
  if(rays&&ok==0)continue;
  if(i==selected){current_r=ok;current_n=fresh;current_sum=sum/fmax(1,ok);}
  if(best<0||test<best_test||(test==best_test&&(ok>best_r||
   (ok==best_r&&(rays?sum/fmax(1,ok)<best_sum:fresh>best_n))))){
   best=i;best_n=fresh;best_r=ok;best_test=test;best_sum=sum/fmax(1,ok);
  }
 }
 /* Bounded variance hysteresis for equivalent complete sources. A new epoch
  * is counted once even when the same batch is queried repeatedly. */
 if(best>=0&&selected>=0&&current_n>=3&&current_r>=best_r){
  int test=sources[selected]->test_state;
  if(test<=best_test){
   int change=0;
   if(best!=selected&&rays&&timediff(t,selection_time)>1E-6&&best_sum<.8*current_sum){
    if(challenger==best)challenger_epochs++;else{challenger=best;challenger_epochs=1;}
    change=challenger_epochs>=3;
   }else if(best!=selected&&rays&&timediff(t,selection_since)>=60&&best_sum<.99*current_sum)change=1;
   else if(timediff(t,selection_time)>1E-6){challenger=-1;challenger_epochs=0;}
   if(!change){best=selected;best_n=current_n;}
  }
 }
 if(best!=selected){selection_since=t;challenger=-1;challenger_epochs=0;}
 selection_time=t;
 selected=best;
 if(best>=0){copy_source(nav,sources[best],t,age);if(!rays)nav->realtime_sbas.flags|=IONOSPP_SBAS_Q_NO_GEOMETRY;}
 else{memset(nav->sbsion,0,sizeof(nav->sbsion));memset(&nav->realtime_sbas,0,sizeof(nav->realtime_sbas));}
 pthread_mutex_unlock(&mu);return best>=0?best_n:0;
}
int ionospp_sbas_pool_merge_into(nav_t *nav,gtime_t t,double age){return ionospp_sbas_pool_merge_geometry(nav,t,age,NULL,0,NULL,0);}
void ionospp_sbas_pool_set_policy(int test,int strict){
 pthread_mutex_lock(&mu);
 if(allow_test!=!!test||require_mt10!=!!strict){for(int i=0;i<SOURCES;i++){free(sources[i]);sources[i]=NULL;}selected=-1;}
 allow_test=!!test;require_mt10=!!strict;pthread_mutex_unlock(&mu);
}
void ionospp_sbas_pool_reset(void){
 pthread_mutex_lock(&mu);for(int i=0;i<SOURCES;i++){free(sources[i]);sources[i]=NULL;}
 selected=-1;challenger=-1;challenger_epochs=0;selection_time=selection_since=(gtime_t){0};
 total=accepted=rejected=ignored=older=duplicates=conflicts=0;
 mt18=mt26=mt0=mt10_count=crc_reject=evicted=0;pthread_mutex_unlock(&mu);
}
void ionospp_sbas_describe(const nav_t *nav,char *out,int size){
 const ionospp_sbas_realtime_t *m=&nav->realtime_sbas;
 snprintf(out,size,"SBAS source_prn=%d,stream=%d,quality_flags=%d,time=%s,age_margin_s=%.3f,mt10=%s,rss=%d,step_m=%.6f,interval_s=%.0f,ramp_mps=%.8f,profile=non_PA_iono_only",
  m->prn,m->stream,m->flags,m->flags&IONOSPP_SBAS_Q_ESTIMATED?"ESTIMATED_RECEPTION":"TRANSMIT",
  m->age_margin,m->mt10_valid?"BROADCAST":"ENGINEERING_FALLBACK",m->rss,m->step,m->interval,m->ramp);
}
void ionospp_sbas_pool_get_summary(char *out,int size){
 int i,n=0,fresh=0,bands=0,best;gtime_t now=utc2gpst(timeget());
 if(!out||size<=0)return;pthread_mutex_lock(&mu);best=selected;
 for(i=0;i<SOURCES;i++)if(sources[i]){int f=source_fresh(sources[i],now,MAXSBSIONAGE,NULL);n++;if(f>fresh){fresh=f;best=i;}}
 if(best>=0&&sources[best])fresh=source_fresh(sources[best],now,MAXSBSIONAGE,&bands);
 snprintf(out,size,"android_sbas=total=%llu,valid=%llu,reject=%llu,ignored=%llu,mt18=%llu,mt26=%llu,mt0=%llu,mt10=%llu,older=%llu,duplicate=%llu,conflict=%llu,crc_reject=%llu,evicted=%llu,sources=%d,fresh_igp=%d,fresh_bands=%d,selected_prn=%d,allow_test=%d,require_mt10=%d,policy=isolated_no_fallback",
  total,accepted,rejected,ignored,mt18,mt26,mt0,mt10_count,older,duplicates,conflicts,crc_reject,evicted,n,fresh,bands,best>=0&&sources[best]?sources[best]->prn:0,allow_test,require_mt10);
 pthread_mutex_unlock(&mu);
}
