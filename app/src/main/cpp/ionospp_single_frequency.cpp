/* A single-frequency range and its exact broadcast record are selected once.
 * Keep one tracking code and one receiver-bias route per constellation/epoch.
 * This avoids absorbing different receiver inter-frequency delays in one ISB. */
#include <float.h>
#include <string.h>
#include "ionospp_iflc.h"
#include "ionospp_modern_nav.h"
#include "ionospp_qzss.h"
#include "ionospp_observation.h"
#include "ionospp_nav_quality.h"
#include "ionospp_receiver_bias.h"
#include "ionospp_signal_bias.h"
#include "ionospp_realtime_selection.h"
#define IONOSPP_SIGNAL_SLOTS (2*(NFREQ+NEXOBS))
static ionospp_rt_selector_t sf_selectors[5];
void ionospp_single_reset_realtime_selector(void){memset(sf_selectors,0,sizeof(sf_selectors));}
static unsigned long long sf_reference(const obsd_t *o,const ionospp_iflc_plan_t *p)
{
    const ionospp_raw_bias_t *b=o->bias+p->slot1;
    if(!p->allow_android_isb)return 0;
    if(!b->metadata)return (unsigned long long)o->sat_isb_ref_sys;
    unsigned long long h=b->profile;
#define REF(v) h=(h^(unsigned long long)(v))*1099511628211ULL
    REF(b->segment);REF(b->ref_sys);REF(b->ref_code);REF(llround(b->ref_hz));
#undef REF
    return h;
}
static double sf_score(const obsd_t *o,const ionospp_iflc_plan_t *p)
{
    double cn=o->SNR[p->slot1]*.25;
    double floor=9*fmax(.25,fmin(100,pow(10,(35-cn)/10)));
    return floor+p->raw_variance+p->bias_variance;
}
typedef struct {ionospp_rt_choice_t choice;int last_obs;double last_score;} sf_group_t;
static int sf_realtime_select(const obsd_t *obs,int n,const ionospp_iflc_plan_t *trials,
        ionospp_iflc_plan_t *plans,int force,int *potential)
{
    const int systems[5]={SYS_GPS,SYS_GLO,SYS_GAL,SYS_CMP,SYS_QZS};
    int cap=n*IONOSPP_SIGNAL_SLOTS,valid=0;if(potential)*potential=0;
    sf_group_t *groups=(sf_group_t*)calloc(cap,sizeof(*groups));ionospp_rt_choice_t *choices=(ionospp_rt_choice_t*)calloc(cap,sizeof(*choices));
    if(!groups||!choices){free(groups);free(choices);return 0;}
    for(int s=0;s<5;s++){
        int ng=0,best=-1,reason=0;
        for(int i=0;i<n;i++)for(int k=0;k<IONOSPP_SIGNAL_SLOTS;k++){
            const ionospp_iflc_plan_t *p=trials+i*IONOSPP_SIGNAL_SLOTS+k;
            if(!p->valid||p->sys!=systems[s])continue;
            ionospp_rt_choice_t c={0};c.code1=p->code1;c.route=p->allow_android_isb;c.reference=sf_reference(obs+i,p);
            /* A 0.3m broadcast satellite-bias prior is not the uncertainty of
             * the full receiver+space datum. Preserve the qualified Full
             * preference at identical code/coverage (legacy B1I excepted). */
            c.datum_priority=p->sys==SYS_CMP&&ionospp_signal_band(p->sys,p->code1)==1?!c.route:c.route;
            int g;for(g=0;g<ng;g++)if(ionospp_rt_same(&groups[g].choice,&c))break;
            if(g==ng){groups[ng].choice=c;groups[ng].last_obs=-1;ng++;}
            double q=sf_score(obs+i,p);
            if(groups[g].last_obs!=i){groups[g].choice.count++;groups[g].choice.score+=q;
                groups[g].last_obs=i;groups[g].last_score=q;}
            else if(q<groups[g].last_score){groups[g].choice.score+=q-groups[g].last_score;groups[g].last_score=q;}
        }
        for(int g=0;g<ng;g++){
            choices[g]=groups[g].choice;choices[g].score/=choices[g].count;
            if(best<0){best=g;continue;}
            const ionospp_rt_choice_t *a=choices+g,*b=choices+best;
            int same_code_route=a->count==b->count&&a->code1==b->code1&&a->route!=b->route;
            int better=same_code_route?a->datum_priority>b->datum_priority:
                a->count>b->count?(b->count<2||a->score<=4*b->score):
                a->count<b->count?(a->count>=2&&b->score>4*a->score):
                a->score<b->score-1E-9||(fabs(a->score-b->score)<=1E-9&&a->code1<b->code1);
            if(better)best=g;
        }
        if(best<0)continue;
        if(potential)*potential+=choices[best].count;
        int chosen=ionospp_rt_select_single(sf_selectors+s,choices,ng,best,obs[0].time,force,&reason);
        const ionospp_rt_choice_t *c=choices+chosen;
        for(int i=0;i<n;i++){
            const ionospp_iflc_plan_t *pbest=NULL;
            for(int k=0;k<IONOSPP_SIGNAL_SLOTS;k++){
                const ionospp_iflc_plan_t *p=trials+i*IONOSPP_SIGNAL_SLOTS+k;
                if(p->valid&&p->sys==systems[s]&&p->code1==c->code1&&p->allow_android_isb==c->route&&
                   sf_reference(obs+i,p)==c->reference&&(!pbest||sf_score(obs+i,p)<sf_score(obs+i,pbest)))pbest=p;
            }
            if(pbest){plans[i]=*pbest;plans[i].selection_reason=reason;plans[i].selection_score_m2=c->score;valid++;}
        }
    }
    free(groups);free(choices);return valid;
}

int ionospp_single_geometry_rank(const obsd_t *obs,int n,const ionospp_iflc_plan_t *plans,
        const double (*los)[3],const int *visible,int *parameters)
{
    const int systems[]={SYS_GPS,SYS_GLO,SYS_GAL,SYS_CMP,SYS_QZS};
    if(!parameters)return -1;*parameters=0;
    if(!obs||!plans||!los||!visible||n<=0||n>MAXOBS)return -1;
    int column[5],cols=3,rows=0,rank=0;double a[8][MAXOBS]={{0}},top=0;
    for(int s=0;s<5;s++){
        column[s]=-1;
        for(int i=0;i<n;i++)if(plans[i].valid&&visible[i]&&satsys(obs[i].sat,NULL)==systems[s]){column[s]=cols++;break;}
    }
    *parameters=cols;
    for(int i=0;i<n;i++)if(plans[i].valid&&visible[i]){
        for(int k=0;k<3;k++)a[k][rows]=los[i][k];
        for(int s=0;s<5;s++)if(column[s]>=0&&satsys(obs[i].sat,NULL)==systems[s])a[column[s]][rows]=1;
        rows++;
    }
    /* Pivoted, reorthogonalized QR for an admission rank check; the actual
     * weighted SPP QR/QC remains authoritative. No normal-equation solve. */
    for(int k=0;k<cols;k++){
        int pivot=k;double norm2=-1;
        for(int j=k;j<cols;j++){double q=0;for(int i=0;i<rows;i++)q+=a[j][i]*a[j][i];if(q>norm2){norm2=q;pivot=j;}}
        if(k==0)top=norm2;
        if(norm2<=fmax(1E-20,top*1E-16))break;
        for(int i=0;i<rows;i++){double q=a[k][i];a[k][i]=a[pivot][i];a[pivot][i]=q;}
        double length=sqrt(norm2);for(int i=0;i<rows;i++)a[k][i]/=length;
        for(int pass=0;pass<2;pass++)for(int j=k+1;j<cols;j++){
            double dot=0;for(int i=0;i<rows;i++)dot+=a[k][i]*a[j][i];
            for(int i=0;i<rows;i++)a[j][i]-=dot*a[k][i];
        }
        rank++;
    }
    return rank;
}
static void sf_recover_geometry(const obsd_t *obs,int n,const nav_t *nav,const prcopt_t *opt,
        const double *seed,const ionospp_iflc_plan_t *trials,ionospp_iflc_plan_t *plans)
{
    double seed_norm=seed?norm(seed,3):0;
    if(!isfinite(seed_norm)||seed_norm<6E6||seed_norm>7E6)return;
    ionospp_iflc_plan_t *tmp=(ionospp_iflc_plan_t*)calloc(n,sizeof(*tmp)),*best=(ionospp_iflc_plan_t*)calloc(n,sizeof(*best));
    if(!tmp||!best){free(tmp);free(best);return;}
    double rs[MAXOBS*6],dt[MAXOBS*2],v[MAXOBS],los[MAXOBS][3],pos[3];int health[MAXOBS],visible[MAXOBS]={0};
    for(int i=0;i<n;i++)for(int k=0;k<IONOSPP_SIGNAL_SLOTS;k++)if(trials[i*IONOSPP_SIGNAL_SLOTS+k].valid){tmp[i]=trials[i*IONOSPP_SIGNAL_SLOTS+k];break;}
    ionospp_satposs_with_plans(obs[0].time,obs,n,nav,EPHOPT_BRDC,tmp,rs,dt,v,health);ecef2pos(seed,pos);
    for(int i=0;i<n;i++){double az[2];visible[i]=tmp[i].valid&&health[i]==0&&geodist(rs+i*6,seed,los[i])>0&&satazel(pos,los[i],az)>=opt->elmin;}
    const int systems[]={SYS_GPS,SYS_GLO,SYS_GAL,SYS_CMP,SYS_QZS};
    for(int pass=0;pass<5;pass++){
        int need,rank=ionospp_single_geometry_rank(obs,n,plans,los,visible,&need),deficit=need-rank;
        if(deficit<=0)break;
        int winner=-1,best_deficit=deficit;double best_score=DBL_MAX;
        ionospp_rt_choice_t winning={0};
        for(int s=0;s<5;s++)for(int i=0;i<n;i++)for(int k=0;k<IONOSPP_SIGNAL_SLOTS;k++){
            const ionospp_iflc_plan_t *p=trials+i*IONOSPP_SIGNAL_SLOTS+k;
            if(!p->valid||p->sys!=systems[s])continue;
            ionospp_rt_choice_t c={0};c.code1=p->code1;c.route=p->allow_android_isb;c.reference=sf_reference(obs+i,p);
            if(ionospp_rt_same(&c,&sf_selectors[s].current))continue;
            memcpy(tmp,plans,n*sizeof(*tmp));double score=0;int count=0;
            for(int j=0;j<n;j++)if(satsys(obs[j].sat,NULL)==systems[s]){
                tmp[j].valid=0;
                for(int l=0;l<IONOSPP_SIGNAL_SLOTS;l++){
                    const ionospp_iflc_plan_t *q=trials+j*IONOSPP_SIGNAL_SLOTS+l;
                    if(q->valid&&q->code1==c.code1&&q->allow_android_isb==c.route&&sf_reference(obs+j,q)==c.reference&&
                       (!tmp[j].valid||sf_score(obs+j,q)<sf_score(obs+j,tmp+j)))tmp[j]=*q;
                }
                if(tmp[j].valid){score+=sf_score(obs+j,tmp+j);count++;}
            }
            int needed;int d=ionospp_single_geometry_rank(obs,n,tmp,los,visible,&needed);d=needed-d;
            if(d<best_deficit||(d==best_deficit&&d<deficit&&score/fmax(1,count)<best_score)){
                best_deficit=d;best_score=score/fmax(1,count);winner=s;winning=c;winning.count=count;winning.score=best_score;
                memcpy(best,tmp,n*sizeof(*best));
            }
        }
        if(winner<0)break;
        memcpy(plans,best,n*sizeof(*plans));sf_selectors[winner].current=winning;
        sf_selectors[winner].epochs=0;sf_selectors[winner].last=sf_selectors[winner].since=obs[0].time;
        for(int i=0;i<n;i++)if(plans[i].valid&&plans[i].sys==systems[winner]){
            plans[i].selection_reason=6;plans[i].selection_score_m2=best_score;
        }
    }
    free(tmp);free(best);
}

static int single_bias(const eph_t *e,int sys,unsigned char code,double *add) {
    code=ionospp_canonical_code(sys,code);
    const char *name=code2obs(code,NULL);double delay,gamma,bgd;int a;
    if(!name||!name[0])return 0;
    if(sys==SYS_GPS||sys==SYS_QZS) {
        if(e->nav_family==IONOSPP_NAV_CNAV||e->nav_family==IONOSPP_NAV_CNAV2) {
            if(!ionospp_gps_signal_delay(e,code,&delay))return 0;
            *add=CLIGHT*delay;return 1;
        }
        if((sys==SYS_QZS?ionospp_qzss_signal_unhealthy(e,code):e->svh))return 0;
        if(!(e->bias_valid&GPS_BIAS_TGD))return 0;
        if(code==CODE_L1C||code==CODE_L1P||code==CODE_L1W||code==CODE_L1Y||(sys==SYS_QZS&&code==CODE_L1E))*add=-CLIGHT*e->tgd[0];
        else if(code==CODE_L2P||code==CODE_L2W||code==CODE_L2Y)*add=-CLIGHT*(FREQ1/FREQ2)*(FREQ1/FREQ2)*e->tgd[0];
        else return 0; /* Legacy TGD alone does not specify L2C/L5/L1C ISC. */
        return 1;
    }
    if(sys==SYS_GAL) {
        if(!(e->accuracy_flags&NAVQ_MISSING_ACCURACY)&&(e->sisa_valid?e->sisa_m<0:e->sva>125))return 0;
        a=(e->code==2||(e->code&0x100))?1:0;
        if(name[0]=='1') {
            if(!(e->bias_valid&(a?GAL_BIAS_BGD_E1E5A:GAL_BIAS_BGD_E1E5B)))return 0;
            bgd=e->tgd[a?0:1];
        } else if(name[0]=='5'||name[0]=='7') {
            int band=name[0]=='5'?0:1;
            if(!(e->bias_valid&(band==0?GAL_BIAS_BGD_E1E5A:GAL_BIAS_BGD_E1E5B))||
               !(e->bias_valid&(a?GAL_BIAS_BGD_E1E5A:GAL_BIAS_BGD_E1E5B)))return 0;
            gamma=(FREQ1/(band==0?FREQ5:FREQ7))*(FREQ1/(band==0?FREQ5:FREQ7));
            bgd=e->tgd[a?0:1]+(gamma-1.0)*e->tgd[band];
        } else return 0;
        *add=-CLIGHT*bgd;return 1;
    }
    if(sys==SYS_CMP) {
        unsigned need=0;double b=0;int modern=e->flag==BDS_NAV_TYPE_CNAV1||e->flag==BDS_NAV_TYPE_CNAV2;
        if(e->svh)return 0;
        if(!modern) {
            if(name[0]=='2'){need=BDS_BIAS_TGD_B1I;b=e->tgd[0];}
            else if(name[0]=='7'&&(code==CODE_L7I||code==CODE_L7Q||code==CODE_L7X)){need=BDS_BIAS_TGD_B2I;b=e->tgd[1];}
            else if(code!=CODE_L6I&&code!=CODE_L6Q&&code!=CODE_L6X)return 0;
        } else if(code==CODE_L1D||code==CODE_L1P||code==CODE_L1X) {
            need=BDS_BIAS_TGD_B1CP;b=e->tgd[0];
            if(code!=CODE_L1P){need|=BDS_BIAS_ISC_B1CD;if(code==CODE_L1X&&e->isc[0]!=0)return 0;b+=e->isc[0];}
        } else if(code==CODE_L5D||code==CODE_L5P||code==CODE_L5X) {
            need=BDS_BIAS_TGD_B2AP;b=e->tgd[1];
            if(code!=CODE_L5P){need|=BDS_BIAS_ISC_B2AD;if(code==CODE_L5X&&e->isc[1]!=0)return 0;b+=e->isc[1];}
        } else if(code!=CODE_L6I&&code!=CODE_L6Q&&code!=CODE_L6X)return 0;
        if((e->bias_valid&need)!=need)return 0;
        *add=-CLIGHT*b;return 1;
    }
    return 0;
}

/* External P1-P2 has the legacy RTKLIB reference-pair meaning (GPS/QZS
 * L1/L2, GLO G1/G2, GAL E1/E5a). BDS broadcast clocks instead refer to B3I;
 * an unqualified P1-P2 value must not replace its required B1I/B3I TGD. */
static int post_single_bias(const obsd_t *obs,const nav_t *nav,const eph_t *e,
                            ionospp_iflc_plan_t *p,double *add)
{
    double conversion=0,var=0,gamma,broadcast=0,bridge=0;
    unsigned char code=ionospp_canonical_code(p->sys,p->code1);
    if(p->sys==SYS_CMP) {
        if(!single_bias(e,p->sys,code,add))return 0;
        p->bias_sources=IONOSPP_BIAS_SRC_BROADCAST;return 1;
    }
    if(!ionospp_post_code_bias(obs,nav,p,p->slot1,e,&conversion,&var))return 0;
    p->bias_variance=.09+var;
    gamma=p->sys==SYS_GAL?(FREQ1/FREQ5)*(FREQ1/FREQ5):
          (FREQ1/FREQ2)*(FREQ1/FREQ2);
    if(nav->cbias_valid[p->sat-1][0]) {
        double dcb=nav->cbias[p->sat-1][0];
        if(!isfinite(dcb))return 0;
        if(p->sys==SYS_GAL && !(e->code==2||(e->code&0x100))) {
            unsigned need=GAL_BIAS_BGD_E1E5A|GAL_BIAS_BGD_E1E5B;
            if((e->bias_valid&need)!=need)return 0;
            bridge=CLIGHT*(e->tgd[0]-e->tgd[1]);
            if(!isfinite(bridge))return 0;
            p->bias_sources|=IONOSPP_BIAS_SRC_REFERENCE_BRIDGE|IONOSPP_BIAS_SRC_BROADCAST;
        }
        *add=conversion-dcb/(1.0-gamma)+bridge;
        p->bias_sources|=IONOSPP_BIAS_SRC_DCB;
        return isfinite(*add);
    }
    if(p->sys==SYS_GPS||p->sys==SYS_QZS) {
        if(!(e->bias_valid&GPS_BIAS_TGD)||!isfinite(e->tgd[0]))return 0;
        broadcast=-CLIGHT*e->tgd[0]; /* fixed post primary is L1 */
    } else if(!single_bias(e,p->sys,code,&broadcast))return 0;
    *add=broadcast+conversion;p->bias_sources|=IONOSPP_BIAS_SRC_BROADCAST;
    return isfinite(*add);
}

static int single_build_epoch(const obsd_t *obs,int n,const nav_t *nav,
        const prcopt_t *opt,int post,const double *seed,ionospp_iflc_plan_t *plans) {
    int i,k,j,valid=0,systems[5]={SYS_GPS,SYS_GLO,SYS_GAL,SYS_CMP,SYS_QZS};
    if(!obs||!nav||!opt||!plans||n<=0||n>MAXOBS)return 0;
    ionospp_iflc_plan_t *trials=(ionospp_iflc_plan_t*)calloc((size_t)n*IONOSPP_SIGNAL_SLOTS,sizeof(*trials));
    if(!trials)return 0;
    memset(plans,0,(size_t)n*sizeof(*plans));
    for(i=0;i<n;i++)for(k=0;k<IONOSPP_SIGNAL_SLOTS;k++) {
        int slot=k%(NFREQ+NEXOBS),external=k>=(NFREQ+NEXOBS);
        ionospp_iflc_plan_t *p=trials+i*IONOSPP_SIGNAL_SLOTS+k;double best=DBL_MAX;int band;
        p->sat=obs[i].sat;p->sys=satsys(p->sat,NULL);p->slot1=p->slot2=slot;
        p->code1=p->code2=obs[i].code[slot];p->eph_index=p->geph_index=-1;
        p->reject=IONOSPP_IFLC_REJECT_NO_PAIR;
        if(post&&external)continue;
        if(post&&slot!=ionospp_post_single_slot(obs+i,opt->rnxopt))continue;
        band=ionospp_signal_band(p->sys,p->code1);if(band<0)continue;
        p->reject=IONOSPP_IFLC_REJECT_NO_EPHEMERIS;p->single_frequency=1;
        if(external){double seconds,v;unsigned src;if(ionospp_composite_bias(obs+i,slot,&seconds,&v,&src)){
            p->allow_android_isb=1;p->add1=-CLIGHT*seconds;p->bias_variance=CLIGHT*CLIGHT*v;p->bias_sources=src;}}
        if(external&&!p->allow_android_isb)continue;
        if(!(p->sys&opt->navsys)||!p->code1||!isfinite(obs[i].P[slot])||obs[i].P[slot]<=0||
           !isfinite(obs[i].Pstd[slot])||obs[i].Pstd_state[slot]==3||obs[i].Pstd[slot]<0||obs[i].Pstd[slot]>150||!isfinite(obs[i].alignment_std[slot])||obs[i].alignment_std[slot]<0)continue;
        if(p->sys==SYS_GLO) {
            for(j=0;j<nav->ng;j++) {
                const geph_t *g=nav->geph+j;double age=fabs(timediff(g->toe,obs[i].time)),gamma;
                unsigned q;double v;
                if(g->sat!=p->sat||age>MAXDTOE_GLO||age>=best||g->frq < -7||g->frq>6||
                   (p->code1!=CODE_L1C&&p->code1!=CODE_L2C&&p->code1!=CODE_L1P&&p->code1!=CODE_L2P))continue;
                if(g->svh){p->reject=IONOSPP_IFLC_REJECT_SIGNAL_HEALTH;continue;}
                if(!g->dtaun_valid&&!p->allow_android_isb&&
                   !(post&&nav->cbias_valid[p->sat-1][0])){p->reject=IONOSPP_IFLC_REJECT_MISSING_BIAS;continue;}
                if(!ionospp_glo_quality(g,&q,&v)){p->reject=IONOSPP_IFLC_REJECT_NAV_ACCURACY;continue;}
                gamma=(FREQ1_GLO/FREQ2_GLO)*(FREQ1_GLO/FREQ2_GLO);
                if(!p->allow_android_isb){
                    ionospp_iflc_plan_t trial=*p;double conv=0,var=0;
                    trial.bias_sources=0;trial.quality_flags=q;
                    if(post&&!ionospp_post_code_bias(obs+i,nav,&trial,slot,NULL,&conv,&var))continue;
                    if(post&&nav->cbias_valid[p->sat-1][0]) {
                        if(!isfinite(nav->cbias[p->sat-1][0]))continue;
                        trial.add1=-nav->cbias[p->sat-1][0]/(1.0-gamma)*(band==1?gamma:1.0)+conv;
                        trial.bias_sources|=IONOSPP_BIAS_SRC_DCB;
                    } else {
                        if(!isfinite(g->dtaun))continue;
                        trial.add1=CLIGHT*g->dtaun/(gamma-1.0)*(band==1?gamma:1.0)+conv;
                        trial.bias_sources|=IONOSPP_BIAS_SRC_BROADCAST;
                    }
                    trial.bias_variance=.09+var;*p=trial;
                } else p->quality_flags=q;
                best=age;p->geph_index=j;
            }
        } else for(j=0;j<nav->n;j++) {
            const eph_t *e=nav->eph+j;double age=fabs(timediff(e->toe,obs[i].time)),add=0;
            double limit=p->sys==SYS_GAL?MAXDTOE_GAL:p->sys==SYS_CMP?MAXDTOE_CMP:p->sys==SYS_QZS?MAXDTOE_QZS:MAXDTOE;
            unsigned q;
            if(e->sat!=p->sat||age>limit||age>=best)continue;
            if(!ionospp_nav_quality(e,&q)){p->reject=IONOSPP_IFLC_REJECT_NAV_ACCURACY;continue;}
            if(p->sys==SYS_GPS||p->sys==SYS_QZS){
                int h=p->sys==SYS_QZS&&e->nav_family!=IONOSPP_NAV_CNAV&&e->nav_family!=IONOSPP_NAV_CNAV2 ?
                    ionospp_qzss_signal_unhealthy(e,p->code1) : ionospp_gps_signal_health(e,nav,obs[i].time,p->code1);
                if(h){p->reject=h<0?IONOSPP_IFLC_REJECT_SIGNAL_HEALTH_UNKNOWN:IONOSPP_IFLC_REJECT_SIGNAL_HEALTH;continue;}
            }
            if(p->sys==SYS_GAL){int h=ionospp_gal_signal_health(e,nav,obs[i].time,p->code1);if(h){p->reject=h<0?IONOSPP_IFLC_REJECT_SIGNAL_HEALTH_UNKNOWN:IONOSPP_IFLC_REJECT_SIGNAL_HEALTH;continue;}}
            if(p->sys==SYS_CMP){int h=ionospp_bds_signal_health(e,nav,obs[i].time,p->code1);if(h){p->reject=h<0?IONOSPP_IFLC_REJECT_SIGNAL_HEALTH_UNKNOWN:IONOSPP_IFLC_REJECT_SIGNAL_HEALTH;continue;}}
            {
                eph_t merged;
                const eph_t *bias=e;
                if(p->sys==SYS_CMP&&ionospp_bds_bias_ephemeris(e,nav,&merged))bias=&merged;
                if(!p->allow_android_isb) {
                    ionospp_iflc_plan_t trial=*p;trial.bias_sources=0;trial.quality_flags=q;trial.used_missing_dcb_fallback=0;
                    int ok=post?post_single_bias(obs+i,nav,bias,&trial,&add):single_bias(bias,p->sys,p->code1,&add);
                    if(!ok){p->reject=IONOSPP_IFLC_REJECT_MISSING_BIAS;continue;}
                    p->bias_sources=trial.bias_sources;p->bias_variance=trial.bias_variance;
                    p->used_missing_dcb_fallback=trial.used_missing_dcb_fallback;q=trial.quality_flags;
                }
            }
            if(!p->allow_android_isb)p->add1=add;best=age;p->eph_index=j;p->quality_flags=q;
        }
        if(p->eph_index<0&&p->geph_index<0)continue;
        if(p->bias_sources&IONOSPP_BIAS_SRC_SIGMA_PRIOR)p->quality_flags|=NAVQ_ENGINEERING|NAVQ_APPROXIMATE_BIAS;
        p->valid=1;p->reject=IONOSPP_IFLC_OK;if(!p->allow_android_isb&&!p->bias_sources)p->bias_sources=IONOSPP_BIAS_SRC_BROADCAST;
        p->pseudorange=obs[i].P[slot]+p->add1;if(p->bias_variance<=0&&!external)p->bias_variance=0.09;
        p->raw_variance=obs[i].Pstd[slot]*obs[i].Pstd[slot]+obs[i].alignment_std[slot]*obs[i].alignment_std[slot];p->has_raw_variance=1;
        p->noise_factor=1;p->coeff1=1;
    }
    if(!post){
        int potential=0;valid=sf_realtime_select(obs,n,trials,plans,0,&potential);
        int active=0;for(j=0;j<5;j++)for(i=0;i<n;i++)if(plans[i].valid&&plans[i].sys==systems[j]){active++;break;}
        /* A retained smaller set must not make a potentially solvable epoch
         * underdetermined. Final SPP still validates actual geometry/rank. */
        if(valid<3+active&&potential>valid){memset(plans,0,(size_t)n*sizeof(*plans));valid=sf_realtime_select(obs,n,trials,plans,1,NULL);}
        sf_recover_geometry(obs,n,nav,opt,seed,trials,plans);
        valid=0;for(i=0;i<n;i++)valid+=plans[i].valid;
    }
    for(j=0;post&&j<5;j++) {
        int code=0,route=0,best_count=0;double best_snr=-1;
        for(i=0;i<n;i++)for(k=0;k<IONOSPP_SIGNAL_SLOTS;k++) {
            const ionospp_iflc_plan_t *p=trials+i*IONOSPP_SIGNAL_SLOTS+k;int count=0,t,l;double snr=0;
            if(!p->valid||p->sys!=systems[j])continue;
            for(t=0;t<n;t++)for(l=0;l<IONOSPP_SIGNAL_SLOTS;l++)if(trials[t*IONOSPP_SIGNAL_SLOTS+l].valid&&
                trials[t*IONOSPP_SIGNAL_SLOTS+l].sys==systems[j]&&(post||trials[t*IONOSPP_SIGNAL_SLOTS+l].code1==p->code1)&&
                trials[t*IONOSPP_SIGNAL_SLOTS+l].allow_android_isb==p->allow_android_isb) {
                count++;snr+=obs[t].SNR[trials[t*IONOSPP_SIGNAL_SLOTS+l].slot1];break;
            }
            /* Preserve the established B1I single-frequency broadcast datum
             * when the same code has identical availability and signal strength.
             * A per-constellation clock already absorbs its common receiver
             * offset. Recognizing a valid B1I Full field must not alone switch
             * an otherwise complete broadcast/TGD route. Full can still fill
             * a route that admits more observations; IF uses its own planner. */
            int prefer_route=p->sys==SYS_CMP&&ionospp_signal_band(p->sys,p->code1)==1?
                    p->allow_android_isb<route:p->allow_android_isb>route;
            if(count>best_count||(count==best_count&&(snr>best_snr||(snr==best_snr&&
                ((!post&&p->code1<code)||((post||p->code1==code)&&prefer_route)))))) {
                code=p->code1;route=p->allow_android_isb;best_count=count;best_snr=snr;
            }
        }
        for(i=0;i<n;i++)for(k=0;k<IONOSPP_SIGNAL_SLOTS;k++)if(trials[i*IONOSPP_SIGNAL_SLOTS+k].sys==systems[j]&&
            trials[i*IONOSPP_SIGNAL_SLOTS+k].valid&&(post||trials[i*IONOSPP_SIGNAL_SLOTS+k].code1==code)&&
            trials[i*IONOSPP_SIGNAL_SLOTS+k].allow_android_isb==route) {
            plans[i]=trials[i*IONOSPP_SIGNAL_SLOTS+k];valid++;break;
        }
    }
    for(i=0;i<n;i++)if(!plans[i].valid){
        plans[i]=trials[i*IONOSPP_SIGNAL_SLOTS];plans[i].valid=0;
        for(k=0;k<IONOSPP_SIGNAL_SLOTS;k++){
            const ionospp_iflc_plan_t *p=trials+i*IONOSPP_SIGNAL_SLOTS+k;
            if(p->code1&&obs[i].P[p->slot1]>0&&p->reject>plans[i].reject){plans[i]=*p;plans[i].valid=0;}
        }
    }
    free(trials);return valid;
}

/* Preserve the established realtime/API policy for direct callers. */
int ionospp_single_build_epoch(const obsd_t *obs,int n,const nav_t *nav,
        const prcopt_t *opt,ionospp_iflc_plan_t *plans) {
    return single_build_epoch(obs,n,nav,opt,0,NULL,plans);
}
int ionospp_single_build_epoch_geometry(const obsd_t *obs,int n,const nav_t *nav,
    const prcopt_t *opt,const double *seed,ionospp_iflc_plan_t *plans)
{return single_build_epoch(obs,n,nav,opt,0,seed,plans);}
int ionospp_single_build_epoch_domain(const obsd_t *obs,int n,const nav_t *nav,
        const prcopt_t *opt,int selector_domain,ionospp_iflc_plan_t *plans) {
    if(selector_domain==IONOSPP_SPP_DOMAIN_REALTIME)
        return ionospp_single_build_epoch(obs,n,nav,opt,plans);
    return single_build_epoch(obs,n,nav,opt,1,NULL,plans);
}
