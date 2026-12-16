#include "ionospp_roti.h"
#include <memory>
#include <new>
#define CHECK(x) do {if(!(x)){snprintf(reason,capacity,"ROTI check failed line%d: %s",__LINE__,#x);return 0;}}while(0)

int ionospp_roti_selftest(char *reason,size_t capacity)
{
    double g;ionospp_roti_sample_t sample={0};ionospp_iflc_plan_t plan={0};
    ionospp_roti_input_t input={ROTI_AUGMENT,ROTI_QC_ORI_MW_GF,1,&sample,ROTI_WEIGHT_DISTURBANCE_WLS};
    ionospp_roti_weight_terms_t t,quiet;
    CHECK(ionospp_roti_window_selftest());CHECK(ionospp_roti_precise_selftest());
    CHECK(ROTI_WEIGHT_DEFAULT==4);
    plan.valid=1;plan.pair=IONOSPP_IFPAIR_GPS_L1_L2;plan.sat=sample.sat=1;
    plan.code1=sample.code1=CODE_L1C;plan.code2=sample.code2=CODE_L2W;
    sample.valid=sample.monitor_geometry_valid=1;sample.roti=.2;
    for(int k=0;k<=14;k++) {
        int supported=k==0||k==4||k==5||k==6;
        CHECK(ionospp_roti_weight_supported(k)==supported);
        if(!supported){input.weight_profile=k;CHECK(ionospp_roti_policy(&input,0,&plan,1,&g)==ROTI_EXCLUDE);}
    }
    for(int profile=4;profile<=6;profile++) {
        input.weight_profile=profile;
        CHECK(ionospp_roti_policy(&input,0,&plan,1,&g)==ROTI_REPLACE_CODE_WEIGHTS);
        CHECK(ionospp_roti_evaluate_weight(30*D2R,.2,profile,&t));
        CHECK(t.weight_variance>0&&isfinite(t.weight_variance));
        if(profile==6)CHECK(t.weight_variance==1);
        sample.valid=0;CHECK(ionospp_roti_policy(&input,0,&plan,1,&g)==ROTI_EXCLUDE);sample.valid=1;
    }
    CHECK(ionospp_roti_evaluate_weight(30*D2R,0,4,&quiet));
    CHECK(ionospp_roti_evaluate_weight(30*D2R,.2,4,&t)&&t.weight_variance>quiet.weight_variance);
    CHECK(ionospp_roti_evaluate_weight(30*D2R,.5,4,&t));
    CHECK(t.disturbance_class==3&&fabs(t.sigma_single-(.0781+.5479*exp(-30/30.1800)))<1e-12);
    CHECK(ionospp_roti_evaluate_weight(30*D2R,100,5,&t)&&t.weight_variance==quiet.weight_variance);
    CHECK(ionospp_roti_disturbance_class(.1)==1&&ionospp_roti_disturbance_class(.25)==2&&ionospp_roti_disturbance_class(.5)==3);
    CHECK(!ionospp_roti_evaluate_weight(14*D2R,.2,4,&t));
    input.mode=ROTI_MONITOR;input.weight_profile=4;
    CHECK(ionospp_roti_policy(&input,0,&plan,1,&g)==ROTI_LEGACY&&g==1);
    CHECK(!ionospp_roti_monitor_supported(2)&&!ionospp_roti_monitor_supported(3));
    snprintf(reason,capacity,"OK");return 1;
}

/* Monitor-only regression: identical original code observations and options. */
int ionospp_roti_file_selftest(const char *path,const char *nav_path,
    const char *directory,char *reason,size_t capacity)
{
    std::unique_ptr<prcopt_t> opt_storage(new (std::nothrow) prcopt_t);
    if (!opt_storage) {
        snprintf(reason,capacity,"ROTI selftest allocation failed");
        return 0;
    }
    prcopt_t &opt=*opt_storage;
    nav_t *nav=(nav_t*)calloc(1,sizeof(*nav));obs_t obs={0},view={0};sta_t sta={0};
    ionospp_roti_session_t session={0};ionospp_roti_trace_t *trace=(ionospp_roti_trace_t*)calloc(1,sizeof(*trace));
    ssat_t *sa=(ssat_t*)calloc(MAXSAT,sizeof(*sa)),*sb=(ssat_t*)calloc(MAXSAT,sizeof(*sb));int ok=0,epochs=0;
    ionospp_spp_context_t *contexts=(ionospp_spp_context_t*)calloc(2,sizeof(*contexts));
    memcpy(&opt,&prcopt_default,sizeof(opt));
    if(!nav||!trace||!sa||!sb||!contexts)goto done;
    if(!readrnx(path,1,"",&obs,nav,&sta)||!readrnx(nav_path,1,"",NULL,nav,NULL))goto done;
    sortobs(&obs);uniqnav(nav);
    if(!ionospp_roti_prepare(path,&obs,nav,&sta,ROTI_MONITOR,ROTI_QC_ORI_MW_GF,directory,NULL,&view,&session))goto done;
    opt.mode=PMODE_SINGLE;opt.nf=NFREQ;opt.navsys=SYS_GPS;opt.ionoopt=IONOOPT_IF12;
    for(int start=0;start<view.n&&epochs<100;epochs++) {
        int n=1;while(start+n<view.n&&fabs(timediff(view.data[start+n].time,view.data[start].time))<DTTOL)n++;
        sol_t a={0},b={0};double az1[2*MAXOBS]={0},az2[2*MAXOBS]={0};char m1[256]={0},m2[256]={0};
        memset(contexts,0,2*sizeof(*contexts));
        ionospp_roti_input_t input={ROTI_MONITOR,ROTI_QC_ORI_MW_GF,n,session.samples+start,ROTI_WEIGHT_DISTURBANCE_WLS};
        if(n>MAXOBS)goto done;memcpy(a.rr,sta.pos,sizeof(sta.pos));b=a;
        memset(sa,0,MAXSAT*sizeof(*sa));memset(sb,0,MAXSAT*sizeof(*sb));
        contexts[0].selector_domain=contexts[1].selector_domain=IONOSPP_SPP_DOMAIN_POSTPROCESSED;
        int x=spp_with_context(view.data+start,n,nav,&opt,&a,az1,sa,m1,contexts);
        int y=spp_with_roti(view.data+start,n,nav,&opt,&b,az2,sb,m2,contexts+1,&input,trace);
        if(x!=y||memcmp(a.rr,b.rr,sizeof(a.rr))||memcmp(a.dtr,b.dtr,sizeof(a.dtr))||a.stat!=b.stat)goto done;
        start+=n;
    }
    ok=epochs>0;
done:
    snprintf(reason,capacity,ok?"OK":"ROTI monitor-only file regression failed");
    freeobs(&obs);freeobs(&view);if(nav){freenav(nav,0xFF);free(nav);}
    ionospp_roti_close(&session);free(trace);free(sa);free(sb);free(contexts);return ok;
}
