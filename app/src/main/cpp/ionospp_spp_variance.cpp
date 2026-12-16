#include "ionospp_spp_variance.h"
#include <math.h>
#define SQ(x) ((x)*(x))
double ionospp_spp_slot_variance(const prcopt_t *opt,const obsd_t *obs,int slot,
                                double el,int sys)
{
    double fact=1,cn0,sigma,varr,sinel=fmax(sin(el),.10);
    if(sys==SYS_GLO)fact=EFACT_GLO;
    else if(sys==SYS_GAL)fact=EFACT_GAL;
    else if(sys==SYS_QZS)fact=EFACT_QZS;
    else if(sys==SYS_CMP)fact=EFACT_CMP;
    else if(sys==SYS_IRN)fact=EFACT_IRN;
    else if(sys==SYS_SBS)fact=EFACT_SBS;
    varr=SQ(opt->err[0])*(SQ(opt->err[1])+SQ(opt->err[2])/sinel);
    cn0=obs&&slot>=0&&slot<NFREQ+NEXOBS?obs->SNR[slot]*.25:0;
    if(cn0>0&&isfinite(cn0)){
        sigma=.5*pow(10.,.05*fmax(45.-cn0,0.));varr=fmax(varr,SQ(sigma));
    }
    return SQ(fact)*varr;
}
double ionospp_spp_code_variance(const prcopt_t *opt,const obsd_t *obs,
        const ionospp_iflc_plan_t *p,double el,int sys)
{
    int slot=p&&p->valid?p->slot1:0;
    double first=ionospp_spp_slot_variance(opt,obs,slot,el,sys);
    if(!p||!p->valid||p->single_frequency)return first;
    return SQ(p->coeff1)*first+SQ(p->coeff2)*
        ionospp_spp_slot_variance(opt,obs,p->slot2,el,sys);
}
double ionospp_spp_variance_total(const prcopt_t *opt,const obsd_t *obs,
        const ionospp_iflc_plan_t *p,double el,int sys,double orbit,
        double measurement,double ion,double trop)
{
    /* Preserve v16 summation order; raw/bias are already in measurement. */
    return ionospp_spp_code_variance(opt,obs,p,el,sys)+orbit+measurement+ion+trop;
}
int ionospp_spp_tropcorr(gtime_t time,const nav_t *nav,const double *pos,
        const double *azel,int option,double *delay,double *variance)
{
    double wet=0;(void)nav;*delay=0;
    if(option==TROPOPT_SAAS||option==TROPOPT_EST||option==TROPOPT_ESTG){
        *delay=tropmodel(time,pos,azel,.7,&wet,0);*delay+=wet;
        *variance=SQ(.3/(sin(azel[1])+.1));
        if(*delay>100)*delay=100;else if(*delay<.05)*delay=.05;
    }else *variance=option==TROPOPT_OFF?9.:0.;
    return 1;
}
