#include <string.h>
#include <stdio.h>
#include "ionospp_observation.h"
unsigned char ionospp_canonical_code(int system,unsigned char code) {
    if(system==SYS_CMP&&code==CODE_L1I)return CODE_L2I;
    if(system==SYS_CMP&&code==CODE_L1Q)return CODE_L2Q;
    return code;
}
int ionospp_post_code_priority(int system,unsigned char code,int secondary,const char *options) {
    const char *priority,*option_prefix,*p,*rank;
    const char *name=code2obs(ionospp_canonical_code(system,code),NULL);
    char requested[3]={0},frequency;
    if(!name||!name[0])return 0;
    frequency=secondary?((system==SYS_GAL||system==SYS_SBS)?'5':system==SYS_CMP?'7':'2'):
        system==SYS_CMP?'2':'1';
    if(name[0]!=frequency)return 0;
    switch(system){
        case SYS_GPS:priority=secondary?"PYWCMNDSLX":"CPYWMNSL";option_prefix="-GL%2s";break;
        case SYS_GLO:priority="PC";option_prefix="-RL%2s";break;
        case SYS_GAL:priority=secondary?"IQX":"CABXZ";option_prefix="-EL%2s";break;
        case SYS_QZS:priority=secondary?"SLX":"CSLXZ";option_prefix="-JL%2s";break;
        case SYS_SBS:priority=secondary?"IQX":"C";option_prefix="-SL%2s";break;
        case SYS_CMP:priority="IQX";option_prefix="-CL%2s";break;
        default:return 0;
    }
    /* The reference reader calls BDS B1I "1I" after header normalization. */
    if(system==SYS_CMP&&!secondary)frequency='1';
    for(p=options;p&&(p=strchr(p,'-'));p++)
        if(sscanf(p,option_prefix,requested)==1&&requested[0]==frequency)
            return requested[1]==name[1]?15:0;
    rank=strchr(priority,name[1]);return rank?14-(int)(rank-priority):0;
}
int ionospp_post_single_priority(int system,unsigned char code,const char *options) {
    return ionospp_post_code_priority(system,code,0,options);
}
static int post_slot(const obsd_t *obs,int secondary,const char *options) {
    int sys,k,best=-1,best_priority=0;
    if(!obs)return -1;
    sys=satsys(obs->sat,NULL);
    if(obs->post_spp_primary_known){
        unsigned char code=secondary?obs->post_spp_secondary_code:obs->post_spp_primary_code;
        if(!code)return -1;
        for(k=0;k<NFREQ+NEXOBS;k++)
            if(ionospp_canonical_code(sys,obs->code[k])==code)return k;
        return -1; /* Header-selected code is absent: do not switch codes. */
    }
    /* Non-RINEX callers have no header. Rank declared codes, never C/N0,
       pseudorange presence or later navigation/bias admission. */
    for(k=0;k<NFREQ+NEXOBS;k++){
        int priority=ionospp_post_code_priority(sys,obs->code[k],secondary,options);
        if(priority>best_priority){best=k;best_priority=priority;}
    }
    return best;
}
int ionospp_post_single_slot(const obsd_t *obs,const char *options) {
    return post_slot(obs,0,options);
}
int ionospp_post_if12_slots(const obsd_t *obs,const char *options,int *first,int *second) {
    if(!first||!second)return 0;
    *first=post_slot(obs,0,options);*second=post_slot(obs,1,options);
    return *first>=0&&*second>=0;
}
int ionospp_signal_band(int system,unsigned char code) {
    const char *c=code2obs(ionospp_canonical_code(system,code),NULL);
    if(!c||!c[0])return -1;
    if(c[0]=='1')return 0;
    if(c[0]=='2'&&(system==SYS_GPS||system==SYS_QZS||system==SYS_GLO||system==SYS_CMP))return 1;
    if(c[0]=='5'&&(system==SYS_GPS||system==SYS_QZS||system==SYS_GAL||system==SYS_CMP))return 2;
    if(c[0]=='6'&&system==SYS_CMP)return 3;
    if(c[0]=='7'&&(system==SYS_GAL||system==SYS_CMP))return 4;
    return -1;
}
static void copy_slot(obsd_t *d,int to,const obsd_t *s,int from) {
    d->P[to]=s->P[from];d->L[to]=s->L[from];d->D[to]=s->D[from];
    d->Pstd[to]=s->Pstd[from];d->Dstd[to]=s->Dstd[from];d->SNR[to]=s->SNR[from];
    d->Pstd_state[to]=s->Pstd_state[from];d->alignment_std[to]=s->alignment_std[from];
    d->code[to]=s->code[from];d->LLI[to]=s->LLI[from];
    d->sat_isb[to]=s->sat_isb[from];d->sat_isb_std[to]=s->sat_isb_std[from];
    d->sat_isb_valid[to]=s->sat_isb_valid[from];
    d->bias[to]=s->bias[from];
}
int ionospp_observation_merge(obsd_t *d,const obsd_t *s,int band) {
    int k,free_slot=-1,existing=-1;
    if(!d||!s||band<0||band>=NFREQ||!s->code[band])return 0;
    if(!d->code[band]||d->code[band]==s->code[band]) {
        if(!d->code[band]||s->SNR[band]>=d->SNR[band])copy_slot(d,band,s,band);
        return 1;
    }
    for(k=NFREQ;k<NFREQ+NEXOBS;k++) {
        if(!d->code[k]&&free_slot<0)free_slot=k;
        if(d->code[k]==s->code[band])existing=k;
    }
    if(s->SNR[band]>d->SNR[band]||
       (s->SNR[band]==d->SNR[band]&&s->code[band]<d->code[band])) {
        if(existing>=0)copy_slot(d,existing,d,band);
        else if(free_slot>=0)copy_slot(d,free_slot,d,band);
        else return 0;
        copy_slot(d,band,s,band);
    } else {
        if(existing<0)existing=free_slot;
        if(existing<0)return 0;
        if(!d->code[existing]||s->SNR[band]>=d->SNR[existing])copy_slot(d,existing,s,band);
    }
    return 1;
}
