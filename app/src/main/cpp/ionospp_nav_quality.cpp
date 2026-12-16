#include <math.h>
#include "ionospp_nav_quality.h"
int ionospp_nav_quality(const eph_t *e,unsigned *flags){
    int sys;unsigned q=0;if(!e)return 0;sys=satsys(e->sat,NULL);
    if(e->accuracy_flags&NAVQ_UNUSABLE_ACCURACY)return 0;
    if(e->nav_family==IONOSPP_NAV_REDCED)q=NAVQ_ENGINEERING;
    else if(sys==SYS_CMP&&(e->flag==BDS_NAV_TYPE_CNAV1||e->flag==BDS_NAV_TYPE_CNAV2))
        q=NAVQ_ENGINEERING; /* B1C v1.0 7.16/7.17 do not define the numerical URE table. */
    else if((sys==SYS_GPS||sys==SYS_QZS)&&(e->nav_family==IONOSPP_NAV_CNAV||e->nav_family==IONOSPP_NAV_CNAV2)){
        unsigned present=e->modern_ura_valid?15U:e->modern_ura_present;
        if(!(e->accuracy_flags&NAVQ_MISSING_ACCURACY)&&(e->sva<=-16||e->sva>=15))return 0;
        if(((present&1)&&(!isfinite(e->modern_ura[0])||e->modern_ura[0]<=-16||e->modern_ura[0]>=15))||
           ((present&2)&&(!isfinite(e->modern_ura[1])||e->modern_ura[1]<0||e->modern_ura[1]>7))||
           ((present&4)&&(!isfinite(e->modern_ura[2])||e->modern_ura[2]<0||e->modern_ura[2]>7)))return 0;
        if(present!=15||(e->accuracy_flags&NAVQ_MISSING_ACCURACY))q=NAVQ_ENGINEERING|NAVQ_MISSING_ACCURACY;
    }else if(e->accuracy_flags&NAVQ_MISSING_ACCURACY)q=NAVQ_ENGINEERING|NAVQ_MISSING_ACCURACY;
    else if(sys==SYS_GAL){
        if(e->sisa_valid?(!isfinite(e->sisa_m)||e->sisa_m<0):(e->sva<0||e->sva>125))return 0;
    }else if(e->sva<0||e->sva>=15)return 0;
    if(flags)*flags=q;return 1;
}
int ionospp_glo_quality(const geph_t *e,unsigned *flags,double *variance){
    const double ft[]={1,2,2.5,4,5,7,10,12,14,16,32,64,128,256,512};
    unsigned q=0;double sigma;if(!e||e->orbit_conflict)return 0;
    if(e->sva_valid){if(e->sva<0||e->sva>=15)return 0;sigma=ft[e->sva];}
    /* Legacy RINEX does not carry F_T. Match stock RTKLIB geph2pos()'s
     * ERREPH_GLO=5 m fallback; retain the missing-accuracy provenance flag.
     * An explicitly supplied F_T is still validated and used above. */
    else {q=NAVQ_ENGINEERING|NAVQ_MISSING_ACCURACY;sigma=5.;}
    if(flags)*flags=q;if(variance)*variance=sigma*sigma;return 1;
}
