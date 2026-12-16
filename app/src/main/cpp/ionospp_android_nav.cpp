/*------------------------------------------------------------------------------
 * ionospp_android_nav.c : Android GnssNavigationMessage ephemeris pool
 *-----------------------------------------------------------------------------*/
#include <pthread.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ionospp_gnss.h"
#include "bds_b1i.h"
#include "ionospp_android_nav.h"
#include "ionospp_qzss.h"
#include "ionospp_rinex_writer.h"
#include "ionospp_ion_records.h"

static pthread_mutex_t g_android_nav_mu = PTHREAD_MUTEX_INITIALIZER;
/* Two recent issues per family. Public entry points remain ABI compatible. */
static eph_t g_extra_eph[5][2][MAXSAT];
static eph_t g_legacy_previous[7][MAXSAT]; /* GPS, QZS, GAL, BDS D1/D2/C1/C2 */
static eph_t g_gps_eph[MAXSAT];
static eph_t g_irn_eph[2][MAXSAT];
static eph_t g_qzs_eph[MAXSAT];
static eph_t g_gal_inav_eph[MAXSAT];
static eph_t g_bds_eph[4][MAXSAT];
static geph_t g_glo_geph[MAXPRNGLO];
static geph_t g_glo_previous[MAXPRNGLO];
static double g_gps_ion[8];
static double g_qzs_ion[8];
static double g_gal_ion[4];
static double g_bds_ion[8];
static int g_gps_ion_valid;
static double g_time_parameters[2][8];
static gtime_t g_time_source[2];
static int g_time_valid[2];
static int g_qzs_ion_valid;
static double g_qzs_wide_ion[8];
static gtime_t g_qzs_wide_time;
static int g_qzs_wide_valid;
static int g_gal_ion_valid;
static int g_bds_ion_valid;
static gtime_t g_gal_ion_time;
static gtime_t g_bds_ion_time;
static int g_bds_ion_source;
static int g_bds_ion_source_svid;
static unsigned long long g_feed_total;
static unsigned long long g_feed_replace;
static unsigned long long g_feed_reject;
static unsigned long long g_qzs_feed_total;
static unsigned long long g_qzs_feed_replace;
static unsigned long long g_qzs_feed_reject;
static unsigned long long g_qzs_iono_feed_total;
static unsigned long long g_qzs_iono_feed_reject;
static unsigned long long g_gal_feed_total;
static unsigned long long g_gal_feed_replace;
static unsigned long long g_gal_feed_reject;
static unsigned long long g_iono_feed_total;
static unsigned long long g_iono_feed_reject;
static unsigned long long g_gal_iono_feed_total;
static unsigned long long g_gal_iono_feed_reject;
static unsigned long long g_bds_feed_total;
static unsigned long long g_bds_feed_replace;
static unsigned long long g_bds_feed_reject;
static unsigned long long g_bds_iono_feed_total;
static unsigned long long g_bds_iono_feed_reject;
static unsigned long long g_glo_feed_total;
static unsigned long long g_glo_feed_replace;
static unsigned long long g_glo_feed_reject;

static int same_issue(const eph_t *a,const eph_t *b)
{
    return a->sat==b->sat&&a->iode==b->iode&&a->iodc==b->iodc&&
        a->nav_family==b->nav_family&&a->flag==b->flag&&a->code==b->code&&
        fabs(timediff(a->toe,b->toe))<.5&&fabs(timediff(a->toc,b->toc))<.5;
}

/* Keep the latest two identities, including reordered deliveries. An update
 * of the same issue replaces its health/bias data rather than creating a copy. */
static void store_legacy(eph_t *latest,eph_t *previous,const eph_t *value)
{
    if(!latest->sat||same_issue(latest,value)){*latest=*value;return;}
    if(previous->sat&&same_issue(previous,value)){*previous=*value;return;}
    if(timediff(value->toe,latest->toe)>=0){*previous=*latest;*latest=*value;}
    else if(!previous->sat||timediff(value->toe,previous->toe)>=0)*previous=*value;
}

int ionospp_android_nav_add_irn_eph(const eph_t *eph)
{
    if (!eph || satsys(eph->sat,NULL) != SYS_IRN || !isfinite(eph->A) ||
        eph->A <= 0 || !eph->toe.time) return 0;
    pthread_mutex_lock(&g_android_nav_mu);
    store_legacy(&g_irn_eph[0][eph->sat-1],&g_irn_eph[1][eph->sat-1],eph);
    pthread_mutex_unlock(&g_android_nav_mu);
    return 1;
}

static int append_or_replace_eph(nav_t *nav, const eph_t *eph)
{
    eph_t *p;
    int i;
    if (!nav || !eph || eph->sat <= 0) return 0;
    for (i = 0; i < nav->n; i++) {
        if (same_issue(nav->eph+i,eph)) {
            nav->eph[i] = *eph;
            nav->eph[i].source_mask=2;
            return 1;
        }
    }
    if (nav->nmax <= nav->n) {
        int nmax = nav->nmax ? nav->nmax + 1024 : 1024;
        p = (eph_t *)realloc(nav->eph, sizeof(eph_t) * (size_t)nmax);
        if (!p) return 0;
        nav->eph = p;
        nav->nmax = nmax;
    }
    nav->eph[nav->n] = *eph;
    nav->eph[nav->n++].source_mask=2;
    return 1;
}

static int append_or_replace_geph(nav_t *nav, const geph_t *geph)
{
    geph_t *p;
    int i;
    if (!nav || !geph || geph->sat <= 0) return 0;
    for (i = 0; i < nav->ng; i++) {
        if (nav->geph[i].sat == geph->sat && nav->geph[i].iode == geph->iode &&
            fabs(timediff(nav->geph[i].toe, geph->toe)) < 0.5) {
            nav->geph[i] = *geph;
            nav->geph[i].source_mask=2;
            return 1;
        }
    }
    if (nav->ngmax <= nav->ng) {
        int ngmax = nav->ngmax ? nav->ngmax + 256 : 256;
        p = (geph_t *)realloc(nav->geph, sizeof(geph_t) * (size_t)ngmax);
        if (!p) return 0;
        nav->geph = p;
        nav->ngmax = ngmax;
    }
    nav->geph[nav->ng] = *geph;
    nav->geph[nav->ng++].source_mask=2;
    return 1;
}

int ionospp_android_nav_add_eph(const eph_t *eph)
{
    int family,slot=-1,i,sys; eph_t *old,logged;
    if(!eph||eph->sat<=0||eph->sat>MAXSAT||!isfinite(eph->A)||eph->A<=0||!eph->toe.time)return 0;
    family=eph->nav_family;
    if(family<2||family>6)return 0;
    sys=satsys(eph->sat,NULL);
    if((family<=3&&sys!=SYS_GPS&&sys!=SYS_QZS)||(family>=4&&sys!=SYS_GAL))return 0;
    pthread_mutex_lock(&g_android_nav_mu);
    old=&g_extra_eph[family-2][0][eph->sat-1];
    for(i=0;i<2;i++){
        const eph_t *p=&g_extra_eph[family-2][i][eph->sat-1];
        if(p->sat&&p->iode==eph->iode&&fabs(timediff(p->toe,eph->toe))<.5&&
           fabs(timediff(p->toc,eph->toc))<.5){slot=i;break;}
    }
    if(slot<0){
        if(!old->sat)slot=0;
        else if(!g_extra_eph[family-2][1][eph->sat-1].sat)slot=1;
        else slot=timediff(old->toe,g_extra_eph[family-2][1][eph->sat-1].toe)<=0?0:1;
    }
    {
        eph_t value=*eph;const eph_t *previous=&g_extra_eph[family-2][slot][eph->sat-1];
        if(previous->sat==value.sat&&fabs(timediff(previous->toe,value.toe))<.5&&
           fabs(timediff(previous->toc,value.toc))<.5) {
            unsigned missing=previous->gps_isc_valid&~value.gps_isc_present;
            for(i=0;i<6;i++)if(missing&(1U<<i))value.gps_isc[i]=previous->gps_isc[i];
            if(missing&0x40U)value.tgd[0]=previous->tgd[0];
            value.gps_isc_valid|=missing;
        }
        g_extra_eph[family-2][slot][eph->sat-1]=value;
        logged=value;
    }
    pthread_mutex_unlock(&g_android_nav_mu);
    ionospp_android_rinex_eph(&logged);
    return 1;
}

int ionospp_android_nav_add_glo_geph(const geph_t *geph)
{
    int prn = 0;
    int sys;
    geph_t checked;
    if (!geph || geph->sat <= 0 || geph->toe.time == 0 || geph->tof.time == 0 ||
        geph->frq < -7 || geph->frq > 6) {
        pthread_mutex_lock(&g_android_nav_mu);
        g_glo_feed_reject++;
        pthread_mutex_unlock(&g_android_nav_mu);
        return 0;
    }
    checked=*geph;
    sys = satsys(geph->sat, &prn);
    if (sys != SYS_GLO || prn < 1 || prn > MAXPRNGLO) {
        pthread_mutex_lock(&g_android_nav_mu);
        g_glo_feed_reject++;
        pthread_mutex_unlock(&g_android_nav_mu);
        return 0;
    }
    pthread_mutex_lock(&g_android_nav_mu);
    /* A repeated tb/Toe must describe the same Cartesian state. Retain the
     * previous state on conflict; never suppress a newly reported fault. */
    {
        geph_t *known[2]={&g_glo_geph[prn-1],&g_glo_previous[prn-1]};int k,j;
        for(k=0;k<2;k++)if(known[k]->sat && fabs(timediff(known[k]->toe,geph->toe))<.5){
            for(j=0;j<3;j++)if(!isfinite(geph->pos[j])||!isfinite(geph->vel[j])||!isfinite(geph->acc[j])||
                fabs(known[k]->pos[j]-geph->pos[j])>.02 ||
                fabs(known[k]->vel[j]-geph->vel[j])>1e-5 ||
                fabs(known[k]->acc[j]-geph->acc[j])>1e-9){
                known[k]->svh|=geph->svh;known[k]->orbit_conflict=1;g_glo_feed_reject++;
                pthread_mutex_unlock(&g_android_nav_mu);return 0;
            }
            /* No first-arrival assumption: once this identity conflicts,
             * repeated raw frames cannot restore it. A new Toe or the
             * independent RTCM merge can supply a usable record. */
            checked.orbit_conflict|=known[k]->orbit_conflict;
        }
    }
    if (g_glo_geph[prn - 1].sat > 0) g_glo_feed_replace++;
    {
        geph_t *latest=&g_glo_geph[prn-1],*previous=&g_glo_previous[prn-1];
        if(!latest->sat||fabs(timediff(latest->toe,geph->toe))<.5)*latest=checked;
        else if(previous->sat&&fabs(timediff(previous->toe,geph->toe))<.5)*previous=checked;
        else if(timediff(geph->toe,latest->toe)>=0){*previous=*latest;*latest=checked;}
        else if(!previous->sat||timediff(geph->toe,previous->toe)>=0)*previous=checked;
    }
    g_glo_feed_total++;
    pthread_mutex_unlock(&g_android_nav_mu);
    ionospp_android_rinex_geph(geph);
    return 1;
}

void ionospp_android_nav_clear_glo(void)
{
    pthread_mutex_lock(&g_android_nav_mu);
    memset(g_glo_geph, 0, sizeof(g_glo_geph));
    memset(g_glo_previous, 0, sizeof(g_glo_previous));
    pthread_mutex_unlock(&g_android_nav_mu);
}

int ionospp_android_nav_add_gps_eph(const eph_t *eph)
{
    int prn = 0;
    int sys;
    if (!eph || eph->sat <= 0 || eph->sat > MAXSAT || eph->A <= 0.0 || eph->week <= 0) {
        pthread_mutex_lock(&g_android_nav_mu);
        g_feed_reject++;
        pthread_mutex_unlock(&g_android_nav_mu);
        return 0;
    }
    sys = satsys(eph->sat, &prn);
    if (sys != SYS_GPS || prn < 1 || prn > MAXPRNGPS) {
        pthread_mutex_lock(&g_android_nav_mu);
        g_feed_reject++;
        pthread_mutex_unlock(&g_android_nav_mu);
        return 0;
    }
    pthread_mutex_lock(&g_android_nav_mu);
    if (g_gps_eph[eph->sat - 1].sat > 0) g_feed_replace++;
    store_legacy(&g_gps_eph[eph->sat-1],&g_legacy_previous[0][eph->sat-1],eph);
    g_feed_total++;
    pthread_mutex_unlock(&g_android_nav_mu);
    ionospp_android_rinex_eph(eph);
    return 1;
}

int ionospp_android_nav_add_qzs_eph(const eph_t *eph)
{
    int prn = 0;
    int sys;
    if (!eph || eph->sat <= 0 || eph->sat > MAXSAT || eph->A <= 0.0 || eph->week <= 0) {
        pthread_mutex_lock(&g_android_nav_mu);
        g_qzs_feed_reject++;
        pthread_mutex_unlock(&g_android_nav_mu);
        return 0;
    }
    sys = satsys(eph->sat, &prn);
    if (sys != SYS_QZS || prn < MINPRNQZS || prn > MAXPRNQZS) {
        pthread_mutex_lock(&g_android_nav_mu);
        g_qzs_feed_reject++;
        pthread_mutex_unlock(&g_android_nav_mu);
        return 0;
    }
    pthread_mutex_lock(&g_android_nav_mu);
    if (g_qzs_eph[eph->sat - 1].sat > 0) g_qzs_feed_replace++;
    store_legacy(&g_qzs_eph[eph->sat-1],&g_legacy_previous[1][eph->sat-1],eph);
    g_qzs_feed_total++;
    pthread_mutex_unlock(&g_android_nav_mu);
    ionospp_android_rinex_eph(eph);
    return 1;
}

int ionospp_android_nav_add_gal_inav_eph(const eph_t *eph)
{
    int prn = 0;
    int sys;
    if (!eph || eph->sat <= 0 || eph->sat > MAXSAT || eph->A <= 0.0 ||
        eph->week <= 0 || (eph->code!=1&&eph->code!=4&&!(eph->code&0x0200))) {
        pthread_mutex_lock(&g_android_nav_mu);
        g_gal_feed_reject++;
        pthread_mutex_unlock(&g_android_nav_mu);
        return 0;
    }
    sys = satsys(eph->sat, &prn);
    if (sys != SYS_GAL || prn < 1 || prn > MAXPRNGAL) {
        pthread_mutex_lock(&g_android_nav_mu);
        g_gal_feed_reject++;
        pthread_mutex_unlock(&g_android_nav_mu);
        return 0;
    }
    pthread_mutex_lock(&g_android_nav_mu);
    if (g_gal_inav_eph[eph->sat - 1].sat > 0) g_gal_feed_replace++;
    store_legacy(&g_gal_inav_eph[eph->sat-1],&g_legacy_previous[2][eph->sat-1],eph);
    g_gal_feed_total++;
    pthread_mutex_unlock(&g_android_nav_mu);
    ionospp_android_rinex_eph(eph);
    return 1;
}

int ionospp_android_nav_add_bds_eph(const eph_t *eph, int nav_type)
{
    int prn = 0;
    int sys;
    if (!eph || eph->sat <= 0 || eph->sat > MAXSAT || eph->A <= 0.0 ||
        eph->week <= 0 || nav_type < BDS_NAV_TYPE_D1 ||
        nav_type > BDS_NAV_TYPE_CNAV2) {
        pthread_mutex_lock(&g_android_nav_mu);
        g_bds_feed_reject++;
        pthread_mutex_unlock(&g_android_nav_mu);
        return 0;
    }
    sys = satsys(eph->sat, &prn);
    if (sys != SYS_CMP || prn < MINPRNCMP || prn > MAXPRNCMP) {
        pthread_mutex_lock(&g_android_nav_mu);
        g_bds_feed_reject++;
        pthread_mutex_unlock(&g_android_nav_mu);
        return 0;
    }
    pthread_mutex_lock(&g_android_nav_mu);
    if (g_bds_eph[nav_type - 1][eph->sat - 1].sat > 0) g_bds_feed_replace++;
    store_legacy(&g_bds_eph[nav_type-1][eph->sat-1],&g_legacy_previous[nav_type+2][eph->sat-1],eph);
    g_bds_feed_total++;
    pthread_mutex_unlock(&g_android_nav_mu);
    ionospp_android_rinex_eph(eph);
    return 1;
}

int ionospp_android_nav_set_gps_ion(const double ion[8])
{
    int i;
    if (!ion) {
        pthread_mutex_lock(&g_android_nav_mu);
        g_iono_feed_reject++;
        pthread_mutex_unlock(&g_android_nav_mu);
        return 0;
    }
    for (i = 0; i < 8; i++) {
        if (!isfinite(ion[i])) {
            pthread_mutex_lock(&g_android_nav_mu);
            g_iono_feed_reject++;
            pthread_mutex_unlock(&g_android_nav_mu);
            return 0;
        }
    }
    pthread_mutex_lock(&g_android_nav_mu);
    memcpy(g_gps_ion, ion, sizeof(g_gps_ion));
    g_gps_ion_valid = 1;
    g_iono_feed_total++;
    pthread_mutex_unlock(&g_android_nav_mu);
    return 1;
}

int ionospp_android_nav_set_qzs_ion(const double ion[8])
{
    int i;
    if (!ion) return 0;
    for (i = 0; i < 8; i++) {
        if (!isfinite(ion[i])) {
            pthread_mutex_lock(&g_android_nav_mu);
            g_qzs_iono_feed_reject++;
            pthread_mutex_unlock(&g_android_nav_mu);
            return 0;
        }
    }
    pthread_mutex_lock(&g_android_nav_mu);
    memcpy(g_qzs_ion, ion, sizeof(g_qzs_ion));
    g_qzs_ion_valid = 1;
    g_qzs_iono_feed_total++;
    pthread_mutex_unlock(&g_android_nav_mu);
    return 1;
}

int ionospp_android_nav_set_gal_ion(const double ion[4], gtime_t source_time,int svid)
{
    int i;
    if (!ion || source_time.time == 0) {
        pthread_mutex_lock(&g_android_nav_mu);
        g_gal_iono_feed_reject++;
        pthread_mutex_unlock(&g_android_nav_mu);
        return 0;
    }
    for (i = 0; i < 4; i++) {
        if (!isfinite(ion[i])) {
            pthread_mutex_lock(&g_android_nav_mu);
            g_gal_iono_feed_reject++;
            pthread_mutex_unlock(&g_android_nav_mu);
            return 0;
        }
    }
    pthread_mutex_lock(&g_android_nav_mu);
    memcpy(g_gal_ion, ion, sizeof(g_gal_ion));
    g_gal_ion_time = source_time;
    g_gal_ion_valid = 1;
    g_gal_iono_feed_total++;
    pthread_mutex_unlock(&g_android_nav_mu);
    ionospp_ion_publish(SYS_GAL,ION_RECORD_GAL,0,"IFNV",svid,source_time,ion,4);
    return 1;
}

int ionospp_android_nav_set_qzs_wide_ion(const double ion[8],gtime_t source_time,int svid)
{
    int i;if(!ion)return 0;
    for(i=0;i<8;i++)if(!isfinite(ion[i]))return 0;
    pthread_mutex_lock(&g_android_nav_mu);
    memcpy(g_qzs_wide_ion,ion,sizeof(g_qzs_wide_ion));
    g_qzs_wide_time=source_time;g_qzs_wide_valid=1;
    pthread_mutex_unlock(&g_android_nav_mu);
    if(source_time.time)ionospp_ion_publish(SYS_QZS,ION_RECORD_KLOB,ION_REGION_WIDE,"CNVX",svid,source_time,ion,8);
    return 1;
}

int ionospp_android_nav_set_bds_ion(const double ion[8], gtime_t source_time,
                                    int source, int source_svid)
{
    if (!ion || source_time.time == 0 ||
        (source != BDS_IONO_SOURCE_ANDROID_D1 && source != BDS_IONO_SOURCE_ANDROID_D2)) {
        pthread_mutex_lock(&g_android_nav_mu);
        g_bds_iono_feed_reject++;
        pthread_mutex_unlock(&g_android_nav_mu);
        return 0;
    }
    if (!bds_b1i_parameters_valid(ion)) {
        pthread_mutex_lock(&g_android_nav_mu);
        g_bds_iono_feed_reject++;
        pthread_mutex_unlock(&g_android_nav_mu);
        return 0;
    }
    pthread_mutex_lock(&g_android_nav_mu);
    if (!g_bds_ion_valid || timediff(source_time, g_bds_ion_time) >= -1.0) {
        memcpy(g_bds_ion, ion, sizeof(g_bds_ion));
        g_bds_ion_time = source_time;
        g_bds_ion_source = source;
        g_bds_ion_source_svid = source_svid;
        g_bds_ion_valid = 1;
    }
    g_bds_iono_feed_total++;
    pthread_mutex_unlock(&g_android_nav_mu);
    ionospp_ion_publish_ex(SYS_CMP,ION_RECORD_BDSK,0,"D1D2",source_svid,source_time,ion,8,source);
    return 1;
}

int ionospp_android_nav_set_time_parameters(int system,const double *p,gtime_t time) {
    int index=system==SYS_GAL?0:system==SYS_GLO?1:-1,i,n=system==SYS_GAL?8:4;
    if(!p||index<0)return 0;
    for(i=0;i<n;i++)if(!isfinite(p[i]))return 0;
    if(fabs(p[0])>1.0||fabs(p[1])>1.0)return 0;
    pthread_mutex_lock(&g_android_nav_mu);
    memcpy(g_time_parameters[index],p,n*sizeof(double));g_time_source[index]=time;g_time_valid[index]=1;
    pthread_mutex_unlock(&g_android_nav_mu);return 1;
}

void ionospp_android_nav_merge_into(nav_t *nav)
{
    int i;
    if (!nav) return;
    pthread_mutex_lock(&g_android_nav_mu);
    if(g_time_valid[0]) {
        memcpy(nav->gal_utc_parameters,g_time_parameters[0],8*sizeof(double));
        nav->gal_utc_valid=1;nav->gal_utc_time=g_time_source[0];
    }
    if(g_time_valid[1]){memcpy(nav->glo_time_parameters,g_time_parameters[1],4*sizeof(double));nav->glo_time_valid=1;}
    if (g_gps_ion_valid) {
        memcpy(nav->ion_gps, g_gps_ion, sizeof(g_gps_ion));
        nav->ion_gps_valid=3;
    }
    if (g_qzs_ion_valid) {
        memcpy(nav->ion_qzs, g_qzs_ion, sizeof(g_qzs_ion));
        nav->ion_qzs_valid=3;
    }
    if(g_qzs_wide_valid){memcpy(nav->ion_qzs_wide,g_qzs_wide_ion,sizeof(g_qzs_wide_ion));
        nav->ion_qzs_wide_valid=3;nav->ion_qzs_wide_time=g_qzs_wide_time;}
    if (g_gal_ion_valid) {
        memcpy(nav->ion_gal, g_gal_ion, sizeof(g_gal_ion));
        nav->ion_gal_valid = 1;
    }
    if (g_bds_ion_valid) {
        memcpy(nav->ion_cmp, g_bds_ion, sizeof(g_bds_ion));
        nav->ion_cmp_valid = BDS_IONO_VALID_ALL;
        nav->ion_cmp_time = g_bds_ion_time;
        nav->ion_cmp_source = g_bds_ion_source;
        nav->ion_cmp_source_sat = g_bds_ion_source_svid;
    }
    for (i = 0; i < MAXSAT; i++) {
        const eph_t *e = &g_gps_eph[i];
        if (e->sat <= 0) continue;
        if (!append_or_replace_eph(nav, e)) break;
    }
    for (i = 0; i < MAXSAT; i++) {
        const eph_t *e = &g_qzs_eph[i];
        if (e->sat <= 0) continue;
        if (!append_or_replace_eph(nav, e)) break;
    }
    for (i = 0; i < MAXSAT; i++) {
        const eph_t *e = &g_gal_inav_eph[i];
        if (e->sat <= 0) continue;
        if (!append_or_replace_eph(nav, e)) break;
    }
    for (i = 0; i < MAXSAT; i++) {
        int type;
        for (type = BDS_NAV_TYPE_D1; type <= BDS_NAV_TYPE_CNAV2; type++) {
            const eph_t *e = &g_bds_eph[type - 1][i];
            if (e->sat <= 0) continue;
            if (!append_or_replace_eph(nav, e)) break;
        }
    }
    { int family,slot;
      for(family=0;family<5;family++)for(slot=0;slot<2;slot++)for(i=0;i<MAXSAT;i++)
        if(g_extra_eph[family][slot][i].sat>0)append_or_replace_eph(nav,&g_extra_eph[family][slot][i]);
      for(family=0;family<7;family++)for(i=0;i<MAXSAT;i++)
        if(g_legacy_previous[family][i].sat)append_or_replace_eph(nav,&g_legacy_previous[family][i]);
    }
    for(i=0;i<MAXPRNGLO;i++)if(g_glo_previous[i].sat)append_or_replace_geph(nav,&g_glo_previous[i]);
    for (i = 0; i < MAXPRNGLO; i++) {
        const geph_t *g = &g_glo_geph[i];
        int prn = 0;
        if (g->sat <= 0) continue;
        if (!append_or_replace_geph(nav, g)) break;
        if (satsys(g->sat, &prn) == SYS_GLO && prn >= 1 && prn <= MAXPRNGLO) {
            nav->glo_fcn[prn - 1] = (char)(g->frq + 8);
        }
    }
    pthread_mutex_unlock(&g_android_nav_mu);
    ionospp_ion_live_merge(nav);
}

int ionospp_android_nav_eph_count(void)
{
    int i, c = 0;
    pthread_mutex_lock(&g_android_nav_mu);
    for (i = 0; i < MAXSAT; i++) {
        if (g_gps_eph[i].sat > 0) c++;
        if (g_qzs_eph[i].sat > 0) c++;
        if (g_gal_inav_eph[i].sat > 0) c++;
        if (g_bds_eph[0][i].sat > 0) c++;
        if (g_bds_eph[1][i].sat > 0) c++;
        if (g_bds_eph[2][i].sat > 0) c++;
        if (g_bds_eph[3][i].sat > 0) c++;
    }
    for (i = 0; i < MAXPRNGLO; i++) {
        if (g_glo_geph[i].sat > 0) c++;
    }
    { int family,slot; for(family=0;family<5;family++)for(slot=0;slot<2;slot++)for(i=0;i<MAXSAT;i++)
        if(g_extra_eph[family][slot][i].sat>0)c++; }
    {int family;for(family=0;family<7;family++)for(i=0;i<MAXSAT;i++)if(g_legacy_previous[family][i].sat)c++;}
    for(i=0;i<MAXPRNGLO;i++)if(g_glo_previous[i].sat)c++;
    pthread_mutex_unlock(&g_android_nav_mu);
    return c;
}

int ionospp_android_nav_geph_count(void)
{
    int i, c = 0;
    pthread_mutex_lock(&g_android_nav_mu);
    for (i = 0; i < MAXPRNGLO; i++) {
        if (g_glo_geph[i].sat > 0) c++;
    }
    pthread_mutex_unlock(&g_android_nav_mu);
    return c;
}

void ionospp_android_nav_get_summary(char *out, int out_len)
{
    int i;
    int modern[5]={0};
    int gps = 0, gps_healthy = 0, gps_unhealthy = 0, gps_stale = 0;
    int qzs = 0, qzs_l1ca_healthy = 0, qzs_l1ca_unhealthy = 0, qzs_stale = 0;
    int gal = 0, gal_healthy = 0, gal_unhealthy = 0, gal_stale = 0;
    int bds = 0, bds_d1 = 0, bds_d2 = 0, bds_cnav1 = 0, bds_cnav2 = 0;
    int bds_healthy = 0, bds_unhealthy = 0, bds_stale = 0;
    int glo = 0, glo_healthy = 0, glo_unhealthy = 0, glo_stale = 0;
    int irn_l5 = 0;
    double gps_newest_age = -1.0, qzs_newest_age = -1.0;
    double gal_newest_age = -1.0, gal_iono_age = -1.0;
    double bds_newest_age = -1.0, bds_iono_age = -1.0;
    double glo_newest_age = -1.0;
    gtime_t now;
    unsigned long long total, replace, reject, gal_total, gal_replace, gal_reject;
    unsigned long long qzs_total, qzs_replace, qzs_reject, qzs_iono_total, qzs_iono_reject;
    unsigned long long iono_total, iono_reject, gal_iono_total, gal_iono_reject;
    unsigned long long bds_total, bds_replace, bds_reject, bds_iono_total, bds_iono_reject;
    unsigned long long glo_total, glo_replace, glo_reject;
    int iono_valid, qzs_iono_valid, gal_iono_valid, bds_iono_valid, bds_iono_source, bds_iono_svid;
    if (!out || out_len <= 0) return;
    out[0] = '\0';
    now = utc2gpst(timeget());
    pthread_mutex_lock(&g_android_nav_mu);
    /* Captured NavIC ephemerides stay separate until SPP supports the NavIC clock and signals. */
    for (i = 0; i < MAXSAT; ++i) if (g_irn_eph[0][i].sat) ++irn_l5;
    {int family,slot;for(family=0;family<5;family++)for(slot=0;slot<2;slot++)for(i=0;i<MAXSAT;i++)
        if(g_extra_eph[family][slot][i].sat)modern[family]++;}
    total = g_feed_total;
    replace = g_feed_replace;
    reject = g_feed_reject;
    qzs_total = g_qzs_feed_total;
    qzs_replace = g_qzs_feed_replace;
    qzs_reject = g_qzs_feed_reject;
    qzs_iono_total = g_qzs_iono_feed_total;
    qzs_iono_reject = g_qzs_iono_feed_reject;
    gal_total = g_gal_feed_total;
    gal_replace = g_gal_feed_replace;
    gal_reject = g_gal_feed_reject;
    iono_total = g_iono_feed_total;
    iono_reject = g_iono_feed_reject;
    gal_iono_total = g_gal_iono_feed_total;
    gal_iono_reject = g_gal_iono_feed_reject;
    bds_total = g_bds_feed_total;
    bds_replace = g_bds_feed_replace;
    bds_reject = g_bds_feed_reject;
    bds_iono_total = g_bds_iono_feed_total;
    bds_iono_reject = g_bds_iono_feed_reject;
    glo_total = g_glo_feed_total;
    glo_replace = g_glo_feed_replace;
    glo_reject = g_glo_feed_reject;
    iono_valid = g_gps_ion_valid;
    qzs_iono_valid = g_qzs_ion_valid;
    gal_iono_valid = g_gal_ion_valid;
    bds_iono_valid = g_bds_ion_valid;
    bds_iono_source = g_bds_ion_source;
    bds_iono_svid = g_bds_ion_source_svid;
    if (g_gal_ion_valid) gal_iono_age = fabs(timediff(now, g_gal_ion_time));
    if (g_bds_ion_valid) bds_iono_age = fabs(timediff(now, g_bds_ion_time));
    for (i = 0; i < MAXSAT; i++) {
        const eph_t *e = &g_gps_eph[i];
        double age;
        if (e->sat <= 0) continue;
        gps++;
        if (e->svh == 0) gps_healthy++;
        else gps_unhealthy++;
        age = fabs(timediff(now, e->toe));
        if (gps_newest_age < 0.0 || age < gps_newest_age) gps_newest_age = age;
        if (age > 4.0 * 3600.0) gps_stale++;
    }
    for (i = 0; i < MAXSAT; i++) {
        const eph_t *e = &g_qzs_eph[i];
        double age;
        if (e->sat <= 0) continue;
        qzs++;
        if (ionospp_qzss_signal_unhealthy(e, CODE_L1C)) qzs_l1ca_unhealthy++;
        else qzs_l1ca_healthy++;
        age = fabs(timediff(now, e->toe));
        if (qzs_newest_age < 0.0 || age < qzs_newest_age) qzs_newest_age = age;
        if (age > MAXDTOE_QZS) qzs_stale++;
    }
    for (i = 0; i < MAXSAT; i++) {
        const eph_t *e = &g_gal_inav_eph[i];
        double age;
        if (e->sat <= 0) continue;
        gal++;
        if (e->svh == 0) gal_healthy++;
        else gal_unhealthy++;
        age = fabs(timediff(now, e->toe));
        if (gal_newest_age < 0.0 || age < gal_newest_age) gal_newest_age = age;
        if (age > 4.0 * 3600.0) gal_stale++;
    }
    for (i = 0; i < MAXSAT; i++) {
        int type;
        for (type = BDS_NAV_TYPE_D1; type <= BDS_NAV_TYPE_CNAV2; type++) {
            const eph_t *e = &g_bds_eph[type - 1][i];
            double age;
            if (e->sat <= 0) continue;
            bds++;
            if (type == BDS_NAV_TYPE_D1) bds_d1++;
            else if (type == BDS_NAV_TYPE_D2) bds_d2++;
            else if (type == BDS_NAV_TYPE_CNAV1) bds_cnav1++;
            else if (type == BDS_NAV_TYPE_CNAV2) bds_cnav2++;
            if (e->svh == 0) bds_healthy++;
            else bds_unhealthy++;
            age = fabs(timediff(now, e->toe));
            if (bds_newest_age < 0.0 || age < bds_newest_age) bds_newest_age = age;
            if (age > MAXDTOE_CMP) bds_stale++;
        }
    }
    for (i = 0; i < MAXPRNGLO; i++) {
        const geph_t *g = &g_glo_geph[i];
        double age;
        if (g->sat <= 0) continue;
        glo++;
        if (g->svh == 0) glo_healthy++;
        else glo_unhealthy++;
        age = fabs(timediff(now, g->toe));
        if (glo_newest_age < 0.0 || age < glo_newest_age) glo_newest_age = age;
        if (age > MAXDTOE_GLO) glo_stale++;
    }
    pthread_mutex_unlock(&g_android_nav_mu);
    snprintf(out, (size_t)out_len,
             "android_nav_pool=cnav_records=%d,cnv2_records=%d,inav_extra_records=%d,fnav_records=%d,redced_records=%d,"
             "android_gps=%d,gps_healthy=%d,gps_unhealthy=%d,gps_stale=%d,"
             "gps_newest_age_s=%.0f,gps_iono=%d,gps_feed_total=%llu,gps_feed_replace=%llu,"
             "gps_feed_reject=%llu,gps_iono_total=%llu,gps_iono_reject=%llu,"
             "android_qzs_lnav=%d,qzs_l1ca_healthy=%d,qzs_l1ca_unhealthy=%d,qzs_stale=%d,"
             "qzs_newest_age_s=%.0f,qzs_iono=%d,qzs_feed_total=%llu,qzs_feed_replace=%llu,"
             "qzs_feed_reject=%llu,qzs_iono_total=%llu,qzs_iono_reject=%llu,"
             "android_gal_inav=%d,gal_healthy=%d,gal_unhealthy=%d,gal_stale=%d,"
             "gal_newest_age_s=%.0f,gal_iono=%d,gal_iono_age_s=%.0f,gal_feed_total=%llu,"
             "gal_feed_replace=%llu,gal_feed_reject=%llu,gal_iono_total=%llu,gal_iono_reject=%llu,"
             "android_bds=%d,bds_d1=%d,bds_d2=%d,bds_cnav1=%d,bds_cnav2=%d,bds_healthy=%d,bds_unhealthy=%d,bds_stale=%d,"
             "bds_newest_age_s=%.0f,bds_iono=%d,bds_iono_age_s=%.0f,bds_iono_source=%d,"
             "bds_iono_svid=%d,bds_feed_total=%llu,bds_feed_replace=%llu,bds_feed_reject=%llu,"
             "bds_iono_total=%llu,bds_iono_reject=%llu,"
             "android_glo=%d,glo_healthy=%d,glo_unhealthy=%d,glo_stale=%d,glo_newest_age_s=%.0f,"
             "glo_feed_total=%llu,glo_feed_replace=%llu,glo_feed_reject=%llu",
             modern[0],modern[1],modern[2],modern[3],modern[4],gps, gps_healthy, gps_unhealthy, gps_stale, gps_newest_age, iono_valid,
             total, replace, reject, iono_total, iono_reject,
             qzs, qzs_l1ca_healthy, qzs_l1ca_unhealthy, qzs_stale,
             qzs_newest_age, qzs_iono_valid, qzs_total, qzs_replace, qzs_reject,
             qzs_iono_total, qzs_iono_reject,
             gal, gal_healthy,
             gal_unhealthy, gal_stale, gal_newest_age, gal_iono_valid, gal_iono_age,
             gal_total, gal_replace, gal_reject, gal_iono_total, gal_iono_reject,
             bds, bds_d1, bds_d2, bds_cnav1, bds_cnav2,
             bds_healthy, bds_unhealthy, bds_stale,
             bds_newest_age, bds_iono_valid, bds_iono_age, bds_iono_source,
             bds_iono_svid, bds_total, bds_replace, bds_reject,
             bds_iono_total, bds_iono_reject,
             glo, glo_healthy, glo_unhealthy, glo_stale, glo_newest_age,
             glo_total, glo_replace, glo_reject);
    if (irn_l5 > 0) {
        const size_t used = strlen(out);
        if (used < (size_t)out_len)
            snprintf(out + used, (size_t)out_len - used, ",android_navic_l5=%d", irn_l5);
    }
}
