#include "ionospp_rtcm_nav.h"
/*------------------------------------------------------------------------------
 * ionospp_rtcm_nav.c : feed NTRIP RTCM3 into RTKLIB decoder, merge nav for SPP
 *-----------------------------------------------------------------------------*/
#include <pthread.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ionospp_gnss.h"
#include "ionospp_qzss.h"

extern int init_rtcm(rtcm_t *rtcm);
extern void free_rtcm(rtcm_t *rtcm);
extern int input_rtcm3(rtcm_t *rtcm, unsigned char data);

static pthread_mutex_t g_rtcm_mu = PTHREAD_MUTEX_INITIALIZER;
static rtcm_t g_rtcm;
static int g_rtcm_inited;

/* RTKLIB's decoder has one scratch ephemeris per satellite. Retain decoded
 * Galileo families before the next 1045/1046 overwrites that scratch slot.
 * Three distinct issues per family bound memory across long/repeated streams. */
#define GAL_RETAINED_ISSUES 3
static eph_t g_gal_eph[NSATGAL > 0 ? NSATGAL : 1][2][GAL_RETAINED_ISSUES];
static unsigned char g_gal_count[NSATGAL > 0 ? NSATGAL : 1][2];
static unsigned long long g_gal_evicted;

static void retain_gal_eph(const eph_t *e)
{
    int prn, f, i, n;
    if (satsys(e->sat, &prn) != SYS_GAL || prn < MINPRNGAL || prn > MAXPRNGAL) return;
    prn -= MINPRNGAL;
    f = e->nav_family == IONOSPP_NAV_FNAV || e->code == 2 ? 1 : 0;
    n = g_gal_count[prn][f];
    for (i = 0; i < n; i++) {
        const eph_t *old = &g_gal_eph[prn][f][i];
        if (old->iode == e->iode && old->iodc == e->iodc &&
            fabs(timediff(old->toe, e->toe)) < 0.5 &&
            fabs(timediff(old->toc, e->toc)) < 0.5) break;
    }
    /* Move replacements to the newest position, retaining changed health/BGD. */
    if (i < n) memmove(&g_gal_eph[prn][f][i], &g_gal_eph[prn][f][i+1],
                       (size_t)(n-i-1)*sizeof(eph_t));
    else if (n == GAL_RETAINED_ISSUES) {
        memmove(g_gal_eph[prn][f], g_gal_eph[prn][f]+1,
                (GAL_RETAINED_ISSUES-1)*sizeof(eph_t));
        g_gal_evicted++;
    } else g_gal_count[prn][f] = ++n;
    g_gal_eph[prn][f][n-1] = *e;
}

static void ensure_rtcm(void)
{
    if (g_rtcm_inited) return;
    memset(&g_rtcm, 0, sizeof(g_rtcm));
    if (!init_rtcm(&g_rtcm)) return;
    strncpy(g_rtcm.opt, "-EPHALL", sizeof(g_rtcm.opt) - 1);
    g_rtcm_inited = 1;
}

void ionospp_rtcm_nav_reset_stream(void)
{
    pthread_mutex_lock(&g_rtcm_mu);
    memset(g_gal_count, 0, sizeof(g_gal_count));
    g_gal_evicted = 0;
    if (g_rtcm_inited) {
        free_rtcm(&g_rtcm);
        memset(&g_rtcm, 0, sizeof(g_rtcm));
        g_rtcm_inited = 0;
    }
    ensure_rtcm();
    pthread_mutex_unlock(&g_rtcm_mu);
}

void ionospp_rtcm_nav_feed(const unsigned char *data, int len)
{
    int k, ret, sat, sys, prn;
    if (!data || len <= 0) return;
    pthread_mutex_lock(&g_rtcm_mu);
    ensure_rtcm();
    if (!g_rtcm_inited) {
        pthread_mutex_unlock(&g_rtcm_mu);
        return;
    }
    g_rtcm.time = utc2gpst(timeget());
    for (k = 0; k < len; k++) {
        ret = input_rtcm3(&g_rtcm, data[k]);
        if (ret == 2 && g_rtcm.ephsat > 0) {
            sat = g_rtcm.ephsat;
            sys = satsys(sat, &prn);
            if (sys == SYS_GLO && g_rtcm.nav.geph && prn >= 1 && prn <= MAXPRNGLO) {
                ionospp_rtcm_rinex_logger_on_geph(&g_rtcm.nav.geph[prn - 1]);
            } else if (g_rtcm.nav.eph && sat >= 1 && sat <= MAXSAT) {
                if (sys == SYS_GAL) retain_gal_eph(&g_rtcm.nav.eph[sat - 1]);
                ionospp_rtcm_rinex_logger_on_eph(&g_rtcm.nav.eph[sat - 1]);
            }
        }
    }
    pthread_mutex_unlock(&g_rtcm_mu);
}

static int append_eph(nav_t *nav, const eph_t *eph)
{
    eph_t *p;
    int i, sys;
    if (!nav || !eph || eph->sat <= 0) return 0;
    sys = satsys(eph->sat, NULL);
    /* The caster is authoritative over an Android LNAV record with the
     * same issue even if corruption changed its Toe. Keep other families. */
    if((sys==SYS_GPS||sys==SYS_QZS)&&eph->nav_family<=1){
        for(i=0;i<nav->n;){const eph_t *a=nav->eph+i;
            if(a->source_mask==2 && a->sat==eph->sat && a->iode==eph->iode &&
               a->iodc==eph->iodc && a->week==eph->week && a->nav_family==eph->nav_family &&
               fabs(timediff(a->toe,eph->toe))<21600){
                memmove(nav->eph+i,nav->eph+i+1,(size_t)(nav->n-i-1)*sizeof(*a));nav->n--;
            }else i++;
        }
    }
    for (i = 0; i < nav->n; i++) {
        if (nav->eph[i].sat == eph->sat && nav->eph[i].iode == eph->iode &&
            fabs(timediff(nav->eph[i].toe, eph->toe)) < 0.5 &&
            (sys != SYS_CMP || nav->eph[i].flag == eph->flag) &&
            (sys != SYS_GAL || nav->eph[i].code == eph->code) &&
            nav->eph[i].nav_family == eph->nav_family) {
            nav->eph[i] = *eph;
            nav->eph[i].source_mask=4;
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
    nav->eph[nav->n++].source_mask=4;
    return 1;
}

static int append_geph(nav_t *nav, const geph_t *geph)
{
    geph_t *p;
    int i;
    if (!nav || !geph || geph->sat <= 0) return 0;
    for (i = 0; i < nav->ng; i++) {
        if (nav->geph[i].sat == geph->sat && nav->geph[i].iode == geph->iode &&
            fabs(timediff(nav->geph[i].toe, geph->toe)) < 0.5) {
            nav->geph[i] = *geph;
            nav->geph[i].source_mask=4;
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
    nav->geph[nav->ng++].source_mask=4;
    return 1;
}

void ionospp_rtcm_nav_merge_into(nav_t *nav)
{
    int i, f, k;
    if (!nav) return;
    pthread_mutex_lock(&g_rtcm_mu);
    if (!g_rtcm_inited || (!g_rtcm.nav.eph && !g_rtcm.nav.geph)) {
        pthread_mutex_unlock(&g_rtcm_mu);
        return;
    }
    if (g_rtcm.nav.eph) {
        for (i = 0; i < MAXSAT; i++) {
            const eph_t *e = &g_rtcm.nav.eph[i];
            if (e->sat <= 0) continue;
            if (satsys(e->sat, NULL) == SYS_GAL) continue;
            if (!append_eph(nav, e)) break;
        }
    }
    for (i = 0; i < NSATGAL; i++) for (f = 0; f < 2; f++)
        for (k = g_gal_count[i][f]-1; k >= 0; k--)
            if (!append_eph(nav, &g_gal_eph[i][f][k])) goto merged;
    if (g_rtcm.nav.geph) {
        for (i = 0; i < MAXPRNGLO; i++) {
            const geph_t *g = &g_rtcm.nav.geph[i];
            if (g->sat <= 0) continue;
            if (!append_geph(nav, g)) break;
        }
    }
merged:
    pthread_mutex_unlock(&g_rtcm_mu);
}

int ionospp_rtcm_nav_eph_count(void)
{
    int i, c = 0;
    pthread_mutex_lock(&g_rtcm_mu);
    if (g_rtcm_inited && g_rtcm.nav.eph) {
        for (i = 0; i < MAXSAT; i++) {
            if (g_rtcm.nav.eph[i].sat > 0) c++;
        }
    }
    pthread_mutex_unlock(&g_rtcm_mu);
    return c;
}

int ionospp_rtcm_nav_geph_count(void)
{
    int i, c = 0;
    pthread_mutex_lock(&g_rtcm_mu);
    if (g_rtcm_inited && g_rtcm.nav.geph) {
        for (i = 0; i < MAXPRNGLO; i++) {
            if (g_rtcm.nav.geph[i].sat > 0) c++;
        }
    }
    pthread_mutex_unlock(&g_rtcm_mu);
    return c;
}

int ionospp_rtcm_nav_dump_snapshot(const char *path)
{
    int i;
    FILE *fp;
    if (!path || !path[0]) return 0;
    fp = fopen(path, "w");
    if (!fp) return 0;

    pthread_mutex_lock(&g_rtcm_mu);
    fprintf(fp, "# rtcm_nav_snapshot\n");
    fprintf(fp, "# inited=%d\n", g_rtcm_inited);
    if (!g_rtcm_inited || (!g_rtcm.nav.eph && !g_rtcm.nav.geph)) {
        pthread_mutex_unlock(&g_rtcm_mu);
        fclose(fp);
        return 1;
    }
    if (g_rtcm.nav.eph) {
        for (i = 0; i < MAXSAT; i++) {
            const eph_t *e = &g_rtcm.nav.eph[i];
            if (e->sat <= 0) continue;
            fprintf(fp, "EPH sat=%d iode=%d iodc=%d week=%d toes=%.1f svh=%d\n",
                    e->sat, e->iode, e->iodc, e->week, e->toes, e->svh);
        }
    }
    if (g_rtcm.nav.geph) {
        for (i = 0; i < MAXPRNGLO; i++) {
            const geph_t *g = &g_rtcm.nav.geph[i];
            if (g->sat <= 0) continue;
            fprintf(fp, "GEPH sat=%d iode=%d frq=%d svh=%d\n",
                    g->sat, g->iode, g->frq, g->svh);
        }
    }
    pthread_mutex_unlock(&g_rtcm_mu);
    fclose(fp);
    return 1;
}

void ionospp_rtcm_nav_get_summary(char *out, int out_len)
{
    int i;
    int gps = 0, glo = 0, gal = 0, bds = 0, qzs = 0, irn = 0, other = 0;
    int healthy = 0, unhealthy = 0, stale = 0;
    int inited = 0, inav_records=0, fnav_records=0;
    unsigned long long evicted;
    double newest_age = -1.0;
    gtime_t now;
    if (!out || out_len <= 0) return;
    out[0] = '\0';
    now = utc2gpst(timeget());
    pthread_mutex_lock(&g_rtcm_mu);
    inited = g_rtcm_inited;
    if (g_rtcm_inited && g_rtcm.nav.eph) {
        for (i = 0; i < MAXSAT; i++) {
            const eph_t *e = &g_rtcm.nav.eph[i];
            int prn = 0;
            int sys;
            double age;
            if (e->sat <= 0) continue;
            sys = satsys(e->sat, &prn);
            if (sys == SYS_GPS) gps++;
            else if (sys == SYS_GAL) gal++;
            else if (sys == SYS_CMP) bds++;
            else if (sys == SYS_QZS) qzs++;
            else if (sys == SYS_IRN) irn++;
            else other++;
            if (sys == SYS_QZS) {
                if (ionospp_qzss_signal_unhealthy(e, CODE_L1C)) unhealthy++;
                else healthy++;
            }
            else if (e->svh == 0) healthy++;
            else unhealthy++;
            age = fabs(timediff(now, e->toe));
            if (newest_age < 0.0 || age < newest_age) newest_age = age;
            if (age > (sys == SYS_QZS ? MAXDTOE_QZS : 4.0 * 3600.0)) stale++;
        }
    }
    if (g_rtcm_inited && g_rtcm.nav.geph) {
        for (i = 0; i < MAXPRNGLO; i++) {
            const geph_t *g = &g_rtcm.nav.geph[i];
            double age;
            if (g->sat <= 0) continue;
            glo++;
            if (g->svh == 0) healthy++;
            else unhealthy++;
            age = fabs(timediff(now, g->toe));
            if (newest_age < 0.0 || age < newest_age) newest_age = age;
            if (age > 2.0 * 3600.0) stale++;
        }
    }
    for(i=0;i<NSATGAL;i++){inav_records+=g_gal_count[i][0];fnav_records+=g_gal_count[i][1];}
    evicted=g_gal_evicted;
    pthread_mutex_unlock(&g_rtcm_mu);
    snprintf(out, (size_t)out_len,
             "nav_pool=inited=%d,gps=%d,glo=%d,gal=%d,bds=%d,qzs=%d,irn=%d,other=%d,"
             "healthy=%d,unhealthy=%d,stale=%d,newest_age_s=%.0f,gal_inav_records=%d,gal_fnav_records=%d,gal_history_evicted=%llu",
             inited, gps, glo, gal, bds, qzs, irn, other,
             healthy, unhealthy, stale, newest_age,inav_records,fnav_records,evicted);
}
