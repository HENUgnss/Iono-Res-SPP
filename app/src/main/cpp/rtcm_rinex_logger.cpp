#include "ionospp_rtcm_nav.h"
#include <stdio.h>
#include <string.h>
#include <pthread.h>
#include "ionospp_gnss.h"
#include "ionospp_rinex_writer.h"

typedef struct {
    FILE *fp;
    int enabled;
    int eph_iode[MAXSAT + 1];
    int eph_week[MAXSAT + 1];
    int geph_iode[MAXSAT + 1];
    long geph_toe_sec[MAXSAT + 1];
    char path[MAXSTRPATH];
} rtcm_rnx_logger_t;

static pthread_mutex_t g_rnx_mu = PTHREAD_MUTEX_INITIALIZER;
static rtcm_rnx_logger_t g_rnx;

static void fmt19(double v, char *out, size_t n)
{
    char tmp[32];
    size_t i;
    snprintf(tmp, sizeof(tmp), "%19.12E", v);
    for (i = 0; tmp[i]; i++) {
        if (tmp[i] == 'E') tmp[i] = 'D';
    }
    snprintf(out, n, "%s", tmp);
}

static void write_nav_header_locked(void){ionospp_rinex4_header(g_rnx.fp,"RTCM3 decoded broadcast parameters from NTRIP");fflush(g_rnx.fp);}
static void write_eph_like_locked(const eph_t *e){ionospp_rinex4_eph(g_rnx.fp,e);fflush(g_rnx.fp);}
static void write_geph_locked(const geph_t *e){ionospp_rinex4_geph(g_rnx.fp,e);fflush(g_rnx.fp);}

int ionospp_rtcm_rinex_logger_start(const char *path)
{
    int i;
    FILE *fp;
    if (!path || !path[0]) return 0;
    fp = fopen(path, "w");
    if (!fp) return 0;
    pthread_mutex_lock(&g_rnx_mu);
    if (g_rnx.fp) fclose(g_rnx.fp);
    memset(&g_rnx, 0, sizeof(g_rnx));
    g_rnx.fp = fp;
    g_rnx.enabled = 1;
    snprintf(g_rnx.path, sizeof(g_rnx.path), "%s", path);
    for (i = 0; i <= MAXSAT; i++) {
        g_rnx.eph_iode[i] = -9999;
        g_rnx.eph_week[i] = -9999;
        g_rnx.geph_iode[i] = -9999;
        g_rnx.geph_toe_sec[i] = -1;
    }
    write_nav_header_locked();
    pthread_mutex_unlock(&g_rnx_mu);
    return 1;
}

void ionospp_rtcm_rinex_logger_stop(void)
{
    pthread_mutex_lock(&g_rnx_mu);
    if (g_rnx.fp) fclose(g_rnx.fp);
    memset(&g_rnx, 0, sizeof(g_rnx));
    pthread_mutex_unlock(&g_rnx_mu);
}

void ionospp_rtcm_rinex_logger_on_eph(const eph_t *eph)
{
    int sat;
    if (!eph) return;
    sat = eph->sat;
    if (sat <= 0 || sat > MAXSAT) return;
    pthread_mutex_lock(&g_rnx_mu);
    if (!g_rnx.enabled || !g_rnx.fp) {
        pthread_mutex_unlock(&g_rnx_mu);
        return;
    }
    g_rnx.eph_iode[sat] = eph->iode;
    g_rnx.eph_week[sat] = eph->week;
    write_eph_like_locked(eph);
    pthread_mutex_unlock(&g_rnx_mu);
}

void ionospp_rtcm_rinex_logger_on_geph(const geph_t *geph)
{
    int sat;
    long toe_sec;
    if (!geph) return;
    sat = geph->sat;
    if (sat <= 0 || sat > MAXSAT) return;
    toe_sec = (long)(geph->toe.time);
    pthread_mutex_lock(&g_rnx_mu);
    if (!g_rnx.enabled || !g_rnx.fp) {
        pthread_mutex_unlock(&g_rnx_mu);
        return;
    }
    g_rnx.geph_iode[sat] = geph->iode;
    g_rnx.geph_toe_sec[sat] = toe_sec;
    write_geph_locked(geph);
    pthread_mutex_unlock(&g_rnx_mu);
}

