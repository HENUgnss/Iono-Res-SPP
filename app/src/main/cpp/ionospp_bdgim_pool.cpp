#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include "ionospp_bdgim_pool.h"
#include "ionospp_ion_records.h"

typedef struct {
    int valid;
    int source;
    int source_svid;
    int coarse_time;
    gtime_t source_time;
    long long elapsed_realtime_ns;
    double params[9];
    unsigned long long updates;
} bdgim_slot_t;

static pthread_mutex_t g_bdgim_mu = PTHREAD_MUTEX_INITIALIZER;
static bdgim_slot_t g_slots[2];
static unsigned long long g_rejects;
static unsigned long long g_expired;
static unsigned long long g_older_ignored;

static int source_index(int source)
{
    if (source == BDS_IONO_SOURCE_ANDROID_CNAV1) return 0;
    if (source == BDS_IONO_SOURCE_ANDROID_CNAV2) return 1;
    return -1;
}

int ionospp_bdgim_pool_update_ex(const double params[9], gtime_t source_time,
                              int source, int source_svid,
                              long long elapsed_realtime_ns,int coarse_time)
{
    int i, index = source_index(source);
    if (!params || index < 0 || source_time.time == 0 ||
        source_svid < 1 || source_svid > MAXPRNCMP) {
        pthread_mutex_lock(&g_bdgim_mu);
        g_rejects++;
        pthread_mutex_unlock(&g_bdgim_mu);
        return 0;
    }
    for (i = 0; i < 9; i++) {
        if (!isfinite(params[i])) {
            pthread_mutex_lock(&g_bdgim_mu);
            g_rejects++;
            pthread_mutex_unlock(&g_bdgim_mu);
            return 0;
        }
    }
    pthread_mutex_lock(&g_bdgim_mu);
    if (g_slots[index].valid &&
        timediff(source_time, g_slots[index].source_time) < -1.0) {
        g_older_ignored++;
        pthread_mutex_unlock(&g_bdgim_mu);
        /* Older than the legacy latest-only view, but still required for
         * causal historical replay and a complete ION export. */
        ionospp_ion_publish_ex(SYS_CMP,ION_RECORD_BDGIM,0,"CNVX",source_svid,source_time,params,9,
            source|(coarse_time?IONOSPP_BDGIM_COARSE_TIME:0));
        return 1;
    }
    g_slots[index].valid = 1;
    g_slots[index].source = source;
    g_slots[index].source_svid = source_svid;
    g_slots[index].coarse_time=coarse_time;
    g_slots[index].source_time = source_time;
    g_slots[index].elapsed_realtime_ns = elapsed_realtime_ns;
    memcpy(g_slots[index].params, params, sizeof(g_slots[index].params));
    g_slots[index].updates++;
    pthread_mutex_unlock(&g_bdgim_mu);
    ionospp_ion_publish_ex(SYS_CMP,ION_RECORD_BDGIM,0,"CNVX",source_svid,source_time,params,9,
        source|(coarse_time?IONOSPP_BDGIM_COARSE_TIME:0));
    return 1;
}
int ionospp_bdgim_pool_update(const double p[9],gtime_t t,int source,int svid,long long ns)
{return ionospp_bdgim_pool_update_ex(p,t,source,svid,ns,0);}

int ionospp_bdgim_pool_get(gtime_t epoch, double max_age_seconds,
                           double params[9], ionospp_bdgim_meta_t *meta)
{
    int i, best = -1;
    double best_age = 1E99;
    if (!params || epoch.time == 0 || max_age_seconds <= 0.0) return 0;
    pthread_mutex_lock(&g_bdgim_mu);
    for (i = 0; i < 2; i++) {
        double age;
        if (!g_slots[i].valid) continue;
        age = timediff(epoch, g_slots[i].source_time);
        if (age < 0 || age > max_age_seconds) continue;
        if (age < best_age - 1E-6 ||
            (fabs(age - best_age) <= 1E-6 &&
             g_slots[i].source == BDS_IONO_SOURCE_ANDROID_CNAV2)) {
            best = i;
            best_age = age;
        }
    }
    if (best < 0) {
        g_expired++;
        pthread_mutex_unlock(&g_bdgim_mu);
        return 0;
    }
    memcpy(params, g_slots[best].params, sizeof(g_slots[best].params));
    if (meta) {
        meta->source = g_slots[best].source;
        meta->source_svid = g_slots[best].source_svid;
        meta->source_time = g_slots[best].source_time;
        meta->age_seconds = best_age;
        meta->coarse_time=g_slots[best].coarse_time;
    }
    pthread_mutex_unlock(&g_bdgim_mu);
    return 1;
}

void ionospp_bdgim_pool_get_summary(char *out, int out_len)
{
    gtime_t now;
    double age1 = -1.0, age2 = -1.0;
    if (!out || out_len <= 0) return;
    now = utc2gpst(timeget());
    pthread_mutex_lock(&g_bdgim_mu);
    if (g_slots[0].valid) age1 = fabs(timediff(now, g_slots[0].source_time));
    if (g_slots[1].valid) age2 = fabs(timediff(now, g_slots[1].source_time));
    snprintf(out, (size_t)out_len,
             "bdgim_pool=cnav1_valid=%d,cnav2_valid=%d,cnav1_svid=%d,cnav2_svid=%d,cnav1_age_s=%.0f,cnav2_age_s=%.0f,cnav1_updates=%llu,cnav2_updates=%llu,rejects=%llu,expired=%llu,older_ignored=%llu",
             g_slots[0].valid, g_slots[1].valid,
             g_slots[0].source_svid, g_slots[1].source_svid, age1, age2,
             g_slots[0].updates, g_slots[1].updates, g_rejects, g_expired,
             g_older_ignored);
    pthread_mutex_unlock(&g_bdgim_mu);
}
