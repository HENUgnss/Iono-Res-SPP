#include "ionospp_gim_cache.h"
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <sys/stat.h>
#include <time.h>

extern int readtec(const char *file, nav_t *nav, int opt);

static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_borrow_lock = PTHREAD_MUTEX_INITIALIZER;
static nav_t g_nav;
static char g_path[1024];
static long long g_mtime = 0;
static long long g_size = 0;
static struct stat g_identity;

static int same_product_identity(const struct stat *a,const struct stat *b)
{
    int same=a->st_dev==b->st_dev&&a->st_ino==b->st_ino&&a->st_size==b->st_size&&
             a->st_mtime==b->st_mtime&&a->st_ctime==b->st_ctime;
#if defined(__APPLE__)
    return same&&a->st_mtimespec.tv_nsec==b->st_mtimespec.tv_nsec&&
                 a->st_ctimespec.tv_nsec==b->st_ctimespec.tv_nsec;
#elif !defined(_WIN32)
    return same&&a->st_mtim.tv_nsec==b->st_mtim.tv_nsec&&a->st_ctim.tv_nsec==b->st_ctim.tv_nsec;
#else
    return same;
#endif
}
static int g_loaded = 0;
static unsigned long long g_version;
static long long g_loaded_utc_ms;
static int g_borrowed = 0;
static pthread_t g_borrow_owner;
static nav_t *g_borrow_nav = NULL;

static int current_thread_owns_borrow(void)
{
    int owns;
    pthread_t self = pthread_self();

    pthread_mutex_lock(&g_borrow_lock);
    owns = g_borrowed && pthread_equal(g_borrow_owner, self);
    pthread_mutex_unlock(&g_borrow_lock);
    return owns;
}

int ionospp_gim_cache_load_if_changed(const char *path)
{
    struct stat st,after;
    nav_t *next;
    if (!path || !path[0]) return 0;
    if (stat(path, &st) != 0) return 0;
    /* Loading while this thread owns a borrowed grid would self-deadlock. */
    if (current_thread_owns_borrow()) return 0;

    pthread_mutex_lock(&g_lock);
    if (g_loaded && strcmp(g_path, path) == 0 &&
        same_product_identity(&g_identity,&st) &&
        g_nav.nt > 0) {
        pthread_mutex_unlock(&g_lock);
        return 1;
    }
    pthread_mutex_unlock(&g_lock);

    /*
     * nav_t is very large in this build (about 34 MiB).  Keeping a temporary
     * nav_t as a local variable overflows Android's executor-thread stack
     * before readtec() can run.  Allocate the staging object on the heap and
     * transfer its ownership to the process cache after a successful parse.
     */
    next = (nav_t *)calloc(1, sizeof(*next));
    if (!next) return 0;
    if (readtec(path, next, 0) == 0 || next->nt <= 0) {
        freetec(next);
        free(next);
        return 0;
    }
    /* Reject an input replaced while parsing; keep the last complete product.
     * Manager-installed immutable SHA paths remain the primary version API. */
    if(stat(path,&after)!=0||!same_product_identity(&st,&after)) {
        freetec(next);free(next);return 0;
    }

    pthread_mutex_lock(&g_lock);
    freetec(&g_nav);
    g_nav = *next;
    strncpy(g_path, path, sizeof(g_path) - 1);
    g_path[sizeof(g_path) - 1] = '\0';
    g_mtime = (long long)st.st_mtime;
    g_size = (long long)st.st_size;
    g_identity=st;
    g_loaded = 1;
    if(++g_version==0)g_version=1;
    {struct timespec ts;if(!clock_gettime(CLOCK_REALTIME,&ts))g_loaded_utc_ms=(long long)ts.tv_sec*1000+ts.tv_nsec/1000000;}
    pthread_mutex_unlock(&g_lock);
    free(next); /* g_nav now owns the transferred TEC allocations. */
    return 1;
}

int ionospp_gim_cache_merge_version(nav_t *nav,unsigned long long required_version)
{
    if (!nav) return 0;

    /* Reject a repeated attach by the owning thread instead of self-deadlocking. */
    if (current_thread_owns_borrow()) return 0;

    /*
     * Keep the cache locked while the caller uses the TEC grids. The grids are
     * immutable between loads, so attaching them avoids allocating and copying
     * the complete IONEX product for every one-second realtime epoch.
     */
    pthread_mutex_lock(&g_lock);
    if (!g_loaded || g_nav.nt <= 0 || !g_nav.tec || (required_version&&g_version!=required_version)) {
        pthread_mutex_unlock(&g_lock);
        return 0;
    }
    freetec(nav);
    nav->tec = g_nav.tec;
    nav->nt = nav->ntmax = g_nav.nt;
    /* TEC attachment must not change the common realtime code-bias datum.
     * Realtime uses broadcast TGD/BGD/ISC or qualified device Full ISB;
     * external DCB and IONEX bias fields never enter this path. */

    pthread_mutex_lock(&g_borrow_lock);
    g_borrowed = 1;
    g_borrow_owner = pthread_self();
    g_borrow_nav = nav;
    pthread_mutex_unlock(&g_borrow_lock);
    return 1;
}
int ionospp_gim_cache_merge_into(nav_t *nav)
{return ionospp_gim_cache_merge_version(nav,0);}
unsigned long long ionospp_gim_cache_attached_version(const nav_t *nav)
{
    if(!current_thread_owns_borrow())return 0;
    return g_borrow_nav==nav?g_version:0; /* owner still holds g_lock */
}

void ionospp_gim_cache_clear_nav_tec(nav_t *nav)
{
    int valid_release;

    if (!nav) return;
    pthread_mutex_lock(&g_borrow_lock);
    valid_release = g_borrowed && g_borrow_nav == nav &&
                    pthread_equal(g_borrow_owner, pthread_self());
    if (valid_release) {
        nav->tec = NULL;
        nav->nt = nav->ntmax = 0;
        g_borrowed = 0;
        g_borrow_nav = NULL;
    }
    pthread_mutex_unlock(&g_borrow_lock);

    /* A wrong-thread, wrong-nav, or duplicate release must never unlock g_lock. */
    if (valid_release) pthread_mutex_unlock(&g_lock);
}

void ionospp_gim_cache_get_summary(char *out, int out_len)
{
    int owns_borrow;

    if (!out || out_len <= 0) return;
    /* The borrow owner already holds g_lock; locking it again would deadlock. */
    owns_borrow = current_thread_owns_borrow();
    if (!owns_borrow) pthread_mutex_lock(&g_lock);
    snprintf(out, (size_t)out_len,
             "gim_cache=loaded=%d,borrowed=%d,nt=%d,size=%lld,mtime=%lld,"
             "first_epoch=%lld,last_epoch=%lld,rms_fallback_count=%llu,path=%s",
             g_loaded, g_borrowed, g_nav.nt, g_size, g_mtime,
             g_nav.nt>0?(long long)g_nav.tec[0].time.time:0LL,
             g_nav.nt>0?(long long)g_nav.tec[g_nav.nt-1].time.time:0LL,
             ionex_rms_fallback_count(), g_path);
    if (!owns_borrow) pthread_mutex_unlock(&g_lock);
}
void ionospp_gim_cache_epoch_trace(const nav_t *nav,gtime_t epoch,char *out,int size) {
    int i,lo=-1,hi=-1,owns=current_thread_owns_borrow();
    const char *method="UNAVAILABLE";double age=0;
    if(!out||size<=0)return;
    if(!owns)pthread_mutex_lock(&g_lock);
    for(i=0;nav&&i<nav->nt;i++) {
        double dt=timediff(epoch,nav->tec[i].time);
        if(fabs(dt)<1e-6){lo=hi=i;method="EXACT";break;}
        if(dt>0)lo=i;else if(hi<0)hi=i;
    }
    if(lo>=0&&hi>=0&&lo!=hi)method="INTERPOLATION";
    else if(lo>=0&&hi<0){method="HOLD_LAST";age=timediff(epoch,nav->tec[lo].time);}
    snprintf(out,size,"path=%s cache_version=%llu loaded_utc_ms=%lld method=%s map_before_tow=%.3f map_after_tow=%.3f age_s=%.3f",
       g_path,g_version,g_loaded_utc_ms,method,lo>=0?time2gpst(nav->tec[lo].time,NULL):-1.,hi>=0?time2gpst(nav->tec[hi].time,NULL):-1.,age);
    if(!owns)pthread_mutex_unlock(&g_lock);
}
