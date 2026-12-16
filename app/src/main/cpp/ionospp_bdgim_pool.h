#ifndef IONOSPP_BDGIM_POOL_H
#define IONOSPP_BDGIM_POOL_H

#include "ionospp_gnss.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int source;
    int source_svid;
    gtime_t source_time;
    double age_seconds;
    int coarse_time;
} ionospp_bdgim_meta_t;
#define IONOSPP_BDGIM_COARSE_TIME 0x10000
int ionospp_bdgim_pool_update_ex(const double params[9],gtime_t source_time,
    int source,int source_svid,long long elapsed_realtime_ns,int coarse_time);

int ionospp_bdgim_pool_update(const double params[9], gtime_t source_time,
                              int source, int source_svid,
                              long long elapsed_realtime_ns);
int ionospp_bdgim_pool_get(gtime_t epoch, double max_age_seconds,
                           double params[9], ionospp_bdgim_meta_t *meta);
void ionospp_bdgim_pool_get_summary(char *out, int out_len);

#ifdef __cplusplus
}
#endif
#endif
