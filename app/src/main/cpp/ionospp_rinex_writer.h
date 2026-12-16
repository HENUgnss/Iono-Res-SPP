#ifndef IONOSPP_RINEX_WRITER_H
#define IONOSPP_RINEX_WRITER_H
#include <stdint.h>
#include "ionospp_gnss.h"

#ifdef __cplusplus
extern "C" {
#endif
int ionospp_rinex4_header(FILE *file,const char *source);
int ionospp_rinex4_eph(FILE *file,const eph_t *eph);
int ionospp_rinex4_geph(FILE *file,const geph_t *eph);
int ionospp_rinex3_observations(const char *path,const obs_t *obs,const nav_t *nav);
int ionospp_android_obs_start(const char *path);
int ionospp_android_obs_epoch(const obsd_t *obs,int count,int discontinuity);
int ionospp_android_obs_from_signals(int64_t time, int64_t full_bias, double bias,
    const int *systems, const int *svids, const int *bands, const int *codes,
    const double *ranges, const double *phases, const float *doppler, const float *cn0,
    const ionospp_raw_bias_t *bias_rows, int bias_count, int count, int discontinuity);
void ionospp_android_obs_stop(void);
int ionospp_android_rinex_start(const char *path);
void ionospp_android_rinex_stop(void);
void ionospp_android_rinex_eph(const eph_t *eph);
void ionospp_android_rinex_geph(const geph_t *eph);
void ionospp_rinex_logger_summary(char *out,int size);
#ifdef __cplusplus
}
#endif
#endif
