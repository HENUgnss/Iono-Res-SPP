#ifndef IONOSPP_RTCM_NAV_H
#define IONOSPP_RTCM_NAV_H

#include "ionospp_gnss.h"

#ifdef __cplusplus
extern "C" {
#endif

void ionospp_rtcm_nav_feed(const unsigned char *data, int len);
void ionospp_rtcm_nav_reset_stream(void);
void ionospp_rtcm_nav_merge_into(nav_t *nav);
int ionospp_rtcm_nav_eph_count(void);
int ionospp_rtcm_nav_geph_count(void);
int ionospp_rtcm_nav_dump_snapshot(const char *path);
void ionospp_rtcm_nav_get_summary(char *out, int out_len);
int ionospp_rtcm_rinex_logger_start(const char *path);
void ionospp_rtcm_rinex_logger_stop(void);
void ionospp_rtcm_rinex_logger_on_eph(const eph_t *eph);
void ionospp_rtcm_rinex_logger_on_geph(const geph_t *geph);

#ifdef __cplusplus
}
#endif
#endif
