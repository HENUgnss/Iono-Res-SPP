#ifndef IONOSPP_ANDROID_NAV_H
#define IONOSPP_ANDROID_NAV_H

#include "ionospp_gnss.h"

#ifdef __cplusplus
extern "C" {
#endif

int ionospp_android_nav_add_eph(const eph_t *eph);
int ionospp_android_nav_add_gps_eph(const eph_t *eph);
int ionospp_android_nav_add_irn_eph(const eph_t *eph);
int ionospp_android_nav_add_qzs_eph(const eph_t *eph);
int ionospp_android_nav_add_gal_inav_eph(const eph_t *eph);
int ionospp_android_nav_add_bds_eph(const eph_t *eph, int nav_type);
int ionospp_android_nav_add_glo_geph(const geph_t *geph);
void ionospp_android_nav_clear_glo(void);
int ionospp_android_nav_set_gps_ion(const double ion[8]);
int ionospp_android_nav_set_qzs_ion(const double ion[8]);
int ionospp_android_nav_set_qzs_wide_ion(const double ion[8],gtime_t source_time,int svid);
int ionospp_android_nav_set_gal_ion(const double ion[4], gtime_t source_time,int svid);
int ionospp_android_nav_set_time_parameters(int system,const double *parameters,gtime_t source_time);
int ionospp_android_nav_set_bds_ion(const double ion[8], gtime_t source_time,
                                    int source, int source_svid);
void ionospp_android_nav_merge_into(nav_t *nav);
int ionospp_android_nav_eph_count(void);
int ionospp_android_nav_geph_count(void);
void ionospp_android_nav_get_summary(char *out, int out_len);

#ifdef __cplusplus
}
#endif
#endif
