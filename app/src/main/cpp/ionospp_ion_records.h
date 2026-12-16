#ifndef IONOSPP_ION_RECORDS_H
#define IONOSPP_ION_RECORDS_H
#include "ionospp_gnss.h"

#ifdef __cplusplus
extern "C" {
#endif
enum { ION_RECORD_KLOB=1, ION_RECORD_BDSK=2, ION_RECORD_GAL=3, ION_RECORD_BDGIM=4 };
enum { ION_REGION_GLOBAL=0, ION_REGION_JAPAN=1, ION_REGION_WIDE=2 };
enum { ION_SOURCE_ANDROID=1, ION_SOURCE_RINEX=2, ION_SOURCE_RTCM=3 };
int ionospp_ion_add(nav_t *nav,const ionospp_ion_record_t *record);
int ionospp_ion_clone(nav_t *dst,const nav_t *src);
int ionospp_bds_header_add(nav_t *nav,const ionospp_bds_header_t *candidate);
int ionospp_gal_header_add(nav_t *nav,const ionospp_gal_header_t *candidate);
int ionospp_gal_parameters_valid(const double p[4]);
/* 1=valid; 0=no dated history for this key; -1=history exists but no causal,
 * nonexpired record. Callers MUST NOT fall back to its flat last-value array. */
int ionospp_ion_find(const nav_t *nav,int sys,int model,int region,gtime_t epoch,
                    ionospp_ion_record_t *record);
int ionospp_ion_parameters(const nav_t *nav,int sys,int model,int region,gtime_t epoch,double p[9]);
/* Same regional selection as the actual Klobuchar correction. */
int ionospp_klobuchar_parameters(const nav_t *nav,int sys,gtime_t epoch,const double *pos,double p[9]);
int ionospp_klobuchar_input_ready(const nav_t *nav,const obsd_t *obs,int n,int navsys,const double *rr);
void ionospp_ion_describe(const nav_t *nav,int sys,int model,int region,gtime_t epoch,char *out,int size);
int ionospp_ion_publish(int sys,int model,int region,const char *family,int svid,
                        gtime_t transmit,const double *p,int count);
int ionospp_ion_publish_ex(int sys,int model,int region,const char *family,int svid,
                        gtime_t transmit,const double *p,int count,int source_detail);
void ionospp_ion_live_merge(nav_t *nav);
int ionospp_ion_write(FILE *file,const ionospp_ion_record_t *record);
void ionospp_ion_snapshot(FILE *file,gtime_t epoch);
void ionospp_android_rinex_ion(const ionospp_ion_record_t *record);
#ifdef __cplusplus
}
#endif
#endif
