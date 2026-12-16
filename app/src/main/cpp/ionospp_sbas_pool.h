#ifndef IONOSPP_SBAS_POOL_H
#define IONOSPP_SBAS_POOL_H

#include "ionospp_gnss.h"

#ifdef __cplusplus
extern "C" {
#endif

#define IONOSPP_SBAS_FEED_ACCEPTED       0x01
#define IONOSPP_SBAS_FEED_MT18_UPDATED   0x02
#define IONOSPP_SBAS_FEED_MT26_UPDATED   0x04
#define IONOSPP_SBAS_FEED_PARITY_REBUILT 0x08
#define IONOSPP_SBAS_FEED_IGNORED_TYPE   0x10
#define IONOSPP_SBAS_FEED_MT0           0x20
#define IONOSPP_SBAS_FEED_MT10          0x40
#define IONOSPP_SBAS_TIME_TRANSMIT 0
#define IONOSPP_SBAS_TIME_RECEPTION 1
#define IONOSPP_SBAS_Q_ESTIMATED 1
#define IONOSPP_SBAS_Q_UNKNOWN_TIME 2
#define IONOSPP_SBAS_Q_NO_MT10 4
#define IONOSPP_SBAS_Q_TEST 8
#define IONOSPP_SBAS_Q_NO_GEOMETRY 16

/* stream=0 is the legacy, caller-validated timed API; Android uses stream=1
 * and requires a complete CRC-valid frame. No cross-stream pooling occurs. */
int ionospp_sbas_pool_feed_ex(int prn,int status,int reported_type,
    const unsigned char *data,int len,int week,double tow,long long elapsed_ns,
    unsigned long long sequence,int stream,int time_kind,double uncertainty_sec);
int ionospp_sbas_update_ion(const sbsmsg_t *msg,sbsion_t *ion);
void ionospp_sbas_pool_set_policy(int allow_test,int require_mt10);
int ionospp_sbas_pool_merge_geometry(nav_t *nav,gtime_t epoch,double max_age,
    const obsd_t *obs,int n,const double *rr,double elmask);
void ionospp_sbas_describe(const nav_t *nav,char *out,int size);

int ionospp_sbas_pool_feed(int prn, int status, int reported_type,
                           const unsigned char *data, int len,
                           int week, int tow, long long elapsed_realtime_ns);
int ionospp_sbas_pool_merge_into(nav_t *nav, gtime_t epoch_time,
                                 double max_age_sec);
void ionospp_sbas_pool_reset(void);
void ionospp_sbas_pool_get_summary(char *out, int out_len);

#ifdef __cplusplus
}
#endif
#endif
