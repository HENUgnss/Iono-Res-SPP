#ifndef IONOSPP_BDS_B1I_H
#define IONOSPP_BDS_B1I_H

#include "ionospp_gnss.h"

#ifdef __cplusplus
extern "C" {
#endif

enum { BDSK_MISSING=0, BDSK_INVALID, BDSK_FUTURE, BDSK_POLICY_EXPIRED,
       BDSK_SELECTED, BDSK_TIME_REQUIRED, BDSK_OUTSIDE_SERVICE, BDSK_BAD_GEOMETRY };
enum { BDSK_Q_TIME_UNKNOWN=1, BDSK_Q_HELD=2, BDSK_Q_OUTSIDE_SERVICE=4,
       BDSK_Q_SUSPICIOUS_PATTERN=8, BDSK_Q_TIME_COARSE=16 };
typedef struct {
    double max_hold_s; /* engineering policy, NOT an ICD expiry definition */
    int require_time,require_service,trace_detail; /* require_time: optional strict replay */
} bds_b1i_policy_t;
typedef struct {
    int status,source_satellite,source_kind;
    unsigned present_mask,quality_flags;
    double p[9],age_s,max_hold_s;
    gtime_t transmit;
    long long received_utc_ms;
    int candidate_count,eligible_count,source_orbit,coarse_hour;
    int alpha_line,beta_line;
    char source[20],family[5],source_file[256];
} bds_b1i_selection_t;
typedef struct {
    double ipp_lat,ipp_lon,bdt_sod,local_time,amplitude_raw,amplitude;
    double period_raw,period,mapping,delay_b1i_m;
} bds_b1i_terms_t;

/* One process/session policy for the shared realtime and postprocessed core.
 * JNI changes it while holding the SPP engine lock, outside an active solve. */
int bds_b1i_set_policy(const bds_b1i_policy_t *policy);
void bds_b1i_get_policy(bds_b1i_policy_t *policy);
int bds_b1i_in_service(const double pos[3]);
unsigned bds_b1i_parameter_quality(const double ion[8]);
const char *bds_b1i_status_name(int status);
int bds_b1i_select(const nav_t *nav,gtime_t epoch,const double *pos,
                  const bds_b1i_policy_t *policy,bds_b1i_selection_t *selection);
void bds_b1i_describe(const nav_t *nav,gtime_t epoch,const double *pos,char *out,int size);
int bds_b1i_broadcast_terms(gtime_t time,const double ion[8],
                          const double pos[3],const double azel[2],bds_b1i_terms_t *terms);

int bds_b1i_parameters_valid(const double ion[8]);
int bds_b1i_orbit_from_eph(const eph_t *eph);
int bds_b1i_source_orbit(const nav_t *nav,int sat,gtime_t epoch,int source_detail);
const char *bds_b1i_orbit_name(int type);

int bds_b1i_broadcast_model(gtime_t time, const double ion[8],
                            const double pos[3], const double azel[2],
                            double *delay_m);

#ifdef __cplusplus
}
#endif
#endif
