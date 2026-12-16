#ifndef IONOSPP_REALTIME_STATE_H
#define IONOSPP_REALTIME_STATE_H

#include "ionospp_driver_linkage.h"

#if defined(IONOSPP_ANDROID_CPP_SOLVER) && defined(__cplusplus)
extern "C" {
#endif
/* Private state shared by each realtime driver and its solver. */
IONOSPP_DRIVER_VAR IONOSPP_THREAD_LOCAL ionospp_raw_bias_t *raw_bias_context;
IONOSPP_DRIVER_VAR IONOSPP_THREAD_LOCAL int raw_bias_count;
/* One immutable broadcast-navigation snapshot is shared by every model in a
 * realtime batch.  Model-specific DCB/TEC mutations are applied to private
 * clones, so the comparison geometry cannot drift while the batch is running. */
IONOSPP_DRIVER_VAR nav_t *g_realtime_batch_nav_snapshot;
IONOSPP_DRIVER_VAR unsigned long long g_realtime_batch_gim_version;
IONOSPP_DRIVER_VAR int g_realtime_batch_nav_capture;
IONOSPP_DRIVER_VAR int g_realtime_batch_ntrip_eph;
IONOSPP_DRIVER_VAR int g_realtime_batch_ntrip_geph;
IONOSPP_DRIVER_VAR int g_realtime_batch_android_eph;
IONOSPP_DRIVER_VAR int g_realtime_batch_sbas_fresh_igp;
IONOSPP_DRIVER_VAR unsigned long long g_realtime_nav_snapshot_sequence;
IONOSPP_DRIVER_VAR unsigned long long g_realtime_nav_snapshot_fingerprint;
IONOSPP_DRIVER_VAR int g_realtime_batch_nav_source_mask;
IONOSPP_DRIVER_VAR obsd_t *g_realtime_batch_obs_snapshot;
IONOSPP_DRIVER_VAR int g_realtime_batch_obs_count;
IONOSPP_DRIVER_VAR int g_realtime_batch_written_slots;
IONOSPP_DRIVER_VAR int g_realtime_batch_drop_snr;
IONOSPP_DRIVER_VAR int g_realtime_batch_drop_no_obs;
#define IONOSPP_NAV_SOURCE_RINEX 1
#define IONOSPP_NAV_SOURCE_ANDROID 2
#define IONOSPP_NAV_SOURCE_RTCM 4
#define REALTIME_MODEL_SEED_SLOTS 32
typedef struct {
    int valid;
    double rr[3];
} realtime_model_seed_t;
IONOSPP_DRIVER_VAR realtime_model_seed_t g_realtime_model_seeds[REALTIME_MODEL_SEED_SLOTS];
IONOSPP_DRIVER_VAR IONOSPP_THREAD_LOCAL int g_realtime_defer_model_seeds;
#if defined(IONOSPP_ANDROID_CPP_SOLVER) && defined(__cplusplus)
}
#endif

static int valid_realtime_seed(const double *rr)
{
    double norm;
    if (!rr || !isfinite(rr[0]) || !isfinite(rr[1]) || !isfinite(rr[2])) return 0;
    norm = sqrt(rr[0] * rr[0] + rr[1] * rr[1] + rr[2] * rr[2]);
    return norm > 6.0E6 && norm < 7.0E6;
}

static int realtime_model_seed_slot(int model_id)
{
    return model_id >= 0 && model_id < REALTIME_MODEL_SEED_SLOTS ? model_id : -1;
}

#endif
