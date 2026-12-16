#ifndef IONOSPP_IFLC_H
#define IONOSPP_IFLC_H

#include "ionospp_gnss.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    IONOSPP_IFPAIR_NONE = 0,
    IONOSPP_IFPAIR_GPS_L1_L2,
    IONOSPP_IFPAIR_GPS_L1_L5,
    IONOSPP_IFPAIR_GLO_G1_G2,
    IONOSPP_IFPAIR_GAL_E1_E5A,
    IONOSPP_IFPAIR_GAL_E1_E5B,
    IONOSPP_IFPAIR_BDS_B1I_B3I,
    IONOSPP_IFPAIR_BDS_B1I_B2I,
    IONOSPP_IFPAIR_BDS_B1C_B2A,
    IONOSPP_IFPAIR_QZS_L1_L2,
    IONOSPP_IFPAIR_QZS_L1_L5,
    IONOSPP_IFPAIR_BDS_B1I_B2A
} ionospp_iflc_pair_t;

typedef enum {
    IONOSPP_CLKREF_UNKNOWN = 0,
    IONOSPP_CLKREF_GPS_L1_L2,
    IONOSPP_CLKREF_GLO_G1_G2,
    IONOSPP_CLKREF_GAL_FNAV_E1_E5A,
    IONOSPP_CLKREF_GAL_INAV_E1_E5B,
    IONOSPP_CLKREF_BDS_B1I_B3I,
    IONOSPP_CLKREF_BDS_B1C_B2A,
    IONOSPP_CLKREF_QZS_L1_L2,
    IONOSPP_CLKREF_ANDROID_GPS_ISB,
    IONOSPP_CLKREF_QZS_L1CP_L5Q
} ionospp_clock_ref_t;

typedef enum {
    IONOSPP_IFLC_OK = 0,
    IONOSPP_IFLC_REJECT_NO_PAIR,
    IONOSPP_IFLC_REJECT_NO_EPHEMERIS,
    IONOSPP_IFLC_REJECT_CLOCK_REFERENCE,
    IONOSPP_IFLC_REJECT_MISSING_BIAS,
    IONOSPP_IFLC_REJECT_SIGNAL_HEALTH,
    IONOSPP_IFLC_REJECT_INVALID_VARIANCE,
    IONOSPP_IFLC_REJECT_GEOMETRY_FREE,
    IONOSPP_IFLC_REJECT_NAV_ACCURACY,
    IONOSPP_IFLC_REJECT_SIGNAL_HEALTH_UNKNOWN
} ionospp_iflc_reject_t;

typedef enum {
    IONOSPP_SPP_DOMAIN_POSTPROCESSED = 0,
    IONOSPP_SPP_DOMAIN_REALTIME = 1,
    IONOSPP_SPP_DOMAIN_COUNT = 2
} ionospp_spp_domain_t;

#define IONOSPP_BIAS_SRC_NONE        0x00U
#define IONOSPP_BIAS_SRC_BROADCAST   0x01U
#define IONOSPP_BIAS_SRC_DCB         0x02U
#define IONOSPP_BIAS_SRC_ANDROID_ISB 0x04U
#define IONOSPP_BIAS_SRC_POST_DCB_FALLBACK 0x08U
#define IONOSPP_BIAS_SRC_RECEIVER_MODEL 0x10U
#define IONOSPP_BIAS_SRC_REFERENCE_BRIDGE 0x20U
#define IONOSPP_BIAS_SRC_SIGMA_PRIOR 0x40U

typedef struct {
    int valid;
    int single_frequency;
    int strict;
    int if12_legacy_compat;
    /* Post IF12 and Auto use code-to-reference DCB priority without enabling
     * the legacy bias/quality bypass associated with if12_legacy_compat. */
    int post_code_bias;
    int allow_android_isb;
    int broadcast_clock;
    /* Standard-RINEX post-processing may retain legacy GPS
     * L1C/L2C availability when legacy P1-C1/P2-C2 DCB is absent. Realtime
     * Auto never enables this policy. */
    int allow_missing_gps_civil_dcb;
    int used_missing_dcb_fallback;
    int sat;
    int sys;
    int slot1;
    int slot2;
    unsigned char code1;
    unsigned char code2;
    ionospp_iflc_pair_t pair;
    ionospp_clock_ref_t clock_ref;
    ionospp_iflc_reject_t reject;
    int eph_index;
    int geph_index;
    double coeff1;
    double coeff2;
    double noise_factor;
    double raw_variance;
    int has_raw_variance;
    int raw_variance_presence; /* bit 0/1: device sigma available for signal 1/2 */
    int covariance_policy; /* 0 unknown/diagonal assumption, 1 upper bound */
    double add1;
    double add2;
    double clock_transfer_m; /* common code offset when translating Galileo clock datum */
    double bias_variance;
    double pseudorange;
    unsigned int bias_sources;
    unsigned int quality_flags; /* NAVQ_*; engineering variance is not integrity assurance */
    int geometry_free_suspect;
    int selection_reason; /* realtime selector; zero for unchanged post policy */
    double selection_score_m2;
    double geometry_free_delta;
    double geometry_free_limit;
    double geometry_free_variance;
} ionospp_iflc_plan_t;

#define IONOSPP_SPP_TRACE_ITERATIONS 64
typedef struct {
    int admitted, postfit_valid;
    double elevation, prefit, postfit;
    double code_floor, raw_variance, bias, orbit, ionosphere, troposphere;
    double robust_scale, startup_scale, total_variance;
} ionospp_spp_equation_t;
typedef struct {
    int iteration, observations, parameters, qr_status, stalled_recovery;
    unsigned long long observation_mask;
    double position_step, clock_step, weighted_cost;
} ionospp_spp_iteration_t;
typedef struct ionospp_spp_context {
    int selector_domain;
    int n;
    ionospp_iflc_plan_t plans[MAXOBS];
    double rs[MAXOBS * 6];
    double dts[MAXOBS * 2];
    double vare[MAXOBS];
    int svh[MAXOBS];
    ionospp_spp_equation_t equations[MAXOBS];
    int iteration_count, iteration_truncated;
    ionospp_spp_iteration_t iterations[IONOSPP_SPP_TRACE_ITERATIONS];
} ionospp_spp_context_t;

double ionospp_spp_code_variance(const prcopt_t *opt,const obsd_t *obs,
        const ionospp_iflc_plan_t *plan,double elevation,int sys);
int ionospp_if12_invalid_pair(const int pairs[5]);
void ionospp_if12_default_pairs(int pairs[5]);
void ionospp_solver_diagnostics(const ionospp_spp_context_t *context,char *out,int size);

int ionospp_iflc_build_epoch(const obsd_t *obs, int n, const nav_t *nav,
                             const prcopt_t *opt, int selector_domain,
                             ionospp_iflc_plan_t *plans);
int ionospp_single_build_epoch(const obsd_t *obs,int n,const nav_t *nav,
        const prcopt_t *opt,ionospp_iflc_plan_t *plans);
int ionospp_single_build_epoch_domain(const obsd_t *obs,int n,const nav_t *nav,
        const prcopt_t *opt,int selector_domain,ionospp_iflc_plan_t *plans);

void ionospp_iflc_reset_selector_domain(int selector_domain);
void ionospp_single_reset_realtime_selector(void);
int ionospp_single_build_epoch_geometry(const obsd_t *obs,int n,const nav_t *nav,
    const prcopt_t *opt,const double *seed,ionospp_iflc_plan_t *plans);
int ionospp_single_geometry_rank(const obsd_t *obs,int n,const ionospp_iflc_plan_t *plans,
    const double (*los)[3],const int *visible,int *parameters);
void ionospp_signal_diagnostics(const obsd_t *obs,int n,const nav_t *nav,
        const ionospp_spp_context_t *context,const ssat_t *ssat,int publish,
        char *out,int size);

void ionospp_satposs_with_plans(gtime_t teph, const obsd_t *obs, int n,
                                const nav_t *nav, int ephopt,
                                const ionospp_iflc_plan_t *plans,
                                double *rs, double *dts, double *var, int *svh);

int spp_with_context(const obsd_t *obs, int n, const nav_t *nav,
                     const prcopt_t *opt, sol_t *sol, double *azel,
                     ssat_t *ssat, char *msg,
                     ionospp_spp_context_t *context);

#ifdef __cplusplus
}
#endif

#endif
