#ifndef IONOSPP_ROTI_H
#define IONOSPP_ROTI_H
#include "ionospp_iflc.h"
#include "ionospp_roti_precise.h"
#include "ionospp_roti_qc.h"

#ifdef __cplusplus
extern "C" {
#endif

enum { ROTI_OFF, ROTI_MONITOR, ROTI_GATE_ONLY, ROTI_AUGMENT };
/* Numeric IDs are stable. Removed strategy IDs are never reused. */
enum { ROTI_MONITOR_CURRENT_30S_300S=0, ROTI_MONITOR_PAPER_1S_60S=1,
       ROTI_MONITOR_DELTA_TEC_5S_300S=4 };
static inline int ionospp_roti_monitor_supported(int p) {return p==0||p==1||p==4;}
static inline int ionospp_roti_monitor_is_1s(int p) {return p==1;}
static inline int ionospp_roti_monitor_cutoff(int p) {(void)p;return 15;}
/* Engineering window policy; not a published ROTI minimum-count rule. */
#define IONOSPP_ROTI_WINDOW_CONTRACT "ROTI_VALID_PAIRS_300S_MIN24_V1"
#define IONOSPP_ROTI_WINDOW_SECONDS 300
#define IONOSPP_ROTI_WINDOW_CAPACITY 60
#define IONOSPP_ROTI_WINDOW_MIN_COUNT 24
enum { ROTI_WEIGHT_NONE=0, ROTI_WEIGHT_DISTURBANCE_WLS=4,
       ROTI_WEIGHT_QUIET_WLS=5, ROTI_WEIGHT_EQUAL_ROWS=6 };
#define ROTI_WEIGHT_DEFAULT ROTI_WEIGHT_DISTURBANCE_WLS
static inline int ionospp_roti_is_weighting_profile(int p) {return p>=4&&p<=6;}
static inline int ionospp_roti_weight_supported(int p) {return p==0||ionospp_roti_is_weighting_profile(p);}
static inline int ionospp_roti_uses_precise_config(int p) {return ionospp_roti_is_weighting_profile(p);}

enum { ROTI_WARMUP, ROTI_VALID, ROTI_MISSING, ROTI_UNSUPPORTED,
       ROTI_GEOMETRY, ROTI_RESET, ROTI_SUSPECT, ROTI_REPAIRED, ROTI_NOT_APPLICABLE, ROTI_NOT_ALIGNED };
enum { ROTI_LEGACY=0, ROTI_EXCLUDE=2,
       ROTI_SOLVER_NOT_READY=4, ROTI_REPLACE_CODE_WEIGHTS=6 };

typedef struct {
    gtime_t time;
    int sat, status, qc_status, raw_segment_id, arc_id;
    int input_index, flag, header_version, site_segment;
    long record_offset;
    unsigned char code1, code2, lli1, lli2;
    int hard_boundary, supported, valid, monitor_geometry_valid;
    double mw, gf_raw, gf_work, code_iono_fit, gf_residual;
    double jump1, jump2, rot, roti, monitor_elevation;
    double d1, d2, gf_threshold, mw_threshold, threshold_index;
    int detected_slip, break_before, detect_reason, gf_enabled;
    /* Statistical support is separate from current phase/QC availability. */
    int window_sample_count;
    double window_coverage, window_latest_delta_age, window_oldest_delta_age;
} ionospp_roti_sample_t;

typedef struct ionospp_roti_trace ionospp_roti_trace_t;
typedef struct {
    int mode, qc_profile;
    int n;
    const ionospp_roti_sample_t *samples;
    int weight_profile;
    void (*diagnostic)(void *,const char *,const ionospp_roti_trace_t *);
    void *diagnostic_context;
    const ionospp_roti_precise_config_t *precise_config;
} ionospp_roti_input_t;

typedef struct {
    int disturbance_class;
    double sigma_single, if_noise_factor, if_noise_variance, weight_variance;
} ionospp_roti_weight_terms_t;
int ionospp_roti_disturbance_class(double roti_delta_tec);
int ionospp_roti_evaluate_weight_model(double elevation,double roti,int profile,const ionospp_roti_precise_config_t *model,ionospp_roti_weight_terms_t *terms);
int ionospp_roti_evaluate_weight(double elevation, double roti_delta_tec,
                              int profile, ionospp_roti_weight_terms_t *terms);

typedef struct {
    int decision, equation, row, solver_geometry_ready;
    const char *reason;
    double g, code_old, bias, eph, iono, trop, total_old;
    double code_new, before_scale, after_scale, robust_scale, startup_scale;
    int weight_profile;
    double solver_elevation, effective_roti;
    double solver_azimuth, cn0_used, cn0_l1, cn0_l2;
    int roti_weight_terms_valid;
    ionospp_roti_weight_terms_t weight_terms;
} ionospp_roti_equation_t;

struct ionospp_roti_trace {
    int n, equation_calls, last_iteration;
    double seed[3], linearization[3];
    /* Read-only snapshot of the last equation set and QR solution, before
     * whitening. Include inactive-clock constraint rows (obs_map == -1). */
    int solver_nx, solver_nv, solver_real_nv, solver_info, solver_called;
    double solver_x[8], solver_dx[8], solver_q[64];
    double solver_h[8*(MAXOBS+5)], solver_v[MAXOBS+5], solver_var[MAXOBS+5];
    int solver_obs_map[MAXOBS+5];
    ionospp_roti_equation_t obs[MAXOBS];
};

typedef struct {
    ionospp_roti_sample_t *samples;
    int n, mode, qc_profile;
    int monitor_profile;
    double grid_offset;
    FILE *decisions, *equations, *epochs, *solver_rows, *solver_states;
} ionospp_roti_session_t;
double ionospp_roti_code_block(double base,const ionospp_iflc_plan_t *plan);
int ionospp_roti_policy(const ionospp_roti_input_t *input, int index,
                       const ionospp_iflc_plan_t *plan, int geometry_ready,
                       double *factor);
const char *ionospp_roti_status_name(int status);
const char *ionospp_roti_decision_name(int decision);
/* Independent phase workspace: the supplied obs/nav are never written. */
int ionospp_roti_prepare(const char *rinex, const obs_t *obs, const nav_t *nav,
                        const sta_t *sta, int mode, int qc_profile,
                        const char *directory, const volatile int *cancel,
                        obs_t *view, ionospp_roti_session_t *session);
int ionospp_roti_prepare_profile(const char *rinex, const obs_t *obs, const nav_t *nav,
                        const sta_t *sta, int mode, int qc_profile, int monitor_profile,
                        const char *directory, const volatile int *cancel,
                        obs_t *view, ionospp_roti_session_t *session);
int ionospp_roti_commit(ionospp_roti_session_t *session, int start, int n,
                       int epoch, int success, const sol_t *sol,
                       const ionospp_roti_trace_t *trace,const char *seed_source);
void ionospp_roti_close(ionospp_roti_session_t *session);
int spp_with_roti(const obsd_t *obs, int n, const nav_t *nav,
                  const prcopt_t *opt, sol_t *sol, double *azel,
                  ssat_t *ssat, char *msg, ionospp_spp_context_t *context,
                  const ionospp_roti_input_t *input, ionospp_roti_trace_t *trace);
int ionospp_roti_selftest(char *reason, size_t capacity);
int ionospp_roti_window_selftest(void);
int ionospp_roti_file_selftest(const char *obs_path,const char *nav_path,
                              const char *directory,char *reason,size_t capacity);
#ifdef __cplusplus
}
#endif
#endif
