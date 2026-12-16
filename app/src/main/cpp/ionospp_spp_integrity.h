#ifndef IONOSPP_SPP_INTEGRITY_H
#define IONOSPP_SPP_INTEGRITY_H

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Solve min ||A' x-y|| using Householder QR with column pivoting.
 * A uses the same column-major state-by-observation layout as RTKLIB lsq().
 * Q receives the covariance (A A')^-1 in the original state order.
 */
int ionospp_qr_lsq(const double *A, const double *y, int n, int m,
                   double *x, double *Q);

double ionospp_chisq_threshold_001(int dof);

typedef enum {
    IONOSPP_IGG3_KEEP = 0,
    IONOSPP_IGG3_DOWNWEIGHT = 1,
    IONOSPP_IGG3_EXCLUDE = 2
} ionospp_igg3_action_t;

/*
 * IGG3 equivalent-weight classification. Residuals at or below k0 are
 * nominal and must never be removed merely because the global test failed.
 */
ionospp_igg3_action_t ionospp_igg3_action(double normalized_residual,
                                          double k0, double k1);

/* Variance inflation for the IGG3 transition region k0 < |t| < k1. */
double ionospp_igg3_variance_scale(double normalized_residual,
                                   double k0, double k1);

/*
 * Independent safety envelope for an ionosphere-free position versus the
 * single-frequency protection solution.  This is deliberately separate from
 * the probabilistic global residual test: the two solutions share code
 * observations, so their covariance difference is not the sum of their
 * marginal covariances.  The envelope only blocks gross coordinates while a
 * calibrated cross-covariance/NIS test is collected from held-out sessions.
 */
#define IONOSPP_IF_GUARD_HORIZONTAL_SOFT_M 25.0
#define IONOSPP_IF_GUARD_VERTICAL_SOFT_M 50.0
#define IONOSPP_IF_GUARD_3D_SOFT_M 50.0
#define IONOSPP_IF_GUARD_HORIZONTAL_HARD_M 35.0
#define IONOSPP_IF_GUARD_VERTICAL_HARD_M 80.0
#define IONOSPP_IF_GUARD_3D_HARD_M 90.0
#define IONOSPP_IF_MONITORED_MIN_DOF 3

typedef enum {
    IONOSPP_IF_GUARD_NOT_EVALUATED = 0,
    IONOSPP_IF_GUARD_PASS = 1,
    IONOSPP_IF_GUARD_SOFT = 2,
    IONOSPP_IF_GUARD_HARD = 3
} ionospp_if_guard_class_t;

typedef struct {
    double east_m;
    double north_m;
    double up_m;
    double horizontal_m;
    double distance_3d_m;
} ionospp_if_separation_t;

/* Classifies the IF position against an independently solved single-frequency guard. */
ionospp_if_guard_class_t ionospp_if_solution_separation_classify(
        const double *if_ecef, const double *guard_ecef,
        ionospp_if_separation_t *separation);

/* Compatibility wrapper: soft anomalies remain displayable, hard anomalies fail. */
int ionospp_if_solution_separation(const double *if_ecef,
                                   const double *guard_ecef,
                                   ionospp_if_separation_t *separation);

#ifdef __cplusplus
}
#endif

#endif
