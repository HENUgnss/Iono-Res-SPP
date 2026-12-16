#ifndef IONOSPP_SIGNAL_BIAS_H
#define IONOSPP_SIGNAL_BIAS_H

#include "ionospp_iflc.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Resolve one signal into the clock reference bound by plan.
 * add_to_pseudorange_m follows P_aligned = P_raw + add.
 */
int ionospp_signal_bias_resolve(const obsd_t *obs, const nav_t *nav,
                                ionospp_iflc_plan_t *plan, int slot,
                                double *add_to_pseudorange_m,
                                double *variance_m2);

/* Post-only C1/P1 and C2/P2 conversions. Inter-frequency P1-P2 is deliberately
 * excluded: single-frequency applies it once; a reference-pair IF cancels it. */
int ionospp_post_code_bias(const obsd_t *obs, const nav_t *nav,
                          ionospp_iflc_plan_t *plan, int slot,
                          const eph_t *eph, double *add, double *variance);

#ifdef __cplusplus
}
#endif

#endif
