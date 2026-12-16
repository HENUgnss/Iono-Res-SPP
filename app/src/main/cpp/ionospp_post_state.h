#ifndef IONOSPP_POST_STATE_H
#define IONOSPP_POST_STATE_H

/* Shared configuration and state for the Android and desktop batch drivers. */
#include "ionospp_language.h"
#include "ionospp_driver_linkage.h"
#include "ionospp_external_dcb.h"

typedef struct {
    int if12_pairs[5], if12_legacy_compat, if_covariance_bound;
} ionospp_if_policy_context_t;

#if defined(IONOSPP_ANDROID_CPP_SOLVER) && defined(__cplusplus)
extern "C" {
#endif
IONOSPP_DRIVER_VAR volatile int g_batch_cancel_requested IONOSPP_DRIVER_INIT(0);
IONOSPP_DRIVER_VAR IONOSPP_THREAD_LOCAL ionospp_if_policy_context_t if_policy_context;
IONOSPP_DRIVER_VAR IONOSPP_THREAD_LOCAL char if_metadata_path[MAXSTRPATH];
IONOSPP_DRIVER_VAR int g_batch_navsys_mask IONOSPP_DRIVER_INIT(SYS_ALL);
#if defined(IONOSPP_ANDROID_CPP_SOLVER) && defined(__cplusplus)
}
#endif
static void apply_if_policy(prcopt_t *opt) {
    memcpy(opt->if12_pairs,if_policy_context.if12_pairs,sizeof(opt->if12_pairs));
    opt->if12_legacy_compat=if_policy_context.if12_legacy_compat;
    opt->if_covariance_bound=if_policy_context.if_covariance_bound;
}
#endif
