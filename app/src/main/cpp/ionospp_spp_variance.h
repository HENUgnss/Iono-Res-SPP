#ifndef IONOSPP_SPP_VARIANCE_H
#define IONOSPP_SPP_VARIANCE_H
#include "ionospp_iflc.h"
#ifdef __cplusplus
extern "C" {
#endif
/* v16 error budget, shared by prediction and the actual ordinary SPP row. */
double ionospp_spp_slot_variance(const prcopt_t*,const obsd_t*,int,double,int);
double ionospp_spp_variance_total(const prcopt_t*,const obsd_t*,
    const ionospp_iflc_plan_t*,double,int,double,double,double,double);
int ionospp_spp_tropcorr(gtime_t,const nav_t*,const double*,const double*,int,double*,double*);
#ifdef __cplusplus
}
#endif
#endif
