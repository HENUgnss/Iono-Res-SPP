#ifndef IONOSPP_SPP_OUTCOME_H
#define IONOSPP_SPP_OUTCOME_H
#include "ionospp_iflc.h"
#ifdef __cplusplus
extern "C" {
#endif
/* A retry is a transaction: retain every part of the published solution. */
typedef struct {
    sol_t sol;
    spp_diag_t diag;
    ionospp_spp_context_t context;
    ssat_t ssat[MAXSAT];
    double azel[MAXOBS*2];
    char msg[256];
} ionospp_spp_outcome_t;
ionospp_spp_outcome_t *ionospp_spp_outcome_save(const sol_t *sol,const spp_diag_t *diag,
        const ionospp_spp_context_t *context,const ssat_t *ssat,const double *azel,int n,const char *msg);
void ionospp_spp_outcome_restore(const ionospp_spp_outcome_t *saved,sol_t *sol,spp_diag_t *diag,
        ionospp_spp_context_t *context,ssat_t *ssat,double *azel,int n,char *msg);
int ionospp_spp_used_satellites(const ssat_t *ssat,char *out,int size);
#ifdef __cplusplus
}
#endif
#endif
