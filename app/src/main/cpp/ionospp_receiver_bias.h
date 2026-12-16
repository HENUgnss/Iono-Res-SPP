#ifndef IONOSPP_RECEIVER_BIAS_H
#define IONOSPP_RECEIVER_BIAS_H
#include "ionospp_gnss.h"

#ifdef __cplusplus
extern "C" {
#endif
/* Corrections are Full = Satellite + receiver. Every record uses Android's
 * B(signal|reference) sign; corrected range is raw-c*B. Covariance NAN means
 * unknown: use a conservative sigma sum, not an independence assumption. */
typedef struct {
    int kind,sys,code,ref_sys,ref_code,segment;
    unsigned long long profile;
    double hz,ref_hz,start,end,bias,sigma,covariance;
} ionospp_receiver_bias_t; /* kind 1 receiver, 2 reference bridge to GPS L1 C/A */
int ionospp_receiver_bias_load(const char *path,char *error,int size);
void ionospp_receiver_bias_clear(void);
void ionospp_receiver_bias_summary(char *out,int size);
int ionospp_composite_bias(const obsd_t *obs,int slot,double *seconds,double *variance,unsigned *source);
unsigned long long ionospp_bias_profile(const char *text);
#ifdef __cplusplus
}
#endif
#endif
