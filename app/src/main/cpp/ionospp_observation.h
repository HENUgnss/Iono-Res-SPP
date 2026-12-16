#ifndef IONOSPP_OBSERVATION_H
#define IONOSPP_OBSERVATION_H
#include "ionospp_gnss.h"

#ifdef __cplusplus
extern "C" {
#endif
/* Retain alternative codes in NEXOBS slots. The primary is deterministic by
 * C/N0; input callback order must not choose a different signal. */
int ionospp_observation_merge(obsd_t *dest,const obsd_t *signal,int band_slot);
int ionospp_signal_band(int system,unsigned char code);
unsigned char ionospp_canonical_code(int system,unsigned char code);
/* RTKLIB 2.4.2 p13 primary frequency/code priority (canonical BDS B1I=2I).
 * Selection precedes pseudorange, health and bias admission; no fallback. */
int ionospp_post_single_priority(int system,unsigned char code,const char *options);
int ionospp_post_single_slot(const obsd_t *obs,const char *options);
int ionospp_post_code_priority(int system,unsigned char code,int secondary,const char *options);
int ionospp_post_if12_slots(const obsd_t *obs,const char *options,int *first,int *second);
#ifdef __cplusplus
}
#endif
#endif
