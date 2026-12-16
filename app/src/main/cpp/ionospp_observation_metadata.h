#ifndef IONOSPP_OBSERVATION_METADATA_H
#define IONOSPP_OBSERVATION_METADATA_H
#include "ionospp_gnss.h"

#ifdef __cplusplus
extern "C" {
#endif
void ionospp_metadata_write(FILE *file,const obsd_t *obs,int n);
/* Caller verifies OBS and companion SHA-256 before passing a path.
 * This also verifies every epoch/SV/code and OBS-rounded measurement identity. */
int ionospp_metadata_load(const char *path,obs_t *obs);
#ifdef __cplusplus
}
#endif
#endif
