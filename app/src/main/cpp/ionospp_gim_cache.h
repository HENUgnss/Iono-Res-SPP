#ifndef IONOSPP_GIM_CACHE_H
#define IONOSPP_GIM_CACHE_H

#include "ionospp_gnss.h"

#ifdef __cplusplus
extern "C" {
#endif

int ionospp_gim_cache_load_if_changed(const char *path);
/* Attach the immutable cached grids and hold the cache lock until clear. */
int ionospp_gim_cache_merge_into(nav_t *nav);
int ionospp_gim_cache_merge_version(nav_t *nav,unsigned long long required_version);
unsigned long long ionospp_gim_cache_attached_version(const nav_t *nav);
void ionospp_gim_cache_clear_nav_tec(nav_t *nav);
void ionospp_gim_cache_get_summary(char *out, int out_len);
void ionospp_gim_cache_epoch_trace(const nav_t *nav,gtime_t epoch,char *out,int size);

#ifdef __cplusplus
}
#endif
#endif
