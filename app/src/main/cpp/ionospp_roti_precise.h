#ifndef IONOSPP_ROTI_PRECISE_H
#define IONOSPP_ROTI_PRECISE_H
#include "ionospp_gnss.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Config is deliberately separate from printed Table2; caller freezes inputs. */
typedef struct {
    double coefficients[4][3], marker[3], antenna_enu[3], receiver[3];
    double pressure_hpa, temperature_k, humidity;
    gtime_t valid_from,valid_until;
    int fitted,solver_broadcast_corrections;
} ionospp_roti_precise_config_t;
int ionospp_roti_load_precise_config(const char *path,nav_t *nav,ionospp_roti_precise_config_t *cfg,char *error,size_t capacity);
double ionospp_roti_hopfield_delay(double elevation,const ionospp_roti_precise_config_t *cfg);
int ionospp_roti_write_noise_epoch(FILE *out,const obsd_t *obs,int n,const nav_t *nav,const prcopt_t *opt,const ionospp_roti_precise_config_t *cfg,const void *samples);
int ionospp_roti_precise_selftest(void);
int ionospp_roti_precise_config_selftest(const char *path,char *error,size_t capacity);
#ifdef __cplusplus
}
#endif
#endif
