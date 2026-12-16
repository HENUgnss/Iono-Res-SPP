#ifndef IONOSPP_RAW_RANGE_H
#define IONOSPP_RAW_RANGE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Android constellation values from GnssStatus. Both integer times are ns. */
double ionospp_raw_code_range(int constellation, int64_t time_ns,
    int64_t full_bias_ns, double bias_ns, double offset_ns,
    int64_t transmitter_ns, int leap_seconds);

#ifdef __cplusplus
}
#endif
#endif
