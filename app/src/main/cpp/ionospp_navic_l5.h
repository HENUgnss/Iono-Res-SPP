#ifndef IONOSPP_NAVIC_L5_H
#define IONOSPP_NAVIC_L5_H

#include "ionospp_gnss.h"

namespace ionospp {
// Returns 0 for a rejected subframe, 1 for a cached subframe and 2 for an ephemeris.
int feed_navic_l5(int svid, int status, int subframe, const unsigned char *words,
                  int length, long long elapsed_ns, gtime_t reference);
}

#endif
