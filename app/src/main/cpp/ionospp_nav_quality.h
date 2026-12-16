#ifndef IONOSPP_NAV_QUALITY_H
#define IONOSPP_NAV_QUALITY_H
#include "ionospp_gnss.h"
#define NAVQ_ENGINEERING 1U
#define NAVQ_APPROXIMATE_BIAS 2U
#define NAVQ_MISSING_ACCURACY 4U
#define NAVQ_UNUSABLE_ACCURACY 8U
/* Unknown BDS modern accuracy is an explicitly labelled engineering prior,
 * never a broadcast URE bound. Explicit NAPA/reserved indices are rejected. */
int ionospp_nav_quality(const eph_t *e,unsigned *flags);
int ionospp_glo_quality(const geph_t *e,unsigned *flags,double *variance);
#endif
