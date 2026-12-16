#ifndef IONOSPP_ANDROID_CONSTELLATION_H
#define IONOSPP_ANDROID_CONSTELLATION_H

#include "ionospp_gnss.h"

/* Android GnssMeasurement.CONSTELLATION_* -> rtklib SYS_* */
static inline int ionospp_android_const_to_sys(int androidConst)
{
    switch (androidConst) {
        case 1: return SYS_GPS;     /* CONSTELLATION_GPS */
        case 2: return SYS_SBS;     /* CONSTELLATION_SBAS */
        case 3: return SYS_GLO;     /* CONSTELLATION_GLONASS */
        case 4: return SYS_QZS;    /* CONSTELLATION_QZSS */
        case 5: return SYS_CMP;     /* CONSTELLATION_BEIDOU */
        case 6: return SYS_GAL;     /* CONSTELLATION_GALILEO */
        case 7: return SYS_IRN;     /* CONSTELLATION_IRNSS */
        default: return SYS_NONE;
    }
}

#endif
