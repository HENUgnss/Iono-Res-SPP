#ifndef IONOSPP_QZSS_H
#define IONOSPP_QZSS_H

#include "ionospp_gnss.h"

#ifdef __cplusplus
extern "C" {
#endif

unsigned int ionospp_qzss_signal_mask(unsigned char code);
void ionospp_qzss_decode_health(eph_t *eph);
int ionospp_qzss_lnav_ephemeris(int svid, int week, int iode, int iodc, int ura,
                              int health, int code, int flag, const double fields[23], eph_t *eph);
int ionospp_qzss_signal_unhealthy(const eph_t *eph, unsigned char code);
/* IS-QZSS-PNT-006 5.9.3: wide-area coefficients only, pos in rad,m. */
int ionospp_qzss_iono_in_area(const double pos[3]);
int ionospp_qzss_iono_in_japan(const double pos[3]);

#ifdef __cplusplus
}
#endif
#endif
