#ifndef IONOSPP_GAL_FEC_H
#define IONOSPP_GAL_FEC_H
#include "ionospp_gnss.h"
/* OS SIS ICD 2.2 Annex F: CRC-validated octets; erasures only. No error
 * correction is claimed for an octet delivered with an undetected bit error. */
int ionospp_gal_rs_recover(unsigned char symbols[118],const unsigned char known[118]);
/* Caller supplies the actual start of transmission in GPST, not reception time. */
int ionospp_gal_redced_decode(int svid,const unsigned char word[16],gtime_t tot,eph_t *eph);
#endif
