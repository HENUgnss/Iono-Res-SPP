#include <stdlib.h>

#ifndef __NTCMG_H__
#define __NTCMG_H__

#ifndef PI
#define PI 3.1415926535897932 /* pi */
#endif
#ifndef R2D
#define R2D (180.0 / PI)      /* rad to deg */
#endif
#ifndef DEGTORAD
#define DEGTORAD (PI / 180.0)
#endif
#define PHIgnp 79.74 // deg
#define LAMBDAgnp -71.78 // deg
#define FREQ1 1.57542E9      /* L1/E1  frequency (Hz) */

/* L1 delay (m); actual UTC day-of-year and decimal UTC hours, LLH in rad,m.
   Returns NaN for invalid inputs/geometry; caller must reject that link. */
double ntcmtec(const double* ionpara, double doy, double hour, const double* rs, const double* pos);
/* Decoded ICD ranges, allowing RINEX D12.4 rounding at the upper endpoints. */
int ntcmg_parameters_valid(const double ionpara[3]);
void lla2xyz(double lat, double lon, double alt, double* x, double* y, double* z);
void ipp(double elev, double azim, double rxlat, double rxlon, double* ipplat, double* ipplon);
void elevazim(double rx, double ry, double rz, double satx, double saty, double satz, double rxlat, double rxlon, double *elev, double *azim);

#endif //__NTCMG_H__
