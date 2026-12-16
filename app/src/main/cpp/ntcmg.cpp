#include "ntcmg.h"
#include <stdio.h>
#include <math.h>

int ntcmg_parameters_valid(const double p[3]) {
  if(!p)return 0;
  for(int i=0;i<3;i++)if(!isfinite(p[i]))return 0;
  /* 11 unsigned bits / 2^2; 11 signed bits / 2^8; 14 signed bits / 2^15.
     Half a D12.4 decimal unit permits rounded endpoint values in RINEX. */
  return p[0]>=0 && p[0]<=511.75+.005 &&
         p[1]>=-4 && p[1]<=3.99609375+.00005 &&
         p[2]>=-.25 && p[2]<=.249969482421875+.000005;
}
static double unit_clamp(double x){return fmax(-1.,fmin(1.,x));}

void lla2xyz(double lat,double lon,double alt,double *x,double *y,double *z) {
  double a = 6378137.; // m
  double b = 6356752.3142; // m
  double e = sqrt(1. - b * b / (a * a));
  double e2 = e * e;

  double cosphi = cos(lat);
  double sinphi = sin(lat);
  double coslambda = cos(lon);
  double sinlambda = sin(lon);
  double Nphi = a / sqrt(1 - e2 * sinphi * sinphi); // Eq. 19

  *x = (Nphi + alt) * cosphi * coslambda; // Eq. 16
  *y = (Nphi + alt) * cosphi * sinlambda; // Eq. 17
  *z = (Nphi * (1 - e2) + alt) * sinphi; // Eq. 18
}

void elevazim(double rx,double ry, double rz, double satx,double saty,double satz,double rxlat,double rxlon,double *elev,double *azim) {
  // Eq. 20
  double dx = satx - rx;
  double dy = saty - ry;
  double dz = satz - rz;

  // Eq. 21
  double cosphi = cos(rxlat);
  double sinphi = sin(rxlat);
  double coslambda = cos(rxlon);
  double sinlambda = sin(rxlon);

  double m11 = -sinphi * coslambda; 	double m12 = -sinphi * sinlambda;	double m13 = cosphi;
  double m21 = -sinlambda;			double m22 = coslambda;			double m23 = 0;
  double m31 = cosphi * coslambda;	double m32 = cosphi * sinlambda;	double m33 = sinphi;

  double Dx = m11 * dx + m12 * dy + m13 * dz;
  double Dy = m21 * dx + m22 * dy + m23 * dz;
  double Dz = m31 * dx + m32 * dy + m33 * dz;

  // Eq. 22
  *azim = atan2(Dy, Dx);
  if (*azim < 0)
	*azim += 2. * PI;

  *elev = (0.5 - atan2(sqrt(Dx * Dx + Dy * Dy), Dz) / PI) * PI; // Eq. 23
}

void ipp(double elev,double azim, double rxlat,double rxlon, double *ipplat,double *ipplon) {
  /* Rotate the unit receiver vector along its local azimuth. This is the
     quadrant-preserving form of Eq.24-26 and remains defined at the poles. */
  double psi=PI/2-elev-asin(unit_clamp(6371*cos(elev)/(6371+450)));
  double c=cos(psi),s=sin(psi),cp=cos(rxlat),sp=sin(rxlat),cl=cos(rxlon),sl=sin(rxlon);
  double x=cp*cl*c+s*(-sp*cl*cos(azim)-sl*sin(azim));
  double y=cp*sl*c+s*(-sp*sl*cos(azim)+cl*sin(azim));
  double z=sp*c+cp*s*cos(azim);
  *ipplat=atan2(z,hypot(x,y));
  *ipplon=atan2(y,x);
}

double ntcmtec(const double* ionpara,double doy, double hour, const double* rs, const double* pos)
{
  if (!ntcmg_parameters_valid(ionpara) || !rs || !pos || !isfinite(doy) || doy < 1.0 || doy > 366.0 ||
      !isfinite(hour) || hour < 0.0 || hour >= 24.0) return NAN;
  for (int i=0;i<3;i++)
    if (!isfinite(ionpara[i]) || !isfinite(rs[i]) || !isfinite(pos[i])) return NAN;
  if (fabs(pos[0]) > PI/2 || fabs(rs[0]) > PI/2 || rs[2] <= pos[2]) return NAN;
  // iono k parameters
  double k1 = 0.92519;
  double k2 = 0.16951;
  double k3 = 0.00443;
  double k4 = 0.06626;
  double k5 = 0.00899;
  double k6 = 0.21289;
  double k7 = -0.15414;
  double k8 = -0.38439;
  double k9 = 1.14023;
  double k10 = 1.20556;
  double k11 = 1.41808; // TECU
  double k12 = 0.13985; // TECU/sfu

  double rx = 0, ry = 0, rz = 0,satx=0,saty=0,satz=0;
  lla2xyz(pos[0],pos[1],pos[2],&rx,&ry,&rz);
  lla2xyz(rs[0], rs[1], rs[2], &satx, &saty, &satz);

  double elev = 0, azim = 0;
  elevazim(rx, ry, rz, satx, saty, satz, pos[0], pos[1], &elev, &azim);
  if (!isfinite(elev) || elev <= 0.0) return NAN;

  double ipplat;
  double ipplon;

  ipp(elev, azim, pos[0], pos[1], &ipplat, &ipplon);

  // calculate F1
  double lt = ipplon * R2D / 15 + hour; // Eq. 27
  double vd = 2 * PI * (lt - 14) / 24;
  double vsd = 2 * PI * lt / 12;
  double vtd = 2 * PI * lt / 8;

  // cal sun_declination
  double delta = 23.44 * sin(0.9856 * (doy - 80.7) * DEGTORAD) * DEGTORAD; // Eq. 28
  // cal solar_zenith_angle_dependence
  double coskhi3 = cos(ipplat - delta) + 0.4;                              // Eq. 29
  double coskhi2 = cos(ipplat - delta) - 2 * ipplat * sin(delta) / PI; // Eq. 30

  double f1 = coskhi3 + coskhi2 * (k1 * cos(vd) + k2 * cos(vsd) + k3 * sin(vsd) + k4 * cos(vtd) + k5 * sin(vtd)); // Eq. 4

  // calculate F2
  double va = 2 * PI * (doy - 18) / 365.25;     // Eq. 9
  double vsa = 4 * PI * (doy - 6) / 365.25;     // Eq. 10, semi-annual
  double f2 = 1 + k6 * cos(va) + k7 * cos(vsa); // Eq. 8

  // calculate F3
  double ipplatsin = sin(ipplat) * sin(PHIgnp * PI / 180) + cos(ipplat) * cos(PHIgnp * PI / 180) * cos(ipplon - LAMBDAgnp * PI / 180);
  double mag_ipplat = asin(unit_clamp(ipplatsin));
  double f3 = 1 + k8 * cos(mag_ipplat); // Eq. 11

  // calculate F4
  double latc1 = 16 * DEGTORAD;
  double latc2 = -10 * DEGTORAD;
  double sigmac1 = 12 * DEGTORAD;
  double sigmac2 = 13 * DEGTORAD;
  double dlat1 = mag_ipplat - latc1;
  double dlat2 = mag_ipplat - latc2;
  double ec1 = -dlat1 * dlat1 / (2 * sigmac1 * sigmac1); // Eq. 13
  double ec2 = -dlat2 * dlat2 / (2 * sigmac2 * sigmac2); // Eq. 14
  double f4 = 1 + k9 * exp(ec1) + k10 * exp(ec2);        // Eq. 12

  // calculate F5
  double azpar = sqrt(ionpara[0] * ionpara[0] + 1633.33 * ionpara[1] * ionpara[1] +
	  4802000 * ionpara[2] * ionpara[2] + 3266.67 * ionpara[0] * ionpara[2]); // Eq. 2
  double f5 = k11 + k12 * azpar;                                                                                            // Eq. 15

  double vtec = f1 * f2 * f3 * f4 * f5; // Eq. 3

  double sinz = 6371 * sin(0.9782 * (PI / 2 - elev)) / (6371 + 450); // Eq. 33
  double mf = 1 / sqrt(1 - sinz * sinz);                               // Eq. 32

  vtec = vtec*40.30e16 / FREQ1 / FREQ1*mf;
  return isfinite(vtec) && vtec>0.0 ? vtec : NAN;
}
