#ifndef IONOSPP_ANDROID_LNAV_H
#define IONOSPP_ANDROID_LNAV_H

#ifdef __cplusplus
extern "C" {
#endif

int ionospp_android_publish_lnav_ephemeris(int constellation, int svid, int week,
    int iode, int iodc, int ura, int health, int code, int flag, const double fields[23]);
int ionospp_android_publish_lnav_ionosphere(int constellation, int svid, int region,
    int week, double tow, const double values[8]);

#ifdef __cplusplus
}
#endif
#endif
