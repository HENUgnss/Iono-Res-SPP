#ifndef IONOSPP_ANDROID_NAV_CLOCK_H
#define IONOSPP_ANDROID_NAV_CLOCK_H

#ifdef __cplusplus
extern "C" {
#endif

int ionospp_android_update_glonass_context(int week, double tow, const int *svids,
    const double *frequencies, int count, long long elapsed);
int ionospp_android_feed_sbas_reception(int prn, int status, int type,
    const unsigned char *data, int length, int week, double tow,
    long long elapsed, unsigned long long sequence, double uncertainty);

#ifdef __cplusplus
}
#endif
#endif
