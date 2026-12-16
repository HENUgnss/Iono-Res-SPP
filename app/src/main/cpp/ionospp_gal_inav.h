#ifndef IONOSPP_GAL_INAV_H
#define IONOSPP_GAL_INAV_H

#ifdef __cplusplus
extern "C" {
#endif

#define IONOSPP_GAL_FEED_ACCEPTED    0x01
#define IONOSPP_GAL_FEED_EPH_UPDATED 0x02
#define IONOSPP_GAL_FEED_ION_UPDATED 0x04
#define IONOSPP_GAL_FEED_LAYOUT_240  0x08

int ionospp_gal_inav_feed(int svid, int status, int message_id,
                          int submessage_id, const unsigned char *data,
                          int data_len, long long elapsed_realtime_ns);
void ionospp_gal_inav_get_summary(char *out, int out_len);

#ifdef __cplusplus
}
#endif
#endif
