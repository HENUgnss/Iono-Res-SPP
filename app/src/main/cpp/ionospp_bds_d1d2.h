#ifndef IONOSPP_BDS_D1D2_H
#define IONOSPP_BDS_D1D2_H

#ifdef __cplusplus
extern "C" {
#endif

#define IONOSPP_BDS_FEED_ACCEPTED    0x01
#define IONOSPP_BDS_FEED_EPH_UPDATED 0x02
#define IONOSPP_BDS_FEED_ION_UPDATED 0x04
#define IONOSPP_BDS_FEED_D1          0x08
#define IONOSPP_BDS_FEED_D2          0x10
#define IONOSPP_BDS_FEED_CNAV1       0x20
#define IONOSPP_BDS_FEED_CNAV2       0x40

int ionospp_bds_d1d2_feed(int svid, int type, int status, int message_id,
                          int submessage_id, const unsigned char *data,
                          int data_len, long long elapsed_realtime_ns);
void ionospp_bds_d1d2_get_summary(char *out, int out_len);
int ionospp_bds_d1d2_feed_with_profile(int svid,int type,int status,int message_id,
        int submessage_id,const unsigned char *data,int data_len,long long elapsed,int mtk_compat);

/* Android bridge serializes publication with the active positioning engine. */
int ionospp_android_feed_bds(int svid, int type, int status, int message_id, int submessage_id,
        const unsigned char *data, int length, long long elapsed, int mtk_compat);

#ifdef __cplusplus
}
#endif
#endif
