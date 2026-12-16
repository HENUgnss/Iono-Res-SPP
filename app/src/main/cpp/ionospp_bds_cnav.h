#ifndef IONOSPP_BDS_CNAV_H
#define IONOSPP_BDS_CNAV_H

#ifdef __cplusplus
extern "C" {
#endif

int ionospp_bds_cnav_feed(int svid, int type, int status, int message_id,
                          int submessage_id, const unsigned char *data,
                          int data_len, long long elapsed_realtime_ns);
void ionospp_bds_cnav_get_summary(char *out, int out_len);

#ifdef __cplusplus
}
#endif
#endif
