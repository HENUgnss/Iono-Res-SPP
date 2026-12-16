#ifndef IONOSPP_GLO_L1CA_H
#define IONOSPP_GLO_L1CA_H

#ifdef __cplusplus
extern "C" {
#endif

#define IONOSPP_GLO_FEED_ACCEPTED        0x01
#define IONOSPP_GLO_FEED_EPH_UPDATED     0x02
#define IONOSPP_GLO_FEED_LAYOUT_STANDARD 0x04
#define IONOSPP_GLO_FEED_LAYOUT_LEGACY   0x08
#define IONOSPP_GLO_FEED_DUPLICATE       0x10
#define IONOSPP_GLO_FEED_WAIT_CONTEXT    0x20

int ionospp_glo_l1ca_feed(int svid, int status, int message_id,
                           int submessage_id, const unsigned char *data,
                           int data_len, long long elapsed_realtime_ns);

int ionospp_glo_l1ca_update_context(int gps_week, double gps_tow,
                                     const int *svids,
                                     const double *carrier_frequency_hz,
                                     int count,
                                     long long elapsed_realtime_ns);

void ionospp_glo_l1ca_reset(void);
void ionospp_glo_l1ca_get_summary(char *out, int out_len);

#ifdef __cplusplus
}
#endif
#endif
