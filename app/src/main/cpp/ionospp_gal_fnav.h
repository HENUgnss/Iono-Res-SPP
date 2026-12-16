#ifndef IONOSPP_GAL_FNAV_H
#define IONOSPP_GAL_FNAV_H

#ifdef __cplusplus
extern "C" {
#endif
int ionospp_gal_fnav_feed(int svid,int status,int mid,int sid,
    const unsigned char *data,int len,long long elapsed);
#ifdef __cplusplus
}
#endif
#endif
