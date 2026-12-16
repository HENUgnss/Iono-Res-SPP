/*------------------------------------------------------------------------------
 * rtcm_min.c : minimal RTCM3 input (init/free/input_rtcm3) from RTKLIB rtcm.c
 *              RTCM2 and encoding paths are omitted because this app does not use them.
 *-----------------------------------------------------------------------------*/
#include <string.h>
#include "ionospp_gnss.h"

extern int decode_rtcm3(rtcm_t *rtcm);
extern void free_rtcm(rtcm_t *rtcm);
extern unsigned int getbitu(const unsigned char *buff, int pos, int len);
extern unsigned int rtk_crc24q(const unsigned char *buff, int len);

#define RTCM3PREAMB 0xD3

extern int init_rtcm(rtcm_t *rtcm)
{
    gtime_t time0 = {0};
    obsd_t data0 = {{0}};
    eph_t eph0 = {0, -1, -1};
    geph_t geph0 = {0, -1};
    ssr_t ssr0;
    int i, j;

    memset(&ssr0, 0, sizeof(ssr0));
    trace(3, "init_rtcm:\n");

    rtcm->staid = rtcm->stah = rtcm->seqno = rtcm->outtype = 0;
    rtcm->time = rtcm->time_s = time0;
    rtcm->sta.name[0] = rtcm->sta.marker[0] = '\0';
    rtcm->sta.antdes[0] = rtcm->sta.antsno[0] = '\0';
    rtcm->sta.rectype[0] = rtcm->sta.recver[0] = rtcm->sta.recsno[0] = '\0';
    rtcm->sta.antsetup = rtcm->sta.itrf = rtcm->sta.deltype = 0;
    for (i = 0; i < 3; i++) {
        rtcm->sta.pos[i] = rtcm->sta.del[i] = 0.0;
    }
    rtcm->sta.hgt = 0.0;
    rtcm->dgps = NULL;
    for (i = 0; i < MAXSAT; i++) {
        rtcm->ssr[i] = ssr0;
    }
    rtcm->msg[0] = rtcm->msgtype[0] = rtcm->opt[0] = '\0';
    for (i = 0; i < 6; i++) rtcm->msmtype[i][0] = '\0';
    rtcm->obsflag = rtcm->ephsat = 0;
    for (i = 0; i < MAXSAT; i++)
        for (j = 0; j < NFREQ + NEXOBS; j++) {
            rtcm->cp[i][j] = 0.0;
            rtcm->lock[i][j] = rtcm->loss[i][j] = 0;
            rtcm->lltime[i][j] = time0;
        }
    rtcm->nbyte = rtcm->nbit = rtcm->len = 0;
    rtcm->word = 0;
    for (i = 0; i < 100; i++) rtcm->nmsg2[i] = 0;
    for (i = 0; i < 300; i++) rtcm->nmsg3[i] = 0;

    rtcm->obs.data = NULL;
    rtcm->nav.eph = NULL;
    rtcm->nav.geph = NULL;

    if (!(rtcm->obs.data = (obsd_t *)malloc(sizeof(obsd_t) * MAXOBS)) ||
        !(rtcm->nav.eph = (eph_t *)malloc(sizeof(eph_t) * MAXSAT)) ||
        !(rtcm->nav.geph = (geph_t *)malloc(sizeof(geph_t) * MAXPRNGLO))) {
        free_rtcm(rtcm);
        return 0;
    }
    rtcm->obs.n = 0;
    rtcm->nav.n = MAXSAT;
    rtcm->nav.ng = MAXPRNGLO;
    for (i = 0; i < MAXOBS; i++) rtcm->obs.data[i] = data0;
    for (i = 0; i < MAXSAT; i++) rtcm->nav.eph[i] = eph0;
    for (i = 0; i < MAXPRNGLO; i++) rtcm->nav.geph[i] = geph0;
    return 1;
}

extern void free_rtcm(rtcm_t *rtcm)
{
    trace(3, "free_rtcm:\n");
    free(rtcm->obs.data);
    rtcm->obs.data = NULL;
    rtcm->obs.n = 0;
    free(rtcm->nav.eph);
    rtcm->nav.eph = NULL;
    rtcm->nav.n = 0;
    free(rtcm->nav.geph);
    rtcm->nav.geph = NULL;
    rtcm->nav.ng = 0;
}

extern int input_rtcm3(rtcm_t *rtcm, unsigned char data)
{
    trace(5, "input_rtcm3: data=%02x\n", data);

    if (rtcm->nbyte == 0) {
        if (data != RTCM3PREAMB) return 0;
        rtcm->buff[rtcm->nbyte++] = data;
        return 0;
    }
    rtcm->buff[rtcm->nbyte++] = data;

    if (rtcm->nbyte == 3) {
        rtcm->len = getbitu(rtcm->buff, 14, 10) + 3;
    }
    if (rtcm->nbyte < 3 || rtcm->nbyte < rtcm->len + 3) return 0;
    rtcm->nbyte = 0;

    if (rtk_crc24q(rtcm->buff, rtcm->len) != getbitu(rtcm->buff, rtcm->len * 8, 24)) {
        trace(2, "rtcm3 parity error: len=%d\n", rtcm->len);
        return 0;
    }
    return decode_rtcm3(rtcm);
}
