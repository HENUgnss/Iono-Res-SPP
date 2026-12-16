/*------------------------------------------------------------------------------
 * ionospp_bds_d1d2.c : Android BeiDou B1I D1/D2 navigation decoder
 *
 * Android reports ten big-endian 30-bit words in forty bytes. Xiaomi D2
 * messages use 0x4BADC0DE in the reserved final five words, so only the first
 * five words are required for D2 subframe-1 pages.
 *-----------------------------------------------------------------------------*/
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "ionospp_gnss.h"
#include "ionospp_android_nav.h"
#include "ionospp_bds_d1d2.h"

#define BDS_TYPE_D1 1281
#define BDS_TYPE_D2 1282
#define BDS_MAX_SVID 63
#define BDS_PREAMBLE 0x712U
#define BDS_POISON_WORD 0x0BADC0DEU
#define BDS_ASSEMBLY_MAX_AGE_NS 120000000000LL
#define BDS_P2_66 1.355252715606881E-20

typedef struct {
    unsigned char d1[3][38];
    long long d1_ns[3];
    unsigned int d1_mask;
    unsigned char d2[10][38];
    long long d2_ns[10];
    unsigned int d2_mask;
    int last_d1_valid;
    int last_d1_iode;
    int last_d1_iodc;
    double last_d1_toes;
    int last_d2_valid;
    int last_d2_iode;
    int last_d2_iodc;
    double last_d2_toes;
    int d2_reported_as_d1;
    eph_t last_d1,last_d2;
} bds_sat_state_t;

typedef struct {
    unsigned long long total, d1, d2;
    unsigned long long effective_d1, effective_d2, d2_to_d1;
    unsigned long long status_unknown, status_passed, status_rebuilt;
    unsigned long long bad_length, poison_reject, preamble_reject;
    unsigned long long metadata_mismatch, other_subframe;
    unsigned long long d1_sf[6], d2_page[11];
    unsigned long long d1_complete, d2_complete, duplicate, decode_reject;
    unsigned long long d1_eph_updates, d2_eph_updates;
    unsigned long long d1_ion_updates, d2_ion_updates;
    int last_svid, last_type, last_iode, last_iodc, last_week;
    double last_toes;
} bds_stats_t;

static pthread_mutex_t g_bds_mu = PTHREAD_MUTEX_INITIALIZER;
static bds_sat_state_t g_sat[BDS_MAX_SVID + 1];
static bds_stats_t g_stats;

static unsigned int getbitu2_local(const unsigned char *buff, int p1, int l1,
                                   int p2, int l2)
{
    return (getbitu(buff, p1, l1) << l2) + getbitu(buff, p2, l2);
}

static int getbits2_local(const unsigned char *buff, int p1, int l1,
                          int p2, int l2)
{
    int width=l1+l2;unsigned int raw;
    if(l1<=0||l2<=0||width>32)return 0;
    raw=getbitu2_local(buff,p1,l1,p2,l2);
    return (int)((int64_t)raw-((raw&(1U<<(width-1)))?(1LL<<width):0));
}

static unsigned int getbitu3_local(const unsigned char *buff, int p1, int l1,
                                   int p2, int l2, int p3, int l3)
{
    return (getbitu(buff, p1, l1) << (l2 + l3)) +
           (getbitu(buff, p2, l2) << l3) + getbitu(buff, p3, l3);
}

static int getbits3_local(const unsigned char *buff, int p1, int l1,
                          int p2, int l2, int p3, int l3)
{
    int width=l1+l2+l3;unsigned int raw;
    if(l1<=0||l2<=0||l3<=0||width>32)return 0;
    raw=getbitu3_local(buff,p1,l1,p2,l2,p3,l3);
    return (int)((int64_t)raw-((raw&(1U<<(width-1)))?(1LL<<width):0));
}

static unsigned int merge_two_u(unsigned int a, unsigned int b, int n)
{
    return (a << n) + b;
}

static int merge_two_s(int a, unsigned int b, int n)
{
    if(n<0||n>31)return 0;
    return (int)((int64_t)a*(1LL<<n)+b);
}

static unsigned int read_word_be(const unsigned char *p)
{
    return (((unsigned int)p[0] << 24) | ((unsigned int)p[1] << 16) |
            ((unsigned int)p[2] << 8) | (unsigned int)p[3]) & 0x3FFFFFFFU;
}

static int pack_android_words(const unsigned char *data, int data_len,
                              int required_words, unsigned char packed[38])
{
    int i;
    if (!data || data_len != 40) return 0;
    memset(packed, 0, 38);
    for (i = 0; i < 10; i++) {
        unsigned int word = read_word_be(data + i * 4);
        if (i < required_words && word == BDS_POISON_WORD) return -1;
        if (word == BDS_POISON_WORD) word = 0;
        setbitu(packed, i * 30, 30, word);
    }
    return 1;
}

static int assembly_fresh(const long long *times, int count,
                          unsigned int required_mask)
{
    long long min_ns = 0, max_ns = 0;
    int i;
    for (i = 0; i < count; i++) {
        if (!(required_mask & (1U << i)) || times[i] <= 0) continue;
        if (!min_ns || times[i] < min_ns) min_ns = times[i];
        if (times[i] > max_ns) max_ns = times[i];
    }
    return min_ns > 0 && max_ns - min_ns <= BDS_ASSEMBLY_MAX_AGE_NS;
}

static int decode_d1_ephemeris(const unsigned char *buff, eph_t *eph)
{
    double toc_bds, sqrt_a;
    unsigned int toe1, toe2, sow1, sow2, sow3;
    int i, frn1, frn2, frn3;

    memset(eph, 0, sizeof(*eph));
    i = 8 * 38 * 0;
    frn1 = (int)getbitu(buff, i + 15, 3);
    sow1 = getbitu2_local(buff, i + 18, 8, i + 30, 12);
    eph->svh = (int)getbitu(buff, i + 42, 1);
    eph->iodc = (int)getbitu(buff, i + 43, 5);
    eph->sva = (int)getbitu(buff, i + 48, 4);
    eph->week = (int)getbitu(buff, i + 60, 13);
    toc_bds = getbitu2_local(buff, i + 73, 9, i + 90, 8) * 8.0;
    eph->tgd[0] = getbits(buff, i + 98, 10) * 0.1E-9;
    eph->tgd[1] = getbits2_local(buff, i + 108, 4, i + 120, 6) * 0.1E-9;
    eph->bias_valid |= BDS_BIAS_TGD_B1I | BDS_BIAS_TGD_B2I;
    eph->f2 = getbits(buff, i + 214, 11) * BDS_P2_66;
    eph->f0 = getbits2_local(buff, i + 225, 7, i + 240, 17) * P2_33;
    eph->f1 = getbits2_local(buff, i + 257, 5, i + 270, 17) * P2_50;
    eph->iode = (int)getbitu(buff, i + 287, 5);

    i = 8 * 38 * 1;
    frn2 = (int)getbitu(buff, i + 15, 3);
    sow2 = getbitu2_local(buff, i + 18, 8, i + 30, 12);
    eph->deln = getbits2_local(buff, i + 42, 10, i + 60, 6) * P2_43 * SC2RAD;
    eph->cuc = getbits2_local(buff, i + 66, 16, i + 90, 2) * P2_31;
    eph->M0 = getbits2_local(buff, i + 92, 20, i + 120, 12) * P2_31 * SC2RAD;
    eph->e = getbitu2_local(buff, i + 132, 10, i + 150, 22) * P2_33;
    eph->cus = getbits(buff, i + 180, 18) * P2_31;
    eph->crc = getbits2_local(buff, i + 198, 4, i + 210, 14) * P2_6;
    eph->crs = getbits2_local(buff, i + 224, 8, i + 240, 10) * P2_6;
    sqrt_a = getbitu2_local(buff, i + 250, 12, i + 270, 20) * P2_19;
    toe1 = getbitu(buff, i + 290, 2);
    eph->A = sqrt_a * sqrt_a;

    i = 8 * 38 * 2;
    frn3 = (int)getbitu(buff, i + 15, 3);
    sow3 = getbitu2_local(buff, i + 18, 8, i + 30, 12);
    toe2 = getbitu2_local(buff, i + 42, 10, i + 60, 5);
    eph->i0 = getbits2_local(buff, i + 65, 17, i + 90, 15) * P2_31 * SC2RAD;
    eph->cic = getbits2_local(buff, i + 105, 7, i + 120, 11) * P2_31;
    eph->OMGd = getbits2_local(buff, i + 131, 11, i + 150, 13) * P2_43 * SC2RAD;
    eph->cis = getbits2_local(buff, i + 163, 9, i + 180, 9) * P2_31;
    eph->idot = getbits2_local(buff, i + 189, 13, i + 210, 1) * P2_43 * SC2RAD;
    eph->OMG0 = getbits2_local(buff, i + 211, 21, i + 240, 11) * P2_31 * SC2RAD;
    eph->omg = getbits2_local(buff, i + 251, 11, i + 270, 21) * P2_31 * SC2RAD;
    eph->toes = merge_two_u(toe1, toe2, 15) * 8.0;

    if (frn1 != 1 || frn2 != 2 || frn3 != 3 ||
        sow1>=604800||sow2 != (sow1 + 6)%604800 || sow3 != (sow2 + 6)%604800 ||
        toc_bds != eph->toes || eph->week <= 0 ||
        sqrt_a < 5000.0 || sqrt_a > 6000.0 || eph->e >= 1.0) return 0;

    eph->ttr = bdt2gpst(bdt2time(eph->week, sow1));
    if (eph->toes > sow1 + 302400.0) eph->week--;
    else if (eph->toes < sow1 - 302400.0) eph->week++;
    eph->toe = bdt2gpst(bdt2time(eph->week, eph->toes));
    eph->toc = bdt2gpst(bdt2time(eph->week, toc_bds));
    eph->flag = 1; /* BeiDou D1. */
    return 1;
}

static int decode_d2_ephemeris(const unsigned char *buff, eph_t *eph)
{
    double toc_bds, sqrt_a;
    unsigned int f1p4, cucp5, ep6, cicp7, i0p8, omgdp9, omgp10;
    unsigned int sow1, sow3, sow4, sow5, sow6, sow7, sow8, sow9, sow10;
    int i, f1p3, cucp4, ep5, cicp6, i0p7, omgdp8, omgp9;
    int pgn1, pgn3, pgn4, pgn5, pgn6, pgn7, pgn8, pgn9, pgn10;

    memset(eph, 0, sizeof(*eph));
    i = 8 * 38 * 0;
    pgn1 = (int)getbitu(buff, i + 42, 4);
    sow1 = getbitu2_local(buff, i + 18, 8, i + 30, 12);
    eph->svh = (int)getbitu(buff, i + 46, 1);
    eph->iodc = (int)getbitu(buff, i + 47, 5);
    eph->sva = (int)getbitu(buff, i + 60, 4);
    eph->week = (int)getbitu(buff, i + 64, 13);
    toc_bds = getbitu2_local(buff, i + 77, 5, i + 90, 12) * 8.0;
    eph->tgd[0] = getbits(buff, i + 102, 10) * 0.1E-9;
    eph->tgd[1] = getbits(buff, i + 120, 10) * 0.1E-9;
    eph->bias_valid |= BDS_BIAS_TGD_B1I | BDS_BIAS_TGD_B2I;

    i = 8 * 38 * 2;
    pgn3 = (int)getbitu(buff, i + 42, 4);
    sow3 = getbitu2_local(buff, i + 18, 8, i + 30, 12);
    eph->f0 = getbits2_local(buff, i + 100, 12, i + 120, 12) * P2_33;
    f1p3 = getbits(buff, i + 132, 4);

    i = 8 * 38 * 3;
    pgn4 = (int)getbitu(buff, i + 42, 4);
    sow4 = getbitu2_local(buff, i + 18, 8, i + 30, 12);
    f1p4 = getbitu2_local(buff, i + 46, 6, i + 60, 12);
    eph->f2 = getbits2_local(buff, i + 72, 10, i + 90, 1) * BDS_P2_66;
    eph->iode = (int)getbitu(buff, i + 91, 5);
    eph->deln = getbits(buff, i + 96, 16) * P2_43 * SC2RAD;
    cucp4 = getbits(buff, i + 120, 14);

    i = 8 * 38 * 4;
    pgn5 = (int)getbitu(buff, i + 42, 4);
    sow5 = getbitu2_local(buff, i + 18, 8, i + 30, 12);
    cucp5 = getbitu(buff, i + 46, 4);
    eph->M0 = getbits3_local(buff, i + 50, 2, i + 60, 22, i + 90, 8) * P2_31 * SC2RAD;
    eph->cus = getbits2_local(buff, i + 98, 14, i + 120, 4) * P2_31;
    ep5 = getbits(buff, i + 124, 10);

    i = 8 * 38 * 5;
    pgn6 = (int)getbitu(buff, i + 42, 4);
    sow6 = getbitu2_local(buff, i + 18, 8, i + 30, 12);
    ep6 = getbitu2_local(buff, i + 46, 6, i + 60, 16);
    sqrt_a = getbitu3_local(buff, i + 76, 6, i + 90, 22, i + 120, 4) * P2_19;
    cicp6 = getbits(buff, i + 124, 10);
    eph->A = sqrt_a * sqrt_a;

    i = 8 * 38 * 6;
    pgn7 = (int)getbitu(buff, i + 42, 4);
    sow7 = getbitu2_local(buff, i + 18, 8, i + 30, 12);
    cicp7 = getbitu2_local(buff, i + 46, 6, i + 60, 2);
    eph->cis = getbits(buff, i + 62, 18) * P2_31;
    eph->toes = getbitu2_local(buff, i + 80, 2, i + 90, 15) * 8.0;
    i0p7 = getbits2_local(buff, i + 105, 7, i + 120, 14);

    i = 8 * 38 * 7;
    pgn8 = (int)getbitu(buff, i + 42, 4);
    sow8 = getbitu2_local(buff, i + 18, 8, i + 30, 12);
    i0p8 = getbitu2_local(buff, i + 46, 6, i + 60, 5);
    eph->crc = getbits2_local(buff, i + 65, 17, i + 90, 1) * P2_6;
    eph->crs = getbits(buff, i + 91, 18) * P2_6;
    omgdp8 = getbits2_local(buff, i + 109, 3, i + 120, 16);

    i = 8 * 38 * 8;
    pgn9 = (int)getbitu(buff, i + 42, 4);
    sow9 = getbitu2_local(buff, i + 18, 8, i + 30, 12);
    omgdp9 = getbitu(buff, i + 46, 5);
    eph->OMG0 = getbits3_local(buff, i + 51, 1, i + 60, 22, i + 90, 9) * P2_31 * SC2RAD;
    omgp9 = getbits2_local(buff, i + 99, 13, i + 120, 14);

    i = 8 * 38 * 9;
    pgn10 = (int)getbitu(buff, i + 42, 4);
    sow10 = getbitu2_local(buff, i + 18, 8, i + 30, 12);
    omgp10 = getbitu(buff, i + 46, 5);
    eph->idot = getbits2_local(buff, i + 51, 1, i + 60, 13) * P2_43 * SC2RAD;

    if (pgn1 != 1 || pgn3 != 3 || pgn4 != 4 || pgn5 != 5 ||
        pgn6 != 6 || pgn7 != 7 || pgn8 != 8 || pgn9 != 9 || pgn10 != 10 ||
        sow1>=604800||sow3 != (sow1 + 6)%604800 || sow4 != (sow3 + 3)%604800 || sow5 != (sow4 + 3)%604800 ||
        sow6 != (sow5 + 3)%604800 || sow7 != (sow6 + 3)%604800 || sow8 != (sow7 + 3)%604800 ||
        sow9 != (sow8 + 3)%604800 || sow10 != (sow9 + 3)%604800 || toc_bds != eph->toes ||
        eph->week <= 0 || sqrt_a < 5000.0 || sqrt_a > 7000.0) return 0;

    eph->f1 = merge_two_s(f1p3, f1p4, 18) * P2_50;
    eph->cuc = merge_two_s(cucp4, cucp5, 4) * P2_31;
    eph->e = merge_two_s(ep5, ep6, 22) * P2_33;
    eph->cic = merge_two_s(cicp6, cicp7, 8) * P2_31;
    eph->i0 = merge_two_s(i0p7, i0p8, 11) * P2_31 * SC2RAD;
    eph->OMGd = merge_two_s(omgdp8, omgdp9, 5) * P2_43 * SC2RAD;
    eph->omg = merge_two_s(omgp9, omgp10, 5) * P2_31 * SC2RAD;
    if (eph->e < 0.0 || eph->e >= 1.0) return 0;

    eph->ttr = bdt2gpst(bdt2time(eph->week, sow1));
    if (eph->toes > sow1 + 302400.0) eph->week--;
    else if (eph->toes < sow1 - 302400.0) eph->week++;
    eph->toe = bdt2gpst(bdt2time(eph->week, eph->toes));
    eph->toc = bdt2gpst(bdt2time(eph->week, toc_bds));
    eph->flag = 2; /* BeiDou D2. */
    return 1;
}

static int decode_d1_iono(const unsigned char *sf1, double ion[8],
                          gtime_t *source_time)
{
    int week = (int)getbitu(sf1, 60, 13);
    unsigned int sow = getbitu2_local(sf1, 18, 8, 30, 12);
    if (week <= 0 || sow >= 604800U) return 0;
    ion[0] = getbits(sf1, 126, 8) * P2_30;
    ion[1] = getbits(sf1, 134, 8) * P2_27;
    ion[2] = getbits(sf1, 150, 8) * P2_24;
    ion[3] = getbits(sf1, 158, 8) * P2_24;
    ion[4] = getbits2_local(sf1, 166, 6, 180, 2) * 2048.0;
    ion[5] = getbits(sf1, 182, 8) * 16384.0;
    ion[6] = getbits(sf1, 190, 8) * 65536.0;
    ion[7] = getbits2_local(sf1, 198, 4, 210, 4) * 65536.0;
    *source_time = bdt2gpst(bdt2time(week, sow));
    return 1;
}

static int decode_d2_iono(const unsigned char *page2,
                          const unsigned char *page1, double ion[8],
                          gtime_t *source_time)
{
    int week;
    unsigned int sow;
    if (!page1 || getbitu(page1, 42, 4) != 1) return 0;
    week = (int)getbitu(page1, 64, 13);
    sow = getbitu2_local(page2, 18, 8, 30, 12);
    if (week <= 0 || sow >= 604800U) return 0;
    ion[0] = getbits2_local(page2, 46, 6, 60, 2) * P2_30;
    ion[1] = getbits(page2, 62, 8) * P2_27;
    ion[2] = getbits(page2, 70, 8) * P2_24;
    ion[3] = getbits2_local(page2, 78, 4, 90, 4) * P2_24;
    ion[4] = getbits(page2, 94, 8) * 2048.0;
    ion[5] = getbits(page2, 102, 8) * 16384.0;
    ion[6] = getbits2_local(page2, 110, 2, 120, 6) * 65536.0;
    ion[7] = getbits(page2, 126, 8) * 65536.0;
    *source_time = bdt2gpst(bdt2time(week, sow));
    return 1;
}

static int same_ephemeris_update(const eph_t *a,const eph_t *b) {
    return a->week==b->week&&a->iode==b->iode&&a->iodc==b->iodc&&a->toes==b->toes&&
        fabs(timediff(a->toc,b->toc))<.5&&a->svh==b->svh&&a->sva==b->sva&&
        a->bias_valid==b->bias_valid&&a->tgd[0]==b->tgd[0]&&a->tgd[1]==b->tgd[1];
}
static int emit_d1(int svid, bds_sat_state_t *sat)
{
    unsigned char all[38 * 3];
    eph_t eph;
    if ((sat->d1_mask & 0x7U) != 0x7U ||
        !assembly_fresh(sat->d1_ns, 3, 0x7U)) return 0;
    memcpy(all, sat->d1[0], 38);
    memcpy(all + 38, sat->d1[1], 38);
    memcpy(all + 76, sat->d1[2], 38);
    g_stats.d1_complete++;
    if (!decode_d1_ephemeris(all, &eph)) {
        g_stats.decode_reject++;
        return 0;
    }
    eph.sat = satno(SYS_CMP, svid);
    if (!eph.sat) return 0;
    if (sat->last_d1_valid && same_ephemeris_update(&sat->last_d1,&eph)) {
        g_stats.duplicate++;
        return 0;
    }
    if (!ionospp_android_nav_add_bds_eph(&eph, BDS_NAV_TYPE_D1)) {
        g_stats.decode_reject++;
        return 0;
    }
    sat->last_d1_valid = 1;
    sat->last_d1_iode = eph.iode;
    sat->last_d1_iodc = eph.iodc;
    sat->last_d1_toes = eph.toes;
    sat->last_d1=eph;
    g_stats.d1_eph_updates++;
    g_stats.last_svid = svid;
    g_stats.last_type = BDS_NAV_TYPE_D1;
    g_stats.last_iode = eph.iode;
    g_stats.last_iodc = eph.iodc;
    g_stats.last_week = eph.week;
    g_stats.last_toes = eph.toes;
    return IONOSPP_BDS_FEED_EPH_UPDATED;
}

static int emit_d2(int svid, bds_sat_state_t *sat)
{
    unsigned char all[38 * 10];
    const unsigned int required = 0x3FDU; /* pages 1,3..10 */
    eph_t eph;
    int i;
    if ((sat->d2_mask & required) != required ||
        !assembly_fresh(sat->d2_ns, 10, required)) return 0;
    for (i = 0; i < 10; i++) memcpy(all + 38 * i, sat->d2[i], 38);
    g_stats.d2_complete++;
    if (!decode_d2_ephemeris(all, &eph)) {
        g_stats.decode_reject++;
        return 0;
    }
    eph.sat = satno(SYS_CMP, svid);
    if (!eph.sat) return 0;
    if (sat->last_d2_valid && same_ephemeris_update(&sat->last_d2,&eph)) {
        g_stats.duplicate++;
        return 0;
    }
    if (!ionospp_android_nav_add_bds_eph(&eph, BDS_NAV_TYPE_D2)) {
        g_stats.decode_reject++;
        return 0;
    }
    sat->last_d2_valid = 1;
    sat->last_d2_iode = eph.iode;
    sat->last_d2_iodc = eph.iodc;
    sat->last_d2_toes = eph.toes;
    sat->last_d2=eph;
    g_stats.d2_eph_updates++;
    g_stats.last_svid = svid;
    g_stats.last_type = BDS_NAV_TYPE_D2;
    g_stats.last_iode = eph.iode;
    g_stats.last_iodc = eph.iodc;
    g_stats.last_week = eph.week;
    g_stats.last_toes = eph.toes;
    return IONOSPP_BDS_FEED_EPH_UPDATED;
}

int ionospp_bds_d1d2_feed_with_profile(int svid, int type, int status, int message_id,
                          int submessage_id, const unsigned char *data,
                          int data_len, long long elapsed_realtime_ns,int mtk_compat)
{
    unsigned char packed[38];
    bds_sat_state_t *sat;
    double ion[8];
    gtime_t ion_time = {0};
    int pack_status, frame_id, page, result, effective_type;

    pthread_mutex_lock(&g_bds_mu);
    g_stats.total++;
    if (type == BDS_TYPE_D1) g_stats.d1++;
    else if (type == BDS_TYPE_D2) g_stats.d2++;
    if (status == 1) g_stats.status_passed++;
    else if (status == 2) g_stats.status_rebuilt++;
    else g_stats.status_unknown++;

    if (!data || data_len != 40 || svid < 1 || svid > BDS_MAX_SVID ||
        (type != BDS_TYPE_D1 && type != BDS_TYPE_D2) ||
        (status != 1 && status != 2)) {
        g_stats.bad_length++;
        pthread_mutex_unlock(&g_bds_mu);
        return 0;
    }
    pack_status = pack_android_words(data, data_len, type == BDS_TYPE_D2 ? 5 : 10, packed);
    if (pack_status < 0) {
        g_stats.poison_reject++;
        pthread_mutex_unlock(&g_bds_mu);
        return 0;
    }
    if (!pack_status || getbitu(packed, 0, 11) != BDS_PREAMBLE) {
        g_stats.preamble_reject++;
        pthread_mutex_unlock(&g_bds_mu);
        return 0;
    }
    frame_id = (int)getbitu(packed, 15, 3);
    if (submessage_id >= 1 && submessage_id <= 5 && submessage_id != frame_id) {
        g_stats.metadata_mismatch++;
    }
    if (frame_id < 1 || frame_id > 5) {
        g_stats.preamble_reject++;
        pthread_mutex_unlock(&g_bds_mu);
        return 0;
    }

    sat = &g_sat[svid];
    effective_type = type;
    /*
     * Some Android GNSS HALs (observed on Redmi K60E/MediaTek) report every
     * legacy BeiDou message as TYPE_BDS_D2.  Reclassify only a D1-shaped
     * payload with absent messageId: D1 SF2..5 identify themselves by the
     * frame id, while SF1 has unavailable messageId and submessageId=1.
     * Once established, retain the decision for subsequent SF1 messages.
     */
    if (mtk_compat && type == BDS_TYPE_D2 && message_id <= 0 &&
        (sat->d2_reported_as_d1 || frame_id != 1 ||
         (message_id <= 0 && submessage_id == 1))) {
        sat->d2_reported_as_d1 = 1;
        effective_type = BDS_TYPE_D1;
        pack_status = pack_android_words(data, data_len, 10, packed);
        if (pack_status <= 0) {
            if (pack_status < 0) g_stats.poison_reject++;
            else g_stats.bad_length++;
            pthread_mutex_unlock(&g_bds_mu);
            return 0;
        }
        g_stats.d2_to_d1++;
    }
    if (effective_type == BDS_TYPE_D1) g_stats.effective_d1++;
    else g_stats.effective_d2++;

    result = IONOSPP_BDS_FEED_ACCEPTED |
             (effective_type == BDS_TYPE_D1 ? IONOSPP_BDS_FEED_D1 : IONOSPP_BDS_FEED_D2);
    if (effective_type == BDS_TYPE_D1) {
        g_stats.d1_sf[frame_id]++;
        if (frame_id <= 3) {
            memcpy(sat->d1[frame_id - 1], packed, 38);
            sat->d1_ns[frame_id - 1] = elapsed_realtime_ns;
            sat->d1_mask |= 1U << (frame_id - 1);
            if (frame_id == 1 && decode_d1_iono(packed, ion, &ion_time) &&
                ionospp_android_nav_set_bds_ion(ion, ion_time, BDS_IONO_SOURCE_ANDROID_D1, svid)) {
                g_stats.d1_ion_updates++;
                result |= IONOSPP_BDS_FEED_ION_UPDATED;
            }
            result |= emit_d1(svid, sat);
        }
    }
    else {
        if (frame_id != 1) {
            g_stats.other_subframe++;
            pthread_mutex_unlock(&g_bds_mu);
            return result;
        }
        page = (int)getbitu(packed, 42, 4);
        if (page < 1 || page > 10) {
            g_stats.preamble_reject++;
            pthread_mutex_unlock(&g_bds_mu);
            return 0;
        }
        g_stats.d2_page[page]++;
        memcpy(sat->d2[page - 1], packed, 38);
        sat->d2_ns[page - 1] = elapsed_realtime_ns;
        sat->d2_mask |= 1U << (page - 1);
        if (page == 2 && (sat->d2_mask & 1U) &&
            decode_d2_iono(packed, sat->d2[0], ion, &ion_time) &&
            ionospp_android_nav_set_bds_ion(ion, ion_time, BDS_IONO_SOURCE_ANDROID_D2, svid)) {
            g_stats.d2_ion_updates++;
            result |= IONOSPP_BDS_FEED_ION_UPDATED;
        }
        result |= emit_d2(svid, sat);
    }
    pthread_mutex_unlock(&g_bds_mu);
    return result;
}

int ionospp_bds_d1d2_feed(int svid,int type,int status,int mid,int sid,
        const unsigned char *data,int len,long long elapsed) {
    return ionospp_bds_d1d2_feed_with_profile(svid,type,status,mid,sid,data,len,elapsed,0);
}

void ionospp_bds_d1d2_get_summary(char *out, int out_len)
{
    if (!out || out_len <= 0) return;
    pthread_mutex_lock(&g_bds_mu);
    snprintf(out, (size_t)out_len,
             "bds_decoder=total=%llu,d1=%llu,d2=%llu,status_unknown=%llu,status_passed=%llu,"
             "effective_d1=%llu,effective_d2=%llu,d2_to_d1=%llu,"
             "status_rebuilt=%llu,bad_len=%llu,poison_reject=%llu,preamble_reject=%llu,"
             "metadata_mismatch=%llu,other_sf=%llu,d1_sf1=%llu,d1_sf2=%llu,d1_sf3=%llu,"
             "d2_p1=%llu,d2_p2=%llu,d2_p3=%llu,d2_p4=%llu,d2_p5=%llu,d2_p6=%llu,"
             "d2_p7=%llu,d2_p8=%llu,d2_p9=%llu,d2_p10=%llu,d1_complete=%llu,d2_complete=%llu,"
             "duplicate=%llu,decode_reject=%llu,d1_eph_updates=%llu,d2_eph_updates=%llu,"
             "d1_iono_updates=%llu,d2_iono_updates=%llu,last=C%02d/type%d/iode%d/iodc%d/week%d/toe%.0f",
             g_stats.total, g_stats.d1, g_stats.d2, g_stats.status_unknown,
             g_stats.status_passed, g_stats.effective_d1, g_stats.effective_d2,
             g_stats.d2_to_d1, g_stats.status_rebuilt, g_stats.bad_length,
             g_stats.poison_reject, g_stats.preamble_reject, g_stats.metadata_mismatch,
             g_stats.other_subframe, g_stats.d1_sf[1], g_stats.d1_sf[2], g_stats.d1_sf[3],
             g_stats.d2_page[1], g_stats.d2_page[2], g_stats.d2_page[3],
             g_stats.d2_page[4], g_stats.d2_page[5], g_stats.d2_page[6],
             g_stats.d2_page[7], g_stats.d2_page[8], g_stats.d2_page[9],
             g_stats.d2_page[10], g_stats.d1_complete, g_stats.d2_complete,
             g_stats.duplicate, g_stats.decode_reject, g_stats.d1_eph_updates,
             g_stats.d2_eph_updates, g_stats.d1_ion_updates, g_stats.d2_ion_updates,
             g_stats.last_svid, g_stats.last_type, g_stats.last_iode,
             g_stats.last_iodc, g_stats.last_week, g_stats.last_toes);
    pthread_mutex_unlock(&g_bds_mu);
}
