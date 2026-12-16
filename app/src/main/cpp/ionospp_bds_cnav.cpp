/* Android BeiDou B1C CNAV1 and B2a CNAV2 navigation decoder. */
#include <math.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "ionospp_gnss.h"
#include "ionospp_android_nav.h"
#include "ionospp_bdgim_pool.h"
#include "ionospp_bds_cnav.h"
#include "ionospp_bds_d1d2.h"

#define BDS_TYPE_CNAV1 1283
#define BDS_TYPE_CNAV2 1284
#define BDS_STATUS_PASSED 1
#define BDS_STATUS_REBUILT 2
#define BDS_CNAV_MAX_AGE_NS 120000000000LL
#define BDS_CNAV2_PAIR_SOW 12.0

typedef struct {
    int valid;
    unsigned char data[36];
    int issue;
    int week;
    int sow;
    long long elapsed_ns;
} cnav2_part_t;

typedef struct {
    int sf1_valid;
    int sf1_soh;
    long long sf1_ns;
    int cnav1_time_valid;
    int cnav1_week;
    int cnav1_how;
    long long cnav1_time_ns;
    int cnav1_time_soh,cnav1_time_soh_valid;
    int cnav1_health_valid;
    int cnav1_hs;
    int cnav1_flags;
    long long cnav1_health_ns,cached_cnav1_ns;
    eph_t cached_cnav1,cached_cnav2;
    unsigned int cnav1_bad;
    double cnav1_bdgim[9];
    int cnav1_bdgim_valid;
    long long cnav1_bdgim_ns;
    cnav2_part_t mt10[2];
    cnav2_part_t mt11[2];
    cnav2_part_t mt30[2];
    int last_cnav1_valid;
    int last_cnav1_iode;
    int last_cnav1_iodc;
    double last_cnav1_toes;
    int last_cnav2_valid;
    int last_cnav2_iode;
    int last_cnav2_iodc;
    double last_cnav2_toes;
} cnav_sat_state_t;

typedef struct {
    unsigned long long total, cnav1, cnav2;
    unsigned long long status_unknown, status_passed, status_rebuilt;
    unsigned long long bad_length, bad_submessage, crc_fail, prn_mismatch;
    unsigned long long metadata_mismatch, unsupported_page, unsupported_mt;
    unsigned long long issue_mismatch, stale_assembly, duplicate;
    unsigned long long cnav1_sf[4], cnav2_mt10, cnav2_mt11, cnav2_mt30;
    unsigned long long cnav1_eph_updates, cnav2_eph_updates;
    unsigned long long cnav1_bdgim_updates, cnav2_bdgim_updates;
    int last_svid, last_type, last_iode, last_iodc, last_week;
    double last_toes;
} cnav_stats_t;

static pthread_mutex_t g_cnav_mu = PTHREAD_MUTEX_INITIALIZER;
static cnav_sat_state_t g_sat[MAXPRNCMP + 1];
static cnav_stats_t g_stats;

static uint64_t getu64(const unsigned char *data, int pos, int len)
{
    uint64_t value = 0;
    int i;
    for (i = 0; i < len; i++) {
        value = (value << 1) | ((uint64_t)((data[(pos + i) >> 3] >>
                 (7 - ((pos + i) & 7))) & 1U));
    }
    return value;
}

static int64_t gets64(const unsigned char *data, int pos, int len)
{
    uint64_t value = getu64(data, pos, len);
    if (len > 0 && len < 64 && (value & (UINT64_C(1) << (len - 1)))) {
        value |= (~UINT64_C(0)) << len;
    }
    return (int64_t)value;
}

static int crc24q_ok(const unsigned char *data, int data_bits)
{
    unsigned int expected = (unsigned int)getu64(data, data_bits, 24);
    return rtk_crc24q(data, data_bits / 8) == expected;
}

static int adjusted_week(int week, double sec, double reference_sec)
{
    if (sec > reference_sec + 302400.0) return week - 1;
    if (sec < reference_sec - 302400.0) return week + 1;
    return week;
}

static double wrapped_sow_diff(double a, double b)
{
    double d = fabs(a - b);
    return d > 302400.0 ? 604800.0 - d : d;
}

static double orbit_reference_a(int orbit_type)
{
    return orbit_type == BDS_ORBIT_MEO ? 27906100.0 : 42162200.0;
}

static int decode_ephemeris_i(const unsigned char *data, int pos, eph_t *eph,
                              double *toe_bdt)
{
    int sat_type;
    double delta_a;
    *toe_bdt = (double)getu64(data, pos, 11) * 300.0;
    sat_type = (int)getu64(data, pos + 11, 2);
    if (sat_type < BDS_ORBIT_GEO || sat_type > BDS_ORBIT_MEO) return 0;
    eph->orbit_type = sat_type;
    delta_a = ldexp((double)gets64(data, pos + 13, 26), -9);
    eph->A = orbit_reference_a(sat_type) + delta_a;
    eph->Adot = ldexp((double)gets64(data, pos + 39, 25), -21);
    eph->deln = ldexp((double)gets64(data, pos + 64, 17), -44) * PI;
    eph->ndot = ldexp((double)gets64(data, pos + 81, 23), -57) * PI;
    eph->M0 = ldexp((double)gets64(data, pos + 104, 33), -32) * PI;
    eph->e = ldexp((double)getu64(data, pos + 137, 33), -34);
    eph->omg = ldexp((double)gets64(data, pos + 170, 33), -32) * PI;
    return eph->A > 2.0E7 && eph->A < 5.0E7 && eph->e >= 0.0 && eph->e < 1.0;
}

static void decode_ephemeris_ii(const unsigned char *data, int pos, eph_t *eph)
{
    eph->OMG0 = ldexp((double)gets64(data, pos, 33), -32) * PI;
    eph->i0 = ldexp((double)gets64(data, pos + 33, 33), -32) * PI;
    eph->OMGd = ldexp((double)gets64(data, pos + 66, 19), -44) * PI;
    eph->idot = ldexp((double)gets64(data, pos + 85, 15), -44) * PI;
    eph->cis = ldexp((double)gets64(data, pos + 100, 16), -30);
    eph->cic = ldexp((double)gets64(data, pos + 116, 16), -30);
    eph->crs = ldexp((double)gets64(data, pos + 132, 24), -8);
    eph->crc = ldexp((double)gets64(data, pos + 156, 24), -8);
    eph->cus = ldexp((double)gets64(data, pos + 180, 21), -30);
    eph->cuc = ldexp((double)gets64(data, pos + 201, 21), -30);
}

static void decode_clock(const unsigned char *data, int pos, eph_t *eph,
                         double *toc_bdt)
{
    *toc_bdt = (double)getu64(data, pos, 11) * 300.0;
    eph->f0 = ldexp((double)gets64(data, pos + 11, 25), -34);
    eph->f1 = ldexp((double)gets64(data, pos + 36, 22), -50);
    eph->f2 = ldexp((double)gets64(data, pos + 58, 11), -66);
}

static void decode_bdgim(const unsigned char *data, int pos, double params[9])
{
    params[0] = ldexp((double)getu64(data, pos, 10), -3);
    params[1] = ldexp((double)gets64(data, pos + 10, 8), -3);
    params[2] = ldexp((double)getu64(data, pos + 18, 8), -3);
    params[3] = ldexp((double)getu64(data, pos + 26, 8), -3);
    params[4] = -ldexp((double)getu64(data, pos + 34, 8), -3);
    params[5] = ldexp((double)gets64(data, pos + 42, 8), -3);
    params[6] = ldexp((double)gets64(data, pos + 50, 8), -3);
    params[7] = ldexp((double)gets64(data, pos + 58, 8), -3);
    params[8] = ldexp((double)gets64(data, pos + 66, 8), -3);
}

static gtime_t cnav1_source_time(const cnav_sat_state_t *state)
{
    double sow;
    if (!state->cnav1_time_valid||llabs(state->cnav1_time_ns-state->cnav1_bdgim_ns)>BDS_CNAV_MAX_AGE_NS)
        return (gtime_t){0};
    sow = state->cnav1_how * 3600.0;
    if (state->cnav1_time_soh_valid) {
        /* Freeze SOH with the SF2 hour context; a subsequent next-hour SF1
         * must not be combined with a previous-hour HOW. */
        sow += state->cnav1_time_soh * 18.0;
    }
    return bdt2gpst(bdt2time(state->cnav1_week, sow));
}

static int publish_cnav1_bdgim(int svid, cnav_sat_state_t *state)
{
    gtime_t source_time;
    if (!state->cnav1_bdgim_valid || !state->cnav1_time_valid) return 0;
    source_time = cnav1_source_time(state);
    if (!ionospp_bdgim_pool_update_ex(state->cnav1_bdgim, source_time,
            BDS_IONO_SOURCE_ANDROID_CNAV1, svid, state->cnav1_bdgim_ns,1)) return 0;
    g_stats.cnav1_bdgim_updates++;
    return IONOSPP_BDS_FEED_ION_UPDATED;
}

static int decode_cnav1_sf2(int svid, const unsigned char *data,
                            long long elapsed_ns, cnav_sat_state_t *state)
{
    eph_t eph;
    double toe_bdt, toc_bdt, reference_sow;
    int week, toe_week, toc_week;
    int result = 0;
    memset(&eph, 0, sizeof(eph));
    week = (int)getu64(data, 0, 13);
    int how=(int)getu64(data,13,8);
    if(how>167||(state->cnav1_time_valid&&
       (elapsed_ns<state->cnav1_time_ns||timediff(bdt2time(week,how*3600.0),
         bdt2time(state->cnav1_week,state->cnav1_how*3600.0))<0))){g_stats.stale_assembly++;return 0;}
    state->cnav1_week = week;state->cnav1_how=how;state->cnav1_time_ns=elapsed_ns;
    state->cnav1_time_soh_valid=state->sf1_valid&&elapsed_ns>=state->sf1_ns&&elapsed_ns-state->sf1_ns<=18000000000LL;
    state->cnav1_time_soh=state->sf1_soh;
    state->cnav1_time_valid = 1;
    eph.iodc = (int)getu64(data, 21, 10);
    eph.iode = (int)getu64(data, 31, 8);
    if (eph.iode != (eph.iodc & 0xFF)) {
        g_stats.issue_mismatch++;
        return publish_cnav1_bdgim(svid, state);
    }
    if (!decode_ephemeris_i(data, 39, &eph, &toe_bdt)) return 0;
    decode_ephemeris_ii(data, 242, &eph);
    decode_clock(data, 464, &eph, &toc_bdt);
    eph.tgd[1] = ldexp((double)gets64(data, 533, 12), -34);
    eph.isc[0] = ldexp((double)gets64(data, 545, 12), -34);
    eph.tgd[0] = ldexp((double)gets64(data, 557, 12), -34);
    eph.bias_valid = BDS_BIAS_TGD_B1CP | BDS_BIAS_TGD_B2AP | BDS_BIAS_ISC_B1CD;
    eph.sat = satno(SYS_CMP, svid);
    eph.week = week;
    eph.toes = toe_bdt;
    eph.flag = BDS_NAV_TYPE_CNAV1;
    eph.code = BDS_NAV_TYPE_CNAV1;
    eph.sva = 15;
    if (state->cnav1_health_valid && elapsed_ns>=state->cnav1_health_ns&&
        elapsed_ns-state->cnav1_health_ns<=BDS_CNAV_MAX_AGE_NS) {
        eph.svh = state->cnav1_hs != 0;
        eph.signal_bad = state->cnav1_bad;
        eph.signal_bad_known = BDS_SIGNAL_B1C;
        eph.modern_flags=state->cnav1_flags;eph.modern_flags_valid=1;
    }
    reference_sow = state->cnav1_how * 3600.0;
    if (state->sf1_valid && llabs(elapsed_ns - state->sf1_ns) <= BDS_CNAV_MAX_AGE_NS)
        reference_sow += state->sf1_soh * 18.0;
    toe_week = adjusted_week(week, toe_bdt, reference_sow);
    toc_week = adjusted_week(week, toc_bdt, reference_sow);
    eph.ttr = bdt2gpst(bdt2time(week, reference_sow));
    eph.toe = bdt2gpst(bdt2time(toe_week, toe_bdt));
    eph.toc = bdt2gpst(bdt2time(toc_week, toc_bdt));
    if (state->last_cnav1_valid && state->last_cnav1_iode == eph.iode &&
        state->last_cnav1_iodc == eph.iodc && fabs(state->last_cnav1_toes - eph.toes) < 0.5&&
        state->cached_cnav1.svh==eph.svh&&state->cached_cnav1.signal_bad==eph.signal_bad&&
        state->cached_cnav1.signal_bad_known==eph.signal_bad_known&&
        state->cached_cnav1.tgd[0]==eph.tgd[0]&&state->cached_cnav1.tgd[1]==eph.tgd[1]&&
        state->cached_cnav1.isc[0]==eph.isc[0]) {
        g_stats.duplicate++;
    } else if (ionospp_android_nav_add_bds_eph(&eph, BDS_NAV_TYPE_CNAV1)) {
        state->last_cnav1_valid = 1;
        state->last_cnav1_iode = eph.iode;
        state->last_cnav1_iodc = eph.iodc;
        state->last_cnav1_toes = eph.toes;
        g_stats.cnav1_eph_updates++;
        g_stats.last_svid = svid;
        g_stats.last_type = BDS_NAV_TYPE_CNAV1;
        g_stats.last_iode = eph.iode;
        g_stats.last_iodc = eph.iodc;
        g_stats.last_week = week;
        g_stats.last_toes = eph.toes;
        result |= IONOSPP_BDS_FEED_EPH_UPDATED;
    }
    state->cached_cnav1=eph;state->cached_cnav1_ns=elapsed_ns;
    result |= publish_cnav1_bdgim(svid, state);
    return result;
}

static int decode_cnav1_page1(int svid, const unsigned char *data,
                              long long elapsed_ns, cnav_sat_state_t *state)
{
    int dif_b1c = (int)getu64(data, 8, 1);
    int sif_b1c = (int)getu64(data, 9, 1);
    state->cnav1_hs = (int)getu64(data, 6, 2);
    state->cnav1_bad = (dif_b1c || sif_b1c) ? BDS_SIGNAL_B1C : 0U;
    state->cnav1_health_valid = 1;
    state->cnav1_health_ns=elapsed_ns;state->cnav1_flags=(int)getu64(data,8,3);
    decode_bdgim(data, 42, state->cnav1_bdgim);
    state->cnav1_bdgim_valid = 1;
    state->cnav1_bdgim_ns = elapsed_ns;
    {
        int result=publish_cnav1_bdgim(svid,state);
        if(state->last_cnav1_valid&&elapsed_ns>=state->cached_cnav1_ns&&
           elapsed_ns-state->cached_cnav1_ns<=BDS_CNAV_MAX_AGE_NS) {
            eph_t e=state->cached_cnav1;e.svh=state->cnav1_hs!=0;e.signal_bad=state->cnav1_bad;
            e.signal_bad_known=BDS_SIGNAL_B1C;e.modern_flags=state->cnav1_flags;e.modern_flags_valid=1;
            if(ionospp_android_nav_add_bds_eph(&e,BDS_NAV_TYPE_CNAV1)) {
                state->cached_cnav1=e;g_stats.cnav1_eph_updates++;result|=IONOSPP_BDS_FEED_EPH_UPDATED;
            }
        }
        return result;
    }
}

static cnav2_part_t *part_slot(cnav2_part_t parts[2], int issue,
                               long long elapsed_ns)
{
    int i, oldest = 0;
    for (i = 0; i < 2; i++) {
        if (parts[i].valid && issue >= 0 && parts[i].issue == issue) return &parts[i];
        if (!parts[i].valid) return &parts[i];
        if (parts[i].elapsed_ns < parts[oldest].elapsed_ns) oldest = i;
    }
    (void)elapsed_ns;
    return &parts[oldest];
}

static void store_part(cnav2_part_t parts[2], const unsigned char *data,
                       int issue, int week, int sow, long long elapsed_ns)
{
    cnav2_part_t *part = part_slot(parts, issue, elapsed_ns);
    memset(part, 0, sizeof(*part));
    part->valid = 1;
    memcpy(part->data, data, 36);
    part->issue = issue;
    part->week = week;
    part->sow = sow;
    part->elapsed_ns = elapsed_ns;
}

static int cnav2_bad_mask(const unsigned char *data, int b2a_pos, int b1c_pos)
{
    int bad_b2a = (int)getu64(data, b2a_pos, 1) || (int)getu64(data, b2a_pos + 1, 1);
    int bad_b1c = (int)getu64(data, b1c_pos, 1) || (int)getu64(data, b1c_pos + 1, 1);
    return (bad_b1c ? BDS_SIGNAL_B1C : 0) | (bad_b2a ? BDS_SIGNAL_B2A : 0);
}

static int try_publish_cnav2(int svid, cnav_sat_state_t *state)
{
    int a, b, c, result = 0;
    for (a = 0; a < 2; a++) {
        cnav2_part_t *p10 = &state->mt10[a];
        cnav2_part_t *p11 = NULL, *p30 = NULL;
        double best11 = 1E99, best30 = 1E99;
        if (!p10->valid) continue;
        for (b = 0; b < 2; b++) {
            double d;
            if (!state->mt11[b].valid) continue;
            d = wrapped_sow_diff(p10->sow, state->mt11[b].sow);
            if (d <= BDS_CNAV2_PAIR_SOW && d < best11) {
                p11 = &state->mt11[b];
                best11 = d;
            }
        }
        for (c = 0; c < 2; c++) {
            double d;
            if (!state->mt30[c].valid ||
                (state->mt30[c].issue & 0xFF) != p10->issue) continue;
            d = fabs((double)(p10->elapsed_ns - state->mt30[c].elapsed_ns));
            if (d <= (double)BDS_CNAV_MAX_AGE_NS && d < best30&&
                wrapped_sow_diff(p10->sow,state->mt30[c].sow)<=120.0) {
                p30 = &state->mt30[c];
                best30 = d;
            }
        }
        if (p30) {
            double params[9];
            int source_week = adjusted_week(p10->week, p30->sow, p10->sow);
            gtime_t source_time = bdt2gpst(bdt2time(source_week, p30->sow));
            decode_bdgim(p30->data, 145, params);
            if (ionospp_bdgim_pool_update(params, source_time,
                    BDS_IONO_SOURCE_ANDROID_CNAV2, svid, p30->elapsed_ns)) {
                g_stats.cnav2_bdgim_updates++;
                result |= IONOSPP_BDS_FEED_ION_UPDATED;
            }
        }
        if (p11 && p30) {
            eph_t eph;
            double toe_bdt, toc_bdt, reference_sow = p10->sow;
            int toe_week, toc_week;
            memset(&eph, 0, sizeof(eph));
            eph.iode = p10->issue;
            eph.iodc = p30->issue;
            if (eph.iode != (eph.iodc & 0xFF)) {
                g_stats.issue_mismatch++;
                continue;
            }
            if (!decode_ephemeris_i(p10->data, 61, &eph, &toe_bdt)) continue;
            decode_ephemeris_ii(p11->data, 42, &eph);
            decode_clock(p30->data, 42, &eph, &toc_bdt);
            eph.tgd[1] = ldexp((double)gets64(p30->data, 121, 12), -34);
            eph.isc[1] = ldexp((double)gets64(p30->data, 133, 12), -34);
            eph.tgd[0] = ldexp((double)gets64(p30->data, 219, 12), -34);
            eph.bias_valid = BDS_BIAS_TGD_B1CP | BDS_BIAS_TGD_B2AP | BDS_BIAS_ISC_B2AD;
            eph.signal_bad = (unsigned int)(cnav2_bad_mask(p10->data, 43, 50) |
                             cnav2_bad_mask(p11->data, 32, 39) |
                             cnav2_bad_mask(p30->data, 32, 39));
            eph.signal_bad_known = BDS_SIGNAL_B1C | BDS_SIGNAL_B2A;
            eph.modern_flags=((getu64(p10->data,43,3)|getu64(p11->data,32,3)|getu64(p30->data,32,3))<<3)|
                (getu64(p10->data,50,3)|getu64(p11->data,39,3)|getu64(p30->data,39,3));
            eph.modern_flags_valid=1;
            eph.svh = (int)getu64(p30->data, 30, 2) != 0;
            eph.sva = 15;
            eph.sat = satno(SYS_CMP, svid);
            eph.week = p10->week;
            eph.toes = toe_bdt;
            eph.flag = BDS_NAV_TYPE_CNAV2;
            eph.code = BDS_NAV_TYPE_CNAV2;
            toe_week = adjusted_week(p10->week, toe_bdt, reference_sow);
            toc_week = adjusted_week(p10->week, toc_bdt, reference_sow);
            eph.ttr = bdt2gpst(bdt2time(p10->week, reference_sow));
            eph.toe = bdt2gpst(bdt2time(toe_week, toe_bdt));
            eph.toc = bdt2gpst(bdt2time(toc_week, toc_bdt));
            if (state->last_cnav2_valid && state->last_cnav2_iode == eph.iode &&
                state->last_cnav2_iodc == eph.iodc && fabs(state->last_cnav2_toes - eph.toes) < 0.5&&
                state->cached_cnav2.svh==eph.svh&&state->cached_cnav2.signal_bad==eph.signal_bad&&
                state->cached_cnav2.tgd[0]==eph.tgd[0]&&state->cached_cnav2.tgd[1]==eph.tgd[1]&&
                state->cached_cnav2.isc[1]==eph.isc[1]) {
                g_stats.duplicate++;
            } else if (ionospp_android_nav_add_bds_eph(&eph, BDS_NAV_TYPE_CNAV2)) {
                state->last_cnav2_valid = 1;
                state->last_cnav2_iode = eph.iode;
                state->last_cnav2_iodc = eph.iodc;
                state->last_cnav2_toes = eph.toes;
                g_stats.cnav2_eph_updates++;
                g_stats.last_svid = svid;
                g_stats.last_type = BDS_NAV_TYPE_CNAV2;
                g_stats.last_iode = eph.iode;
                g_stats.last_iodc = eph.iodc;
                g_stats.last_week = eph.week;
                g_stats.last_toes = eph.toes;
                result |= IONOSPP_BDS_FEED_EPH_UPDATED;
            }
            state->cached_cnav2=eph;
        }
    }
    return result;
}

static int feed_cnav1(int svid, int status, int message_id, int submessage_id,
                      const unsigned char *data, int data_len, long long elapsed_ns)
{
    cnav_sat_state_t *state = &g_sat[svid];
    int result = IONOSPP_BDS_FEED_ACCEPTED | IONOSPP_BDS_FEED_CNAV1;
    if (submessage_id < 1 || submessage_id > 3) {
        g_stats.bad_submessage++;
        return 0;
    }
    if ((submessage_id == 1 && data_len != 2) ||
        (submessage_id == 2 && data_len != 75) ||
        (submessage_id == 3 && data_len != 33)) {
        g_stats.bad_length++;
        return 0;
    }
    g_stats.cnav1_sf[submessage_id]++;
    if (submessage_id == 1) {
        int payload_prn;
        if (status != BDS_STATUS_PASSED && status != BDS_STATUS_REBUILT) return 0;
        payload_prn = (int)getu64(data, 0, 6);
        if (payload_prn != svid) {
            g_stats.prn_mismatch++;
            return 0;
        }
        state->sf1_valid = 1;
        state->sf1_soh = (int)getu64(data, 6, 8);
        if(state->sf1_soh>199){state->sf1_valid=0;g_stats.bad_submessage++;return 0;}
        state->sf1_ns = elapsed_ns;
    } else if (submessage_id == 2) {
        if (!crc24q_ok(data, 576)) {
            g_stats.crc_fail++;
            return 0;
        }
        result |= decode_cnav1_sf2(svid, data, elapsed_ns, state);
    } else {
        int page_id;
        if (!crc24q_ok(data, 240)) {
            g_stats.crc_fail++;
            return 0;
        }
        page_id = (int)getu64(data, 0, 6);
        if (message_id >= 0 && message_id != page_id) g_stats.metadata_mismatch++;
        if (page_id == 1) result |= decode_cnav1_page1(svid, data, elapsed_ns, state);
        else g_stats.unsupported_page++;
    }
    return result;
}

static int feed_cnav2(int svid, int message_id, int submessage_id,
                      const unsigned char *data, int data_len, long long elapsed_ns)
{
    cnav_sat_state_t *state = &g_sat[svid];
    int payload_prn, mt, sow, issue = -1, week = -1;
    int result = IONOSPP_BDS_FEED_ACCEPTED | IONOSPP_BDS_FEED_CNAV2;
    if (data_len != 36) {
        g_stats.bad_length++;
        return 0;
    }
    if (!crc24q_ok(data, 264)) {
        g_stats.crc_fail++;
        return 0;
    }
    payload_prn = (int)getu64(data, 0, 6);
    mt = (int)getu64(data, 6, 6);
    sow = (int)getu64(data, 12, 18) * 3;
    if (payload_prn != svid) {
        g_stats.prn_mismatch++;
        return 0;
    }
    if (submessage_id >= 0 && submessage_id != mt) g_stats.metadata_mismatch++;
    (void)message_id;
    if (mt == 10) {
        week = (int)getu64(data, 30, 13);
        issue = (int)getu64(data, 53, 8);
        store_part(state->mt10, data, issue, week, sow, elapsed_ns);
        g_stats.cnav2_mt10++;
    } else if (mt == 11) {
        store_part(state->mt11, data, -1, -1, sow, elapsed_ns);
        g_stats.cnav2_mt11++;
    } else if (mt == 30) {
        issue = (int)getu64(data, 111, 10);
        store_part(state->mt30, data, issue, -1, sow, elapsed_ns);
        g_stats.cnav2_mt30++;
    } else {
        g_stats.unsupported_mt++;
        return result;
    }
    result |= try_publish_cnav2(svid, state);
    return result;
}

int ionospp_bds_cnav_feed(int svid, int type, int status, int message_id,
                          int submessage_id, const unsigned char *data,
                          int data_len, long long elapsed_realtime_ns)
{
    int result;
    pthread_mutex_lock(&g_cnav_mu);
    g_stats.total++;
    if (status == 0) g_stats.status_unknown++;
    else if (status == BDS_STATUS_PASSED) g_stats.status_passed++;
    else if (status == BDS_STATUS_REBUILT) g_stats.status_rebuilt++;
    if (!data || svid < 1 || svid > MAXPRNCMP) {
        g_stats.bad_length++;
        pthread_mutex_unlock(&g_cnav_mu);
        return 0;
    }
    if (type == BDS_TYPE_CNAV1) {
        g_stats.cnav1++;
        result = feed_cnav1(svid, status, message_id, submessage_id,
                            data, data_len, elapsed_realtime_ns);
    } else if (type == BDS_TYPE_CNAV2) {
        g_stats.cnav2++;
        result = feed_cnav2(svid, message_id, submessage_id,
                            data, data_len, elapsed_realtime_ns);
    } else {
        result = 0;
    }
    pthread_mutex_unlock(&g_cnav_mu);
    return result;
}

void ionospp_bds_cnav_get_summary(char *out, int out_len)
{
    if (!out || out_len <= 0) return;
    pthread_mutex_lock(&g_cnav_mu);
    snprintf(out, (size_t)out_len,
             "bds_cnav=total=%llu,cnav1=%llu,cnav2=%llu,sf1=%llu,sf2=%llu,sf3=%llu,mt10=%llu,mt11=%llu,mt30=%llu,crc_fail=%llu,prn_mismatch=%llu,metadata_mismatch=%llu,issue_mismatch=%llu,unsupported_page=%llu,unsupported_mt=%llu,duplicates=%llu,cnav1_eph_updates=%llu,cnav2_eph_updates=%llu,cnav1_bdgim_updates=%llu,cnav2_bdgim_updates=%llu,last_svid=%d,last_type=%d,last_iode=%d,last_iodc=%d,last_week=%d,last_toes=%.0f",
             g_stats.total, g_stats.cnav1, g_stats.cnav2,
             g_stats.cnav1_sf[1], g_stats.cnav1_sf[2], g_stats.cnav1_sf[3],
             g_stats.cnav2_mt10, g_stats.cnav2_mt11, g_stats.cnav2_mt30,
             g_stats.crc_fail, g_stats.prn_mismatch, g_stats.metadata_mismatch,
             g_stats.issue_mismatch, g_stats.unsupported_page, g_stats.unsupported_mt,
             g_stats.duplicate, g_stats.cnav1_eph_updates, g_stats.cnav2_eph_updates,
             g_stats.cnav1_bdgim_updates, g_stats.cnav2_bdgim_updates,
             g_stats.last_svid, g_stats.last_type, g_stats.last_iode,
             g_stats.last_iodc, g_stats.last_week, g_stats.last_toes);
    pthread_mutex_unlock(&g_cnav_mu);
}
