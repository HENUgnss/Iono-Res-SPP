/*------------------------------------------------------------------------------
 * ionospp_glo_l1ca.c : Android GLONASS L1 C/A navigation-message decoder
 *
 * Android specifies MSB-first 85 bits followed by three unused bits (Mi 8).
 * Some HALs (including the captured MTK payloads) prepend three pad bits.
 * Both layouts are independently validated
 * against the GLONASS Hamming code and the in-band string/slot identifiers.
 *-----------------------------------------------------------------------------*/
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ionospp_gnss.h"
#include "ionospp_android_nav.h"
#include "ionospp_glo_l1ca.h"

#define GLO_ANDROID_MAX_SVID 24
#define GLO_STRING_BYTES 11
#define GLO_FRAME_BYTES 40
#define GLO_FRAME_TIMEOUT_NS 12000000000LL
#define GLO_DUPLICATE_WINDOW_NS 1500000000LL
#define GLO_CONTEXT_MAX_AGE_NS 120000000000LL
#define GLO_CHANNEL_MAX_AGE_NS 300000000000LL
#define GLO_CHANNEL_RESIDUAL_HZ 100000.0

enum {
    GLO_LAYOUT_UNKNOWN = 0,
    GLO_LAYOUT_MTK_LEADING_PAD = 1,
    GLO_LAYOUT_API_MSB_ALIGNED = 2
};

enum {
    CAND_BAD_IDLE = 0x01,
    CAND_BAD_PADDING = 0x02,
    CAND_BAD_HAMMING = 0x04,
    CAND_BAD_STRING = 0x08,
    CAND_BAD_SLOT = 0x10
};

typedef struct {
    unsigned char strings[4][10];
    unsigned char complete[GLO_FRAME_BYTES];
    unsigned char last_payload[GLO_STRING_BYTES];
    int expected_string;
    int frame_message_id;
    int last_string;
    int complete_valid;
    int channel_valid;
    int channel;
    long long frame_start_ns;
    long long last_frame_ns;
    long long complete_ns;
    long long last_payload_ns;
    long long channel_ns;
} glo_sat_state_t;

static pthread_mutex_t g_glo_mu = PTHREAD_MUTEX_INITIALIZER;
static glo_sat_state_t g_sat[GLO_ANDROID_MAX_SVID + 1];
static gtime_t g_anchor_time;
static long long g_anchor_elapsed_ns;
static int g_anchor_valid;
static int g_layout_lock;
static int g_layout_candidate;
static int g_layout_confidence;
static int g_layout_failures;

static unsigned long long g_total;
static unsigned long long g_accepted;
static unsigned long long g_rejected;
static unsigned long long g_layout_standard;
static unsigned long long g_layout_legacy;
static unsigned long long g_layout_ambiguous;
static unsigned long long g_layout_relock;
static unsigned long long g_hamming_fail;
static unsigned long long g_string_mismatch;
static unsigned long long g_slot_mismatch;
static unsigned long long g_status_rebuilt;
static unsigned long long g_duplicate;
static unsigned long long g_out_of_order;
static unsigned long long g_timeout;
static unsigned long long g_frame_id_mismatch;
static unsigned long long g_complete;
static unsigned long long g_decode_reject;
static unsigned long long g_eph_updates;
static unsigned long long g_context_updates;
static unsigned long long g_context_missing;
static unsigned long long g_channel_updates;
static unsigned long long g_channel_reject;
static unsigned long long g_channel_conflict;
static unsigned long long g_channel_missing;
static int g_last_svid;
static int g_last_iode;
static int g_last_channel;

static int parity8(unsigned char v)
{
    v ^= (unsigned char)(v >> 4);
    v ^= (unsigned char)(v >> 2);
    v ^= (unsigned char)(v >> 1);
    return v & 1;
}

/* RTKLIB-compatible GLONASS Hamming validation (RTKLIB rcvraw.c). */
static int test_glostr_compat(const unsigned char *buff)
{
    static const unsigned char mask_hamming[8][11] = {
        {0x55,0x55,0x5A,0xAA,0xAA,0xAA,0xB5,0x55,0x6A,0xD8,0x08},
        {0x66,0x66,0x6C,0xCC,0xCC,0xCC,0xD9,0x99,0xB3,0x68,0x10},
        {0x87,0x87,0x8F,0x0F,0x0F,0x0F,0x1E,0x1E,0x3C,0x70,0x20},
        {0x07,0xF8,0x0F,0xF0,0x0F,0xF0,0x1F,0xE0,0x3F,0x80,0x40},
        {0xF8,0x00,0x0F,0xFF,0xF0,0x00,0x1F,0xFF,0xC0,0x00,0x80},
        {0x00,0x00,0x0F,0xFF,0xFF,0xFF,0xE0,0x00,0x00,0x01,0x00},
        {0xFF,0xFF,0xF0,0x00,0x00,0x00,0x00,0x00,0x00,0x02,0x00},
        {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xF8}
    };
    int i, j, n = 0, cs = 0;
    for (i = 0; i < 8; i++) {
        for (j = 0, cs = 0; j < 11; j++) {
            cs ^= parity8((unsigned char)(buff[j] & mask_hamming[i][j]));
        }
        if (cs) n++;
    }
    return n == 0 || (n == 2 && cs);
}

static double getbitg_local(const unsigned char *buff, int pos, int len)
{
    double value = getbitu(buff, pos + 1, len - 1);
    return getbitu(buff, pos, 1) ? -value : value;
}

static void normalize_standard(const unsigned char *src, unsigned char *dst)
{
    int i;
    memset(dst, 0, GLO_STRING_BYTES);
    for (i = 0; i < 85; i++) {
        int source_bit = i + 3;
        int bit = (src[source_bit / 8] >> (7 - source_bit % 8)) & 1;
        if (bit) dst[i / 8] |= (unsigned char)(1u << (7 - i % 8));
    }
}

static int validate_candidate(const unsigned char *buff, int svid,
                              int submessage_id, int *reason)
{
    int m, slot;
    int r = 0;
    if (getbitu(buff, 0, 1) != 0) r |= CAND_BAD_IDLE;
    if ((buff[10] & 0x07u) != 0) r |= CAND_BAD_PADDING;
    if (!test_glostr_compat(buff)) r |= CAND_BAD_HAMMING;
    m = (int)getbitu(buff, 1, 4);
    if (m < 1 || m > 15 || m != submessage_id) r |= CAND_BAD_STRING;
    if (m == 4) {
        slot = (int)getbitu(buff, 70, 5);
        if (slot != svid) r |= CAND_BAD_SLOT;
    }
    if (reason) *reason = r;
    return r == 0;
}

static int choose_layout(const unsigned char *data, int svid, int submessage_id,
                         unsigned char *normalized)
{
    unsigned char standard[GLO_STRING_BYTES];
    unsigned char legacy[GLO_STRING_BYTES];
    int standard_reason = 0, legacy_reason = 0;
    int standard_ok, legacy_ok, chosen = GLO_LAYOUT_UNKNOWN;

    normalize_standard(data, standard);
    memcpy(legacy, data, sizeof(legacy));
    standard_ok = validate_candidate(standard, svid, submessage_id, &standard_reason);
    legacy_ok = validate_candidate(legacy, svid, submessage_id, &legacy_reason);

    if (standard_ok && !legacy_ok) chosen = GLO_LAYOUT_MTK_LEADING_PAD;
    else if (!standard_ok && legacy_ok) chosen = GLO_LAYOUT_API_MSB_ALIGNED;
    else if (standard_ok && legacy_ok) {
        if (g_layout_lock == GLO_LAYOUT_MTK_LEADING_PAD ||
            g_layout_lock == GLO_LAYOUT_API_MSB_ALIGNED) {
            chosen = g_layout_lock;
        } else {
            g_layout_ambiguous++;
            return GLO_LAYOUT_UNKNOWN;
        }
    } else {
        if ((standard_reason & CAND_BAD_HAMMING) &&
            (legacy_reason & CAND_BAD_HAMMING)) g_hamming_fail++;
        else if ((standard_reason & CAND_BAD_SLOT) &&
                 (legacy_reason & CAND_BAD_SLOT)) g_slot_mismatch++;
        else g_string_mismatch++;
        return GLO_LAYOUT_UNKNOWN;
    }

    if (g_layout_lock == GLO_LAYOUT_UNKNOWN) {
        if (g_layout_candidate != chosen) {
            g_layout_candidate = chosen;
            g_layout_confidence = 1;
        } else if (g_layout_confidence < 100) {
            g_layout_confidence++;
        }
        if (g_layout_confidence >= 3) g_layout_lock = chosen;
    } else if (g_layout_lock == chosen) {
        if (g_layout_confidence < 100) g_layout_confidence++;
        g_layout_failures = 0;
    } else {
        g_layout_failures++;
        if (g_layout_failures >= 3) {
            g_layout_lock = chosen;
            g_layout_candidate = chosen;
            g_layout_confidence = 1;
            g_layout_failures = 0;
            g_layout_relock++;
        }
    }
    memcpy(normalized,
           chosen == GLO_LAYOUT_MTK_LEADING_PAD ? standard : legacy,
           GLO_STRING_BYTES);
    return chosen;
}

static void reset_frame(glo_sat_state_t *sat)
{
    memset(sat->strings, 0, sizeof(sat->strings));
    sat->expected_string = 0;
    sat->frame_message_id = -1;
    sat->frame_start_ns = 0;
    sat->last_frame_ns = 0;
}

/* Minimal RTKLIB decode_glostr port. geph->tof must contain a nearby GPST. */
static int decode_glostr_core(const unsigned char *buff, geph_t *geph)
{
    double tow, tod, tof, toe;
    int P, P1, P2, P3, P4, tk_h, tk_m, tk_s, tb, ln, NT, slot, M, week;
    int i = 1, frn1, frn2, frn3, frn4;

    frn1 = (int)getbitu(buff, i, 4); i += 4 + 2;
    P1 = (int)getbitu(buff, i, 2); i += 2;
    tk_h = (int)getbitu(buff, i, 5); i += 5;
    tk_m = (int)getbitu(buff, i, 6); i += 6;
    tk_s = (int)getbitu(buff, i, 1) * 30; i += 1;
    geph->vel[0] = getbitg_local(buff, i, 24) * P2_20 * 1E3; i += 24;
    geph->acc[0] = getbitg_local(buff, i, 5) * P2_30 * 1E3; i += 5;
    geph->pos[0] = getbitg_local(buff, i, 27) * P2_11 * 1E3; i += 27 + 4;

    frn2 = (int)getbitu(buff, i, 4); i += 4;
    /* ICD 5.1 section 4.4: Bn low two bits are not health bits. */
    geph->raw_bn=(int)getbitu(buff,i,3);
    geph->svh=geph->raw_bn>>2; i+=3;
    P2 = (int)getbitu(buff, i, 1); i += 1;
    tb = (int)getbitu(buff, i, 7); i += 7 + 5;
    geph->vel[1] = getbitg_local(buff, i, 24) * P2_20 * 1E3; i += 24;
    geph->acc[1] = getbitg_local(buff, i, 5) * P2_30 * 1E3; i += 5;
    geph->pos[1] = getbitg_local(buff, i, 27) * P2_11 * 1E3; i += 27 + 4;

    frn3 = (int)getbitu(buff, i, 4); i += 4;
    P3 = (int)getbitu(buff, i, 1); i += 1;
    geph->gamn = getbitg_local(buff, i, 11) * P2_40; i += 11 + 1;
    P = (int)getbitu(buff, i, 2); i += 2;
    ln = (int)getbitu(buff, i, 1); i += 1;
    geph->vel[2] = getbitg_local(buff, i, 24) * P2_20 * 1E3; i += 24;
    geph->acc[2] = getbitg_local(buff, i, 5) * P2_30 * 1E3; i += 5;
    geph->pos[2] = getbitg_local(buff, i, 27) * P2_11 * 1E3; i += 27 + 4;

    frn4 = (int)getbitu(buff, i, 4); i += 4;
    geph->taun = getbitg_local(buff, i, 22) * P2_30; i += 22;
    geph->dtaun = getbitg_local(buff, i, 5) * P2_30; i += 5;
    geph->age = (int)getbitu(buff, i, 5); i += 5 + 14;
    P4 = (int)getbitu(buff, i, 1); i += 1;
    geph->sva = (int)getbitu(buff, i, 4); i += 4 + 3;
    NT = (int)getbitu(buff, i, 11); i += 11;
    slot = (int)getbitu(buff, i, 5); i += 5;
    M = (int)getbitu(buff, i, 2);

    (void)P; (void)P1; (void)P2; (void)P3; (void)P4;
    /* l_n is an independent immediate unhealthy indication. */
    geph->raw_ln=ln;geph->raw_health_valid=1;
    geph->svh |= ln;
    (void)NT;
    geph->dtaun_valid=M==1;
    geph->sva_valid=M==1;
    if (frn1 != 1 || frn2 != 2 || frn3 != 3 || frn4 != 4 ||
        tk_h > 23 || tk_m > 59 || tb > 95) return 0;
    if (!(geph->sat = satno(SYS_GLO, slot))) return 0;

    geph->frq = 0;
    geph->iode = tb;
    tow = time2gpst(gpst2utc(geph->tof), &week);
    tod = fmod(tow, 86400.0);
    tow -= tod;
    tof = tk_h * 3600.0 + tk_m * 60.0 + tk_s - 10800.0;
    if (tof < tod - 43200.0) tof += 86400.0;
    else if (tof > tod + 43200.0) tof -= 86400.0;
    geph->tof = utc2gpst(gpst2time(week, tow + tof));
    toe = tb * 900.0 - 10800.0;
    if (toe < tod - 43200.0) toe += 86400.0;
    else if (toe > tod + 43200.0) toe -= 86400.0;
    geph->toe = utc2gpst(gpst2time(week, tow + toe));
    return 1;
}

static int channel_from_frequency(double frequency_hz, int *channel)
{
    double base, step, q, expected;
    int k;
    if (!isfinite(frequency_hz) || frequency_hz <= 0.0) return 0;
    if (frequency_hz >= 1.59E9 && frequency_hz <= 1.61E9) {
        base = 1602.0E6;
        step = 562.5E3;
    } else if (frequency_hz >= 1.24E9 && frequency_hz <= 1.25E9) {
        base = 1246.0E6;
        step = 437.5E3;
    } else return 0;
    q = (frequency_hz - base) / step;
    k = (int)round(q);
    expected = base + k * step;
    if (k < -7 || k > 6 || fabs(frequency_hz - expected) > GLO_CHANNEL_RESIDUAL_HZ) return 0;
    *channel = k;
    return 1;
}

/* -1: waiting for context, 0: rejected, 1: published. Caller holds g_glo_mu. */
static int publish_complete_locked(int svid, glo_sat_state_t *sat)
{
    geph_t geph;
    gtime_t message_time;
    double radius;
    long long dt_ns;
    if (!sat->complete_valid) return 0;
    if (!g_anchor_valid || g_anchor_elapsed_ns <= 0) {
        g_context_missing++;
        return -1;
    }
    dt_ns = sat->complete_ns - g_anchor_elapsed_ns;
    if (llabs(dt_ns) > GLO_CONTEXT_MAX_AGE_NS) {
        g_context_missing++;
        return -1;
    }
    if (!sat->channel_valid ||
        llabs(sat->complete_ns - sat->channel_ns) > GLO_CHANNEL_MAX_AGE_NS) {
        g_channel_missing++;
        return -1;
    }
    message_time = timeadd(g_anchor_time, (double)dt_ns * 1E-9);
    memset(&geph, 0, sizeof(geph));
    geph.tof = message_time;
    if (!decode_glostr_core(sat->complete, &geph) ||
        geph.sat != satno(SYS_GLO, svid) ||
        fabs(timediff(geph.toe, message_time)) > MAXDTOE_GLO) {
        g_decode_reject++;
        sat->complete_valid = 0;
        return 0;
    }
    radius = sqrt(geph.pos[0] * geph.pos[0] +
                  geph.pos[1] * geph.pos[1] +
                  geph.pos[2] * geph.pos[2]);
    if (!isfinite(radius) || radius < 1.5E7 || radius > 3.5E7) {
        g_decode_reject++;
        sat->complete_valid = 0;
        return 0;
    }
    geph.frq = sat->channel;
    if (!ionospp_android_nav_add_glo_geph(&geph)) {
        g_decode_reject++;
        sat->complete_valid = 0;
        return 0;
    }
    sat->complete_valid = 0;
    g_eph_updates++;
    g_last_svid = svid;
    g_last_iode = geph.iode;
    g_last_channel = geph.frq;
    return 1;
}

int ionospp_glo_l1ca_feed(int svid, int status, int message_id,
                           int submessage_id, const unsigned char *data,
                           int data_len, long long elapsed_realtime_ns)
{
    unsigned char normalized[GLO_STRING_BYTES];
    glo_sat_state_t *sat;
    int layout, result, publish_result = 0;

    pthread_mutex_lock(&g_glo_mu);
    g_total++;
    if (svid < 1 || svid > GLO_ANDROID_MAX_SVID ||
        status < 0 || status > 2 || submessage_id < 1 || submessage_id > 15 ||
        !data || data_len != GLO_STRING_BYTES || elapsed_realtime_ns <= 0) {
        g_rejected++;
        pthread_mutex_unlock(&g_glo_mu);
        return 0;
    }
    if (status == 2) g_status_rebuilt++;
    layout = choose_layout(data, svid, submessage_id, normalized);
    if (layout == GLO_LAYOUT_UNKNOWN) {
        g_rejected++;
        pthread_mutex_unlock(&g_glo_mu);
        return 0;
    }
    result = IONOSPP_GLO_FEED_ACCEPTED |
             (layout == GLO_LAYOUT_MTK_LEADING_PAD ?
              IONOSPP_GLO_FEED_LAYOUT_STANDARD : IONOSPP_GLO_FEED_LAYOUT_LEGACY);
    if (layout == GLO_LAYOUT_MTK_LEADING_PAD) g_layout_standard++;
    else g_layout_legacy++;
    g_accepted++;

    sat = &g_sat[svid];
    if (sat->last_string == submessage_id &&
        sat->last_payload_ns > 0 &&
        elapsed_realtime_ns >= sat->last_payload_ns &&
        elapsed_realtime_ns - sat->last_payload_ns <= GLO_DUPLICATE_WINDOW_NS &&
        memcmp(sat->last_payload, normalized, GLO_STRING_BYTES) == 0) {
        g_duplicate++;
        result |= IONOSPP_GLO_FEED_DUPLICATE;
        pthread_mutex_unlock(&g_glo_mu);
        return result;
    }
    memcpy(sat->last_payload, normalized, GLO_STRING_BYTES);
    sat->last_string = submessage_id;
    sat->last_payload_ns = elapsed_realtime_ns;

    if(submessage_id==5) {
        double time_parameters[4];
        time_parameters[0]=ldexp(getbits(normalized,16,32),-31);
        time_parameters[1]=ldexp(getbits(normalized,55,22),-30);
        time_parameters[2]=getbitu(normalized,49,5);time_parameters[3]=getbitu(normalized,5,11);
        if(time_parameters[2]>=1&&time_parameters[3]>=1&&time_parameters[3]<=1461&&
           ionospp_android_nav_set_time_parameters(SYS_GLO,time_parameters,(gtime_t){0}))result|=0x40;
    }
    if (submessage_id > 4) {
        pthread_mutex_unlock(&g_glo_mu);
        return result;
    }
    if (sat->expected_string > 0 && sat->last_frame_ns > 0 &&
        elapsed_realtime_ns - sat->last_frame_ns > GLO_FRAME_TIMEOUT_NS) {
        g_timeout++;
        reset_frame(sat);
    }
    if (submessage_id == 1) {
        reset_frame(sat);
        memcpy(sat->strings[0], normalized, 10);
        sat->expected_string = 2;
        sat->frame_message_id = message_id;
        sat->frame_start_ns = elapsed_realtime_ns;
        sat->last_frame_ns = elapsed_realtime_ns;
        pthread_mutex_unlock(&g_glo_mu);
        return result;
    }
    if (sat->expected_string != submessage_id || sat->frame_start_ns <= 0) {
        g_out_of_order++;
        reset_frame(sat);
        pthread_mutex_unlock(&g_glo_mu);
        return result;
    }
    if (sat->frame_message_id > 0 && message_id > 0 &&
        sat->frame_message_id != message_id) g_frame_id_mismatch++;
    memcpy(sat->strings[submessage_id - 1], normalized, 10);
    sat->last_frame_ns = elapsed_realtime_ns;
    sat->expected_string++;
    if (submessage_id == 4) {
        int i;
        for (i = 0; i < 4; i++) memcpy(sat->complete + i * 10, sat->strings[i], 10);
        sat->complete_ns = elapsed_realtime_ns;
        sat->complete_valid = 1;
        g_complete++;
        reset_frame(sat);
        publish_result = publish_complete_locked(svid, sat);
        if (publish_result > 0) result |= IONOSPP_GLO_FEED_EPH_UPDATED;
        else if (publish_result < 0) result |= IONOSPP_GLO_FEED_WAIT_CONTEXT;
    }
    pthread_mutex_unlock(&g_glo_mu);
    return result;
}

int ionospp_glo_l1ca_update_context(int gps_week, double gps_tow,
                                     const int *svids,
                                     const double *carrier_frequency_hz,
                                     int count,
                                     long long elapsed_realtime_ns)
{
    int i, updates = 0;
    pthread_mutex_lock(&g_glo_mu);
    if (gps_week <= 0 || !isfinite(gps_tow) || gps_tow < 0.0 ||
        gps_tow >= 604800.0 || elapsed_realtime_ns <= 0 || count < 0) {
        pthread_mutex_unlock(&g_glo_mu);
        return 0;
    }
    g_anchor_time = gpst2time(gps_week, gps_tow);
    g_anchor_elapsed_ns = elapsed_realtime_ns;
    g_anchor_valid = 1;
    g_context_updates++;
    for (i = 0; i < count; i++) {
        int svid = svids ? svids[i] : 0;
        int channel;
        glo_sat_state_t *sat;
        if (svid < 1 || svid > GLO_ANDROID_MAX_SVID ||
            !carrier_frequency_hz ||
            !channel_from_frequency(carrier_frequency_hz[i], &channel)) {
            g_channel_reject++;
            continue;
        }
        sat = &g_sat[svid];
        if (sat->channel_valid && sat->channel != channel) {
            g_channel_conflict++;
            continue;
        }
        sat->channel = channel;
        sat->channel_valid = 1;
        sat->channel_ns = elapsed_realtime_ns;
        g_channel_updates++;
    }
    for (i = 1; i <= GLO_ANDROID_MAX_SVID; i++) {
        if (g_sat[i].complete_valid && publish_complete_locked(i, &g_sat[i]) > 0) updates++;
    }
    pthread_mutex_unlock(&g_glo_mu);
    return updates;
}

void ionospp_glo_l1ca_reset(void)
{
    pthread_mutex_lock(&g_glo_mu);
    memset(g_sat, 0, sizeof(g_sat));
    memset(&g_anchor_time, 0, sizeof(g_anchor_time));
    g_anchor_elapsed_ns = 0;
    g_anchor_valid = 0;
    g_layout_lock = GLO_LAYOUT_UNKNOWN;
    g_layout_candidate = GLO_LAYOUT_UNKNOWN;
    g_layout_confidence = 0;
    g_layout_failures = 0;
    g_total = g_accepted = g_rejected = 0;
    g_layout_standard = g_layout_legacy = g_layout_ambiguous = g_layout_relock = 0;
    g_hamming_fail = g_string_mismatch = g_slot_mismatch = g_status_rebuilt = 0;
    g_duplicate = g_out_of_order = g_timeout = g_frame_id_mismatch = 0;
    g_complete = g_decode_reject = g_eph_updates = 0;
    g_context_updates = g_context_missing = 0;
    g_channel_updates = g_channel_reject = g_channel_conflict = g_channel_missing = 0;
    g_last_svid = g_last_iode = 0;
    g_last_channel = 0;
    pthread_mutex_unlock(&g_glo_mu);
    ionospp_android_nav_clear_glo();
}

void ionospp_glo_l1ca_get_summary(char *out, int out_len)
{
    int i, channels = 0, pending = 0;
    if (!out || out_len <= 0) return;
    pthread_mutex_lock(&g_glo_mu);
    for (i = 1; i <= GLO_ANDROID_MAX_SVID; i++) {
        if (g_sat[i].channel_valid) channels++;
        if (g_sat[i].complete_valid) pending++;
    }
    snprintf(out, (size_t)out_len,
             "android_glo_decoder=total=%llu,accepted=%llu,rejected=%llu,mtk_leading_pad=%llu,api_msb_aligned=%llu,"
             "ambiguous=%llu,relock=%llu,hamming_fail=%llu,string_mismatch=%llu,slot_mismatch=%llu,"
             "parity_rebuilt=%llu,duplicate=%llu,out_of_order=%llu,timeout=%llu,frame_id_mismatch=%llu,"
             "complete=%llu,decode_reject=%llu,eph_updates=%llu,context_updates=%llu,context_missing=%llu,"
             "channel_updates=%llu,channel_reject=%llu,channel_conflict=%llu,channel_missing=%llu,"
             "layout_lock=%d,anchor_valid=%d,channels=%d,pending=%d,last=R%02d/iode%d/frq%d",
             g_total, g_accepted, g_rejected, g_layout_standard, g_layout_legacy,
             g_layout_ambiguous, g_layout_relock, g_hamming_fail, g_string_mismatch,
             g_slot_mismatch, g_status_rebuilt, g_duplicate, g_out_of_order, g_timeout,
             g_frame_id_mismatch, g_complete, g_decode_reject, g_eph_updates,
             g_context_updates, g_context_missing, g_channel_updates, g_channel_reject,
             g_channel_conflict, g_channel_missing, g_layout_lock, g_anchor_valid,
             channels, pending, g_last_svid, g_last_iode, g_last_channel);
    pthread_mutex_unlock(&g_glo_mu);
}
