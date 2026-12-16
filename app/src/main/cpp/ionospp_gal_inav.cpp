/*------------------------------------------------------------------------------
 * ionospp_gal_inav.c : Android Galileo I/NAV decoder
 *
 * Android specifies a compact 228-bit payload. Some Xiaomi devices instead
 * return two complete 120-bit page parts, including each 6-bit tail. Both
 * layouts are accepted only after the Galileo vertical CRC24Q validates.
 *-----------------------------------------------------------------------------*/
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include "ionospp_gnss.h"
#include "ionospp_android_nav.h"
#include "ionospp_gal_inav.h"
#include "ionospp_gal_fec.h"

#define GAL_MAX_SVID 36
#define GAL_IOD_SLOTS 2
#define GAL_COMPLETE_MASK 0x1EU
#define GAL_ASSEMBLY_MAX_AGE_NS 600000000000LL

typedef struct {
    int iod;
    unsigned int mask;
    unsigned char word[5][16];
    long long received_ns[5];
} gal_iod_slot_t;

typedef struct {
    gal_iod_slot_t slot[GAL_IOD_SLOTS];
    unsigned char word5[16];
    int word5_valid;
    long long word5_received_ns;
    int emitted_valid;
    int last_emitted_iod;
    double last_emitted_toes;
    unsigned char last_emitted_word5[16];
} gal_sat_state_t;

typedef struct {
    unsigned long long total;
    unsigned long long status_unknown;
    unsigned long long status_passed;
    unsigned long long status_rebuilt;
    unsigned long long length_29;
    unsigned long long length_30;
    unsigned long long bad_length;
    unsigned long long layout_228;
    unsigned long long layout_240;
    unsigned long long crc_fail;
    unsigned long long page_reject;
    unsigned long long alert_page;
    unsigned long long metadata_mismatch;
    unsigned long long word_count[21];
    unsigned long long rs_recovered;
    unsigned long long complete;
    unsigned long long duplicate;
    unsigned long long decode_reject;
    unsigned long long eph_updates;
    unsigned long long ion_updates;
    int last_svid;
    int last_iod;
    int last_week;
    double last_toes;
} gal_inav_stats_t;

static pthread_mutex_t g_gal_mu = PTHREAD_MUTEX_INITIALIZER;
static gal_sat_state_t g_sat[GAL_MAX_SVID + 1];
static gal_inav_stats_t g_stats;

typedef struct {
    unsigned char value[118],known[118];
    long long received,created;
    int iod,iod_known;
} rs_group_t;
static rs_group_t rs_groups[GAL_MAX_SVID+1][4];

/* CRC has already validated the whole I/NAV page. Never combine satellites,
 * full IOD identities, or parity groups outside a short reception window. */
static int rs_process(int svid,int type,const unsigned char *word,long long elapsed,
                       unsigned char recovered[5][16],int *issue) {
    int iod=-1,low,i,k,count=0,offset;unsigned char decoded[118];rs_group_t *g;
    if(elapsed<=0||!((type>=1&&type<=4)||(type>=17&&type<=20)))return 0;
    if(type<=4){iod=getbitu(word,6,10);low=iod&3;}else low=getbitu(word,14,2);
    g=&rs_groups[svid][low];
    if(elapsed<g->received||elapsed-g->created>120000000000LL||
       (iod>=0&&g->iod_known&&g->iod!=iod))memset(g,0,sizeof(*g));
    if(!g->created)g->created=elapsed;
    g->received=elapsed;
    if(iod>=0){
        g->iod=iod;g->iod_known=1;
        g->value[0]=(unsigned char)(4|low);g->value[1]=(unsigned char)(iod>>2);
        g->known[0]=g->known[1]=1;
        offset=type==1?2:16+(type-2)*14;
        for(k=0;k<14;k++){g->value[offset+k]=word[2+k];g->known[offset+k]=1;}
    }else {
        offset=58+(type-17)*15;g->value[offset]=getbitu(word,6,8);g->known[offset]=1;
        for(k=0;k<14;k++){g->value[offset+1+k]=word[k+2];g->known[offset+1+k]=1;}
    }
    for(i=0;i<118;i++)count+=g->known[i]!=0;
    if(count<58)return 0;
    for(i=0;i<58&&g->known[i];i++){}if(i==58)return 0;
    memcpy(decoded,g->value,118);
    if(!ionospp_gal_rs_recover(decoded,g->known)||decoded[0]!=(4|low))return 0;
    iod=(decoded[1]<<2)|low;if(g->iod_known&&iod!=g->iod)return 0;
    memset(recovered,0,5*16);
    for(i=1;i<=4;i++){
        setbitu(recovered[i],0,6,i);setbitu(recovered[i],6,10,iod);
        offset=i==1?2:16+(i-2)*14;
        memcpy(recovered[i]+2,decoded+offset,14);
    }
    *issue=iod;return 1;
}

extern unsigned int rtk_crc24q(const unsigned char *buff, int len);

/* Return 1 for a valid nominal page, -1 for page flags, -2 for CRC failure. */
static int extract_word_candidate(const unsigned char *data, int data_len,
                                  int second_part, unsigned char word[16])
{
    unsigned char crc_buff[25] = {0};
    unsigned int expected_crc;
    int i;
    if (!data || data_len * 8 < second_part + 106 || data_len * 8 < 114) return 0;

    if (getbitu(data, 1, 1) != 0 || getbitu(data, second_part + 1, 1) != 0) {
        return -3; /* alert page */
    }
    if (getbitu(data, 0, 1) != 0 || getbitu(data, second_part, 1) != 1) {
        return -1;
    }

    /* CRC input: four zero pad bits + even 114 bits + first 82 odd bits. */
    for (i = 0; i < 114; i++) {
        setbitu(crc_buff, 4 + i, 1, getbitu(data, i, 1));
    }
    for (i = 0; i < 82; i++) {
        setbitu(crc_buff, 118 + i, 1, getbitu(data, second_part + i, 1));
    }
    expected_crc = getbitu(data, second_part + 82, 24);
    if (rtk_crc24q(crc_buff, 25) != expected_crc) return -2;

    memset(word, 0, 16);
    for (i = 0; i < 112; i++) {
        setbitu(word, i, 1, getbitu(data, 2 + i, 1));
    }
    for (i = 0; i < 16; i++) {
        setbitu(word, 112 + i, 1, getbitu(data, second_part + 2 + i, 1));
    }
    return 1;
}

static long long slot_newest_ns(const gal_iod_slot_t *slot)
{
    long long newest = 0;
    int i;
    if (!slot) return 0;
    for (i = 1; i <= 4; i++) {
        if (slot->received_ns[i] > newest) newest = slot->received_ns[i];
    }
    return newest;
}

static gal_iod_slot_t *select_iod_slot(gal_sat_state_t *sat, int iod)
{
    int i, replace = 0;
    long long oldest;
    for (i = 0; i < GAL_IOD_SLOTS; i++) {
        if (sat->slot[i].mask && sat->slot[i].iod == iod) return &sat->slot[i];
    }
    for (i = 0; i < GAL_IOD_SLOTS; i++) {
        if (!sat->slot[i].mask) {
            memset(&sat->slot[i], 0, sizeof(sat->slot[i]));
            sat->slot[i].iod = iod;
            return &sat->slot[i];
        }
    }
    oldest = slot_newest_ns(&sat->slot[0]);
    for (i = 1; i < GAL_IOD_SLOTS; i++) {
        long long age = slot_newest_ns(&sat->slot[i]);
        if (age < oldest) {
            oldest = age;
            replace = i;
        }
    }
    memset(&sat->slot[replace], 0, sizeof(sat->slot[replace]));
    sat->slot[replace].iod = iod;
    return &sat->slot[replace];
}

static int assembly_is_fresh(const gal_iod_slot_t *slot,
                             const gal_sat_state_t *sat)
{
    long long min_ns = 0, max_ns = 0;
    int i;
    if (!slot || !sat || !sat->word5_valid) return 0;
    for (i = 1; i <= 4; i++) {
        long long t = slot->received_ns[i];
        if (t <= 0) continue;
        if (!min_ns || t < min_ns) min_ns = t;
        if (t > max_ns) max_ns = t;
    }
    if (sat->word5_received_ns > 0) {
        if (!min_ns || sat->word5_received_ns < min_ns) min_ns = sat->word5_received_ns;
        if (sat->word5_received_ns > max_ns) max_ns = sat->word5_received_ns;
    }
    return !min_ns || max_ns - min_ns <= GAL_ASSEMBLY_MAX_AGE_NS;
}

static void decode_iono_word5(const unsigned char *word, double ion[4],
                              int *week, double *tow)
{
    ion[0] = getbitu(word, 6, 11) * ldexp(1.0, -2);
    ion[1] = getbits(word, 17, 11) * ldexp(1.0, -8);
    ion[2] = getbits(word, 28, 14) * ldexp(1.0, -15);
    ion[3] = (double)getbitu(word, 42, 5);
    if (week) *week = (int)getbitu(word, 73, 12);
    if (tow) *tow = (double)getbitu(word, 85, 20);
}

static int decode_ephemeris(int callback_svid, const gal_iod_slot_t *slot,
                            const gal_sat_state_t *sat, eph_t *eph)
{
    const unsigned char *w1 = slot->word[1];
    const unsigned char *w2 = slot->word[2];
    const unsigned char *w3 = slot->word[3];
    const unsigned char *w4 = slot->word[4];
    const unsigned char *w5 = sat->word5;
    double sqrt_a, toc, tow, tt;
    int svid, week, adjusted_week;

    if (getbitu(w1, 0, 6) != 1 || getbitu(w2, 0, 6) != 2 ||
        getbitu(w3, 0, 6) != 3 || getbitu(w4, 0, 6) != 4 ||
        getbitu(w5, 0, 6) != 5) return 0;
    if ((int)getbitu(w1, 6, 10) != slot->iod ||
        (int)getbitu(w2, 6, 10) != slot->iod ||
        (int)getbitu(w3, 6, 10) != slot->iod ||
        (int)getbitu(w4, 6, 10) != slot->iod) return 0;

    svid = (int)getbitu(w4, 16, 6);
    if (svid != callback_svid) return 0;
    memset(eph, 0, sizeof(*eph));
    eph->sat = satno(SYS_GAL, svid);
    if (!eph->sat) return 0;

    eph->iode = eph->iodc = slot->iod;
    eph->toes = getbitu(w1, 16, 14) * 60.0;
    eph->M0 = getbits(w1, 30, 32) * ldexp(1.0, -31) * PI;
    eph->e = getbitu(w1, 62, 32) * ldexp(1.0, -33);
    sqrt_a = getbitu(w1, 94, 32) * ldexp(1.0, -19);

    eph->OMG0 = getbits(w2, 16, 32) * ldexp(1.0, -31) * PI;
    eph->i0 = getbits(w2, 48, 32) * ldexp(1.0, -31) * PI;
    eph->omg = getbits(w2, 80, 32) * ldexp(1.0, -31) * PI;
    eph->idot = getbits(w2, 112, 14) * ldexp(1.0, -43) * PI;

    eph->OMGd = getbits(w3, 16, 24) * ldexp(1.0, -43) * PI;
    eph->deln = getbits(w3, 40, 16) * ldexp(1.0, -43) * PI;
    eph->cuc = getbits(w3, 56, 16) * ldexp(1.0, -29);
    eph->cus = getbits(w3, 72, 16) * ldexp(1.0, -29);
    eph->crc = getbits(w3, 88, 16) * ldexp(1.0, -5);
    eph->crs = getbits(w3, 104, 16) * ldexp(1.0, -5);
    eph->sva = (int)getbitu(w3, 120, 8);

    eph->cic = getbits(w4, 22, 16) * ldexp(1.0, -29);
    eph->cis = getbits(w4, 38, 16) * ldexp(1.0, -29);
    toc = getbitu(w4, 54, 14) * 60.0;
    eph->f0 = getbits(w4, 68, 31) * ldexp(1.0, -34);
    eph->f1 = getbits(w4, 99, 21) * ldexp(1.0, -46);
    eph->f2 = getbits(w4, 120, 6) * ldexp(1.0, -59);

    eph->tgd[0] = getbits(w5, 47, 10) * ldexp(1.0, -32);
    eph->tgd[1] = getbits(w5, 57, 10) * ldexp(1.0, -32);
    eph->bias_valid |= GAL_BIAS_BGD_E1E5A | GAL_BIAS_BGD_E1E5B;
    eph->svh = ((int)getbitu(w5, 67, 2) << 7) |
               ((int)getbitu(w5, 71, 1) << 6) |
               ((int)getbitu(w5, 69, 2) << 1) |
               (int)getbitu(w5, 72, 1);
    week = (int)getbitu(w5, 73, 12);
    tow = (double)getbitu(w5, 85, 20);

    if (week <= 0 || tow < 0.0 || tow >= 604800.0 || eph->toes >= 604800.0 ||
        toc >= 604800.0 || sqrt_a < 5000.0 || sqrt_a > 6000.0 ||
        eph->e < 0.0 || eph->e >= 1.0) return 0;

    eph->A = sqrt_a * sqrt_a;
    eph->ttr = gst2time(week, tow);
    adjusted_week = week;
    tt = timediff(gst2time(adjusted_week, eph->toes), eph->ttr);
    if (tt > 302400.0) adjusted_week--;
    else if (tt < -302400.0) adjusted_week++;
    eph->toe = gst2time(adjusted_week, eph->toes);
    eph->toc = gst2time(adjusted_week, toc);
    eph->week = adjusted_week + 1024;
    eph->code = 0x0200; /* E1/E5b clock; Android does not identify the carrier. */
    eph->nav_family = IONOSPP_NAV_INAV;
    eph->signal_bad_known=5; /* E1 and E5b health; E5a is not in Word 5. */
    return 1;
}

static int try_emit_ephemeris(int svid, gal_sat_state_t *sat,
                              gal_iod_slot_t *slot)
{
    eph_t eph;
    if ((slot->mask & GAL_COMPLETE_MASK) != GAL_COMPLETE_MASK ||
        !sat->word5_valid || !assembly_is_fresh(slot, sat)) return 0;
    g_stats.complete++;
    if (!decode_ephemeris(svid, slot, sat, &eph)) {
        g_stats.decode_reject++;
        return 0;
    }
    if (sat->emitted_valid && sat->last_emitted_iod == eph.iode &&
        sat->last_emitted_toes == eph.toes &&
        memcmp(sat->last_emitted_word5, sat->word5, 16) == 0) {
        g_stats.duplicate++;
        return 0;
    }
    if (!ionospp_android_nav_add_gal_inav_eph(&eph)) {
        g_stats.decode_reject++;
        return 0;
    }
    sat->emitted_valid = 1;
    sat->last_emitted_iod = eph.iode;
    sat->last_emitted_toes = eph.toes;
    memcpy(sat->last_emitted_word5, sat->word5, 16);
    g_stats.eph_updates++;
    g_stats.last_svid = svid;
    g_stats.last_iod = eph.iode;
    g_stats.last_week = eph.week;
    g_stats.last_toes = eph.toes;
    return IONOSPP_GAL_FEED_EPH_UPDATED;
}

int ionospp_gal_inav_feed(int svid, int status, int message_id,
                          int submessage_id, const unsigned char *data,
                          int data_len, long long elapsed_realtime_ns)
{
    unsigned char compact_word[16], split_word[16], *word;
    gal_sat_state_t *sat;
    gal_iod_slot_t *slot;
    double ion[4], tow;
    int compact, split = 0, layout240 = 0, type, iod, week, result = 0;
    (void)message_id;

    pthread_mutex_lock(&g_gal_mu);
    g_stats.total++;
    if (status == 1) g_stats.status_passed++;
    else if (status == 2) g_stats.status_rebuilt++;
    else g_stats.status_unknown++;
    if (data_len == 29) g_stats.length_29++;
    else if (data_len == 30) g_stats.length_30++;

    if (!data || svid < 1 || svid > GAL_MAX_SVID || data_len < 29) {
        g_stats.bad_length++;
        pthread_mutex_unlock(&g_gal_mu);
        return 0;
    }

    compact = extract_word_candidate(data, data_len, 114, compact_word);
    if (data_len * 8 >= 226) {
        split = extract_word_candidate(data, data_len, 120, split_word);
    }
    if (compact == 1 && split == 1 && memcmp(compact_word, split_word, 16) != 0) {
        g_stats.page_reject++;
        pthread_mutex_unlock(&g_gal_mu);
        return 0;
    }
    if (compact == 1) {
        word = compact_word;
        g_stats.layout_228++;
    }
    else if (split == 1) {
        word = split_word;
        layout240 = 1;
        g_stats.layout_240++;
    }
    else {
        if (compact == -3 || split == -3) g_stats.alert_page++;
        else if (compact == -2 || split == -2) g_stats.crc_fail++;
        else g_stats.page_reject++;
        pthread_mutex_unlock(&g_gal_mu);
        return 0;
    }

    type = (int)getbitu(word, 0, 6);
    if (submessage_id >= 0 && submessage_id != type) g_stats.metadata_mismatch++;
    if (type >= 0 && type <= 20) g_stats.word_count[type]++;
    result = IONOSPP_GAL_FEED_ACCEPTED |
             (layout240 ? IONOSPP_GAL_FEED_LAYOUT_240 : 0);

    {
        unsigned char recovered[5][16];int recovered_iod,k;
        if(rs_process(svid,type,word,elapsed_realtime_ns,recovered,&recovered_iod)) {
            gal_iod_slot_t *restored=select_iod_slot(&g_sat[svid],recovered_iod);
            for(k=1;k<=4;k++){
                memcpy(restored->word[k],recovered[k],16);restored->mask|=1U<<k;
                restored->received_ns[k]=elapsed_realtime_ns;
            }
            g_stats.rs_recovered++;
            result|=try_emit_ephemeris(svid,&g_sat[svid],restored);
        }
    }

    if(type==6) {
        double utc[8];gtime_t epoch={0};int wn=(int)getbitu(word,78,8);
        utc[0]=ldexp(getbits(word,6,32),-30);utc[1]=ldexp(getbits(word,38,24),-50);
        utc[2]=getbitu(word,70,8)*3600.;utc[3]=wn;utc[4]=getbits(word,62,8);
        utc[5]=getbitu(word,86,8);utc[6]=getbitu(word,94,3);utc[7]=getbits(word,97,8);
        if(g_sat[svid].word5_valid) {
            int week=getbitu(g_sat[svid].word5,73,12);
            utc[3]=wn+256*(int)floor((week-wn+128.)/256.);
            epoch=gst2time(week,getbitu(word,105,20));
        }
        if(utc[2]<604800&&utc[4]>=0&&utc[4]<=100&&utc[6]>=1&&utc[6]<=7&&
           utc[7]>=0&&utc[7]<=100&&ionospp_android_nav_set_time_parameters(SYS_GAL,utc,epoch))result|=0x10;
    }
    if (type < 1 || type > 5) {
        pthread_mutex_unlock(&g_gal_mu);
        return result;
    }

    sat = &g_sat[svid];
    if (type == 5) {
        gal_iod_slot_t *newest_complete = NULL;
        long long newest_ns = -1;
        memcpy(sat->word5, word, 16);
        sat->word5_valid = 1;
        sat->word5_received_ns = elapsed_realtime_ns;
        decode_iono_word5(word, ion, &week, &tow);
        if (week > 0 && tow >= 0.0 && tow < 604800.0 &&
            ionospp_android_nav_set_gal_ion(ion, gst2time(week, tow),svid)) {
            g_stats.ion_updates++;
            result |= IONOSPP_GAL_FEED_ION_UPDATED;
        }
        for (iod = 0; iod < GAL_IOD_SLOTS; iod++) {
            gal_iod_slot_t *candidate = &sat->slot[iod];
            long long candidate_ns;
            if ((candidate->mask & GAL_COMPLETE_MASK) != GAL_COMPLETE_MASK ||
                !assembly_is_fresh(candidate, sat)) continue;
            candidate_ns = slot_newest_ns(candidate);
            if (!newest_complete || candidate_ns > newest_ns) {
                newest_complete = candidate;
                newest_ns = candidate_ns;
            }
        }
        if (newest_complete) result |= try_emit_ephemeris(svid, sat, newest_complete);
    }
    else {
        iod = (int)getbitu(word, 6, 10);
        slot = select_iod_slot(sat, iod);
        memcpy(slot->word[type], word, 16);
        slot->received_ns[type] = elapsed_realtime_ns;
        slot->mask |= 1U << type;
        result |= try_emit_ephemeris(svid, sat, slot);
    }
    pthread_mutex_unlock(&g_gal_mu);
    return result;
}

void ionospp_gal_inav_get_summary(char *out, int out_len)
{
    unsigned long long w1, w2, w3, w4, w5;
    if (!out || out_len <= 0) return;
    pthread_mutex_lock(&g_gal_mu);
    w1 = g_stats.word_count[1];
    w2 = g_stats.word_count[2];
    w3 = g_stats.word_count[3];
    w4 = g_stats.word_count[4];
    w5 = g_stats.word_count[5];
    snprintf(out, (size_t)out_len,
             "gal_inav_decoder=total=%llu,status_unknown=%llu,status_passed=%llu,"
             "status_rebuilt=%llu,len29=%llu,len30=%llu,bad_len=%llu,layout228=%llu,"
             "layout240=%llu,crc_fail=%llu,page_reject=%llu,alert=%llu,metadata_mismatch=%llu,"
             "wt1=%llu,wt2=%llu,wt3=%llu,wt4=%llu,wt5=%llu,complete=%llu,duplicate=%llu,"
             "decode_reject=%llu,eph_updates=%llu,iono_updates=%llu,rs_recovered=%llu,wt16=%llu,last=E%02d/iod%d/week%d/toe%.0f",
             g_stats.total, g_stats.status_unknown, g_stats.status_passed,
             g_stats.status_rebuilt, g_stats.length_29, g_stats.length_30,
             g_stats.bad_length, g_stats.layout_228, g_stats.layout_240,
             g_stats.crc_fail, g_stats.page_reject, g_stats.alert_page,
             g_stats.metadata_mismatch, w1, w2, w3, w4, w5,
             g_stats.complete, g_stats.duplicate, g_stats.decode_reject,
             g_stats.eph_updates, g_stats.ion_updates,g_stats.rs_recovered,g_stats.word_count[16],g_stats.last_svid,
             g_stats.last_iod, g_stats.last_week, g_stats.last_toes);
    pthread_mutex_unlock(&g_gal_mu);
}
