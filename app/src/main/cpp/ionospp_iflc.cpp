#include "ionospp_iflc.h"
#include "ionospp_qzss.h"
#include "ionospp_modern_nav.h"
#include "ionospp_signal_bias.h"
#include "ionospp_observation.h"
#include "ionospp_nav_quality.h"
#include "ionospp_receiver_bias.h"
#include "ionospp_realtime_selection.h"

#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <stdarg.h>

static int trace_append(char *out,int size,int *used,const char *fmt,...) {
    int n;va_list a;va_start(a,fmt);n=vsnprintf(out+*used,size-*used,fmt,a);va_end(a);
    if(n<0||n>=size-*used)return 0;*used+=n;return 1;
}
static const char *trace_number(double value,char text[40]) {
    if(!isfinite(value))return "null";
    snprintf(text,40,"%.6f",value);return text;
}
void ionospp_signal_diagnostics(const obsd_t *obs,int n,const nav_t *nav,
        const ionospp_spp_context_t *context,const ssat_t *ssat,int publish,char *out,int size) {
    int i,k,used=0;if(!out||size<3)return;out[0]=0;
#define T(...) do{if(!trace_append(out,size,&used,__VA_ARGS__))goto truncated;}while(0)
    T("[");
    for(i=0;obs&&i<n;i++) {
        const ionospp_iflc_plan_t *p=context&&context->n==n?context->plans+i:NULL;
        const eph_t *e=p&&p->valid&&p->eph_index>=0&&p->eph_index<nav->n?nav->eph+p->eph_index:NULL;
        const geph_t *g=p&&p->valid&&p->geph_index>=0&&p->geph_index<nav->ng?nav->geph+p->geph_index:NULL;
        int present=0,count=0,week=0,is_used=publish&&ssat&&ssat[obs[i].sat-1].vs;
        char id[8];gtime_t toe=e?e->toe:g?g->toe:(gtime_t){0};double tow=toe.time?time2gpst(toe,&week):0;
        for(k=0;k<nav->n;k++)present|=nav->eph[k].sat==obs[i].sat;
        for(k=0;k<nav->ng;k++)present|=nav->geph[k].sat==obs[i].sat;
        satno2id(obs[i].sat,id);
        T("%s{\"sv\":\"%s\",\"observed\":[",i?",":"",id);
        for(k=0;k<NFREQ+NEXOBS;k++)if(obs[i].P[k]>0&&obs[i].code[k])
            T("%s\"%s:%u\"",count++?",":"",code2obs(obs[i].code[k],NULL),obs[i].bias[k].present);
        T("],\"nav_present\":%d,\"plan_valid\":%d,\"used\":%d,\"reject\":%d,\"codes\":[\"%s\",\"%s\"],\"pair\":%d,\"clock_ref\":%d,\"source_mask\":%u,\"family\":%d,\"iod\":%d,\"toe_week\":%d,\"toe_tow\":%.3f,\"bias_source\":%u,\"quality\":%u",
          present,p?p->valid:0,is_used,p?p->reject:-1,p?code2obs(p->code1,NULL):"",p?code2obs(p->code2,NULL):"",
          p?p->pair:0,p?p->clock_ref:0,e?e->source_mask:g?g->source_mask:0,e?e->nav_family:g?6:0,
          e?e->iode:g?g->iode:-1,week,tow,p?p->bias_sources:0,p?p->quality_flags:0);
        if(p){
          if(context->selector_domain==IONOSPP_SPP_DOMAIN_REALTIME)
            T(",\"selection_reason\":%d,\"selection_score_m2\":%.6f",p->selection_reason,p->selection_score_m2);
          const ionospp_spp_equation_t *q=context->equations+i;
          char align1[40],align2[40];
          T(",\"pstd_state\":[%u,%u],\"reported_sigma_presence\":%d,\"covariance_policy\":%d,\"legacy_if12\":%d,\"alignment_sigma_m\":[%s,%s]",
            obs[i].Pstd_state[p->slot1],obs[i].Pstd_state[p->slot2],p->raw_variance_presence,p->covariance_policy,p->if12_legacy_compat,
            trace_number(obs[i].alignment_std[p->slot1],align1),trace_number(obs[i].alignment_std[p->slot2],align2));
          char std1[40],std2[40];
          T(",\"coeff\":[%.6f,%.6f],\"pstd\":[%s,%s],\"cn0\":[%.2f,%.2f],\"equation\":{\"admitted\":%d,\"elevation_deg\":%.5f,\"prefit_m\":%.6f,\"postfit_valid\":%d,\"postfit_m\":%.6f,\"code_floor_m2\":%.6f,\"raw_m2\":%.6f,\"bias_m2\":%.6f,\"orbit_m2\":%.6f,\"iono_m2\":%.6f,\"trop_m2\":%.6f,\"robust_scale\":%.6f,\"startup_scale\":%.1f,\"total_m2\":%.6f}",
            p->coeff1,p->coeff2,trace_number(obs[i].Pstd[p->slot1],std1),trace_number(obs[i].Pstd[p->slot2],std2),
            obs[i].SNR[p->slot1]*.25,obs[i].SNR[p->slot2]*.25,q->admitted,q->elevation*R2D,
            q->prefit,q->postfit_valid,q->postfit,q->code_floor,q->raw_variance,q->bias,q->orbit,
            q->ionosphere,q->troposphere,q->robust_scale,q->startup_scale,q->total_variance);
        }
        T("}");
    }
    T("]");return;
truncated:
    snprintf(out,size,"[{\"truncated\":true}]");
#undef T
}

void ionospp_solver_diagnostics(const ionospp_spp_context_t *c,char *out,int size) {
    int i,used=0;if(!out||size<32)return;
#define T(...) do{if(!trace_append(out,size,&used,__VA_ARGS__))goto truncated;}while(0)
    T("{\"truncated\":%s,\"iterations\":[",c&&c->iteration_truncated?"true":"false");
    for(i=0;c&&i<c->iteration_count;i++){
        const ionospp_spp_iteration_t *t=c->iterations+i;
        T("%s{\"iteration\":%d,\"real\":%d,\"parameters\":%d,\"qr_status\":%d,\"set_hash\":\"%llx\",\"position_step_m\":%.9g,\"clock_step_m\":%.9g,\"cost\":%.9g,\"stalled_robust_retry\":%d}",
          i?",":"",t->iteration,t->observations,t->parameters,t->qr_status,t->observation_mask,
          t->position_step,t->clock_step,t->weighted_cost,t->stalled_recovery);
    }
    T("]}");return;
truncated:
    snprintf(out,size,"{\"truncated\":true,\"iterations\":[]}");
#undef T
}

#define SQR_(x) ((x) * (x))
#define IFLC_NOMINAL_CODE_SIGMA_M 3.0
#define IFLC_MAX_PAIR_CANDIDATES 8
#define IFLC_MAX_PAIR_AGGREGATES 96
#define IFLC_SELECTOR_STALE_SECONDS 300.0
#define IFLC_MAX_PSTD_M 100.0
#define IFLC_GF_ABSOLUTE_LIMIT_M 100.0
#define IFLC_ANDROID_ISB_MAX_STD_S 1.0E-7
#define IFLC_AUTO_MAX_MEAN_VARIANCE_RATIO_FOR_COUNT_GAIN 4.0

typedef struct {
    ionospp_iflc_pair_t pair;
    int slot1;
    int slot2;
} pair_candidate_t;

typedef struct {
    int sys;
    ionospp_iflc_pair_t pair;
    int count;
    double score_sum;
    int android_isb;
    unsigned char code1,code2;
    unsigned long long reference;
} pair_aggregate_t;

typedef struct {
    int initialized;
    ionospp_iflc_pair_t current;
    int current_android_isb;
    ionospp_iflc_pair_t challenger;
    int challenger_android_isb;
    int challenger_epochs;
    gtime_t last_time;
} pair_selector_t;

/*
 * JNI serializes access, but realtime and post-processed sessions must not
 * inherit each other's frequency-pair history. Each domain also retains an
 * independent slot for IF12/IFLC-Auto so model evaluation order is irrelevant.
 */
static pair_selector_t
        g_pair_selectors[IONOSPP_SPP_DOMAIN_COUNT][2][5];
static ionospp_rt_selector_t g_realtime_code_selectors[2][5];

static int normalize_selector_domain(int selector_domain)
{
    return selector_domain == IONOSPP_SPP_DOMAIN_REALTIME ?
           IONOSPP_SPP_DOMAIN_REALTIME : IONOSPP_SPP_DOMAIN_POSTPROCESSED;
}

void ionospp_iflc_reset_selector_domain(int selector_domain)
{
    int domain = normalize_selector_domain(selector_domain);
    memset(g_pair_selectors[domain], 0, sizeof(g_pair_selectors[domain]));
    if(domain==IONOSPP_SPP_DOMAIN_REALTIME){
        memset(g_realtime_code_selectors,0,sizeof(g_realtime_code_selectors));
        ionospp_single_reset_realtime_selector();
    }
}

static int code_in(unsigned char code, const unsigned char *set, int n)
{
    int i;
    for (i = 0; i < n; i++) if (code == set[i]) return 1;
    return 0;
}

static double cn0_variance_scale(unsigned char snr_quarter_dbhz)
{
    double cn0, scale;
    if (!snr_quarter_dbhz) return 1.0;
    cn0 = snr_quarter_dbhz * 0.25;
    scale = pow(10.0, (45.0 - cn0) / 20.0);
    if (scale < 0.25) scale = 0.25;
    if (scale > 100.0) scale = 100.0;
    return scale;
}

static int pair_codes_match(int sys, ionospp_iflc_pair_t pair,
                            unsigned char c1, unsigned char c2)
{
    static const unsigned char bds_b1i[] = {CODE_L2I, CODE_L2Q, CODE_L2X,
                                            CODE_L1I, CODE_L1Q};
    static const unsigned char bds_b3i[] = {CODE_L6I, CODE_L6Q, CODE_L6X};
    static const unsigned char bds_b2i[] = {CODE_L7I, CODE_L7Q, CODE_L7X};
    static const unsigned char bds_b1c[] = {CODE_L1D, CODE_L1P, CODE_L1X};
    static const unsigned char bds_b2a[] = {CODE_L5D, CODE_L5P, CODE_L5X};
    static const unsigned char l1[] = {CODE_L1C, CODE_L1P, CODE_L1W, CODE_L1Y,
        CODE_L1M, CODE_L1N, CODE_L1S, CODE_L1L, CODE_L1X, CODE_L1B, CODE_L1Z,CODE_L1E};
    static const unsigned char l2[] = {CODE_L2C, CODE_L2P, CODE_L2W, CODE_L2Y,
        CODE_L2M, CODE_L2N, CODE_L2S, CODE_L2L, CODE_L2X, CODE_L2D};
    static const unsigned char l5[] = {CODE_L5I, CODE_L5Q, CODE_L5X};
    static const unsigned char l7[] = {CODE_L7I, CODE_L7Q, CODE_L7X};
    (void)sys;
    switch (pair) {
    case IONOSPP_IFPAIR_GPS_L1_L2:
    case IONOSPP_IFPAIR_QZS_L1_L2:
        return code_in(c1, l1, sizeof(l1)) && code_in(c2, l2, sizeof(l2));
    case IONOSPP_IFPAIR_GPS_L1_L5:
    case IONOSPP_IFPAIR_QZS_L1_L5:
    case IONOSPP_IFPAIR_GAL_E1_E5A:
        return code_in(c1, l1, sizeof(l1)) && code_in(c2, l5, sizeof(l5));
    case IONOSPP_IFPAIR_GAL_E1_E5B:
        return code_in(c1, l1, sizeof(l1)) && code_in(c2, l7, sizeof(l7));
    case IONOSPP_IFPAIR_GLO_G1_G2:
        return (c1 == CODE_L1C || c1 == CODE_L1P) &&
               (c2 == CODE_L2C || c2 == CODE_L2P);
    case IONOSPP_IFPAIR_BDS_B1I_B3I:
        return code_in(c1, bds_b1i, 5) && code_in(c2, bds_b3i, 3);
    case IONOSPP_IFPAIR_BDS_B1I_B2I:
        return code_in(c1, bds_b1i, 5) && code_in(c2, bds_b2i, 3);
    case IONOSPP_IFPAIR_BDS_B1C_B2A:
        return code_in(c1, bds_b1c, 3) && code_in(c2, bds_b2a, 3);
    case IONOSPP_IFPAIR_BDS_B1I_B2A:
        return code_in(c1, bds_b1i, 5) && code_in(c2, bds_b2a, 3);
    default:
        return 1;
    }
}

static int pair_candidates(int sys, pair_candidate_t *out)
{
    int n = 0;
    if (sys == SYS_GPS) {
        out[n++] = (pair_candidate_t){IONOSPP_IFPAIR_GPS_L1_L2, 0, 1};
        out[n++] = (pair_candidate_t){IONOSPP_IFPAIR_GPS_L1_L5, 0, 2};
    }
    else if (sys == SYS_GLO) {
        out[n++] = (pair_candidate_t){IONOSPP_IFPAIR_GLO_G1_G2, 0, 1};
    }
    else if (sys == SYS_GAL) {
        out[n++] = (pair_candidate_t){IONOSPP_IFPAIR_GAL_E1_E5A, 0, 2};
        out[n++] = (pair_candidate_t){IONOSPP_IFPAIR_GAL_E1_E5B, 0, 4};
    }
    else if (sys == SYS_CMP) {
        out[n++] = (pair_candidate_t){IONOSPP_IFPAIR_BDS_B1C_B2A, 0, 2};
        out[n++] = (pair_candidate_t){IONOSPP_IFPAIR_BDS_B1I_B3I, 1, 3};
        out[n++] = (pair_candidate_t){IONOSPP_IFPAIR_BDS_B1I_B2I, 1, 4};
        out[n++] = (pair_candidate_t){IONOSPP_IFPAIR_BDS_B1I_B2A, 1, 2};
    }
    else if (sys == SYS_QZS) {
        out[n++] = (pair_candidate_t){IONOSPP_IFPAIR_QZS_L1_L2, 0, 1};
        out[n++] = (pair_candidate_t){IONOSPP_IFPAIR_QZS_L1_L5, 0, 2};
    }
    return n;
}

/* The default IF12 uses one fixed pair per constellation: L1/L2
 * for GPS/GLO/QZS and E1/E5a for Galileo. IonoSpp's expanded Android slot
 * layout stores the corresponding BeiDou B1I/B2I signals in slots 1/4. */
static int default_if12_pair_for_system(int sys, pair_candidate_t *out)
{
    if (sys == SYS_GPS) *out = (pair_candidate_t){IONOSPP_IFPAIR_GPS_L1_L2, 0, 1};
    else if (sys == SYS_GLO) *out = (pair_candidate_t){IONOSPP_IFPAIR_GLO_G1_G2, 0, 1};
    else if (sys == SYS_GAL) *out = (pair_candidate_t){IONOSPP_IFPAIR_GAL_E1_E5A, 0, 2};
    else if (sys == SYS_CMP) *out = (pair_candidate_t){IONOSPP_IFPAIR_BDS_B1I_B2I, 1, 4};
    else if (sys == SYS_QZS) *out = (pair_candidate_t){IONOSPP_IFPAIR_QZS_L1_L2, 0, 1};
    else return 0;
    return 1;
}

static const int fixed_pair_systems[] = {SYS_GPS, SYS_GLO, SYS_GAL, SYS_CMP, SYS_QZS};

void ionospp_if12_default_pairs(int pairs[5])
{
    for (int i = 0; i < 5; ++i) {
        pair_candidate_t candidate;
        default_if12_pair_for_system(fixed_pair_systems[i], &candidate);
        pairs[i] = candidate.pair;
    }
}

int ionospp_if12_invalid_pair(const int pairs[5])
{
    for (int i = 0; i < 5; ++i) {
        pair_candidate_t available[IFLC_MAX_PAIR_CANDIDATES];
        const int count = pair_candidates(fixed_pair_systems[i], available);
        int k = 0;
        while (k < count && available[k].pair != pairs[i]) ++k;
        if (k == count) return i;
    }
    return -1;
}

static int selector_index(int sys)
{
    if (sys == SYS_GPS) return 0;
    if (sys == SYS_GLO) return 1;
    if (sys == SYS_GAL) return 2;
    if (sys == SYS_CMP) return 3;
    if (sys == SYS_QZS) return 4;
    return -1;
}

static int configured_if12_candidate(int sys,const prcopt_t *opt,pair_candidate_t *out)
{
    pair_candidate_t available[IFLC_MAX_PAIR_CANDIDATES];
    int index=selector_index(sys),n,i,id=index>=0?opt->if12_pairs[index]:0;
    if(!id)return default_if12_pair_for_system(sys,out);
    n=pair_candidates(sys,available);
    for(i=0;i<n;i++)if(available[i].pair==id){*out=available[i];return 1;}
    return 0; /* invalid configuration never silently switches frequency */
}

static int pair_preference(int sys, ionospp_iflc_pair_t pair)
{
    if (sys == SYS_GPS) {
        if (pair == IONOSPP_IFPAIR_GPS_L1_L2) return 0;
        if (pair == IONOSPP_IFPAIR_GPS_L1_L5) return 1;
    }
    else if (sys == SYS_GLO) {
        if (pair == IONOSPP_IFPAIR_GLO_G1_G2) return 0;
    }
    else if (sys == SYS_GAL) {
        if (pair == IONOSPP_IFPAIR_GAL_E1_E5A) return 0;
        if (pair == IONOSPP_IFPAIR_GAL_E1_E5B) return 1;
    }
    else if (sys == SYS_CMP) {
        if (pair == IONOSPP_IFPAIR_BDS_B1I_B3I) return 0;
        if (pair == IONOSPP_IFPAIR_BDS_B1C_B2A) return 1;
        if (pair == IONOSPP_IFPAIR_BDS_B1I_B2I) return 2;
        if (pair == IONOSPP_IFPAIR_BDS_B1I_B2A) return 3;
    }
    else if (sys == SYS_QZS) {
        if (pair == IONOSPP_IFPAIR_QZS_L1_L2) return 0;
        if (pair == IONOSPP_IFPAIR_QZS_L1_L5) return 1;
    }
    return 99;
}

/* A single score unit is used for every candidate. Android Pstd is already in
 * metres, while noise_factor is dimensionless and therefore needs a nominal
 * code-variance scale before the two can be compared. */
static double candidate_score_m2(const ionospp_iflc_plan_t *plan)
{
    double measurement_variance = plan->has_raw_variance ?
            plan->raw_variance :
            SQR_(IFLC_NOMINAL_CODE_SIGMA_M) * plan->noise_factor;
    return measurement_variance + plan->bias_variance;
}

static int aggregate_find(const pair_aggregate_t *aggregates, int count,
                          int sys, ionospp_iflc_pair_t pair, int android_isb,unsigned char code1,unsigned char code2,
                          unsigned long long reference)
{
    int i;
    for (i = 0; i < count; i++) {
        if (aggregates[i].sys == sys && aggregates[i].pair == pair &&
            aggregates[i].android_isb == android_isb&&aggregates[i].code1==code1&&aggregates[i].code2==code2&&
            aggregates[i].reference==reference) return i;
    }
    return -1;
}

static int aggregate_better(const pair_aggregate_t *candidate,
                            const pair_aggregate_t *current)
{
    double candidate_mean, current_mean, scale;
    if (!current) return 1;
    candidate_mean = candidate->score_sum / candidate->count;
    current_mean = current->score_sum / current->count;
    if (candidate->count != current->count) {
        /* One extra observation is not useful if its pair is dominated by
         * Android ISB/raw-code uncertainty. A fourfold variance ratio equals
         * a twofold standard-deviation loss and is deliberately conservative. */
        if (candidate->count > current->count) {
            if (current->count >= 2 &&
                candidate_mean > IFLC_AUTO_MAX_MEAN_VARIANCE_RATIO_FOR_COUNT_GAIN *
                                 current_mean) return 0;
            return 1;
        }
        return candidate->count >= 2 &&
               current_mean > IFLC_AUTO_MAX_MEAN_VARIANCE_RATIO_FOR_COUNT_GAIN *
                              candidate_mean;
    }
    scale = fmax(1.0, fmax(fabs(candidate_mean), fabs(current_mean)));
    if (fabs(candidate_mean - current_mean) > 1E-9 * scale) {
        return candidate_mean < current_mean;
    }
    return pair_preference(candidate->sys, candidate->pair) <
           pair_preference(current->sys, current->pair);
}

static const pair_aggregate_t *select_pair_with_hysteresis(
        int selector_domain, int ionoopt, int sys,
        const pair_aggregate_t *aggregates, int aggregate_count,
        const pair_aggregate_t *best, gtime_t time, int required_android_mode)
{
    pair_selector_t *state;
    const pair_aggregate_t *current = NULL;
    double dt, best_mean, current_mean;
    int index, i, required_epochs = 0;

    index = selector_index(sys);
    if (index < 0) return best;
    state = &g_pair_selectors[normalize_selector_domain(selector_domain)]
                             [ionoopt == IONOOPT_IFLC_AUTO ? 1 : 0][index];
    dt = state->initialized ? timediff(time, state->last_time) : 0.0;
    if (!state->initialized || dt < -0.5 || dt > IFLC_SELECTOR_STALE_SECONDS) {
        memset(state, 0, sizeof(*state));
        state->initialized = 1;
        state->current = best->pair;
        state->current_android_isb = best->android_isb;
        state->last_time = time;
        return best;
    }
    state->last_time = time;
    if (state->current == best->pair && state->current_android_isb == best->android_isb) {
        state->challenger = IONOSPP_IFPAIR_NONE;
        state->challenger_epochs = 0;
        return best;
    }
    for (i = 0; i < aggregate_count; i++) {
        if (aggregates[i].sys == sys && aggregates[i].pair == state->current &&
            aggregates[i].android_isb == state->current_android_isb &&
            (required_android_mode < 0 || aggregates[i].android_isb == required_android_mode)) {
            current = aggregates + i;
            break;
        }
    }
    /* Never keep a pair that cannot produce a range in this epoch. */
    if (!current) {
        state->current = best->pair;
        state->current_android_isb = best->android_isb;
        state->challenger = IONOSPP_IFPAIR_NONE;
        state->challenger_epochs = 0;
        return best;
    }
    /* Re-solving the same frozen epoch must not count as new evidence. */
    if (dt <= 1E-6) return current;
    best_mean = best->score_sum / best->count;
    current_mean = current->score_sum / current->count;
    if (best->count >= current->count + 2) {
        state->current = best->pair;
        state->current_android_isb = best->android_isb;
        state->challenger = IONOSPP_IFPAIR_NONE;
        state->challenger_epochs = 0;
        return best;
    }
    if (best->count == current->count + 1) {
        required_epochs = 2;
    }
    else if (best->count == current->count) {
        /* Do not switch on ordinary 1--2 dB-Hz C/N0 movement. */
        if (best_mean <= 0.80 * current_mean) required_epochs = 3;
    }
    else if (best->count >= 2 &&
             current_mean > IFLC_AUTO_MAX_MEAN_VARIANCE_RATIO_FOR_COUNT_GAIN *
                            best_mean) {
        /* Permit a smaller but much cleaner set to replace a high-uncertainty
         * Android-ISB pair after persistent evidence. */
        required_epochs = 3;
    }
    if (!required_epochs) {
        state->challenger = IONOSPP_IFPAIR_NONE;
        state->challenger_epochs = 0;
        return current;
    }
    if (state->challenger == best->pair &&
        state->challenger_android_isb == best->android_isb) state->challenger_epochs++;
    else {
        state->challenger = best->pair;
        state->challenger_android_isb = best->android_isb;
        state->challenger_epochs = 1;
    }
    if (state->challenger_epochs >= required_epochs) {
        state->current = best->pair;
        state->current_android_isb = best->android_isb;
        state->challenger = IONOSPP_IFPAIR_NONE;
        state->challenger_epochs = 0;
    }
    return state->current == best->pair &&
           state->current_android_isb == best->android_isb ? best : current;
}

/* Realtime fixed-pair/Auto code and route identity. The legacy selector above
 * remains byte-for-byte the postprocessing policy. */
static unsigned long long realtime_pair_reference(const obsd_t *obs,const ionospp_iflc_plan_t *p)
{
    if(!p->allow_android_isb)return 0;
    unsigned long long h=1469598103934665603ULL;
    const int slots[]={p->slot1,p->slot2};
    for(int i=0;i<2;i++){
        const ionospp_raw_bias_t *b=obs->bias+slots[i];
#define PAIR_REF(v) h=(h^(unsigned long long)(v))*1099511628211ULL
        if(b->metadata){PAIR_REF(b->profile);PAIR_REF(b->segment);PAIR_REF(b->ref_sys);
            PAIR_REF(b->ref_code);PAIR_REF(llround(b->ref_hz));}
        else {PAIR_REF(obs->sat_isb_ref_sys);}
#undef PAIR_REF
    }
    return h;
}
static const pair_aggregate_t *realtime_code_select(int model,int index,
    const pair_aggregate_t *a,int n,const pair_aggregate_t *best,const obsd_t *obs,int *reason)
{
    ionospp_rt_choice_t choices[IFLC_MAX_PAIR_AGGREGATES];int count=0,map[IFLC_MAX_PAIR_AGGREGATES],b=-1;
    for(int i=0;i<n;i++)if(a[i].sys==best->sys){
        ionospp_rt_choice_t c={0};c.pair=a[i].pair;c.code1=a[i].code1;c.code2=a[i].code2;
        c.route=a[i].android_isb;c.count=a[i].count;c.score=a[i].score_sum/a[i].count;
        c.reference=a[i].reference;
        choices[count]=c;map[count]=i;if(a+i==best)b=count;count++;
    }
    int chosen=ionospp_rt_select(&g_realtime_code_selectors[model==IONOOPT_IFLC_AUTO][index],
        choices,count,b,obs[0].time,0,reason);
    return chosen<0?best:a+map[chosen];
}

static ionospp_clock_ref_t pair_clock_ref(ionospp_iflc_pair_t pair)
{
    switch (pair) {
    case IONOSPP_IFPAIR_GPS_L1_L2:
    case IONOSPP_IFPAIR_GPS_L1_L5:
        return IONOSPP_CLKREF_GPS_L1_L2;
    case IONOSPP_IFPAIR_GLO_G1_G2: return IONOSPP_CLKREF_GLO_G1_G2;
    case IONOSPP_IFPAIR_GAL_E1_E5A: return IONOSPP_CLKREF_GAL_FNAV_E1_E5A;
    case IONOSPP_IFPAIR_GAL_E1_E5B: return IONOSPP_CLKREF_GAL_INAV_E1_E5B;
    case IONOSPP_IFPAIR_BDS_B1I_B3I: return IONOSPP_CLKREF_BDS_B1I_B3I;
    case IONOSPP_IFPAIR_BDS_B1I_B2I: return IONOSPP_CLKREF_BDS_B1I_B3I;
    case IONOSPP_IFPAIR_BDS_B1C_B2A: return IONOSPP_CLKREF_BDS_B1C_B2A;
    case IONOSPP_IFPAIR_BDS_B1I_B2A: return IONOSPP_CLKREF_ANDROID_GPS_ISB;
    case IONOSPP_IFPAIR_QZS_L1_L2:
    case IONOSPP_IFPAIR_QZS_L1_L5:
        return IONOSPP_CLKREF_QZS_L1_L2;
    default: return IONOSPP_CLKREF_UNKNOWN;
    }
}

static double max_toe_age(int sys)
{
    if (sys == SYS_GAL) return MAXDTOE_GAL + 1.0;
    if (sys == SYS_CMP) return MAXDTOE_CMP + 1.0;
    if (sys == SYS_QZS) return MAXDTOE_QZS + 1.0;
    return MAXDTOE + 1.0;
}

static int gal_clock_matches(const eph_t *eph, ionospp_iflc_pair_t pair)
{
    if (pair == IONOSPP_IFPAIR_GAL_E1_E5A) {
        /* RINEX stores the clock-reference flag in bit 8, whereas RTCM 1045
         * uses the compact data-source value 2. */
        return eph->code == 2 ||
               (eph->code & 0x0102) == 0x0102; /* F/NAV E5a + E1 */
    }
    if (pair == IONOSPP_IFPAIR_GAL_E1_E5B) {
        /* Android I/NAV and RTCM 1046 use compact value 1; RINEX uses the
         * E5b source plus bit 9 for the E1/E5b clock reference. */
        return eph->code == 1 || eph->code == 4 || eph->code == 0x0200 ||
               ((eph->code & 0x0200) && (eph->code & 0x0005));
    }
    return 1;
}

static int gal_clock_transfer(const eph_t *eph, ionospp_iflc_pair_t pair,
                               int allow_transfer, double *add)
{
    unsigned int need = GAL_BIAS_BGD_E1E5A | GAL_BIAS_BGD_E1E5B;
    *add = 0.0;
    if (gal_clock_matches(eph, pair)) return 1;
    if (!allow_transfer || (eph->bias_valid & need) != need ||
        !isfinite(eph->tgd[0]) || !isfinite(eph->tgd[1]) ||
        fabs(eph->tgd[0]) > 1E-5 || fabs(eph->tgd[1]) > 1E-5) return 0;
    /* b_E1 - b_IF(1,5x) = BGD(1,5x). Move the code IF to the
     * broadcast clock's datum, not the clock polynomial to a new datum. */
    if (pair == IONOSPP_IFPAIR_GAL_E1_E5A &&
        gal_clock_matches(eph, IONOSPP_IFPAIR_GAL_E1_E5B)) {
        *add = CLIGHT * (eph->tgd[0] - eph->tgd[1]);
        return 1;
    }
    if (pair == IONOSPP_IFPAIR_GAL_E1_E5B &&
        gal_clock_matches(eph, IONOSPP_IFPAIR_GAL_E1_E5A)) {
        *add = CLIGHT * (eph->tgd[1] - eph->tgd[0]);
        return 1;
    }
    return 0;
}

static int bds_legacy_eph(const eph_t *eph)
{
    return eph->flag == 0 || eph->flag == BDS_NAV_TYPE_D1 ||
           eph->flag == BDS_NAV_TYPE_D2;
}

static int bds_modern_bias_complete(const eph_t *eph,
                                    unsigned char code1, unsigned char code2)
{
    unsigned int need = 0U;
    if (code1 == CODE_L1D || code1 == CODE_L1X) {
        need |= BDS_BIAS_TGD_B1CP | BDS_BIAS_ISC_B1CD;
        if(code1==CODE_L1X&&eph->isc[0]!=0.0)return 0;
    }
    else if (code1 == CODE_L1P) need |= BDS_BIAS_TGD_B1CP;
    else return 0; /* X has no unambiguous component-specific ISC recipe */
    if (code2 == CODE_L5D || code2 == CODE_L5X) {
        need |= BDS_BIAS_TGD_B2AP | BDS_BIAS_ISC_B2AD;
        if(code2==CODE_L5X&&eph->isc[1]!=0.0)return 0;
    }
    else if (code2 == CODE_L5P) need |= BDS_BIAS_TGD_B2AP;
    else return 0;
    return (eph->bias_valid & need) == need;
}

static int android_isb_pair_complete(const obsd_t *obs,
                                     int slot1, int slot2)
{
    return ionospp_composite_bias(obs,slot1,NULL,NULL,NULL)&&
           ionospp_composite_bias(obs,slot2,NULL,NULL,NULL);
}

static int eph_matches(const eph_t *eph,const nav_t *nav,gtime_t time, int sys, ionospp_iflc_pair_t pair,
                       unsigned char code1, unsigned char code2,
                       int external_isb_complete, int allow_gal_transfer,
                       int check_clock_reference, int post_code_bias,
                       ionospp_iflc_reject_t *reject)
{
    /* Unknown health remains rejected, separately from a broadcast fault. */
    int h1=0,h2=0;
    if(sys==SYS_CMP){h1=ionospp_bds_signal_health(eph,nav,time,code1);h2=ionospp_bds_signal_health(eph,nav,time,code2);}
    else if(sys==SYS_GAL){
        if(eph->nav_family!=IONOSPP_NAV_REDCED&&!(eph->accuracy_flags&NAVQ_MISSING_ACCURACY)&&
           (eph->sisa_valid?eph->sisa_m<0:eph->sva>125)){if(reject)*reject=IONOSPP_IFLC_REJECT_SIGNAL_HEALTH;return 0;}
        h1=ionospp_gal_signal_health(eph,nav,time,code1);h2=ionospp_gal_signal_health(eph,nav,time,code2);
    } else if((sys==SYS_GPS||sys==SYS_QZS)&&(eph->nav_family==IONOSPP_NAV_CNAV||eph->nav_family==IONOSPP_NAV_CNAV2)){
        h1=ionospp_gps_signal_health(eph,nav,time,code1);h2=ionospp_gps_signal_health(eph,nav,time,code2);
    } else if(sys==SYS_QZS){h1=ionospp_qzss_signal_unhealthy(eph,code1);h2=ionospp_qzss_signal_unhealthy(eph,code2);}
    else h1=eph->svh!=0;
    if(h1||h2){if(reject)*reject=(h1>0||h2>0)?IONOSPP_IFLC_REJECT_SIGNAL_HEALTH:IONOSPP_IFLC_REJECT_SIGNAL_HEALTH_UNKNOWN;return 0;}
    /* Preserve fixed IF12's precise-product path: these polynomials supply
     * orbit/health only, not the clock datum used by satpos(). */
    if (!check_clock_reference) return 1;
    if ((sys == SYS_GPS || sys == SYS_QZS) && !external_isb_complete && !post_code_bias &&
        (eph->nav_family == IONOSPP_NAV_CNAV || eph->nav_family == IONOSPP_NAV_CNAV2 ||
         pair == IONOSPP_IFPAIR_GPS_L1_L5 || pair == IONOSPP_IFPAIR_QZS_L1_L5)) {
        double d1,d2;
        if (!ionospp_gps_signal_delay(eph,code1,&d1) || !ionospp_gps_signal_delay(eph,code2,&d2)) {
            if (reject) *reject = IONOSPP_IFLC_REJECT_MISSING_BIAS;
            return 0;
        }
    }
    double transfer;
    if (sys == SYS_GAL && !gal_clock_transfer(eph, pair, allow_gal_transfer, &transfer)) {
        if (reject) *reject = IONOSPP_IFLC_REJECT_CLOCK_REFERENCE;
        return 0;
    }
    if (sys == SYS_CMP) {
        if (pair == IONOSPP_IFPAIR_BDS_B1C_B2A) {
            if (external_isb_complete) return 1;
            if (eph->flag != BDS_NAV_TYPE_CNAV1 &&
                eph->flag != BDS_NAV_TYPE_CNAV2) {
                if (reject) *reject = IONOSPP_IFLC_REJECT_CLOCK_REFERENCE;
                return 0;
            }
            eph_t merged;ionospp_bds_bias_ephemeris(eph,nav,&merged);
            if (!bds_modern_bias_complete(&merged, code1, code2)) {
                if (reject) *reject = IONOSPP_IFLC_REJECT_MISSING_BIAS;
                return 0;
            }
        }
        else if (pair == IONOSPP_IFPAIR_BDS_B1I_B2A) {
            if (!external_isb_complete) {
                if (reject) *reject = IONOSPP_IFLC_REJECT_MISSING_BIAS;
                return 0;
            }
        }
        else if (!bds_legacy_eph(eph)) {
            if (reject) *reject = IONOSPP_IFLC_REJECT_CLOCK_REFERENCE;
            return 0;
        }
        else if (!external_isb_complete) {
            unsigned int need = BDS_BIAS_TGD_B1I;
            if (pair == IONOSPP_IFPAIR_BDS_B1I_B2I) need |= BDS_BIAS_TGD_B2I;
            if ((eph->bias_valid & need) != need) {
                if (reject) *reject = IONOSPP_IFLC_REJECT_MISSING_BIAS;
                return 0;
            }
        }
    }
    return 1;
}

static int select_bound_nav(const obsd_t *obs, const nav_t *nav,
                            ionospp_iflc_plan_t *plan)
{
    double best_age = DBL_MAX;
    ionospp_iflc_reject_t last_reject = IONOSPP_IFLC_REJECT_NO_EPHEMERIS;
    int i;
    int external_isb_complete = plan->allow_android_isb &&
            android_isb_pair_complete(obs, plan->slot1, plan->slot2);
    if (plan->sys == SYS_GLO) {
        for (i = 0; i < nav->ng; i++) {
            double age;
            unsigned q;double v;
            if (nav->geph[i].sat != obs->sat) continue;
            if(nav->geph[i].svh){last_reject=IONOSPP_IFLC_REJECT_SIGNAL_HEALTH;continue;}
            if(!ionospp_glo_quality(nav->geph+i,&q,&v)){last_reject=IONOSPP_IFLC_REJECT_NAV_ACCURACY;continue;}
            age = fabs(timediff(nav->geph[i].toe, obs->time));
            if (age <= MAXDTOE_GLO && age < best_age) {
                best_age = age;
                plan->geph_index = i;
                plan->quality_flags=q;
            }
        }
        if (plan->geph_index < 0) {
            plan->reject = last_reject;
            return 0;
        }
        return 1;
    }
    for (i = 0; i < nav->n; i++) {
        double age;
        ionospp_iflc_reject_t reject = IONOSPP_IFLC_REJECT_NO_EPHEMERIS;
        if (nav->eph[i].sat != obs->sat) continue;
        {unsigned q;if(!ionospp_nav_quality(nav->eph+i,&q)){last_reject=IONOSPP_IFLC_REJECT_NAV_ACCURACY;continue;}}
        age = fabs(timediff(nav->eph[i].toe, obs->time));
        if(nav->eph[i].nav_family==IONOSPP_NAV_REDCED) {
            double dt=timediff(obs->time,nav->eph[i].toe);
            if(dt<0||dt>600.0)continue;
            age+=10000.0; /* Complete CED is always preferred. */
        }
        else if (age > max_toe_age(plan->sys)) continue;
        /* Fixed and adaptive pairs must obey the same clock/health contract. */
        if (!eph_matches(nav->eph + i,nav,obs->time, plan->sys, plan->pair,
                         plan->code1, plan->code2, external_isb_complete,
                         plan->broadcast_clock && !plan->allow_android_isb,
                         plan->broadcast_clock || !plan->if12_legacy_compat,
                         plan->post_code_bias,
                         &reject)) {
            last_reject = reject;
            continue;
        }
        {
            ionospp_iflc_plan_t trial=*plan;double add,variance;
            trial.eph_index=i;
            if(!ionospp_signal_bias_resolve(obs,nav,&trial,plan->slot1,&add,&variance)||
               !ionospp_signal_bias_resolve(obs,nav,&trial,plan->slot2,&add,&variance)) {
                last_reject=IONOSPP_IFLC_REJECT_MISSING_BIAS;
                continue;
            }
        }
        if (age < best_age) {
            best_age = age;
            plan->eph_index = i;
            ionospp_nav_quality(nav->eph+i,&plan->quality_flags);
        }
    }
    if (plan->eph_index < 0) {
        plan->reject = last_reject;
        return 0;
    }
    if (plan->sys == SYS_GAL && plan->broadcast_clock) {
        const eph_t *eph = nav->eph + plan->eph_index;
        gal_clock_transfer(eph, plan->pair,
                plan->broadcast_clock && !plan->allow_android_isb,
                &plan->clock_transfer_m);
        plan->clock_ref = gal_clock_matches(eph, IONOSPP_IFPAIR_GAL_E1_E5A) ?
                IONOSPP_CLKREF_GAL_FNAV_E1_E5A : IONOSPP_CLKREF_GAL_INAV_E1_E5B;
    }
    return 1;
}

static int build_candidate(const obsd_t *obs, const nav_t *nav,
                           pair_candidate_t candidate,
                           int if12_legacy_compat,
                           int use_android_isb, int broadcast_clock,
                           int selector_domain, const prcopt_t *opt,
                           ionospp_iflc_plan_t *plan)
{
    double lam1, lam2;
    double gamma;
    double bias_variance1 = 0.0, bias_variance2 = 0.0;
    memset(plan, 0, sizeof(*plan));
    plan->strict = 1;
    plan->if12_legacy_compat = if12_legacy_compat;
    plan->post_code_bias = normalize_selector_domain(selector_domain) ==
            IONOSPP_SPP_DOMAIN_POSTPROCESSED;
    plan->allow_android_isb = !if12_legacy_compat && use_android_isb &&
            android_isb_pair_complete(obs, candidate.slot1, candidate.slot2);
    plan->broadcast_clock = broadcast_clock;
    plan->sat = obs->sat;
    plan->sys = satsys(obs->sat, NULL);
    plan->allow_missing_gps_civil_dcb =
            !if12_legacy_compat && plan->sys == SYS_GPS &&
            !obs->bias[candidate.slot1].realtime_device_only &&
            normalize_selector_domain(selector_domain) ==
                    IONOSPP_SPP_DOMAIN_POSTPROCESSED;
    plan->slot1 = candidate.slot1;
    plan->slot2 = candidate.slot2;
    plan->pair = candidate.pair;
    plan->clock_ref = pair_clock_ref(candidate.pair);
    plan->eph_index = -1;
    plan->geph_index = -1;
    plan->reject = IONOSPP_IFLC_REJECT_NO_PAIR;

    if (candidate.slot1 < 0 || candidate.slot1 >= NFREQ+NEXOBS ||
        candidate.slot2 < 0 || candidate.slot2 >= NFREQ+NEXOBS ||
        obs->P[candidate.slot1] == 0.0 || obs->P[candidate.slot2] == 0.0) return 0;
    if (!isfinite(obs->P[candidate.slot1]) || !isfinite(obs->P[candidate.slot2]) ||
        obs->P[candidate.slot1] < 0.0 || obs->P[candidate.slot2] < 0.0 ||
        !isfinite(obs->Pstd[candidate.slot1]) || !isfinite(obs->Pstd[candidate.slot2]) ||
        obs->Pstd[candidate.slot1] < 0.0 || obs->Pstd[candidate.slot2] < 0.0 ||
        obs->Pstd_state[candidate.slot1] == 3 || obs->Pstd_state[candidate.slot2] == 3 ||
        !isfinite(obs->alignment_std[candidate.slot1]) || !isfinite(obs->alignment_std[candidate.slot2]) ||
        obs->alignment_std[candidate.slot1] < 0 || obs->alignment_std[candidate.slot2] < 0) {
        plan->reject = IONOSPP_IFLC_REJECT_INVALID_VARIANCE;
        return 0;
    }
    plan->code1 = obs->code[candidate.slot1];
    plan->code2 = obs->code[candidate.slot2];
    if (!pair_codes_match(plan->sys, plan->pair, plan->code1, plan->code2)) return 0;
    if (plan->allow_android_isb && plan->sys == SYS_CMP &&
        android_isb_pair_complete(obs, plan->slot1, plan->slot2)) {
        plan->clock_ref = IONOSPP_CLKREF_ANDROID_GPS_ISB;
    }
    if (!select_bound_nav(obs, nav, plan)) return 0;
    if(plan->sys==SYS_QZS&&plan->eph_index>=0&&
       (nav->eph[plan->eph_index].nav_family==IONOSPP_NAV_CNAV||nav->eph[plan->eph_index].nav_family==IONOSPP_NAV_CNAV2))
        plan->clock_ref=IONOSPP_CLKREF_QZS_L1CP_L5Q;
    {int b1=ionospp_signal_band(plan->sys,plan->code1),b2=ionospp_signal_band(plan->sys,plan->code2);
     if(b1<0||b2<0)return 0;
     lam1 = nav->lam[obs->sat - 1][b1];
     lam2 = nav->lam[obs->sat - 1][b2];}
    if (plan->sys == SYS_GLO) {
        int channel = nav->geph[plan->geph_index].frq;
        if (channel < -7 || channel > 6) {
            plan->reject = IONOSPP_IFLC_REJECT_INVALID_VARIANCE;
            return 0;
        }
        lam1 = CLIGHT / (FREQ1_GLO + DFRQ1_GLO * channel);
        lam2 = CLIGHT / (FREQ2_GLO + DFRQ2_GLO * channel);
    }
    if (!isfinite(lam1) || !isfinite(lam2) || lam1 <= 0.0 || lam2 <= 0.0) {
        plan->reject = IONOSPP_IFLC_REJECT_INVALID_VARIANCE;
        return 0;
    }
    if (!ionospp_signal_bias_resolve(obs, nav, plan, plan->slot1,
                                     &plan->add1, &bias_variance1) ||
        !ionospp_signal_bias_resolve(obs, nav, plan, plan->slot2,
                                     &plan->add2, &bias_variance2)) {
        plan->reject = IONOSPP_IFLC_REJECT_MISSING_BIAS;
        return 0;
    }
    gamma = SQR_(lam2) / SQR_(lam1);
    if (!isfinite(gamma) || fabs(gamma - 1.0) < 1E-12) {
        plan->reject = IONOSPP_IFLC_REJECT_INVALID_VARIANCE;
        return 0;
    }
    plan->coeff1 = gamma / (gamma - 1.0);
    plan->coeff2 = -1.0 / (gamma - 1.0);
    plan->noise_factor = if12_legacy_compat ? SQR_(3.0) :
            SQR_(plan->coeff1) * cn0_variance_scale(obs->SNR[plan->slot1]) +
            SQR_(plan->coeff2) * cn0_variance_scale(obs->SNR[plan->slot2]);
    if (!isfinite(plan->noise_factor) || plan->noise_factor <= 0.0) {
        plan->reject = IONOSPP_IFLC_REJECT_INVALID_VARIANCE;
        return 0;
    }
    plan->pseudorange = plan->coeff1 * (obs->P[plan->slot1] + plan->add1) +
                        plan->coeff2 * (obs->P[plan->slot2] + plan->add2);
    if (!isfinite(plan->pseudorange) || plan->pseudorange == 0.0) {
        plan->reject = IONOSPP_IFLC_REJECT_INVALID_VARIANCE;
        return 0;
    }
    if (!if12_legacy_compat && ((obs->Pstd[plan->slot1] > IFLC_MAX_PSTD_M) ||
        (obs->Pstd[plan->slot2] > IFLC_MAX_PSTD_M))) {
        plan->reject = IONOSPP_IFLC_REJECT_INVALID_VARIANCE;
        return 0;
    }
    if (!if12_legacy_compat) {
        int s1=plan->slot1,s2=plan->slot2;
        int h1=obs->Pstd_state[s1]==2 || (!obs->Pstd_state[s1]&&obs->Pstd[s1]>0);
        int h2=obs->Pstd_state[s2]==2 || (!obs->Pstd_state[s2]&&obs->Pstd[s2]>0);
        double v1=(h1?SQR_(obs->Pstd[s1]):0)+SQR_(obs->alignment_std[s1]);
        double v2=(h2?SQR_(obs->Pstd[s2]):0)+SQR_(obs->alignment_std[s2]);
        plan->raw_variance_presence=h1|(h2<<1);
        plan->covariance_policy=opt->if_covariance_bound;
        plan->raw_variance=SQR_(plan->coeff1)*v1+SQR_(plan->coeff2)*v2;
        if(opt->if_covariance_bound)plan->raw_variance+=2*fabs(plan->coeff1*plan->coeff2)*sqrt(v1*v2);
        plan->has_raw_variance=h1||h2||v1>0||v2>0;
    }
    plan->bias_variance = SQR_(0.30) + ((if12_legacy_compat && !(plan->quality_flags&NAVQ_APPROXIMATE_BIAS)) ? 0.0 :
            SQR_(plan->coeff1) * bias_variance1 +
            SQR_(plan->coeff2) * bias_variance2);
    plan->geometry_free_variance = SQR_(obs->Pstd[plan->slot1]) +
            SQR_(obs->Pstd[plan->slot2]) + SQR_(obs->alignment_std[plan->slot1]) +
            SQR_(obs->alignment_std[plan->slot2]) + bias_variance1 + bias_variance2;
    if(!if12_legacy_compat&&opt->if_covariance_bound)
        plan->geometry_free_variance+=2*sqrt(
            (SQR_(obs->Pstd[plan->slot1])+SQR_(obs->alignment_std[plan->slot1]))*
            (SQR_(obs->Pstd[plan->slot2])+SQR_(obs->alignment_std[plan->slot2])));
    if(plan->allow_android_isb){
        /* Android does not supply the cross-signal covariance. A shared
         * reference is not evidence of independence. Bound its contribution. */
        plan->bias_variance=SQR_(.30)+SQR_(fabs(plan->coeff1)*sqrt(bias_variance1)+fabs(plan->coeff2)*sqrt(bias_variance2));
        plan->geometry_free_variance+=2*sqrt(bias_variance1*bias_variance2);
    }
    if (!isfinite(plan->bias_variance) || plan->bias_variance <= 0.0) {
        plan->reject = IONOSPP_IFLC_REJECT_INVALID_VARIANCE;
        return 0;
    }
    plan->valid = 1;
    plan->reject = IONOSPP_IFLC_OK;
    return 1;
}

static int build_best_candidate(const obsd_t *obs,const nav_t *nav,pair_candidate_t pair,
        int fixed,int android_isb,int broadcast,int domain,const prcopt_t *opt,ionospp_iflc_plan_t *best) {
    int i,j,sys=satsys(obs->sat,NULL);double score=DBL_MAX;
    memset(best,0,sizeof(*best));best->reject=IONOSPP_IFLC_REJECT_NO_PAIR;
    for(i=0;i<NFREQ+NEXOBS;i++)for(j=0;j<NFREQ+NEXOBS;j++) {
        pair_candidate_t candidate=pair;ionospp_iflc_plan_t trial;double value;
        if((fixed&&(i!=pair.slot1||j!=pair.slot2))||
           (i!=pair.slot1&&i<NFREQ)||(j!=pair.slot2&&j<NFREQ)||
           ionospp_signal_band(sys,obs->code[i])!=pair.slot1||
           ionospp_signal_band(sys,obs->code[j])!=pair.slot2)continue;
        if(android_isb&&!android_isb_pair_complete(obs,i,j))continue;
        candidate.slot1=i;candidate.slot2=j;
        if(!build_candidate(obs,nav,candidate,fixed,android_isb,broadcast,domain,opt,&trial)) {
            if(!best->valid&&trial.reject>best->reject)best->reject=trial.reject;
            continue;
        }
        value=candidate_score_m2(&trial);
        if(value<score||(value==score&&(trial.code1<best->code1||
           (trial.code1==best->code1&&trial.code2<best->code2)))) {*best=trial;score=value;}
    }
    return best->valid;
}

static void sort_small(double *values, int n)
{
    int i, j;
    for (i = 1; i < n; i++) {
        double value = values[i];
        for (j = i; j > 0 && values[j - 1] > value; j--) values[j] = values[j - 1];
        values[j] = value;
    }
}

static int apply_geometry_free_check(const obsd_t *obs, int n,
                                     ionospp_iflc_plan_t *plans)
{
    int i, valid = 0;
    unsigned char reject[MAXOBS] = {0};
    for (i = 0; i < n && i < MAXOBS; i++) {
        double values[MAXOBS], median, current, sigma, limit;
        int j, count = 0;
        ionospp_iflc_plan_t *plan = plans + i;
        if (!plan->valid) continue;
        for (j = 0; j < n && j < MAXOBS; j++) {
            ionospp_iflc_plan_t *other = plans + j;
            if (!other->valid || other->sys != plan->sys || other->pair != plan->pair) continue;
            values[count++] = (obs[j].P[other->slot1] + other->add1) -
                              (obs[j].P[other->slot2] + other->add2);
        }
        if (count >= 3) {
            sort_small(values, count);
            median = (count & 1) ? values[count / 2] :
                    0.5 * (values[count / 2 - 1] + values[count / 2]);
            current = (obs[i].P[plan->slot1] + plan->add1) -
                      (obs[i].P[plan->slot2] + plan->add2);
            sigma = sqrt(plan->geometry_free_variance);
            limit = fmax(IFLC_GF_ABSOLUTE_LIMIT_M, 6.0 * sigma);
            if (!isfinite(current) || fabs(current - median) > limit) {
                plan->geometry_free_suspect = 1;
                plan->geometry_free_delta = isfinite(current) ?
                        fabs(current - median) : INFINITY;
                plan->geometry_free_limit = limit;
                /* This deliberately very loose 100 m/6-sigma gate is only a
                 * pre-admission gross-error check. It does not replace the
                 * post-fit global test or robust FDE. */
                reject[i] = 1;
            }
        }
    }
    for (i = 0; i < n && i < MAXOBS; i++) {
        if (reject[i]) {
            plans[i].valid = 0;
            plans[i].reject = IONOSPP_IFLC_REJECT_GEOMETRY_FREE;
        }
        if (plans[i].valid) valid++;
    }
    return valid;
}

int ionospp_iflc_build_epoch(const obsd_t *obs, int n, const nav_t *nav,
                             const prcopt_t *opt, int selector_domain,
                             ionospp_iflc_plan_t *plans)
{
    ionospp_iflc_plan_t (*candidates_by_obs)[IFLC_MAX_PAIR_CANDIDATES] = NULL;
    ionospp_iflc_reject_t *strongest_by_obs = NULL;
    int *candidate_count_by_obs = NULL;
    pair_aggregate_t aggregates[IFLC_MAX_PAIR_AGGREGATES];
    int i, valid = 0, aggregate_count = 0, obs_count;
    if (!obs || !nav || !opt || !plans) return 0;

    obs_count = n < MAXOBS ? n : MAXOBS;
    if (obs_count <= 0) return 0;
    memset(plans, 0, (size_t)obs_count * sizeof(*plans));
    /* Post IF12 freezes the reference frequencies AND header-selected codes
     * per satellite. Reuse the normal bound-navigation/bias builder: the old
     * compatibility flag must not remove BDS TGD, Galileo clock transfer, DCB,
     * health checks or signal-dependent variances. Auto/realtime stay below. */
    if(opt->ionoopt==IONOOPT_IF12&&
       normalize_selector_domain(selector_domain)==IONOSPP_SPP_DOMAIN_POSTPROCESSED){
        for(i=0;i<obs_count;i++){
            pair_candidate_t pair;int first,second,sys=satsys(obs[i].sat,NULL);
            plans[i].sat=obs[i].sat;plans[i].sys=sys;
            plans[i].eph_index=plans[i].geph_index=-1;
            plans[i].reject=IONOSPP_IFLC_REJECT_NO_PAIR;
            if(obs[i].sat<=0||obs[i].sat>MAXSAT||!(sys&opt->navsys)||
               !default_if12_pair_for_system(sys,&pair)||
               !ionospp_post_if12_slots(obs+i,opt->rnxopt,&first,&second))continue;
            pair.slot1=first;pair.slot2=second;
            build_candidate(obs+i,nav,pair,0,0,opt->sateph==EPHOPT_BRDC,
                            selector_domain,opt,plans+i);
        }
        return apply_geometry_free_check(obs,obs_count,plans);
    }
    candidates_by_obs = (ionospp_iflc_plan_t (*)[8])calloc((size_t)obs_count, sizeof(*candidates_by_obs));
    strongest_by_obs = (ionospp_iflc_reject_t*)calloc((size_t)obs_count, sizeof(*strongest_by_obs));
    candidate_count_by_obs = (int*)calloc((size_t)obs_count, sizeof(*candidate_count_by_obs));
    if (!candidates_by_obs || !strongest_by_obs || !candidate_count_by_obs) {
        free(candidates_by_obs);
        free(strongest_by_obs);
        free(candidate_count_by_obs);
        return 0;
    }

    memset(aggregates, 0, sizeof(aggregates));
    for (i = 0; i < obs_count; i++) {
        pair_candidate_t candidates[IFLC_MAX_PAIR_CANDIDATES];
        ionospp_iflc_reject_t strongest = IONOSPP_IFLC_REJECT_NO_PAIR;
        int count, k;
        memset(plans + i, 0, sizeof(plans[i]));
        plans[i].sat = obs[i].sat;
        plans[i].sys = satsys(obs[i].sat, NULL);
        plans[i].eph_index = plans[i].geph_index = -1;
        plans[i].reject = IONOSPP_IFLC_REJECT_NO_PAIR;
        if (obs[i].sat <= 0 || obs[i].sat > MAXSAT ||
            !(plans[i].sys & opt->navsys)) continue;
        count = opt->ionoopt == IONOOPT_IF12 ?
                configured_if12_candidate(plans[i].sys, opt, candidates) :
                pair_candidates(plans[i].sys, candidates);
        for (k = 0; k < count; k++) {
          int mode, legacy = opt->ionoopt == IONOOPT_IF12 && opt->if12_legacy_compat;
          int modes = legacy ? 1 : 2;
          for (mode = 0; mode < modes; mode++) {
            ionospp_iflc_plan_t trial;
            /* Enumerate an all-Full-ISB pair and a broadcast/DCB pair as
             * separate datums. Never mix them under one constellation clock. */
            if (build_best_candidate(obs + i, nav, candidates[k],
                                legacy,
                                mode, opt->sateph == EPHOPT_BRDC,
                                selector_domain, opt, &trial)) {
                if (candidate_count_by_obs[i] < IFLC_MAX_PAIR_CANDIDATES) {
                    int aggregate_index;
                    int realtime=normalize_selector_domain(selector_domain)==IONOSPP_SPP_DOMAIN_REALTIME;
                    unsigned char c1=(!realtime&&(trial.allow_android_isb||trial.if12_legacy_compat))?0:trial.code1;
                    unsigned char c2=(!realtime&&(trial.allow_android_isb||trial.if12_legacy_compat))?0:trial.code2;
                    unsigned long long reference=realtime?realtime_pair_reference(obs+i,&trial):0;
                    candidates_by_obs[i][candidate_count_by_obs[i]++] = trial;
                    aggregate_index = aggregate_find(aggregates, aggregate_count,
                                                     trial.sys, trial.pair, trial.allow_android_isb,c1,c2,reference);
                    if (aggregate_index < 0 &&
                        aggregate_count < IFLC_MAX_PAIR_AGGREGATES) {
                        aggregate_index = aggregate_count++;
                        aggregates[aggregate_index].sys = trial.sys;
                        aggregates[aggregate_index].pair = trial.pair;
                        aggregates[aggregate_index].android_isb = trial.allow_android_isb;
                        aggregates[aggregate_index].code1=c1;aggregates[aggregate_index].code2=c2;
                        aggregates[aggregate_index].reference=reference;
                    }
                    if (aggregate_index >= 0) {
                        aggregates[aggregate_index].count++;
                        aggregates[aggregate_index].score_sum +=
                                candidate_score_m2(&trial);
                    }
                }
            }
            else if (trial.reject > strongest) strongest = trial.reject;
          }
        }
        strongest_by_obs[i] = strongest;
        /* No aggregate is created when every candidate fails. Preserve the
         * most specific admission failure now; otherwise the selection loop
         * below is skipped and the epoch is incorrectly reported as NO_PAIR. */
        if (candidate_count_by_obs[i] == 0) {
            plans[i].reject = strongest;
        }
    }

    /* Both fixed IF12 and Auto select exactly one pair for each constellation. This prevents a
     * single constellation ISB state from having to absorb several different
     * receiver inter-frequency code biases in the same epoch. */
    const int system_order[] = {SYS_GPS, SYS_GLO, SYS_GAL, SYS_CMP, SYS_QZS};
    for (i = 0; i < 5; i++) {
        const pair_aggregate_t *best = NULL;
        const pair_aggregate_t *selected;
        int j, k, required_mode = -1, sys = system_order[i];
        for (j = 0; j < aggregate_count; j++) {
            if (aggregates[j].sys != sys ||
                (required_mode >= 0 && aggregates[j].android_isb != required_mode)) continue;
            if (opt->ionoopt == IONOOPT_IF12 && opt->if12_legacy_compat) {
                if (!best || pair_preference(aggregates[j].sys, aggregates[j].pair) <
                             pair_preference(best->sys, best->pair)) best = aggregates + j;
            }
            else if (aggregate_better(aggregates + j, best)) best = aggregates + j;
        }
        if (!best) continue;
        int selection_reason=0;
        selected = normalize_selector_domain(selector_domain)==IONOSPP_SPP_DOMAIN_REALTIME&&
                   !opt->if12_legacy_compat ?
                realtime_code_select(opt->ionoopt,i,aggregates,aggregate_count,best,obs,&selection_reason):
                opt->ionoopt == IONOOPT_IF12 ? best :
                select_pair_with_hysteresis(selector_domain, opt->ionoopt,
                                            sys, aggregates, aggregate_count,
                                            best, obs[0].time, required_mode);
        for (j = 0; j < obs_count; j++) {
            if (plans[j].sys != sys) continue;
            for (k = 0; k < candidate_count_by_obs[j]; k++) {
                if (candidates_by_obs[j][k].pair == selected->pair &&
                    (!selected->code1||(candidates_by_obs[j][k].code1==selected->code1&&
                     candidates_by_obs[j][k].code2==selected->code2))&&
                    candidates_by_obs[j][k].allow_android_isb == selected->android_isb) {
                    if(normalize_selector_domain(selector_domain)==IONOSPP_SPP_DOMAIN_REALTIME&&
                       realtime_pair_reference(obs+j,&candidates_by_obs[j][k])!=selected->reference)continue;
                    plans[j] = candidates_by_obs[j][k];
                    if(normalize_selector_domain(selector_domain)==IONOSPP_SPP_DOMAIN_REALTIME){
                        plans[j].selection_reason=selection_reason;
                        plans[j].selection_score_m2=selected->score_sum/selected->count;
                    }
                    valid++;
                    break;
                }
            }
            if (k >= candidate_count_by_obs[j]) {
                plans[j].reject = candidate_count_by_obs[j] > 0 ?
                        IONOSPP_IFLC_REJECT_NO_PAIR : strongest_by_obs[j];
            }
        }
    }
    /* Fixed and Auto share admission checks. Only explicit historical
     * compatibility omits the loose geometry-free precheck. */
    if (opt->ionoopt == IONOOPT_IFLC_AUTO || !opt->if12_legacy_compat) {
        valid = apply_geometry_free_check(obs, obs_count, plans);
    }
    free(candidates_by_obs);
    free(strongest_by_obs);
    free(candidate_count_by_obs);
    return valid;
}
