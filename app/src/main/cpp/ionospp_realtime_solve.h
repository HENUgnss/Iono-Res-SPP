#ifndef IONOSPP_REALTIME_SOLVE_H
#define IONOSPP_REALTIME_SOLVE_H

#include <limits.h>

#include "ionospp_android_constellation.h"

/* Native realtime processing, with platform-specific callbacks outside this file. */
static void free_realtime_nav_snapshot(void)
{
    g_realtime_batch_gim_version=0;
    if (!g_realtime_batch_nav_snapshot) return;
    freenav(g_realtime_batch_nav_snapshot, 0xFF);
    free(g_realtime_batch_nav_snapshot);
    g_realtime_batch_nav_snapshot = NULL;
}

static void free_realtime_obs_snapshot(void)
{
    free(g_realtime_batch_obs_snapshot);
    g_realtime_batch_obs_snapshot = NULL;
    g_realtime_batch_obs_count = 0;
    g_realtime_batch_written_slots = 0;
    g_realtime_batch_drop_snr = 0;
    g_realtime_batch_drop_no_obs = 0;
}

/* Clone only data used by broadcast-ephemeris SPP.  Precise products and TEC
 * are model-specific and are therefore deliberately not shared. */
static nav_t *clone_realtime_broadcast_nav(const nav_t *src)
{
    nav_t *dst;
    if (!src) return NULL;
    dst = (nav_t *)calloc(1, sizeof(*dst));
    if (!dst) return NULL;
    *dst = *src;
    dst->ion_records=NULL;dst->nion=dst->nionmax=0;
    dst->bds_ion_headers=NULL;dst->nbds_ion_headers=dst->nbds_ion_headers_max=0;
    dst->gal_ion_headers=NULL;dst->ngal_ion_headers=dst->ngal_ion_headers_max=0;
    dst->eph = NULL;
    dst->geph = NULL;
    dst->peph = NULL;
    dst->pclk = NULL;
    dst->tec = NULL;
    dst->erp.data = NULL;
    dst->ne = dst->nemax = 0;
    dst->nc = dst->ncmax = 0;
    dst->nt = dst->ntmax = 0;
    dst->erp.n = dst->erp.nmax = 0;
    if (src->n > 0) {
        dst->eph = (eph_t *)malloc((size_t)src->n * sizeof(*dst->eph));
        if (!dst->eph) goto fail;
        memcpy(dst->eph, src->eph, (size_t)src->n * sizeof(*dst->eph));
        dst->n = dst->nmax = src->n;
    } else {
        dst->n = dst->nmax = 0;
    }
    if (src->ng > 0) {
        dst->geph = (geph_t *)malloc((size_t)src->ng * sizeof(*dst->geph));
        if (!dst->geph) goto fail;
        memcpy(dst->geph, src->geph, (size_t)src->ng * sizeof(*dst->geph));
        dst->ng = dst->ngmax = src->ng;
    } else {
        dst->ng = dst->ngmax = 0;
    }
    if(!ionospp_ion_clone(dst,src))goto fail;
    return dst;
fail:
    freenav(dst, 0xFF);
    free(dst);
    return NULL;
}

static unsigned long long realtime_nav_fingerprint(const nav_t *nav, int source_mask)
{
    unsigned long long hash = 1469598103934665603ULL;
    int i;
#define HASH_NAV_VALUE(v) do { \
    unsigned long long _x = (unsigned long long)(v); \
    hash ^= _x; hash *= 1099511628211ULL; \
} while (0)
    if (!nav) return 0;
    HASH_NAV_VALUE(source_mask);
    HASH_NAV_VALUE(nav->n);
    HASH_NAV_VALUE(nav->ng);
    HASH_NAV_VALUE(nav->ion_gal_valid);
    HASH_NAV_VALUE(nav->ion_cmp_valid);
    HASH_NAV_VALUE(nav->nion);
    HASH_NAV_VALUE(nav->nbds_ion_headers);
    HASH_NAV_VALUE(nav->ngal_ion_headers);
    HASH_NAV_VALUE(nav->gal_ion_header_rejected);
    for(i=0;i<nav->ngal_ion_headers;i++){size_t k;const unsigned char *r=(const unsigned char*)(nav->gal_ion_headers+i);
        for(k=0;k<sizeof(*nav->gal_ion_headers);k++)HASH_NAV_VALUE(r[k]);}
    for(i=0;i<nav->nbds_ion_headers;i++){size_t k;const unsigned char *r=(const unsigned char*)(nav->bds_ion_headers+i);
        for(k=0;k<sizeof(*nav->bds_ion_headers);k++)HASH_NAV_VALUE(r[k]);}
    for(i=0;i<nav->nion;i++){size_t k;const unsigned char *r=(const unsigned char*)(nav->ion_records+i);
        for(k=0;k<sizeof(*nav->ion_records);k++)HASH_NAV_VALUE(r[k]);}
    for (i = 0; i < nav->n; i++) {
        HASH_NAV_VALUE(nav->eph[i].sat);
        HASH_NAV_VALUE(nav->eph[i].iode);
        HASH_NAV_VALUE(nav->eph[i].iodc);
        HASH_NAV_VALUE(nav->eph[i].toe.time);
        HASH_NAV_VALUE(nav->eph[i].svh);
    }
    for (i = 0; i < nav->ng; i++) {
        HASH_NAV_VALUE(nav->geph[i].sat);
        HASH_NAV_VALUE(nav->geph[i].iode);
        HASH_NAV_VALUE(nav->geph[i].toe.time);
        HASH_NAV_VALUE(nav->geph[i].svh);
    }
#undef HASH_NAV_VALUE
    return hash;
}

static int feed_gps_l1ca_ephemeris(        int prn, int week, int iode, int iodc, int sva, int svh,
        int code, int flag, double toes, double toc, double A, double e,
        double i0, double OMG0, double omg, double M0, double deln,
        double OMGd, double idot, double crc, double crs, double cuc,
        double cus, double cic, double cis, double f0, double f1,
        double f2, double tgd, double fit,double transmitted_tow)
{
    eph_t eph;
    int sat;
    memset(&eph, 0, sizeof(eph));
    sat = satno(SYS_GPS, (int)prn);
    if (sat <= 0 || week <= 0 || A <= 0.0||!isfinite(transmitted_tow)||transmitted_tow<0||transmitted_tow>=604800.) return 0;

    eph.sat = sat;
    eph.week = (int)week;
    eph.iode = (int)iode;
    eph.iodc = (int)iodc;
    eph.sva = (int)sva;
    eph.svh = (int)svh;
    eph.code = (int)code;
    eph.flag = (int)flag;
    eph.toes = (double)toes;
    eph.toe = gpst2time((int)week, (double)toes);
    eph.toc = gpst2time((int)week, (double)toc);
    eph.ttr = gpst2time((int)week,transmitted_tow);
    if(timediff(eph.toe,eph.ttr)>302400.)eph.toe=timeadd(eph.toe,-604800.);
    else if(timediff(eph.toe,eph.ttr)<-302400.)eph.toe=timeadd(eph.toe,604800.);
    if(timediff(eph.toc,eph.ttr)>302400.)eph.toc=timeadd(eph.toc,-604800.);
    else if(timediff(eph.toc,eph.ttr)<-302400.)eph.toc=timeadd(eph.toc,604800.);
    eph.A = (double)A;
    eph.e = (double)e;
    eph.i0 = (double)i0;
    eph.OMG0 = (double)OMG0;
    eph.omg = (double)omg;
    eph.M0 = (double)M0;
    eph.deln = (double)deln;
    eph.OMGd = (double)OMGd;
    eph.idot = (double)idot;
    eph.crc = (double)crc;
    eph.crs = (double)crs;
    eph.cuc = (double)cuc;
    eph.cus = (double)cus;
    eph.cic = (double)cic;
    eph.cis = (double)cis;
    eph.f0 = (double)f0;
    eph.f1 = (double)f1;
    eph.f2 = (double)f2;
    eph.tgd[0] = (double)tgd;
    eph.bias_valid|=GPS_BIAS_TGD;
    eph.fit = (double)fit;

    return ionospp_android_nav_add_gps_eph(&eph) ? 1 : 0;
}

/* Runs single-epoch SPP from raw signals, retaining same-band alternatives. */
IONOSPP_DRIVER_API int run_spp_from_raw(const char *nav_file, int ionoopt, const char *cnav_path,
    const char *tec_path, const char *dcb_path, int64_t time_nanos, int64_t full_bias_nanos, double bias_nanos,
    const int *const_types, const int *svids, const int *freq_index,
    const double *pseudorange_m, const double *carrier_phase_cyc, const float *doppler_hz,
    const float *doppler_std_mps, const float *cn0_dbhz,
    const float *pseudorange_std_m, const double *satellite_isb_s,
    const double *satellite_isb_std_s,
    const unsigned char *satellite_isb_valid, int isb_reference_constellation,
    const double *initial_rr,
    double snr_mask_dbhz,
    double elmask_deg,
    const int *code_indicator, int count,
    SppResult *result)
#if defined(IONOSPP_ANDROID_CPP_SOLVER) && !defined(IONOSPP_DRIVER_IMPLEMENTATION)
;
#else
{
    nav_t *nav = NULL;
    obsd_t *obs_epoch = NULL;
    prcopt_t *opt = NULL;
    sol_t sol = {0};
    sol_t initial_sol = {0};
    double *azel = NULL;
    ssat_t *ssat = NULL;
    ionospp_spp_context_t *spp_context = NULL;
    char msg[256] = {0};
    int ret = 0;
    int i, j, sys, sat_no, n_obs = 0;
    int sys_list[MAXSAT], sat_list[MAXSAT];
    int drop_sys_map = 0, drop_sat_map = 0, drop_snr = 0, written_slots = 0;
    int drop_bad_freq = 0;
    int drop_no_obs = 0, drop_no_eph = 0;
    int ntrip_eph_cnt = 0, ntrip_geph_cnt = 0, android_eph_cnt = 0;
    int sbas_fresh_igp = 0;
    int requested_ionoopt = ionoopt;
    int gim_cache_attached = 0;
    int week = -1;
    gtime_t gt;
    int f;
    int using_batch_obs_snapshot = 0;
    double ion_parameters[9] = {0};

    if (count <= 0 || count > MAXRAWSIG || !const_types || !svids || !pseudorange_m) {
        result->failure_stage = SPP_STAGE_OBSERVATION_ADMISSION;
        result->failure_code = SPP_FAILURE_INSUFFICIENT_OBSERVATIONS;
        result->integrity_status = SPP_INTEGRITY_FAILED;
        strncpy(result->error_msg, "invalid raw obs count or null arrays", sizeof(result->error_msg) - 1);
        return 0;
    }
    if (snr_mask_dbhz < 0.0) snr_mask_dbhz = 0.0;
    if (snr_mask_dbhz > 60.0) snr_mask_dbhz = 60.0;

    if (g_realtime_batch_nav_capture && g_realtime_batch_obs_snapshot) {
        n_obs = g_realtime_batch_obs_count;
        using_batch_obs_snapshot = 1;
    } else {
        /* Deduplicate by (system, satellite number) to build the unique satellite list. */
        for (i = 0; i < count; i++) {
            sys = ionospp_android_const_to_sys(const_types[i]);
            if (sys == SYS_NONE) { drop_sys_map++; continue; }
            sat_no = satno(sys, svids[i]);
            if (sat_no <= 0) { drop_sat_map++; continue; }
            for (j = 0; j < n_obs; j++)
                if (sys_list[j] == sys && sat_list[j] == sat_no) break;
            if (j >= n_obs) {
                if (n_obs >= MAXSAT) continue;
                sys_list[n_obs] = sys;
                sat_list[n_obs] = sat_no;
                n_obs++;
            }
        }
    }
    nav = (nav_t *)calloc(1, sizeof(nav_t));
    obs_epoch = (obsd_t *)calloc((size_t)n_obs, sizeof(obsd_t));
    azel = (double *)calloc((size_t)n_obs * 2U, sizeof(double));
    ssat = (ssat_t *)calloc(MAXSAT, sizeof(ssat_t));
    spp_context = (ionospp_spp_context_t *)calloc(1, sizeof(*spp_context));
    opt = (prcopt_t *)malloc(sizeof(*opt));
    if (!nav || !obs_epoch || !azel || !ssat || !spp_context || !opt) {
        LOGE("run_spp_from_raw: alloc failed");
        strncpy(result->error_msg, "memory alloc failed", sizeof(result->error_msg) - 1);
        goto cleanup;
    }
    spp_context->selector_domain = IONOSPP_SPP_DOMAIN_REALTIME;

    {
        long long delta,remainder;
        if(full_bias_nanos==LLONG_MIN||!isfinite(bias_nanos)||
           (full_bias_nanos>0&&time_nanos<LLONG_MIN+full_bias_nanos)||
           (full_bias_nanos<0&&time_nanos>LLONG_MAX+full_bias_nanos)) {
            strncpy(result->error_msg,"invalid GNSS receiver clock",sizeof(result->error_msg)-1);goto cleanup;
        }
        delta=time_nanos-full_bias_nanos;if(delta<0){strncpy(result->error_msg,"negative GNSS epoch",sizeof(result->error_msg)-1);goto cleanup;}
        week=(int)(delta/604800000000000LL);remainder=delta%604800000000000LL;
        gt=gpst2time(week,(double)(remainder/1000000000LL));
        gt=timeadd(gt,((double)(remainder%1000000000LL)-bias_nanos)*1E-9);
    }

    if (using_batch_obs_snapshot) {
        memcpy(obs_epoch, g_realtime_batch_obs_snapshot,
               (size_t)n_obs * sizeof(*obs_epoch));
        written_slots = g_realtime_batch_written_slots;
        drop_snr = g_realtime_batch_drop_snr;
        drop_no_obs = g_realtime_batch_drop_no_obs;
    } else {
        for (j = 0; j < n_obs; j++) {
            memset(&obs_epoch[j], 0, sizeof(obsd_t));
            obs_epoch[j].time = gt;
            obs_epoch[j].sat = (unsigned char)sat_list[j];
            obs_epoch[j].sat_isb_ref_sys =
                    ionospp_android_const_to_sys(isb_reference_constellation);
        }

        /* Populate each satellite's P[f], L[f], D[f], and code[f] from observation slots. */
        for (i = 0; i < count; i++) {
        sys = ionospp_android_const_to_sys(const_types[i]);
        if (sys == SYS_NONE) continue;
        sat_no = satno(sys, svids[i]);
        if (sat_no <= 0) continue;
        for (j = 0; j < n_obs; j++)
            if (sys_list[j] == sys && sat_list[j] == sat_no) break;
        if (j >= n_obs) continue;
        if (cn0_dbhz != NULL &&
            (!isfinite((double)cn0_dbhz[i]) || cn0_dbhz[i] <= 0.0f ||
             cn0_dbhz[i] < (float)snr_mask_dbhz)) {
            drop_snr++;
            continue;
        }
        if (freq_index == NULL || freq_index[i] < 0 || freq_index[i] >= NFREQ) {
            drop_bad_freq++;
            continue;
        }
        obsd_t candidate = {0};
        f = freq_index[i];
        if(code_indicator==NULL||code_indicator[i]<=0||code_indicator[i]>MAXCODE||
           !getcodepri(sys,(unsigned char)code_indicator[i],NULL)||
           (ionospp_signal_band(sys,(unsigned char)code_indicator[i])!=f&&
            !(sys==SYS_CMP&&f==1&&(code_indicator[i]==CODE_L1I||code_indicator[i]==CODE_L1Q)))||
           !isfinite(pseudorange_m[i])||pseudorange_m[i]<=0.0) {drop_bad_freq++;continue;}
        candidate.P[f] = pseudorange_m[i];
        if(raw_bias_context&&i<raw_bias_count)candidate.bias[f]=raw_bias_context[i];
        candidate.bias[f].realtime_device_only=1;
        candidate.Pstd_state[f]=(unsigned char)candidate.bias[f].pstd_state;
        candidate.alignment_std[f]=candidate.bias[f].alignment_std;
        if(pseudorange_std_m)candidate.Pstd[f]=pseudorange_std_m[i];
        if(!isfinite(candidate.Pstd[f])||candidate.Pstd[f]<0)candidate.Pstd_state[f]=3;
        if (satellite_isb_s != NULL && satellite_isb_valid != NULL &&
            satellite_isb_valid[i] && isfinite(satellite_isb_s[i])) {
            candidate.sat_isb[f] = satellite_isb_s[i];
            candidate.sat_isb_std[f] = satellite_isb_std_s != NULL &&
                    isfinite(satellite_isb_std_s[i]) && satellite_isb_std_s[i] >= 0.0 ?
                    satellite_isb_std_s[i] : 20.0E-9;
            candidate.sat_isb_valid[f] = 1;
        }
        candidate.L[f] = (carrier_phase_cyc != NULL) ? carrier_phase_cyc[i] : 0.0;
        candidate.D[f] = (doppler_hz != NULL) ? doppler_hz[i] : 0.0f;
        candidate.Dstd[f] = (doppler_std_mps != NULL &&
                                doppler_std_mps[i] > 0.0f &&
                                isfinite(doppler_std_mps[i])) ?
                               doppler_std_mps[i] : 0.0f;
        if (cn0_dbhz != NULL) {
            double snr_scaled = (double)cn0_dbhz[i] * 4.0 + 0.5; /* dB-Hz -> 0.25 dB-Hz */
            if (snr_scaled < 0.0) snr_scaled = 0.0;
            if (snr_scaled > 255.0) snr_scaled = 255.0;
            candidate.SNR[f] = (unsigned char)snr_scaled;
        }
        candidate.code[f] = ionospp_canonical_code(sys,(unsigned char)code_indicator[i]);
        if(ionospp_observation_merge(&obs_epoch[j], &candidate, f))written_slots++;
        else drop_bad_freq++;
        }
    }

    if (g_realtime_batch_nav_capture && g_realtime_batch_nav_snapshot) {
        nav_t *snapshot_clone = clone_realtime_broadcast_nav(
                g_realtime_batch_nav_snapshot);
        if (!snapshot_clone) {
            strncpy(result->error_msg, "failed to clone realtime navigation snapshot",
                    sizeof(result->error_msg) - 1);
            goto cleanup;
        }
        free(nav);
        nav = snapshot_clone;
        ntrip_eph_cnt = g_realtime_batch_ntrip_eph;
        ntrip_geph_cnt = g_realtime_batch_ntrip_geph;
        android_eph_cnt = g_realtime_batch_android_eph;
        sbas_fresh_igp = g_realtime_batch_sbas_fresh_igp;
    } else {
        const char *nf = (nav_file && nav_file[0]) ? nav_file : "";
        if (nf[0] != '\0') {
            if (!readrnx(nf, 1, "", NULL, nav, NULL)) {
                LOGE("run_spp_from_raw: failed to read nav: %s", nf);
                strncpy(result->error_msg, "failed to read nav file", sizeof(result->error_msg) - 1);
                goto cleanup;
            }
        }
        ntrip_eph_cnt = ionospp_rtcm_nav_eph_count();
        ntrip_geph_cnt = ionospp_rtcm_nav_geph_count();
        android_eph_cnt = ionospp_android_nav_eph_count();
        ionospp_android_nav_merge_into(nav);
        /* Prefer the caster's complete RTCM ephemeris when the same issue is
         * available from both Android and RTCM; Android remains the fallback. */
        ionospp_rtcm_nav_merge_into(nav);
        sbas_fresh_igp = ionospp_sbas_pool_merge_geometry(nav,gt,MAXSBSIONAGE,
                obs_epoch,n_obs,initial_rr,elmask_deg*D2R);
        uniqnav(nav);
        if (g_realtime_batch_nav_capture) {
            free_realtime_nav_snapshot();
            g_realtime_batch_nav_snapshot = clone_realtime_broadcast_nav(nav);
            if (!g_realtime_batch_nav_snapshot) {
                strncpy(result->error_msg, "failed to freeze realtime navigation snapshot",
                        sizeof(result->error_msg) - 1);
                goto cleanup;
            }
            g_realtime_batch_ntrip_eph = ntrip_eph_cnt;
            g_realtime_batch_ntrip_geph = ntrip_geph_cnt;
            g_realtime_batch_android_eph = android_eph_cnt;
            g_realtime_batch_sbas_fresh_igp = sbas_fresh_igp;
            g_realtime_batch_nav_source_mask =
                    ((nf[0] != '\0') ? IONOSPP_NAV_SOURCE_RINEX : 0) |
                    (android_eph_cnt > 0 ? IONOSPP_NAV_SOURCE_ANDROID : 0) |
                    ((ntrip_eph_cnt > 0 || ntrip_geph_cnt > 0) ?
                     IONOSPP_NAV_SOURCE_RTCM : 0);
            {
                unsigned long long fingerprint = realtime_nav_fingerprint(
                        nav, g_realtime_batch_nav_source_mask);
                if (fingerprint != g_realtime_nav_snapshot_fingerprint) {
                    g_realtime_nav_snapshot_fingerprint = fingerprint;
                    g_realtime_nav_snapshot_sequence++;
                }
            }
        }
        if (nav->n <= 0 && nav->ng <= 0 && nav->nc <= 0 && nav->ne <= 0) {
            result->failure_stage = SPP_STAGE_EPHEMERIS;
            result->failure_code = SPP_FAILURE_NO_EPHEMERIS;
            result->integrity_status = SPP_INTEGRITY_FAILED;
            snprintf(result->error_msg, sizeof(result->error_msg),
                     "no ephemeris (RINEX nav empty and realtime nav not ready/insufficient): ntrip_eph=%d ntrip_geph=%d android_eph=%d",
                     ntrip_eph_cnt, ntrip_geph_cnt, android_eph_cnt);
            goto cleanup;
        }
    }
    result->nav_snapshot_sequence =
            (int)(g_realtime_nav_snapshot_sequence & 0x7fffffffULL);
    result->nav_source_mask = g_realtime_batch_nav_capture ?
            g_realtime_batch_nav_source_mask :
            (((nav_file && nav_file[0]) ? IONOSPP_NAV_SOURCE_RINEX : 0) |
             (android_eph_cnt > 0 ? IONOSPP_NAV_SOURCE_ANDROID : 0) |
             ((ntrip_eph_cnt > 0 || ntrip_geph_cnt > 0) ?
              IONOSPP_NAV_SOURCE_RTCM : 0));

    /* Retain observations only. Ephemeris usability is decided by the same
     * signal-aware satpos/seleph path used by the actual SPP solution. */
    if (!using_batch_obs_snapshot) {
        int valid_n = 0;
        for (j = 0; j < n_obs; j++) {
            int has_obs = 0;
            for (f = 0; f < NFREQ; f++) {
                if (obs_epoch[j].P[f] > 0.0) {
                    has_obs = 1;
                    break;
                }
            }
            if (!has_obs) { drop_no_obs++; continue; }
            if (valid_n != j) obs_epoch[valid_n] = obs_epoch[j];
            valid_n++;
        }
        n_obs = valid_n;
        if (g_realtime_batch_nav_capture && n_obs > 0) {
            free_realtime_obs_snapshot();
            g_realtime_batch_obs_snapshot = (obsd_t *)malloc(
                    (size_t)n_obs * sizeof(*g_realtime_batch_obs_snapshot));
            if (!g_realtime_batch_obs_snapshot) {
                strncpy(result->error_msg, "failed to freeze realtime observation snapshot",
                        sizeof(result->error_msg) - 1);
                goto cleanup;
            }
            memcpy(g_realtime_batch_obs_snapshot, obs_epoch,
                   (size_t)n_obs * sizeof(*obs_epoch));
            g_realtime_batch_obs_count = n_obs;
            g_realtime_batch_written_slots = written_slots;
            g_realtime_batch_drop_snr = drop_snr;
            g_realtime_batch_drop_no_obs = drop_no_obs;
        }
    }
    if (n_obs < 4) {
        result->failure_stage = SPP_STAGE_OBSERVATION_ADMISSION;
        result->failure_code = SPP_FAILURE_INSUFFICIENT_OBSERVATIONS;
        result->integrity_status = SPP_INTEGRITY_FAILED;
        snprintf(result->error_msg, sizeof(result->error_msg),
                 "insufficient valid satellites after filters (need >= 4): valid=%d unique=%d written_slots=%d drop_snr=%d drop_no_obs=%d drop_no_eph=%d drop_sys=%d drop_sat=%d nav_eph=%d nav_geph=%d ntrip_eph=%d ntrip_geph=%d android_eph=%d",
                 n_obs, n_obs, written_slots, drop_snr, drop_no_obs, drop_no_eph, drop_sys_map, drop_sat_map,
                 nav->n, nav->ng, ntrip_eph_cnt, ntrip_geph_cnt, android_eph_cnt);
        goto cleanup;
    }

    memcpy(opt, &prcopt_default, sizeof(*opt));
    apply_if_policy(opt);
    opt->mode = PMODE_SINGLE;
    opt->nf = NFREQ;
    opt->tropopt = TROPOPT_SAAS;
    opt->sateph = EPHOPT_BRDC;
    opt->ionoopt = ionoopt;  /* Preserve IF12 so prange() uses an ionosphere-free combination for dual-frequency satellites. */
    opt->elmin = sanitize_elmask_deg(elmask_deg) * D2R;
    opt->navsys = navsys_for_iono_model(opt->ionoopt);
    if (opt->ionoopt == IONOOPT_SBAS && sbas_fresh_igp < 3) {
        char sbas_summary[1024] = {0};
        ionospp_sbas_pool_get_summary(sbas_summary, (int)sizeof(sbas_summary));
        snprintf(result->error_msg, sizeof(result->error_msg),
                 "SBAS ionosphere unavailable: need fresh matching MT18/MT26 IGPs; "
                 "fallback disabled | %s", sbas_summary);
        result->failure_stage = SPP_STAGE_IONOSPHERE;
        result->failure_code = SPP_FAILURE_IONO_PRODUCT_UNAVAILABLE;
        result->integrity_status = SPP_INTEGRITY_FAILED;
        goto cleanup;
    }
    if(opt->ionoopt==IONOOPT_SBAS)
        ionospp_sbas_describe(nav,result->ion_input_trace,sizeof(result->ion_input_trace));
    if (opt->ionoopt == IONOOPT_TEC || opt->ionoopt == IONOOPT_RT_GIM) {
        if (!tec_path || strlen(tec_path) == 0) {
            strncpy(result->error_msg, "GIM/RT-GIM correction requires an IONEX file", sizeof(result->error_msg) - 1);
            result->failure_stage = SPP_STAGE_IONOSPHERE;
            result->failure_code = SPP_FAILURE_IONO_PRODUCT_UNAVAILABLE;
            result->integrity_status = SPP_INTEGRITY_FAILED;
            goto cleanup;
        }
        int load_needed=!g_realtime_batch_nav_capture||!g_realtime_batch_gim_version;
        if ((load_needed&&!ionospp_gim_cache_load_if_changed(tec_path)) ||
            !ionospp_gim_cache_merge_version(nav,g_realtime_batch_nav_capture?g_realtime_batch_gim_version:0) || nav->nt == 0) {
            strncpy(result->error_msg, "failed to read realtime GIM IONEX", sizeof(result->error_msg) - 1);
            result->failure_stage = SPP_STAGE_IONOSPHERE;
            result->failure_code = SPP_FAILURE_IONO_PRODUCT_UNAVAILABLE;
            result->integrity_status = SPP_INTEGRITY_FAILED;
            goto cleanup;
        }
        if(g_realtime_batch_nav_capture&&!g_realtime_batch_gim_version)
            g_realtime_batch_gim_version=ionospp_gim_cache_attached_version(nav);
        gim_cache_attached = 1;
    }
    /* Realtime never reads legacy DCB files or searches data directories.
     * The legacy JNI argument remains ABI-compatible and is ignored.
     * Broadcast TGD/BGD/ISC live in ephemerides, not this external-bias array. */
    (void)dcb_path;
    clear_nav_code_biases(nav);
    if(opt->ionoopt==IONOOPT_BDS_B1I)
        fill_bdsk_trace(result,nav,gt,NULL,NULL,0,NULL,NULL,NULL,0);
    if (opt->ionoopt == IONOOPT_BDS_B1I &&
        !ionospp_ion_parameters(nav,SYS_CMP,ION_RECORD_BDSK,0,gt,ion_parameters)) {
        snprintf(result->error_msg,sizeof(result->error_msg),
                "BDSK parameters unavailable at observation epoch: %.180s",result->ion_input_trace);
        result->failure_stage = SPP_STAGE_IONOSPHERE;
        result->failure_code = SPP_FAILURE_IONO_PRODUCT_UNAVAILABLE;
        result->integrity_status = SPP_INTEGRITY_FAILED;
        goto cleanup;
    }
    opt->snrmask.ena[0] = 1; /* rover SNR mask */
    for (i = 0; i < NFREQ; i++) {
        int k;
        for (k = 0; k < 9; k++) opt->snrmask.mask[i][k] = snr_mask_dbhz;
    }

    if (opt->ionoopt == IONOOPT_BDGIM) {
        int ready=ionospp_cnav_select_realtime(nav,timediff(gt,gpst2time(0,0)),cnav_path);
        snprintf(result->ion_input_trace,sizeof(result->ion_input_trace),"%s",nav->realtime_bdgim.trace);
        if(!ready){
            snprintf(result->error_msg,sizeof(result->error_msg),"BDGIM parameters unavailable: %.200s",nav->realtime_bdgim.trace);
            result->failure_stage = SPP_STAGE_IONOSPHERE;
            result->failure_code = SPP_FAILURE_IONO_PRODUCT_UNAVAILABLE;
            result->integrity_status = SPP_INTEGRITY_FAILED;
            goto cleanup;
        }
    }
    if (opt->ionoopt == IONOOPT_NEQUICK && PPP_Glo.neqData == NULL) {
        PPP_Glo.neqData = (NeQuickInputData_st *)calloc(1, sizeof(NeQuickInputData_st));
        if (PPP_Glo.neqData) {
            PPP_Glo.neqData->siNumCoeff = 3;
            PPP_Glo.neqData->siMaxRecurse = 5;
            PPP_Glo.neqData->pdKronrodTol[0] = 0.001;
            PPP_Glo.neqData->pdKronrodTol[1] = 0.01;
            PPP_Glo.neqData->pstModip = NULL;
            PPP_Glo.neqData->pstCCIR = NULL;
        }
    }

    if(opt->ionoopt==IONOOPT_NEQUICK||opt->ionoopt==IONOOPT_NTCMG)
        ionospp_ion_describe(nav,SYS_GAL,ION_RECORD_GAL,0,gt,result->ion_input_trace,sizeof(result->ion_input_trace));
    if((opt->ionoopt==IONOOPT_NEQUICK||opt->ionoopt==IONOOPT_NTCMG)&&
       !ionospp_ion_parameters(nav,SYS_GAL,ION_RECORD_GAL,0,gt,ion_parameters)){
        snprintf(result->error_msg,sizeof(result->error_msg),"%s Galileo parameters unavailable: %.180s",
                 iono_model_name_from_opt(opt->ionoopt),result->ion_input_trace);
        result->failure_stage=SPP_STAGE_IONOSPHERE;result->failure_code=SPP_FAILURE_IONO_PRODUCT_UNAVAILABLE;
        result->integrity_status=SPP_INTEGRITY_FAILED;goto cleanup;
    }
    sol.time = gt;
    sol.stat = SOLQ_NONE;
    if (initial_rr && isfinite(initial_rr[0]) && isfinite(initial_rr[1]) &&
        isfinite(initial_rr[2])) {
        double initial_norm = sqrt(initial_rr[0] * initial_rr[0] +
                                   initial_rr[1] * initial_rr[1] +
                                   initial_rr[2] * initial_rr[2]);
        if (initial_norm > 6.0E6 && initial_norm < 7.0E6) {
            sol.rr[0] = initial_rr[0];
            sol.rr[1] = initial_rr[1];
            sol.rr[2] = initial_rr[2];
        }
    }
    memset(sol.dtr, 0, sizeof(sol.dtr));
    memset(sol.dop, 0, sizeof(sol.dop));
    initial_sol = sol;
    memset(azel, 0, (size_t)n_obs * 2U * sizeof(double));
    memset(ssat, 0, MAXSAT * sizeof(ssat_t));

    {
        spp_diag_t diag;
        int stat = spp_with_context(obs_epoch, n_obs, nav, opt, &sol,
                                    azel, ssat, msg, spp_context);
        spp_get_last_diag(&diag);
        if (opt->ionoopt == IONOOPT_IF12 ||
            opt->ionoopt == IONOOPT_IFLC_AUTO) {
            spp_diag_t first_if_diag = diag;
            prcopt_t *guard_opt = (prcopt_t *)malloc(sizeof(*guard_opt));
            sol_t guard_sol = initial_sol;
            ssat_t *guard_ssat = (ssat_t *)calloc(MAXSAT, sizeof(*guard_ssat));
            double *guard_azel = (double *)calloc((size_t)n_obs * 2U, sizeof(double));
            ionospp_spp_context_t *guard_context =
                    (ionospp_spp_context_t *)calloc(1, sizeof(*guard_context));
            char guard_msg[256] = {0};
            int guard_stat = 0;
            /* The protection solution is deliberately single-frequency and is
             * never published as an IF result. It only detects gross IF bias. */
            if (guard_opt) {
                *guard_opt = *opt;
                guard_opt->ionoopt = IONOOPT_KLOBUCHAR;
            }
            if (guard_opt && guard_azel && guard_ssat && guard_context) {
                guard_context->selector_domain = IONOSPP_SPP_DOMAIN_REALTIME;
                guard_stat = spp_with_context(obs_epoch, n_obs, nav, guard_opt,
                                               &guard_sol, guard_azel, guard_ssat,
                                               guard_msg, guard_context);
            }
            if (!stat && guard_stat &&
                first_if_diag.failure_code == SPP_FAILURE_ITERATION_DIVERGED) {
                /* A single bad coarse coordinate must not make all IF models fail.
                 * Retry once from the independently converged single-frequency
                 * coordinate; the SF solution itself is never published as IF. */
                sol = initial_sol;
                sol.rr[0] = guard_sol.rr[0];
                sol.rr[1] = guard_sol.rr[1];
                sol.rr[2] = guard_sol.rr[2];
                memset(azel, 0, (size_t)n_obs * 2U * sizeof(double));
                memset(ssat, 0, MAXSAT * sizeof(*ssat));
                memset(spp_context, 0, sizeof(*spp_context));
                spp_context->selector_domain = IONOSPP_SPP_DOMAIN_REALTIME;
                memset(msg, 0, sizeof(msg));
                stat = spp_with_context(obs_epoch, n_obs, nav, opt, &sol,
                                        azel, ssat, msg, spp_context);
                spp_get_last_diag(&diag);
                diag.if_seed_retry = 1;
            } else if (!stat) {
                /* The guard solve updates the thread-local diagnostic snapshot;
                 * preserve the actual IF failure returned to Java. */
                diag = first_if_diag;
            }
            if (stat && guard_stat) {
                ionospp_if_separation_t separation;
                ionospp_if_guard_class_t classification =
                        ionospp_if_solution_separation_classify(
                                sol.rr, guard_sol.rr, &separation);
                if (classification == IONOSPP_IF_GUARD_HARD &&
                    !diag.if_seed_retry) {
                    /* A converged IF iteration can still have inherited a poor
                     * warm coordinate. Re-solve once from the independently
                     * converged protection coordinate before declaring an
                     * integrity failure. The retry must pass the same guard;
                     * it never weakens the hard safety envelope. */
                    ionospp_spp_outcome_t *original=ionospp_spp_outcome_save(
                            &sol,&diag,spp_context,ssat,azel,n_obs,msg);
                    sol_t retry_sol = initial_sol;
                    spp_diag_t retry_diag;
                    int retry_stat;
                    retry_sol.rr[0] = guard_sol.rr[0];
                    retry_sol.rr[1] = guard_sol.rr[1];
                    retry_sol.rr[2] = guard_sol.rr[2];
                    if(original) {
                    memset(azel, 0, (size_t)n_obs * 2U * sizeof(double));
                    memset(ssat, 0, MAXSAT * sizeof(*ssat));
                    memset(spp_context, 0, sizeof(*spp_context));
                    spp_context->selector_domain = IONOSPP_SPP_DOMAIN_REALTIME;
                    memset(msg, 0, sizeof(msg));
                    retry_stat = spp_with_context(obs_epoch, n_obs, nav, opt,
                                                  &retry_sol, azel, ssat, msg,
                                                  spp_context);
                    spp_get_last_diag(&retry_diag);
                    if (retry_stat) {
                        sol = retry_sol;
                        diag = retry_diag;
                        diag.if_seed_retry = 1;
                        classification = ionospp_if_solution_separation_classify(
                                sol.rr, guard_sol.rr, &separation);
                    }
                    else {
                        ionospp_spp_outcome_restore(original,&sol,&diag,spp_context,ssat,azel,n_obs,msg);
                    }
                    free(original);
                    } /* Allocation failure retains the complete original result. */
                }
                diag.if_sf_classification = (int)classification;
                diag.if_sf_delta_m = separation.distance_3d_m;
                diag.if_sf_horizontal_m = separation.horizontal_m;
                diag.if_sf_vertical_m = separation.up_m;
                diag.if_sf_diagnostic_limit_m = IONOSPP_IF_GUARD_3D_HARD_M;
                if (classification == IONOSPP_IF_GUARD_SOFT) {
                    result->degradation_reasons|=4;
                    diag.if_sf_suspect = 1;
                    /* Keep the point visible and recordable, but prevent it from
                     * becoming a future warm seed. */
                    diag.integrity_status = SPP_INTEGRITY_UNMONITORED;
                    LOGI("IF/SF soft separation h=%.1f up=%.1f 3d=%.1f m",
                         separation.horizontal_m, separation.up_m,
                         separation.distance_3d_m);
                } else if (classification == IONOSPP_IF_GUARD_HARD) {
                    diag.if_sf_suspect = 1;
                    diag.failure_stage = SPP_STAGE_INTEGRITY;
                    diag.failure_code = SPP_FAILURE_IF_SF_INCONSISTENT;
                    diag.integrity_status = SPP_INTEGRITY_FAILED;
                    diag.stat = 0;
                    stat = 0;
                    sol.stat = SOLQ_NONE;
                    snprintf(msg, sizeof(msg),
                             "IF/SF hard separation failed h=%.1f up=%.1f 3d=%.1f m",
                             separation.horizontal_m, separation.up_m,
                             separation.distance_3d_m);
                }
            } else if (stat) {
                result->degradation_reasons|=2;
                /* An IF result without an independently converged guard cannot be
                 * integrity-monitored. It may be displayed with its integrity status. */
                diag.integrity_status = SPP_INTEGRITY_UNMONITORED;
            }
            free(guard_azel);
            free(guard_ssat);
            free(guard_context);
            free(guard_opt);
            if (stat && diag.residual_dof < IONOSPP_IF_MONITORED_MIN_DOF) {
                result->degradation_reasons|=1;
                /* A low-redundancy IF solution remains visible and recordable,
                 * but it is explicitly barred from recursive filtering. */
                diag.integrity_status = SPP_INTEGRITY_UNMONITORED;
            }
        }
        log_spp_diag_if_needed(&diag, iono_model_name_from_opt(requested_ionoopt),
                               opt->ionoopt == IONOOPT_IFLC_AUTO || !stat, 1);
        fill_result_diag(result, &diag, iono_model_name_from_opt(requested_ionoopt));
        if(spp_context->n==n_obs){int k;result->health_unknown=0;
            for(k=0;k<n_obs;k++)result->health_unknown+=spp_context->plans[k].reject==IONOSPP_IFLC_REJECT_SIGNAL_HEALTH_UNKNOWN;}
        if(diag.engineering_nav_used)result->degradation_reasons|=8;
        if(opt->ionoopt==IONOOPT_SBAS&&nav->realtime_sbas.flags){
            result->degradation_reasons|=64;
            if(nav->realtime_sbas.flags&(IONOSPP_SBAS_Q_UNKNOWN_TIME|IONOSPP_SBAS_Q_TEST))
                result->integrity_status=SPP_INTEGRITY_UNMONITORED;
        }
        if(opt->ionoopt==IONOOPT_BDGIM&&nav->realtime_bdgim.flags){
            result->degradation_reasons|=64;
            if(nav->realtime_bdgim.flags&(2|8))result->integrity_status=SPP_INTEGRITY_UNMONITORED;
        }
        if(opt->ionoopt==IONOOPT_KLOBUCHAR||opt->ionoopt==IONOOPT_IF12||opt->ionoopt==IONOOPT_IFLC_AUTO)
            ionospp_ion_describe(nav,SYS_GPS,ION_RECORD_KLOB,0,gt,result->ion_input_trace,sizeof(result->ion_input_trace));
        else if(opt->ionoopt==IONOOPT_BDS_B1I)
            fill_bdsk_trace(result,nav,gt,&sol,obs_epoch,n_obs,azel,spp_context,ssat,stat);
        else if(opt->ionoopt==IONOOPT_NEQUICK||opt->ionoopt==IONOOPT_NTCMG)
            ionospp_ion_describe(nav,SYS_GAL,ION_RECORD_GAL,0,gt,result->ion_input_trace,sizeof(result->ion_input_trace));
        if(gim_cache_attached)ionospp_gim_cache_epoch_trace(nav,gt,result->gim_trace,sizeof(result->gim_trace));
        {int size=n_obs*2048+3;result->signal_diagnostics=(char *)calloc(size,1);
         if(result->signal_diagnostics)ionospp_signal_diagnostics(obs_epoch,n_obs,nav,spp_context,ssat,stat,result->signal_diagnostics,size);}
        {int size=spp_context->iteration_count*320+128;result->solver_diagnostics=(char *)calloc(size,1);
         if(result->solver_diagnostics)ionospp_solver_diagnostics(spp_context,result->solver_diagnostics,size);}

    if (stat) {
        double pos[3];
        ecef2pos(sol.rr, pos);
        result->x = sol.rr[0];
        result->y = sol.rr[1];
        result->z = sol.rr[2];
        result->lat = pos[0] * R2D;
        result->lon = pos[1] * R2D;
        result->height = pos[2];
        result->status = sol.stat;
        result->nsat = solution_total_nsat(&sol);
        result->gdop = sol.dop[0];
        result->pdop = sol.dop[1];
        result->hdop = sol.dop[2];
        result->vdop = sol.dop[3];
        result->clock_bias = sol.dtr[0];
        if(ionospp_spp_used_satellites(ssat,result->used_satellites,sizeof(result->used_satellites))!=result->nsat){
            result->degradation_reasons|=16;result->integrity_status=SPP_INTEGRITY_UNMONITORED;
        }
        fill_result_velocity(result, &sol);

        result->time = sol.time;
        strncpy(result->time_str, time_str(sol.time, 3), sizeof(result->time_str) - 1);
        strncpy(result->model_name, iono_model_name_from_opt(requested_ionoopt),
                sizeof(result->model_name) - 1);
        ret = 1;
    } else {
        char base_msg[256];
        if (opt->ionoopt == IONOOPT_SBAS && diag.ionocorr_fail > 0) {
            snprintf(base_msg, sizeof(base_msg),
                     "SBAS ionosphere unavailable for current IPP: out of coverage, stale, or incomplete MT18/MT26 | ionocorr_fail=%d fresh_igp=%d",
                     diag.ionocorr_fail, sbas_fresh_igp);
        } else {
            snprintf(base_msg, sizeof(base_msg),
                     "%s%sstats: valid=%d written_slots=%d drop_snr=%d drop_no_obs=%d drop_no_eph=%d nav_eph=%d nav_geph=%d ntrip_eph=%d ntrip_geph=%d android_eph=%d",
                     msg[0] ? msg : "spp failed",
                     msg[0] ? " | " : " | ",
                     n_obs, written_slots, drop_snr, drop_no_obs, drop_no_eph,
                     nav->n, nav->ng, ntrip_eph_cnt, ntrip_geph_cnt, android_eph_cnt);
        }
        set_result_error_with_diag(result, base_msg, &diag, iono_model_name_from_opt(requested_ionoopt));
    }
    }

cleanup:
    {
        char dump_line[512];
        snprintf(dump_line, sizeof(dump_line),
                 "run_spp_from_raw ret=%d gps_week=%d nav_eph=%d nav_geph=%d ntrip_eph=%d ntrip_geph=%d android_eph=%d sbas_fresh_igp=%d valid=%d slots=%d drop_snr=%d drop_bad_freq=%d drop_no_obs=%d drop_no_eph=%d err=%s\n",
                 ret, week, nav ? nav->n : 0, nav ? nav->ng : 0, ntrip_eph_cnt, ntrip_geph_cnt, android_eph_cnt,
                 sbas_fresh_igp, n_obs, written_slots, drop_snr, drop_bad_freq, drop_no_obs, drop_no_eph,
                 result->error_msg[0] ? result->error_msg : "");
        spp_debug_append_line(dump_line);
    }
    if (gim_cache_attached) ionospp_gim_cache_clear_nav_tec(nav);
    if (nav) freenav(nav, 0xFF);
    if (nav) free(nav);
    if (obs_epoch) free(obs_epoch);
    if (azel) free(azel);
    if (ssat) free(ssat);
    if (spp_context) free(spp_context);
    free(opt);
    return ret;
}

#endif

#define REALTIME_MODEL_SUCCESS 1
#define REALTIME_MODEL_SOLVE_FAILED 2
#define REALTIME_MODEL_INPUT_UNAVAILABLE 3
#define REALTIME_BATCH_MAX_MODELS 16

static int realtime_model_failure_status(const SppResult *result)
{
    const char *message = result ? result->error_msg : NULL;
    if (result) {
        switch (result->failure_code) {
        case SPP_FAILURE_NO_EPHEMERIS:
        case SPP_FAILURE_INSUFFICIENT_OBSERVATIONS:
        case SPP_FAILURE_IF_NO_PAIR:
        case SPP_FAILURE_IF_VARIANCE_INVALID:
        case SPP_FAILURE_IONO_PRODUCT_UNAVAILABLE:
            return REALTIME_MODEL_INPUT_UNAVAILABLE;
        default:
            break;
        }
    }
    if (!message || !message[0]) return REALTIME_MODEL_SOLVE_FAILED;
    if (strstr(message, "requires") || strstr(message, "unavailable") ||
        strstr(message, "no ephemeris") || strstr(message, "failed to read") ||
        strstr(message, "insufficient valid satellites") ||
        strstr(message, "not ready") || strstr(message, "need fresh")) {
        return REALTIME_MODEL_INPUT_UNAVAILABLE;
    }
    return REALTIME_MODEL_SOLVE_FAILED;
}

#endif
