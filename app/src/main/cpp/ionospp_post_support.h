#ifndef IONOSPP_POST_SUPPORT_H
#define IONOSPP_POST_SUPPORT_H

/* Private batch support. The driver supplies logging and the optional debug sink. */

#ifdef IONOSPP_ANDROID_CPP_SOLVER
#include "ionospp_sha256.h"
#endif

typedef struct {
    void *context;
    int (*record)(void *, const char *, const char *, const char *);
} ionospp_dcb_audit_t;

// Initialize global variables.
static void init_global(void)
{
    int i, prn;
    /* Clean up heap/file resources from previous runs (JNI may call repeatedly). */
    if (PPP_Glo.neqData) {
        free(PPP_Glo.neqData);
        PPP_Glo.neqData = NULL;
    }
    for (i = 0; i < MAXOUTFILE; i++) {
        if (PPP_Glo.outFp[i]) {
            fclose(PPP_Glo.outFp[i]);
            PPP_Glo.outFp[i] = NULL;
        }
    }

    memset(&PPP_Glo, 0, sizeof(PPPGlobal_t));

    PPP_Glo.prcOpt_Ex.errRatioGLO = 1.0;
    PPP_Glo.prcOpt_Ex.errRatioBDS = 1.0;
    PPP_Glo.prcOpt_Ex.errRatioGAL = 1.0;
    PPP_Glo.prcOpt_Ex.errRatioQZS = 1.0;
    PPP_Glo.prcOpt_Ex.bElevCheckEx = 0;
    PPP_Glo.prcOpt_Ex.navSys = SYS_ALL;

    for (i = 0; i < MAXSAT; i++) {
        int sat = i + 1;
        PPP_Glo.sFlag[i].sys = satsys(sat, &prn);
        PPP_Glo.sFlag[i].prn = prn;
        if (PPP_Glo.sFlag[i].sys != SYS_NONE) {
            satno2id(sat, PPP_Glo.sFlag[i].id);
        }
    }

    PPP_Glo.neqData = NULL;
}

static int navsys_for_iono_model(int ionoopt)
{
    const int full_navsys = SYS_GPS | SYS_GLO | SYS_CMP | SYS_GAL | SYS_QZS | SYS_IRN;
    (void)ionoopt;
    /* Controlled realtime comparison: every model receives the same
     * constellation mask.  Per-model differences must come from the
     * ionosphere treatment, not from silently adding/removing BeiDou. */
    return g_batch_navsys_mask ? g_batch_navsys_mask : full_navsys;
}

static int sanitize_batch_navsys_mask(int navsys_mask)
{
    const int supported = SYS_GPS | SYS_GLO | SYS_CMP | SYS_GAL | SYS_QZS | SYS_IRN;
    navsys_mask &= supported;
    return navsys_mask ? navsys_mask : supported;
}

static unsigned int nav_legacy_dcb_mask(const nav_t *nav)
{
    int s;
    unsigned int mask = 0U;
    if (!nav) return 0U;
    for (s = 0; s < MAXSAT; s++) {
        if (nav->cbias_valid[s][0]) mask |= 1U << 0; /* P1-P2 */
        if (nav->cbias_valid[s][1]) mask |= 1U << 1; /* P1-C1 */
        if (nav->cbias_valid[s][2]) mask |= 1U << 2; /* P2-C2 */
    }
    return mask;
}

static void clear_nav_code_biases(nav_t *nav)
{
    if (nav) {
        memset(nav->cbias, 0, sizeof(nav->cbias));
        memset(nav->cbias_valid, 0, sizeof(nav->cbias_valid));
    }
}

/* Loaded file: 1, no applicable records: 0, failed input audit: -1. */
static int load_dcb_file_simple(const char *file, nav_t *nav,
                                const ionospp_dcb_audit_t *audit, const char *origin)
{
    FILE *fp;
    char buff[256];
    int type = 0, sat, loaded = 0;
    double cbias;

    if (!file || !nav) return 0;
    fp = fopen(file, "r");
    if (!fp) return 0;

#ifdef IONOSPP_ANDROID_CPP_SOLVER
    std::string before;
    if (audit && (!ionospp::sha256_stream(fp, before) || fseek(fp, 0, SEEK_SET) != 0)) {
        fclose(fp);
        return -1;
    }
#else
    (void)audit;
    (void)origin;
#endif
    while (fgets(buff, sizeof(buff), fp)) {
        if      (strstr(buff, "DIFFERENTIAL (P1-P2) CODE BIASES")) type = 1;
        else if (strstr(buff, "DIFFERENTIAL (P1-C1) CODE BIASES")) type = 2;
        else if (strstr(buff, "DIFFERENTIAL (P2-C2) CODE BIASES")) type = 3;
        if (!type) continue;

        sat = satid2no(buff);
        cbias = str2num(buff, 26, 9);
        if (!sat) continue;
        nav->cbias[sat - 1][type - 1] = cbias * 1E-9 * CLIGHT; /* ns->m */
        nav->cbias_valid[sat - 1][type - 1] = 1;
        loaded = 1;
    }
#ifdef IONOSPP_ANDROID_CPP_SOLVER
    if (audit && (ferror(fp) || loaded)) {
        std::string after;
        if (ferror(fp) || fseek(fp, 0, SEEK_SET) != 0 || !ionospp::sha256_stream(fp, after) ||
            after != before || !audit->record(audit->context, file, before.c_str(), origin)) {
            fclose(fp);
            return -1;
        }
    }
#endif
    fclose(fp);
    return loaded;
}

/* A Java path-set uses '|' because it is not valid in Android/Linux file
 * names (and is also invalid in Windows file names). This keeps the JNI API
 * backward compatible: an ordinary single path remains valid. */
static int load_dcb_path_set(const char *path_set, nav_t *nav, const ionospp_dcb_audit_t *audit)
{
    const char *begin, *end;
    char path[MAXSTRPATH];
    size_t len;
    int loaded = 0;

    if (!path_set || !path_set[0] || !nav) return 0;
    begin = path_set;
    while (*begin) {
        end = strchr(begin, '|');
        len = end ? (size_t)(end - begin) : strlen(begin);
        while (len > 0 && isspace((unsigned char)begin[0])) {
            begin++;
            len--;
        }
        while (len > 0 && isspace((unsigned char)begin[len - 1])) len--;
        if (len > 0 && len < sizeof(path)) {
            memcpy(path, begin, len);
            path[len] = '\0';
            const int result = load_dcb_file_simple(path, nav, audit, "selected");
            if (result < 0) return -1;
            if (result > 0) {
                loaded = 1;
                LOGI("Loaded legacy DCB set member: %s", path);
            } else {
                LOGI("Legacy DCB set member could not be loaded: %s", path);
            }
        }
        if (!end) break;
        begin = end + 1;
    }
    return loaded;
}

static int has_dcb_extension(const char *name)
{
    size_t n;
    if (!name) return 0;
    n = strlen(name);
    return n >= 4 &&
           name[n - 4] == '.' &&
           tolower((unsigned char)name[n - 3]) == 'd' &&
           tolower((unsigned char)name[n - 2]) == 'c' &&
           tolower((unsigned char)name[n - 1]) == 'b';
}

/* Return YYMM from P1P2yymm..., P1C1yymm... or P2C2yymm.... */
static int legacy_dcb_month_key(const char *path, char key[5])
{
    const char *name, *p;
    int i;
    if (!path || !key) return 0;
    name = path;
    for (p = path; *p && *p != '|'; p++) {
        if (*p == '/' || *p == '\\') name = p + 1;
    }
    if (!(strncasecmp(name, "P1P2", 4) == 0 ||
          strncasecmp(name, "P1C1", 4) == 0 ||
          strncasecmp(name, "P2C2", 4) == 0)) return 0;
    for (i = 0; i < 4; i++) {
        if (!isdigit((unsigned char)name[4 + i])) return 0;
        key[i] = name[4 + i];
    }
    key[4] = '\0';
    return 1;
}

static int legacy_dcb_name_matches_month(const char *name, const char *key)
{
    if (!key || !key[0]) return 1;
    if (!name || strlen(name) < 8) return 0;
    if (!(strncasecmp(name, "P1P2", 4) == 0 ||
          strncasecmp(name, "P1C1", 4) == 0 ||
          strncasecmp(name, "P2C2", 4) == 0)) return 0;
    return strncmp(name + 4, key, 4) == 0;
}

static int parent_dir_from_path(const char *src_file, char *out, int out_len)
{
    const char *p;
    int n;
    if (!src_file || !out || out_len <= 0) return 0;
    p = strrchr(src_file, '/');
    if (!p) p = strrchr(src_file, '\\');
    if (!p) return 0;
    n = (int)(p - src_file);
    if (n == 0) n = 1; /* root directory */
    if (n <= 0 || n >= out_len) return 0;
    memcpy(out, src_file, n);
    out[n] = '\0';
    return 1;
}

static int try_load_dcb_from_dir(nav_t *nav, const char *src_file,
                                 const char *month_key, const ionospp_dcb_audit_t *audit,
                                 const char *origin)
{
    DIR *dir;
    struct dirent *ent;
    char dir_path[MAXSTRPATH] = {0};
    char file_path[MAXSTRPATH] = {0};
    int loaded = 0;

    if (!nav || !parent_dir_from_path(src_file, dir_path, MAXSTRPATH)) return 0;
    dir = opendir(dir_path);
    if (!dir) return 0;

    while ((ent = readdir(dir)) != NULL) {
        if (!has_dcb_extension(ent->d_name) ||
            !legacy_dcb_name_matches_month(ent->d_name, month_key)) continue;
        if (snprintf(file_path, sizeof(file_path), "%s/%s", dir_path, ent->d_name) >= (int)sizeof(file_path)) {
            continue;
        }
        const int result = load_dcb_file_simple(file_path, nav, audit, origin);
        if (result < 0) {
            loaded = -1;
            break;
        }
        if (result > 0) {
            loaded = 1;
            LOGI("Loaded DCB file from data directory: %s", file_path);
        }
    }
    closedir(dir);
    return loaded;
}

static int try_load_dcb(nav_t *nav, const char *obs_file, const char *nav_file,
                        const char *dcb_file, const ionospp_dcb_audit_t *audit)
{
    int loaded = 0;
    char month_key[5] = {0};

    if (!nav) return 0;

    if (dcb_file && dcb_file[0]) legacy_dcb_month_key(dcb_file, month_key);

    /* Directory products are fallback inputs. Restrict them to the explicit
     * set's month when available, then load the explicit set last so user
     * choices cannot be overwritten by directory enumeration order. */
    const int from_obs = try_load_dcb_from_dir(nav, obs_file, month_key, audit, "observation_directory");
    if (from_obs < 0) return -1;
    const int from_nav = try_load_dcb_from_dir(nav, nav_file, month_key, audit, "navigation_directory");
    if (from_nav < 0) return -1;
    const int selected = load_dcb_path_set(dcb_file, nav, audit);
    if (selected < 0) return -1;
    loaded = from_obs || from_nav || selected;
    if (selected) {
        LOGI("Loaded user DCB file set with highest priority: %s", dcb_file);
    }

    if (!loaded) {
        LOGI("No DCB file selected or found in data directories, fallback to TGD only");
    } else {
        unsigned int mask = nav_legacy_dcb_mask(nav);
        LOGI("Legacy DCB coverage: P1-P2=%d P1-C1=%d P2-C2=%d",
             (mask & 1U) != 0U, (mask & 2U) != 0U, (mask & 4U) != 0U);
    }
    return loaded;
}

static int sanitize_external_dcb_mode(int mode)
{
    return mode == EXTERNAL_DCB_SELECTED_ONLY || mode == EXTERNAL_DCB_AUTO ?
           mode : EXTERNAL_DCB_DISABLED;
}

static const char *external_dcb_mode_name(int mode)
{
    switch (sanitize_external_dcb_mode(mode)) {
        case EXTERNAL_DCB_SELECTED_ONLY: return "SELECTED_ONLY";
        case EXTERNAL_DCB_AUTO: return "AUTO";
        default: return "DISABLED";
    }
}

/* Load the external DCB state shared by the non-TEC post strategies. The
 * batch driver keeps readtec()'s IONEX overlay exclusive to its TEC strategy. */
static int load_postprocessed_external_dcb(nav_t *nav, const char *obs_file,
                                           const char *nav_file,
                                           const char *dcb_file, int mode,
                                           char *error, int error_len,
                                           const ionospp_dcb_audit_t *audit)
{
    mode = sanitize_external_dcb_mode(mode);
    if (mode == EXTERNAL_DCB_DISABLED) {
        LOGI("External legacy DCB disabled; selected path and directory search ignored");
        return 1;
    }
    if (mode == EXTERNAL_DCB_SELECTED_ONLY) {
        if (!dcb_file || !dcb_file[0]) {
            if (error && error_len > 0) {
                snprintf(error, (size_t)error_len,
                         "Selected-file-set DCB mode requires one or more .dcb files");
            }
            return 0;
        }
        clear_nav_code_biases(nav);
        const int loaded = load_dcb_path_set(dcb_file, nav, audit);
        if (loaded < 0) return -1;
        if (!loaded) {
            if (error && error_len > 0) {
                snprintf(error, (size_t)error_len,
                         "Failed to load selected legacy DCB file set");
            }
            LOGE("Failed to load selected legacy DCB file set: %s", dcb_file);
            return 0;
        }
        {
            unsigned int mask = nav_legacy_dcb_mask(nav);
            LOGI("Loaded selected legacy DCB file set: %s; P1-P2=%d P1-C1=%d P2-C2=%d",
                 dcb_file, (mask & 1U) != 0U, (mask & 2U) != 0U,
                 (mask & 4U) != 0U);
        }
        return 1;
    }
    return try_load_dcb(nav, obs_file, nav_file, dcb_file, audit) < 0 ? -1 : 1;
}

static int load_sbas_messages_to_nav(const char *sbas_file, nav_t *nav, sbs_t *sbs)
{
    if (!sbas_file || !sbas_file[0] || !nav || !sbs) return 0;
    char prepared[IONOSPP_RINEX_PREPROCESS_MAX_PATH];
    const int temporary = ionospp_prepare_sbas_input(sbas_file, prepared, sizeof(prepared));
    if (temporary < 0) return 0;
    const int count = sbsreadmsg(prepared, 0, sbs);
    if (temporary) remove(prepared);
    return count > 0;
}

static void apply_sbas_corrections_until(const sbs_t *sbs, int *isbs, const gtime_t obs_time, nav_t *nav)
{
    if (!sbs || !isbs || !nav) return;
    while (*isbs < sbs->n) {
        gtime_t tmsg = gpst2time(sbs->msgs[*isbs].week, sbs->msgs[*isbs].tow);
        if (getbitu(sbs->msgs[*isbs].msg, 8, 6) != 9) { /* except for geo nav */
            sbsupdatecorr_post(sbs->msgs + *isbs, nav);
        }
        if (timediff(tmsg, obs_time) > -1.0 - DTTOL) break;
        (*isbs)++;
    }
}

static double sanitize_elmask_deg(double elmask_deg)
{
    if (!isfinite(elmask_deg)) return 15.0;
    if (elmask_deg < 0.0) return 0.0;
    if (elmask_deg > 90.0) return 90.0;
    return elmask_deg;
}

static int count_raw_doppler(const obsd_t *obs, int n)
{
    int i, f, count = 0;
    if (!obs || n <= 0) return 0;
    for (i = 0; i < n && i < MAXOBS; i++) {
        for (f = 0; f < NFREQ; f++) {
            if (obs[i].D[f] != 0.0f && isfinite((double)obs[i].D[f])) {
                count++;
                break;
            }
        }
    }
    return count;
}

// Solution-result structure.
#define BATCH_OUTPUT_SPP 1
#define BATCH_MODEL_COUNT 10
#define BATCH_RESULT_COUNT BATCH_MODEL_COUNT

typedef struct {
    gtime_t time;
    int epoch_index;
    int attempted;
    int gps_week;
    double gps_tow;
    double x, y, z;           // ECEF coordinates (m)
    double lat, lon, height;  // Geodetic coordinates (deg, m)
    int status;                // Solution status
    int nsat;                  // Satellite count
    double gdop, pdop, hdop, vdop;  // DOP values
    double clock_bias;         // Receiver clock bias (s)
    double vx, vy, vz;
    double speed;
    double clock_drift;
    double clock_drift_mps;
    double doppler_wls_clock_drift_mps;
    double spp_position_cov[6];
    double spp_velocity_cov[6];
    double spp_clock_bias_variance_m2;
    double spp_clock_drift_variance_m2ps2;
    double spp_isb_m[3];
    double spp_isb_variance_m2[3];
    char time_str[64];         // Time string
    char model_name[32];       // Model name
    char error_msg[256];       // Error message
    char diag_msg[2048];
    int diag_nobs;
    int diag_no_eph;
    int diag_prange_fail;
    int diag_no_iflc_pair;
    int diag_ionocorr_fail;
    int diag_valsol_fail;
    int diag_nv;
    int diag_nx;
    int diag_iter;
    int diag_stat;
    int failure_stage;
    int failure_code;
    int integrity_status;
    int nav_snapshot_sequence;
    int nav_source_mask;
    int robust_iterations;
    int robust_downweighted;
    int robust_excluded;
    int worst_sat;
    double worst_standardized_residual;
    double global_test_statistic;
    double global_test_threshold;
    char excluded_satellites[64];
    char used_satellites[MAXSAT*8];
    char *signal_diagnostics; /* realtime only; caller frees after JNI copy */
    char *solver_diagnostics;
    char *bdsk_diagnostics; /* optional structured per-ray BDSK export */
    unsigned bdsk_quality_flags;
    char ion_input_trace[1024];
    char gim_trace[1536];
    int degradation_reasons,residual_dof,health_unknown;
    int candidate_gps;
    int candidate_glo;
    int candidate_gal;
    int candidate_bds;
    int candidate_qzs;
    int no_iflc_pair_gps;
    int no_iflc_pair_glo;
    int no_iflc_pair_gal;
    int no_iflc_pair_bds;
    int no_iflc_pair_qzs;
    int no_eph_gps;
    int no_eph_glo;
    int no_eph_gal;
    int no_eph_bds;
    int no_eph_qzs;
    int bds_obs;
    int bds_slot0_p;
    int bds_slot1_p;
    int bds_slot2_p;
    int bds_code_c2;
    int bds_code_c6;
    int bds_code_c7;
    int bds_pair_26;
    int bds_pair_27;
    int iflc_plan_valid;
    int iflc_reject_no_pair;
    int iflc_reject_no_eph;
    int iflc_reject_clock_ref;
    int iflc_reject_missing_bias;
    int iflc_reject_signal_health;
    int iflc_reject_variance;
    int iflc_post_dcb_fallback;
    int iflc_qzs_plan_valid;
    int iflc_qzs_reject_no_pair;
    int iflc_qzs_reject_no_eph;
    int iflc_qzs_reject_clock_ref;
    int iflc_qzs_reject_missing_bias;
    int iflc_qzs_reject_signal_health;
    int iflc_qzs_reject_variance;
    int if_sf_classification;
    int if_sf_suspect;
    int if_seed_retry;
    double if_sf_delta_m;
    double if_sf_horizontal_m;
    double if_sf_vertical_m;
    double if_sf_diagnostic_limit_m;
    int iflc_gal_fnav;
    int iflc_gal_inav;
    int iflc_bds_modern;
    int iflc_bds_legacy;
    int iflc_bds_b1c_b2a;
    int iflc_bds_b1i_b2a;
    int iflc_bds_b1i_b3i;
    int iflc_bds_b1i_b2i;
    int iflc_bds_legacy_fallback;
    int used_gps;
    int used_glo;
    int used_gal;
    int used_bds;
    int used_qzs;
    int doppler_avail;
    int doppler_used;
    int doppler_missing;
    int doppler_lsq_fail;
    int doppler_status;
    int doppler_raw;
    int doppler_file_capability;
    double doppler_rms;
    double doppler_max;
} SppResult;

static void free_result_extras(SppResult *r)
{
    if(!r)return;
    free(r->signal_diagnostics);r->signal_diagnostics=NULL;
    free(r->solver_diagnostics);r->solver_diagnostics=NULL;
    free(r->bdsk_diagnostics);r->bdsk_diagnostics=NULL;
}
static void free_result_rows(SppResult **rows,int models,int epochs)
{
    int m,e;if(!rows)return;
    for(m=0;m<models;m++)if(rows[m]){
        for(e=0;e<epochs;e++)free_result_extras(rows[m]+e);
        free(rows[m]);
    }
    free(rows);
}
static void fill_bdsk_trace(SppResult *result,const nav_t *nav,gtime_t time,
        const sol_t *sol,const obsd_t *obs,int n,const double *azel,
        const ionospp_spp_context_t *context,const ssat_t *ssat,int success)
{
    bds_b1i_policy_t policy;bds_b1i_selection_t selected;
    double pos[3],*position=NULL;int i,used=0,size;
    free(result->bdsk_diagnostics);result->bdsk_diagnostics=NULL;
    bds_b1i_get_policy(&policy);
    if(sol&&norm(sol->rr,3)>6e6&&norm(sol->rr,3)<7e6){ecef2pos(sol->rr,pos);position=pos;}
    bds_b1i_describe(nav,time,position,result->ion_input_trace,sizeof(result->ion_input_trace));
    bds_b1i_select(nav,time,position,&policy,&selected);result->bdsk_quality_flags=selected.quality_flags;
    if(selected.quality_flags)result->degradation_reasons|=64;
    if(!policy.trace_detail||!obs||!azel||!position||n<=0)return;
    size=n*1100+3;free(result->bdsk_diagnostics);result->bdsk_diagnostics=(char *)calloc(size,1);
    if(!result->bdsk_diagnostics)return;
    used=snprintf(result->bdsk_diagnostics,size,"[");
    for(i=0;i<n;i++){
        const ionospp_iflc_plan_t *plan=context&&context->n==n?context->plans+i:NULL;
        bds_b1i_terms_t terms={0};char id[8];double f=0,scale=0,delay=0,var=0;
        int ok=selected.status==BDSK_SELECTED&&bds_b1i_broadcast_terms(time,selected.p,position,azel+i*2,&terms);
        int band=plan?ionospp_signal_band(plan->sys,plan->code1):-1;
        if(plan&&plan->valid&&band>=0&&band<NFREQ){
            double wavelength=nav->lam[obs[i].sat-1][band];
            if(plan->sys==SYS_GLO&&plan->geph_index>=0){
                int ch=nav->geph[plan->geph_index].frq;
                wavelength=CLIGHT/((band==0?FREQ1_GLO:FREQ2_GLO)+ch*(band==0?DFRQ1_GLO:DFRQ2_GLO));
            }
            if(wavelength>0)f=CLIGHT/wavelength;
        }
        if(ok&&f>0){scale=(FREQ1_CMP/f)*(FREQ1_CMP/f);delay=terms.delay_b1i_m*scale;
            var=MAX(terms.delay_b1i_m*.5,.5);var=var*var*scale*scale;}
        satno2id(obs[i].sat,id);
        int count=snprintf(result->bdsk_diagnostics+used,size-used,
            "%s{\"sv\":\"%s\",\"evaluation\":\"recomputed\",\"spp_success\":%d,\"position_basis\":\"%s\",\"used\":%d,\"selection\":\"%s\",\"quality_flags\":%u,\"model_ok\":%d,\"scaled_ok\":%d,\"ipp_lat_deg\":%.12g,\"ipp_lon_deg\":%.12g,\"bdt_sod\":%.12g,\"local_time_s\":%.12g,\"amplitude_raw_s\":%.12g,\"amplitude_s\":%.12g,\"period_raw_s\":%.12g,\"period_s\":%.12g,\"mapping\":%.12g,\"b1i_delay_m\":%.12g,\"frequency_hz\":%.12g,\"scale\":%.12g,\"delay_m\":%.12g,\"variance_m2\":%.12g}",
            i?",":"",id,success,success?"solution":"candidate",success&&ssat&&ssat[obs[i].sat-1].vs,
            bds_b1i_status_name(selected.status),selected.quality_flags,ok,ok&&f>0,terms.ipp_lat*R2D,terms.ipp_lon*R2D,
            terms.bdt_sod,terms.local_time,terms.amplitude_raw,terms.amplitude,terms.period_raw,terms.period,
            terms.mapping,terms.delay_b1i_m,f,scale,delay,var);
        if(count<0||count>=size-used){snprintf(result->bdsk_diagnostics,size,"[{\"truncated\":true}]");return;}
        used+=count;
    }
    snprintf(result->bdsk_diagnostics+used,size-used,"]");
}

static int solution_total_nsat(const sol_t *sol)
{
    int i, n = 0;
    if (!sol) return 0;
    for (i = 0; i < NSYS_USED; i++) {
        n += sol->ns[i];
    }
    return n;
}

static const char *iono_model_name_from_opt(int ionoopt)
{
    switch (ionoopt) {
    case IONOOPT_OFF: return "OFF";
    case IONOOPT_KLOBUCHAR: return "GPSK";
    case IONOOPT_IF12: return "IF12";
    case IONOOPT_IFLC_AUTO: return "IFLC-Auto";
    case IONOOPT_TEC: return "GIM";
    case IONOOPT_RT_GIM: return "RT-GIM";
    case IONOOPT_BDGIM: return "BDGIM";
    case IONOOPT_NEQUICK: return "NeQuick-G";
    case IONOOPT_NTCMG: return "NTCM-G";
    case IONOOPT_SBAS: return "SBAS";
    case IONOOPT_BDS_B1I: return "BDSK";
    default: return "UNKNOWN";
    }
}

static int spp_diag_has_counts(const spp_diag_t *diag)
{
    return diag &&
           (diag->no_eph > 0 || diag->prange_fail > 0 || diag->no_iflc_pair > 0 ||
            diag->ionocorr_fail > 0 || diag->valsol_fail > 0 ||
             diag->reject_underdetermined > 0 ||
             diag->reject_no_redundancy > 0 ||
             diag->reject_multi_pdop > 0 ||
             diag->doppler_lsq_fail > 0 ||
            diag->doppler_status == SPP_DOPPLER_LSQ_ERROR ||
            diag->doppler_status == SPP_DOPPLER_NO_CONVERGE);
}

static void format_spp_diag(const spp_diag_t *diag, const char *model_name,
                            char *out, size_t out_len)
{
    if (!out || out_len == 0) return;
    if (!diag) {
        snprintf(out, out_len, "diag unavailable");
        return;
    }
    snprintf(out, out_len,
             "diag model=%s time=%s nobs=%d no_eph=%d prange_fail=%d no_iflc_pair=%d ionocorr_fail=%d valsol_fail=%d nv=%d nx=%d geom[real=%d clocks=%d enx=%d dof=%d G=%d R=%d E=%d C=%d under=%d no_red=%d pdop_rej=%d fallback=%d mpdop=%.3f chisq=%.3f/%.3f] integrity[stage=%d code=%d status=%d robust=%d down=%d excluded=%d worst_sat=%d worst_t=%.3f] ifdiag[gf_suspect=%d gf_max=%.3f class=%d suspect=%d seed_retry=%d delta=%.3f h=%.3f v=%.3f limit=%.3f post_dcb_fallback=%d] iter=%d stat=%d candidate GPS=%d GLO=%d GAL=%d BDS=%d QZS=%d no_iflc_pair GPS=%d GLO=%d GAL=%d BDS=%d QZS=%d no_eph GPS=%d GLO=%d GAL=%d BDS=%d QZS=%d used GPS=%d GLO=%d GAL=%d BDS=%d QZS=%d bds obs=%d slot0P=%d slot1P=%d slot2P=%d C2=%d C6=%d C7=%d pair26=%d pair27=%d iflc plan=%d reject[np=%d eph=%d clk=%d bias=%d health=%d var=%d] qzs[valid=%d np=%d eph=%d clk=%d bias=%d health=%d var=%d] gal[fnav=%d inav=%d] bds[modern=%d legacy=%d b1c_b2a=%d b1i_b2a=%d b1i_b3i=%d b1i_b2i=%d fallback=%d] doppler status=%d avail=%d used=%d missing=%d lsq_fail=%d rms=%.3f max=%.3f msg=%s",
             model_name ? model_name : "",
             time_str(diag->time, 3),
              diag->nobs, diag->no_eph, diag->prange_fail, diag->no_iflc_pair,
              diag->ionocorr_fail, diag->valsol_fail, diag->nv, diag->nx,
              diag->real_nv, diag->active_clocks, diag->effective_nx,
              diag->residual_dof, diag->geometry_gps, diag->geometry_glo,
              diag->geometry_gal, diag->geometry_bds,
              diag->reject_underdetermined, diag->reject_no_redundancy,
              diag->reject_multi_pdop, diag->single_system_fallback,
              diag->multi_pdop, diag->postfit_chisq,
              diag->global_test_threshold, diag->failure_stage,
              diag->failure_code, diag->integrity_status,
              diag->robust_iterations, diag->robust_downweighted,
              diag->robust_excluded, diag->worst_sat,
              diag->worst_standardized_residual,
              diag->iflc_geometry_free_suspect,
              diag->iflc_geometry_free_max_delta,
               diag->if_sf_classification, diag->if_sf_suspect,
               diag->if_seed_retry, diag->if_sf_delta_m,
               diag->if_sf_horizontal_m, diag->if_sf_vertical_m,
              diag->if_sf_diagnostic_limit_m,
              diag->iflc_post_dcb_fallback,
              diag->iter, diag->stat,
             diag->candidate_gps, diag->candidate_glo, diag->candidate_gal, diag->candidate_bds, diag->candidate_qzs,
             diag->no_iflc_pair_gps, diag->no_iflc_pair_glo, diag->no_iflc_pair_gal, diag->no_iflc_pair_bds, diag->no_iflc_pair_qzs,
             diag->no_eph_gps, diag->no_eph_glo, diag->no_eph_gal, diag->no_eph_bds, diag->no_eph_qzs,
             diag->used_gps, diag->used_glo, diag->used_gal, diag->used_bds, diag->used_qzs,
             diag->bds_obs, diag->bds_slot0_p, diag->bds_slot1_p, diag->bds_slot2_p,
             diag->bds_code_c2, diag->bds_code_c6, diag->bds_code_c7,
             diag->bds_pair_26, diag->bds_pair_27,
             diag->iflc_plan_valid, diag->iflc_reject_no_pair,
             diag->iflc_reject_no_eph, diag->iflc_reject_clock_ref,
              diag->iflc_reject_missing_bias, diag->iflc_reject_signal_health,
              diag->iflc_reject_variance, diag->iflc_qzs_plan_valid,
              diag->iflc_qzs_reject_no_pair, diag->iflc_qzs_reject_no_eph,
              diag->iflc_qzs_reject_clock_ref,
              diag->iflc_qzs_reject_missing_bias,
              diag->iflc_qzs_reject_signal_health,
              diag->iflc_qzs_reject_variance, diag->iflc_gal_fnav,
             diag->iflc_gal_inav, diag->iflc_bds_modern,
              diag->iflc_bds_legacy, diag->iflc_bds_b1c_b2a,
              diag->iflc_bds_b1i_b2a, diag->iflc_bds_b1i_b3i,
             diag->iflc_bds_b1i_b2i, diag->iflc_bds_legacy_fallback,
             diag->doppler_status, diag->doppler_avail, diag->doppler_used,
             diag->doppler_missing, diag->doppler_lsq_fail,
             diag->doppler_rms, diag->doppler_max,
             diag->msg);
    {size_t used=strlen(out);char model[128];
     if(diag->receiver_bias_used||diag->reference_bridge_used)ionospp_receiver_bias_summary(model,sizeof(model));
     else snprintf(model,sizeof(model),"No external receiver model used.");
     if(used<out_len)snprintf(out+used,out_len-used,
        " navq[engineering=%d receiver_model=%d reference_bridge=%d] bias_model[%s]",
        diag->engineering_nav_used,diag->receiver_bias_used,diag->reference_bridge_used,model);}
}

static void log_spp_diag_if_needed(const spp_diag_t *diag, const char *model_name,
                                   int force, int emit_logcat)
{
    char line[4096];
    char dump_line[4160];
    int dump_enabled = spp_debug_dump_enabled();
    if (!emit_logcat && !dump_enabled) return;
    if (!force && !spp_diag_has_counts(diag)) return;
    format_spp_diag(diag, model_name, line, sizeof(line));
    if (emit_logcat) LOGI("%s", line);
    if (dump_enabled) {
        snprintf(dump_line, sizeof(dump_line), "%s\n", line);
        spp_debug_append_line(dump_line);
    }
}

static void fill_result_diag(SppResult *result, const spp_diag_t *diag, const char *model_name)
{
    if (!result || !diag) return;
    result->diag_nobs = diag->nobs;
    result->diag_no_eph = diag->no_eph;
    result->diag_prange_fail = diag->prange_fail;
    result->diag_no_iflc_pair = diag->no_iflc_pair;
    result->diag_ionocorr_fail = diag->ionocorr_fail;
    result->diag_valsol_fail = diag->valsol_fail;
    result->diag_nv = diag->nv;
    result->diag_nx = diag->nx;
    result->diag_iter = diag->iter;
    result->diag_stat = diag->stat;
    result->failure_stage = diag->failure_stage;
    result->failure_code = diag->failure_code;
    result->integrity_status = diag->integrity_status;
    result->robust_iterations = diag->robust_iterations;
    result->robust_downweighted = diag->robust_downweighted;
    result->robust_excluded = diag->robust_excluded;
    result->worst_sat = diag->worst_sat;
    result->worst_standardized_residual = diag->worst_standardized_residual;
    result->global_test_statistic = diag->postfit_chisq;
    result->global_test_threshold = diag->global_test_threshold;
    result->excluded_satellites[0] = '\0';
    {
        int i, used = 0;
        for (i = 0; i < diag->robust_excluded && i < 4; i++) {
            int wrote = snprintf(result->excluded_satellites + used,
                                 sizeof(result->excluded_satellites) - (size_t)used,
                                 "%s%d", used > 0 ? "," : "", diag->excluded_sats[i]);
            if (wrote <= 0 || (size_t)wrote >= sizeof(result->excluded_satellites) - (size_t)used) break;
            used += wrote;
        }
    }
    result->candidate_gps = diag->candidate_gps;
    result->candidate_glo = diag->candidate_glo;
    result->candidate_gal = diag->candidate_gal;
    result->candidate_bds = diag->candidate_bds;
    result->candidate_qzs = diag->candidate_qzs;
    result->no_iflc_pair_gps = diag->no_iflc_pair_gps;
    result->no_iflc_pair_glo = diag->no_iflc_pair_glo;
    result->no_iflc_pair_gal = diag->no_iflc_pair_gal;
    result->no_iflc_pair_bds = diag->no_iflc_pair_bds;
    result->no_iflc_pair_qzs = diag->no_iflc_pair_qzs;
    result->no_eph_gps = diag->no_eph_gps;
    result->no_eph_glo = diag->no_eph_glo;
    result->no_eph_gal = diag->no_eph_gal;
    result->no_eph_bds = diag->no_eph_bds;
    result->no_eph_qzs = diag->no_eph_qzs;
    result->bds_obs = diag->bds_obs;
    result->bds_slot0_p = diag->bds_slot0_p;
    result->bds_slot1_p = diag->bds_slot1_p;
    result->bds_slot2_p = diag->bds_slot2_p;
    result->bds_code_c2 = diag->bds_code_c2;
    result->bds_code_c6 = diag->bds_code_c6;
    result->bds_code_c7 = diag->bds_code_c7;
    result->bds_pair_26 = diag->bds_pair_26;
    result->bds_pair_27 = diag->bds_pair_27;
    result->iflc_plan_valid = diag->iflc_plan_valid;
    result->iflc_reject_no_pair = diag->iflc_reject_no_pair;
    result->iflc_reject_no_eph = diag->iflc_reject_no_eph;
    result->iflc_reject_clock_ref = diag->iflc_reject_clock_ref;
    result->iflc_reject_missing_bias = diag->iflc_reject_missing_bias;
    result->iflc_reject_signal_health = diag->iflc_reject_signal_health;
    result->iflc_reject_variance = diag->iflc_reject_variance;
    result->iflc_post_dcb_fallback = diag->iflc_post_dcb_fallback;
    result->iflc_qzs_plan_valid = diag->iflc_qzs_plan_valid;
    result->iflc_qzs_reject_no_pair = diag->iflc_qzs_reject_no_pair;
    result->iflc_qzs_reject_no_eph = diag->iflc_qzs_reject_no_eph;
    result->iflc_qzs_reject_clock_ref = diag->iflc_qzs_reject_clock_ref;
    result->iflc_qzs_reject_missing_bias = diag->iflc_qzs_reject_missing_bias;
    result->iflc_qzs_reject_signal_health = diag->iflc_qzs_reject_signal_health;
    result->iflc_qzs_reject_variance = diag->iflc_qzs_reject_variance;
    result->residual_dof=diag->residual_dof;
    result->health_unknown=diag->iflc_reject_health_unknown;
    result->if_sf_classification = diag->if_sf_classification;
    result->if_sf_suspect = diag->if_sf_suspect;
    result->if_seed_retry = diag->if_seed_retry;
    result->if_sf_delta_m = diag->if_sf_delta_m;
    result->if_sf_horizontal_m = diag->if_sf_horizontal_m;
    result->if_sf_vertical_m = diag->if_sf_vertical_m;
    result->if_sf_diagnostic_limit_m = diag->if_sf_diagnostic_limit_m;
    result->iflc_gal_fnav = diag->iflc_gal_fnav;
    result->iflc_gal_inav = diag->iflc_gal_inav;
    result->iflc_bds_modern = diag->iflc_bds_modern;
    result->iflc_bds_legacy = diag->iflc_bds_legacy;
    result->iflc_bds_b1c_b2a = diag->iflc_bds_b1c_b2a;
    result->iflc_bds_b1i_b2a = diag->iflc_bds_b1i_b2a;
    result->iflc_bds_b1i_b3i = diag->iflc_bds_b1i_b3i;
    result->iflc_bds_b1i_b2i = diag->iflc_bds_b1i_b2i;
    result->iflc_bds_legacy_fallback = diag->iflc_bds_legacy_fallback;
    result->used_gps = diag->used_gps;
    result->used_glo = diag->used_glo;
    result->used_gal = diag->used_gal;
    result->used_bds = diag->used_bds;
    result->used_qzs = diag->used_qzs;
    result->doppler_avail = diag->doppler_avail;
    result->doppler_used = diag->doppler_used;
    result->doppler_missing = diag->doppler_missing;
    result->doppler_lsq_fail = diag->doppler_lsq_fail;
    result->doppler_status = diag->doppler_status;
    result->doppler_rms = diag->doppler_rms;
    result->doppler_max = diag->doppler_max;
    format_spp_diag(diag, model_name, result->diag_msg, sizeof(result->diag_msg));
}

/* Serialize the actual satellites accepted by SPP for strict geometry
 * control. The list is ordered by RTKLIB satellite index. */
static void fill_used_satellites(SppResult *result, const ssat_t *ssat)
{
    if(result)ionospp_spp_used_satellites(ssat,result->used_satellites,sizeof(result->used_satellites));
}

static void fill_result_velocity(SppResult *result, const sol_t *sol)
{
    int i;
    if (!result || !sol) return;
    result->vx = sol->rr[3];
    result->vy = sol->rr[4];
    result->vz = sol->rr[5];
    result->speed = sqrt(result->vx * result->vx + result->vy * result->vy + result->vz * result->vz);
    result->clock_drift = sol->dtr[5];
    result->clock_drift_mps = sol->dtr[5] * CLIGHT;
    result->doppler_wls_clock_drift_mps = sol->dtr[5] * CLIGHT;
    for (i = 0; i < 6; i++) {
        result->spp_position_cov[i] = sol->qr[i];
        result->spp_velocity_cov[i] = sol->qv[i];
    }
    result->spp_clock_bias_variance_m2 = sol->qc[0];
    result->spp_clock_drift_variance_m2ps2 = sol->qc[4];
    for (i = 0; i < 3; i++) {
        result->spp_isb_m[i] = sol->dtr[i + 1] * CLIGHT;
        result->spp_isb_variance_m2[i] = sol->qc[i + 1];
    }
}

static void set_result_error_with_diag(SppResult *result, const char *msg,
                                       const spp_diag_t *diag, const char *model_name)
{
    char diag_msg[4096];
    if (!result) return;
    format_spp_diag(diag, model_name, diag_msg, sizeof(diag_msg));
    fill_result_diag(result, diag, model_name);
    if (msg && msg[0]) {
        snprintf(result->error_msg, sizeof(result->error_msg), "%s | %s", msg, diag_msg);
    } else {
        snprintf(result->error_msg, sizeof(result->error_msg), "spp failed | %s", diag_msg);
    }
}

#endif
