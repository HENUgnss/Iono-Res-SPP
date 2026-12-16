#ifndef IONOSPP_POST_BATCH_H
#define IONOSPP_POST_BATCH_H

#include "ionospp_modern_nav.h"
#include <memory>
#include <new>
#if defined(__cplusplus)
#include <algorithm>
#endif

/* Shared offline batch loop. The platform driver handles user-facing callbacks. */
typedef struct {
    void *context;
    void (*progress)(void *, int, int, int, int);
    void (*argument_error)(void *, const char *);
    int (*save_input_hash)(void *, const char *, const char *);
    const ionospp_dcb_audit_t *dcb_audit;
    int (*roti_meteorology)(void *, gtime_t, ionospp_roti_precise_config_t *);
    bool require_precise_roti_code_bias;
} ionospp_post_hooks_t;

static void ionospp_post_progress(const ionospp_post_hooks_t *hooks,
                                 int epoch, int epochs, int model, int models)
{
    if (hooks && hooks->progress) hooks->progress(hooks->context, epoch, epochs, model, models);
}

// Return one result array per model.
IONOSPP_DRIVER_API int ionospp_run_post_batch(const ionospp_post_hooks_t *hooks, const char *obs_file, const char *nav_file,
                                     const char *cnav_path, const char *tec_file,
                                     const char *sbas_file, const char *dcb_file,
                                     int external_dcb_mode, double elmask_deg,
                                     int model_mask, int navsys_mask,
                                     int output_mask,
                                     int roti_mode, int roti_qc, int roti_weight, int roti_monitor, const char *roti_directory,
                                     const char *roti_precise_configuration,
                                     SppResult ***results, int *num_epochs, int *num_models)
#if defined(IONOSPP_ANDROID_CPP_SOLVER) && !defined(IONOSPP_DRIVER_IMPLEMENTATION)
;
#else
{
    struct CodeBiasWorkspace {
        double external[MAXSAT][5];
        unsigned char external_valid[MAXSAT][5];
        double gim[MAXSAT][5];
        unsigned char gim_valid[MAXSAT][5];
    };
    std::unique_ptr<CodeBiasWorkspace> code_bias_storage(new (std::nothrow) CodeBiasWorkspace{});
    std::unique_ptr<prcopt_t> opt_storage(new (std::nothrow) prcopt_t);
    std::unique_ptr<ionospp_spp_context_t> context_storage(new (std::nothrow) ionospp_spp_context_t);
    std::unique_ptr<ionospp_roti_trace_t> trace_storage(
        roti_mode != ROTI_OFF ? new (std::nothrow) ionospp_roti_trace_t : nullptr);
    if (!code_bias_storage || !opt_storage || !context_storage || (roti_mode != ROTI_OFF && !trace_storage)) {
        LOGE("Failed to allocate post-processing workspace");
        return 0;
    }
    prcopt_t &opt=*opt_storage;
    ionospp_spp_context_t &spp_context=*context_storage;
    obs_t obs = {0};
    obs_t original_obs = {0};
    ionospp_roti_session_t roti_session = {0};
    ionospp_roti_precise_config_t precise_cfg={0};FILE *roti_noise=NULL;
    nav_t *nav = NULL;
    ionospp::ScopedSignalHealthIndex health_index;
    sta_t sta = {0};
    sol_t sol = {0};
    double *azel = NULL;
    ssat_t *ssat = NULL;
    SppResult **result_series = NULL;
    sbs_t sbs = {0};
    int isbs = 0;
    char msg[256] = {0};
    int ret = 0;
    int epoch_count = 0;
    int epoch_idx = 0;
    gtime_t last_time = {0};
    int tec_loaded = 0;
    int bdgim_valid_hours = 0;
    unsigned int bdgim_valid_mask = 0U;
    int file_has_doppler = 0;
    auto &external_cbias=code_bias_storage->external;
    auto &external_cbias_valid=code_bias_storage->external_valid;
    auto &gim_cbias=code_bias_storage->gim;
    auto &gim_cbias_valid=code_bias_storage->gim_valid;
    char prepared_obs[IONOSPP_RINEX_PREPROCESS_MAX_PATH] = {0};
    char obs_cleanup[IONOSPP_RINEX_PREPROCESS_MAX_CLEANUP]
                    [IONOSPP_RINEX_PREPROCESS_MAX_PATH] = {{0}};
    int obs_cleanup_count = 0;
    const ionospp_dcb_audit_t *dcb_audit = NULL;
    int dcb_loaded = 0;

    // Supported model list; data availability is checked dynamically.
    int ionoOpts[] = {
        IONOOPT_OFF, IONOOPT_KLOBUCHAR, IONOOPT_IF12, IONOOPT_IFLC_AUTO,
        IONOOPT_TEC, IONOOPT_BDS_B1I, IONOOPT_BDGIM, IONOOPT_NEQUICK,
        IONOOPT_NTCMG, IONOOPT_SBAS
    };
    const char *ionoNames[] = {
        "OFF", "GPSK", "IF12", "IFLC-Auto", "GIM", "BDSK",
        "BDGIM", "NeQuick-G", "NTCM-G", "SBAS"
    };
    int n_spp_models = BATCH_MODEL_COUNT;
    int n_models = BATCH_RESULT_COUNT;
    int selected_model_count = 0;

    /* Validate before defaults/sanitization or any mutation of engine state. */
    if (roti_mode < ROTI_OFF || roti_mode > ROTI_AUGMENT ||
        (roti_mode != ROTI_OFF && (model_mask != (1 << 2) ||
         output_mask != BATCH_OUTPUT_SPP || !ionospp_roti_qc_supported(roti_qc) ||
         !roti_directory || !roti_directory[0]))) {
        LOGE("ROTI requires IF12-only, SPP-only and a writable diagnostics directory");
        return 0;
    }
    if (roti_mode == ROTI_AUGMENT &&
        (!ionospp_roti_is_weighting_profile(roti_weight) || !roti_precise_configuration || !roti_precise_configuration[0])) {
        LOGE("ROTI augmentation requires a precise configuration and a supported weight profile");
        return 0;
    }

    g_batch_navsys_mask = sanitize_batch_navsys_mask(navsys_mask);

    model_mask &= (1 << BATCH_MODEL_COUNT) - 1;
    if (!model_mask) model_mask = (1 << BATCH_MODEL_COUNT) - 1;
    if (output_mask != BATCH_OUTPUT_SPP) return 0;
    memset(&spp_context, 0, sizeof(spp_context));
    spp_context.selector_domain = IONOSPP_SPP_DOMAIN_POSTPROCESSED;
    for (int model_idx = 0; model_idx < n_spp_models; model_idx++) {
        if (model_mask & (1 << model_idx)) selected_model_count++;

    }

    // Allocate memory.
    nav = (nav_t *)calloc(1, sizeof(nav_t));
    azel = (double *)calloc(MAXOBS * 2, sizeof(double));
    ssat = (ssat_t *)calloc(MAXSAT, sizeof(ssat_t));
    if (!nav || !azel || !ssat) {
        LOGE("Failed to allocate memory");
        goto cleanup;
    }

    // Expand gzip/CRINEX input before handing it to the RINEX reader.
    if (!ionospp_prepare_rinex_input(
            obs_file, prepared_obs, sizeof(prepared_obs),
            obs_cleanup, &obs_cleanup_count)) {
        LOGE("Failed to prepare observation file: %s", obs_file);
        goto cleanup;
    }
    if (!readrnx(prepared_obs, 1, "", &obs, nav, &sta)) {
        LOGE("Failed to read observation file: %s", obs_file);
        goto cleanup;
    }

    // Read the navigation file required for offline batch processing.
    if(!ionospp_metadata_load(if_metadata_path,&obs)) {
        LOGE("Observation metadata identity/format mismatch");goto cleanup;
    }
#if defined(__cplusplus)
    if (roti_mode != ROTI_OFF) {
        for (int k = 1; k < obs.n; ++k) {
            if (timediff(obs.data[k].time, obs.data[k - 1].time) < -DTTOL) {
                LOGI("ROTI input contains nonchronological observations; restoring epoch order");
                // Keep the RINEX satellite order and the first record from a repeated block.
                std::stable_sort(obs.data, obs.data + obs.n, [](const obsd_t &a, const obsd_t &b) {
                    return timediff(a.time, b.time) < 0.0;
                });
                bool seen[MAXSAT + 1][MAXRCV + 1] = {};
                int kept = 0;
                for (int i = 0; i < obs.n; ++i) {
                    if (!i || timediff(obs.data[i].time, obs.data[i - 1].time) != 0.0)
                        memset(seen, 0, sizeof(seen));
                    const auto sat = obs.data[i].sat;
                    const auto receiver = obs.data[i].rcv;
                    if (sat <= MAXSAT && receiver <= MAXRCV) {
                        if (seen[sat][receiver]) continue;
                        seen[sat][receiver] = true;
                    }
                    if (kept != i) obs.data[kept] = obs.data[i];
                    ++kept;
                }
                obs.n = kept;
                break;
            }
        }
    }
#endif
    if (!nav_file || strlen(nav_file) == 0) {
        LOGE("Navigation file is required for batch offline SPP");
        goto cleanup;
    }
    if (!readrnx(nav_file, 1, "", NULL, nav, NULL)) {
        LOGE("Failed to read navigation file: %s", nav_file);
        goto cleanup;
    } else {
        uniqnav(nav);
    }
    if (nav->n <= 0 && nav->ng <= 0 && nav->nc <= 0 && nav->ne <= 0) {
        LOGE("No ephemeris found in navigation file");
        goto cleanup;
    }

    /*
     * Preserve the selected external DCB before readtec() overlays IONEX
     * P1-P2 values. Only the corresponding TEC strategy uses that overlay.
     * Other strategies retain external DCB and their signal-specific
     * broadcast fallbacks, independently of the loaded IONEX product.
     */
    external_dcb_mode = sanitize_external_dcb_mode(external_dcb_mode);
    dcb_audit = hooks && roti_mode != ROTI_OFF ? hooks->dcb_audit : NULL;
    dcb_loaded = load_postprocessed_external_dcb(nav, obs_file, nav_file, dcb_file,
                    external_dcb_mode, msg, sizeof(msg), dcb_audit);
    if (dcb_loaded <= 0) {
        if (dcb_loaded < 0) LOGE("Cannot verify ROTI external DCB input");
        LOGE("Batch external DCB policy failed: %s", msg);
        if (roti_precise_configuration && hooks && hooks->argument_error)
            hooks->argument_error(hooks->context, dcb_loaded < 0 ?
                "Precise ROTI could not verify the selected external DCB files" : msg);
        goto cleanup;
    }
    memcpy(external_cbias, nav->cbias, sizeof(external_cbias));
    memcpy(external_cbias_valid, nav->cbias_valid, sizeof(external_cbias_valid));
    if (tec_file && strlen(tec_file) > 0) {
        if (readtec(tec_file, nav, 0) == 0) {
            LOGE("Failed to read TEC file: %s", tec_file);
        } else {
            tec_loaded = nav->nt > 0;
            LOGI("Successfully loaded TEC data from: %s", tec_file);
        }
    }
    memcpy(gim_cbias, nav->cbias, sizeof(gim_cbias));
    memcpy(gim_cbias_valid, nav->cbias_valid, sizeof(gim_cbias_valid));
    memcpy(nav->cbias, external_cbias, sizeof(external_cbias));
    memcpy(nav->cbias_valid, external_cbias_valid, sizeof(external_cbias_valid));
    LOGI("Postprocessed SPP code-bias policy=model-specific external_dcb=%s "
         "ionex=%s tec_loaded=%d",
         external_dcb_mode_name(external_dcb_mode),
         tec_file && strlen(tec_file) > 0 ? tec_file : "none", tec_loaded);

    // Read the SBAS message file through the RTKLIB-compatible path.
    if (sbas_file && strlen(sbas_file) > 0) {
        if (load_sbas_messages_to_nav(sbas_file, nav, &sbs)) {
            LOGI("Successfully loaded SBAS messages: %d", sbs.n);
            isbs = 0;
        } else {
            LOGE("Failed to read SBAS messages from: %s", sbas_file);
        }
    }

    if (obs.n <= 0) {
        LOGE("No observation data");
        goto cleanup;
    }
    for (int obs_idx = 0; obs_idx < obs.n; obs_idx++) {
        if (count_raw_doppler(obs.data + obs_idx, 1) > 0) {
            file_has_doppler = 1;
            break;
        }
    }

    if(roti_precise_configuration) {
        char error[256]={0};
        if(!ionospp_roti_load_precise_config(roti_precise_configuration,nav,&precise_cfg,error,sizeof(error)) ||
           (ionospp_roti_is_weighting_profile(roti_weight) && precise_cfg.solver_broadcast_corrections) ||
           timediff(obs.data[0].time,precise_cfg.valid_from)<0 ||
           timediff(obs.data[obs.n-1].time,precise_cfg.valid_until)>=0) {
            if (hooks && hooks->argument_error)
                hooks->argument_error(hooks->context, error[0] ? error : "ROTI station reference validity does not cover input");
            goto cleanup;
        }
        memcpy(sta.pos,precise_cfg.receiver,sizeof(sta.pos));
        char noise_path[4096];snprintf(noise_path,sizeof(noise_path),"%s/roti_noise_records.csv",roti_directory);
        if(!(roti_noise=fopen(noise_path,"w")))goto cleanup;
        fprintf(roti_noise,"gps_week,gps_tow,satellite,noise_valid,clock_satellite_count,arc_id,roti_valid,elevation_deg,p3_m,range_apc_m,satellite_clock_m,hopfield_m,right_side_m,receiver_clock_mean_m,epsilon3_m,valid_roti,roti_delta_tec_tecu,disturbance_class,fitted_model\n");
    }

    /* OFF never allocates or executes the new phase/event/QC/grid path. */
    if (roti_mode != ROTI_OFF) {
        obs_t view = {0};
        if (!hooks || !hooks->save_input_hash ||
            !hooks->save_input_hash(hooks->context, prepared_obs, roti_directory)) goto cleanup;
        if (!ionospp_roti_prepare_profile(prepared_obs, &obs, nav, &sta,
                                 roti_mode, roti_qc, roti_monitor, roti_directory,
                                 &g_batch_cancel_requested, &view, &roti_session)) {
            LOGE("ROTI preprocessing failed or was cancelled");
            if (roti_monitor==ROTI_MONITOR_DELTA_TEC_5S_300S && !g_batch_cancel_requested && hooks && hooks->argument_error) {
                hooks->argument_error(hooks->context, "ROTI preprocessing failed: requires supported GPS dual-frequency source cadence <=5s, valid within-arc 5s differences in trailing300s and usable header geometry");
            }
            goto cleanup;
        }
        original_obs = obs;
        obs = view;

    }

    // Count epochs.
    for (int i = 0; i < obs.n; i++) {
        if (i == 0 || timediff(obs.data[i].time, last_time) >= DTTOL) {
            epoch_count++;
            last_time = obs.data[i].time;
        }
    }

    if (epoch_count == 0) {
        LOGE("No epochs found");
        goto cleanup;
    }

    /* Allocate only selected SPP model series. */
    result_series = (SppResult **)calloc(n_models, sizeof(SppResult *));
    if (!result_series) {
        LOGE("Failed to allocate result series table");
        goto cleanup;
    }
    for (int model_idx = 0; model_idx < n_spp_models; model_idx++) {
        if (!(model_mask & (1 << model_idx))) continue;
        result_series[model_idx] = (SppResult *)calloc(epoch_count, sizeof(SppResult));

        if (!result_series[model_idx]) {
            LOGE("Failed to allocate result series for model %d", model_idx);
            goto cleanup;
        }
    }

    // Replace, rather than extend, the file-backed BDGIM cache for this run.
    ClearBrdParas();
    if (cnav_path && strlen(cnav_path) > 0) {
        strncpy(PPP_Glo.cnavPath, cnav_path, MAXSTRPATH - 1);
        PPP_Glo.cnavPath[MAXSTRPATH - 1] = '\0';
        bdgim_valid_hours = ReadBrdParasToMem(PPP_Glo.cnavPath);
        bdgim_valid_mask = GetBrdParasValidHourMask();
        if (bdgim_valid_hours > 0) {
            LOGI("Loaded batch BDGIM CNAV parameters: valid_hours=%d "
                 "mask=0x%06X file=%s", bdgim_valid_hours,
                 bdgim_valid_mask, PPP_Glo.cnavPath);
        }
        else {
            LOGE("Batch CNAV file has no complete BDGIM hourly parameter set: %s",
                 PPP_Glo.cnavPath);
        }
    }

    if (g_batch_navsys_mask & (SYS_GAL | SYS_CMP)) health_index.prepare(nav);

    // Report calculation start.
    ionospp_post_progress(hooks, 0, epoch_count, 0, selected_model_count);

    // Iterate over every epoch.
    for (int i = 0; i < obs.n && epoch_idx < epoch_count; ) {
        int progress_model_index = 0;
        if (g_batch_cancel_requested) {
            LOGI("Batch calculation cancelled at epoch %d/%d", epoch_idx, epoch_count);
            goto cleanup;
        }
        // Find all observations in the current epoch.
        obsd_t *obs_epoch = &obs.data[i];
        obsd_t *spp_epoch = obs_epoch;
        int n_epoch = 1;
        int epoch_raw_doppler;
        for (int j = i + 1; j < obs.n; j++) {
            if (timediff(obs.data[j].time, obs_epoch[0].time) < DTTOL) {
                n_epoch++;
            } else {
                break;
            }
        }
        if (roti_precise_configuration && hooks && hooks->roti_meteorology &&
            !hooks->roti_meteorology(hooks->context, obs_epoch[0].time, &precise_cfg)) {
            LOGE("ROTI meteorology does not cover the observation epoch");
            goto cleanup;
        }
        if (sbs.n > 0) {
            apply_sbas_corrections_until(&sbs, &isbs, obs_epoch[0].time, nav);
        }
        epoch_raw_doppler = count_raw_doppler(obs_epoch, n_epoch);

        // Report the start of a new epoch.
        ionospp_post_progress(hooks, epoch_idx + 1, epoch_count, 0, selected_model_count);

        // Calculate each model.
        for (int model_idx = 0; model_idx < n_spp_models; model_idx++) {
            if (!(model_mask & (1 << model_idx))) continue;
            progress_model_index++;
            // Report the start of a new model.
            ionospp_post_progress(hooks, epoch_idx + 1, epoch_count,
                            progress_model_index, selected_model_count);
            int ionoopt = ionoOpts[model_idx];
            SppResult *result = &result_series[model_idx][epoch_idx];
            spp_diag_t diag;
            int stat;
            double ion_parameters[9] = {0};
            result->time = spp_epoch[0].time;
            result->epoch_index = epoch_idx;
            result->gps_tow = time2gpst(spp_epoch[0].time, &result->gps_week);
            result->doppler_raw = epoch_raw_doppler;
            result->doppler_file_capability = file_has_doppler ? 1 : 0;
            strncpy(result->time_str, time_str(spp_epoch[0].time, 3), sizeof(result->time_str) - 1);
            strncpy(result->model_name, ionoNames[model_idx], sizeof(result->model_name) - 1);

            // Configure processing options.
            memcpy(&opt, &prcopt_default, sizeof(prcopt_t));
    apply_if_policy(&opt);
            opt.mode = PMODE_SINGLE;
            opt.nf = NFREQ;
            opt.tropopt = TROPOPT_SAAS;
            opt.sateph = roti_precise_configuration&&!precise_cfg.solver_broadcast_corrections?EPHOPT_PREC:EPHOPT_BRDC;
            opt.ionoopt = ionoopt;
            if(roti_mode!=ROTI_OFF)opt.if12_legacy_compat=1; /* Frozen paper/research path. */
            opt.elmin = sanitize_elmask_deg(elmask_deg) * D2R;
            opt.navsys = navsys_for_iono_model(opt.ionoopt);
            const bool use_ionex_dcb = opt.ionoopt == IONOOPT_TEC;
            memcpy(nav->cbias, use_ionex_dcb ? gim_cbias : external_cbias,
                   sizeof(nav->cbias));
            memcpy(nav->cbias_valid,
                   use_ionex_dcb ? gim_cbias_valid : external_cbias_valid,
                   sizeof(nav->cbias_valid));

            // Check model-specific input data dynamically.
            if (opt.ionoopt == IONOOPT_BDGIM &&
                !ionospp_ion_parameters(nav,SYS_CMP,ION_RECORD_BDGIM,0,spp_epoch[0].time,ion_parameters)) {
                if (!cnav_path || strlen(cnav_path) == 0) {
                    strncpy(result->error_msg, "BDGIM requires CNAV file", sizeof(result->error_msg) - 1);
                    result->failure_stage = SPP_STAGE_IONOSPHERE;
                    result->failure_code = SPP_FAILURE_IONO_PRODUCT_UNAVAILABLE;
                    result->integrity_status = SPP_INTEGRITY_FAILED;
                    strncpy(result->model_name, ionoNames[model_idx], sizeof(result->model_name) - 1);
                    strncpy(result->time_str, time_str(spp_epoch[0].time, 3), sizeof(result->time_str) - 1);

                    continue; // Skip calculation while preserving the result slot.
                }
                if (bdgim_valid_hours <= 0) {
                    strncpy(result->error_msg,
                            "CNAV file has no complete BDGIM BDS1/BDS2/BDS3 hourly parameter set",
                            sizeof(result->error_msg) - 1);
                    result->failure_stage = SPP_STAGE_IONOSPHERE;
                    result->failure_code = SPP_FAILURE_IONO_PRODUCT_UNAVAILABLE;
                    result->integrity_status = SPP_INTEGRITY_FAILED;
                    strncpy(result->model_name, ionoNames[model_idx],
                            sizeof(result->model_name) - 1);
                    strncpy(result->time_str, time_str(spp_epoch[0].time, 3),
                            sizeof(result->time_str) - 1);

                    continue;
                }
                {
                    int bdt_week;
                    double bdt_sow = time2bdt(gpst2bdt(spp_epoch[0].time),
                                               &bdt_week);
                    double bdt_daysec = fmod(bdt_sow, 86400.0);
                    int bdt_hour = (int)(bdt_daysec / 3600.0);
                    if (bdt_daysec < 0.0) {
                        bdt_daysec += 86400.0;
                        bdt_hour = (int)(bdt_daysec / 3600.0);
                    }
                    if (bdt_hour < 0 || bdt_hour >= BDGIM_HOURS_PER_DAY ||
                        !(bdgim_valid_mask & (1U << bdt_hour))) {
                        snprintf(result->error_msg, sizeof(result->error_msg),
                                 "BDGIM parameters unavailable for BDT hour %02d "
                                 "(valid_hour_mask=0x%06X)",
                                 bdt_hour, bdgim_valid_mask);
                        result->failure_stage = SPP_STAGE_IONOSPHERE;
                        result->failure_code = SPP_FAILURE_IONO_PRODUCT_UNAVAILABLE;
                        result->integrity_status = SPP_INTEGRITY_FAILED;

                        continue;
                    }
                }
            }

            // Initialize NeQuick data when required.
            if(opt.ionoopt==IONOOPT_BDS_B1I)
                fill_bdsk_trace(result,nav,spp_epoch[0].time,NULL,NULL,0,NULL,NULL,NULL,0);
            if (opt.ionoopt == IONOOPT_BDS_B1I &&
                !ionospp_ion_parameters(nav,SYS_CMP,ION_RECORD_BDSK,0,spp_epoch[0].time,ion_parameters)) {
                snprintf(result->error_msg,sizeof(result->error_msg),
                        "BDSK parameters unavailable at observation epoch: %.180s",result->ion_input_trace);
                result->failure_stage = SPP_STAGE_IONOSPHERE;
                result->failure_code = SPP_FAILURE_IONO_PRODUCT_UNAVAILABLE;
                result->integrity_status = SPP_INTEGRITY_FAILED;
                strncpy(result->model_name, ionoNames[model_idx],
                        sizeof(result->model_name) - 1);
                strncpy(result->time_str, time_str(spp_epoch[0].time, 3),
                        sizeof(result->time_str) - 1);

                continue;
            }
            if (opt.ionoopt == IONOOPT_NEQUICK && PPP_Glo.neqData == NULL) {
                PPP_Glo.neqData = (NeQuickInputData_st *)calloc(1, sizeof(NeQuickInputData_st));
                if (PPP_Glo.neqData == NULL) {
                    strncpy(result->error_msg, "Failed to allocate memory for NeQuick-G", sizeof(result->error_msg) - 1);
                    strncpy(result->model_name, ionoNames[model_idx], sizeof(result->model_name) - 1);
                    strncpy(result->time_str, time_str(spp_epoch[0].time, 3), sizeof(result->time_str) - 1);

                    continue;
                }
            // Initialize default values.
                PPP_Glo.neqData->siNumCoeff = 3;
                PPP_Glo.neqData->siMaxRecurse = 5;
                PPP_Glo.neqData->pdKronrodTol[0] = 0.001;
                PPP_Glo.neqData->pdKronrodTol[1] = 0.01;
                // pstModip and pstCCIR may be NULL; the NeQuick function handles them.
                PPP_Glo.neqData->pstModip = NULL;
                PPP_Glo.neqData->pstCCIR = NULL;
            }
            if (opt.ionoopt == IONOOPT_TEC) {
                if (nav->nt == 0) {
                    strncpy(result->error_msg, "GIM correction requires IONEX data (no TEC grid is available)", sizeof(result->error_msg) - 1);
                    result->failure_stage = SPP_STAGE_IONOSPHERE;
                    result->failure_code = SPP_FAILURE_IONO_PRODUCT_UNAVAILABLE;
                    result->integrity_status = SPP_INTEGRITY_FAILED;
                    strncpy(result->model_name, ionoNames[model_idx], sizeof(result->model_name) - 1);
                    strncpy(result->time_str, time_str(spp_epoch[0].time, 3), sizeof(result->time_str) - 1);

                    continue; // Skip calculation while preserving the result slot.
                }
            }
            if(opt.ionoopt==IONOOPT_NEQUICK||opt.ionoopt==IONOOPT_NTCMG)
                ionospp_ion_describe(nav,SYS_GAL,ION_RECORD_GAL,0,spp_epoch[0].time,result->ion_input_trace,sizeof(result->ion_input_trace));
            if ((opt.ionoopt == IONOOPT_NEQUICK||opt.ionoopt==IONOOPT_NTCMG) &&
                !ionospp_ion_parameters(nav,SYS_GAL,ION_RECORD_GAL,0,spp_epoch[0].time,ion_parameters)) {
                snprintf(result->error_msg,sizeof(result->error_msg),"%s Galileo parameters unavailable: %.180s",
                         ionoNames[model_idx],result->ion_input_trace);
                result->failure_stage = SPP_STAGE_IONOSPHERE;
                result->failure_code = SPP_FAILURE_IONO_PRODUCT_UNAVAILABLE;
                result->integrity_status = SPP_INTEGRITY_FAILED;
                strncpy(result->model_name, ionoNames[model_idx], sizeof(result->model_name) - 1);
                strncpy(result->time_str, time_str(spp_epoch[0].time, 3), sizeof(result->time_str) - 1);

                continue; // Skip calculation while preserving the result slot.
            }
            if (opt.ionoopt == IONOOPT_SBAS) {
                if (sbs.n <= 0) {
                    strncpy(result->error_msg, "SBAS model requires messages from .sbs/.ems/RINEX-B", sizeof(result->error_msg) - 1);
                    result->failure_stage = SPP_STAGE_IONOSPHERE;
                    result->failure_code = SPP_FAILURE_IONO_PRODUCT_UNAVAILABLE;
                    result->integrity_status = SPP_INTEGRITY_FAILED;
                    strncpy(result->model_name, ionoNames[model_idx], sizeof(result->model_name) - 1);
                    strncpy(result->time_str, time_str(spp_epoch[0].time, 3), sizeof(result->time_str) - 1);

                    continue; // Skip calculation while preserving the result slot.
                }
            }

            // Initialize the solution.
            sol.time = spp_epoch[0].time;
            sol.stat = SOLQ_NONE;
            memset(sol.dtr, 0, sizeof(sol.dtr));
            memset(sol.dop, 0, sizeof(sol.dop));

                // Use the first epoch's solution as the initial position when available.
            if (epoch_idx == 0) {
                if (norm(sta.pos, 3) > 100.0) {
                    for (int k = 0; k < 3; k++) {
                        sol.rr[k] = sta.pos[k];
                    }
                }
            } else {
                // Use the previous epoch's solution as the initial position.
                SppResult *prev_result = &result_series[model_idx][epoch_idx - 1];
                if (prev_result->status > 0) {
                    sol.rr[0] = prev_result->x;
                    sol.rr[1] = prev_result->y;
                    sol.rr[2] = prev_result->z;
                } else if (norm(sta.pos, 3) > 100.0) {
                    for (int k = 0; k < 3; k++) {
                        sol.rr[k] = sta.pos[k];
                    }
                }
            }

            memset(azel, 0, MAXOBS * 2 * sizeof(double));
            memset(ssat, 0, MAXSAT * sizeof(ssat_t));
            memset(msg, 0, sizeof(msg));

            // Run SPP.
            result->attempted = 1;
            if (roti_mode == ROTI_OFF) {
                stat = spp_with_context(spp_epoch, n_epoch, nav, &opt, &sol,
                                        azel, ssat, msg, &spp_context);
            } else {
                ionospp_roti_input_t input = {roti_mode, roti_qc, n_epoch,
                                              roti_session.samples + i, roti_weight};
                input.precise_config=roti_precise_configuration?&precise_cfg:NULL;
                if(roti_noise && !ionospp_roti_write_noise_epoch(roti_noise,spp_epoch,n_epoch,nav,&opt,&precise_cfg,roti_session.samples+i))goto cleanup;

                ionospp_roti_trace_t &trace=*trace_storage;
                stat = spp_with_roti(spp_epoch, n_epoch, nav, &opt, &sol,
                                     azel, ssat, msg, &spp_context, &input, &trace);
                if (roti_mode == ROTI_AUGMENT && roti_precise_configuration && hooks &&
                    hooks->require_precise_roti_code_bias) {
                    for (int row = 0; row < spp_context.n; ++row) {
                        if (!trace.obs[row].equation ||
                            !spp_context.plans[row].used_missing_dcb_fallback) continue;
                        char satellite[16];
                        satno2id(spp_epoch[row].sat, satellite);
                        snprintf(msg, sizeof(msg),
                            "Precise ROTI is missing a civil-code bias for %s. "
                            "Choose Selected file set only and import the matching CODE DCB (P1-C1 or P2-C2).",
                            satellite);
                        LOGE("%s", msg);
                        if (hooks->argument_error) hooks->argument_error(hooks->context, msg);
                        goto cleanup;
                    }
                }
                if (!ionospp_roti_commit(&roti_session, i, n_epoch, epoch_idx,
                                         stat, &sol, &trace,
                                         epoch_idx>0 && result_series[model_idx][epoch_idx-1].status>0?
                                         "previous_success":norm(sta.pos,3)>100?"header":"legacy_retained_or_fallback")) goto cleanup;
            }
            if(roti_mode==ROTI_OFF&&(opt.ionoopt==IONOOPT_IF12||opt.ionoopt==IONOOPT_IFLC_AUTO)){
                int size=n_epoch*2048+3;result->signal_diagnostics=(char *)calloc(size,1);
                if(result->signal_diagnostics)ionospp_signal_diagnostics(spp_epoch,n_epoch,nav,&spp_context,ssat,stat,result->signal_diagnostics,size);
            }
            spp_get_last_diag(&diag);
            log_spp_diag_if_needed(&diag, ionoNames[model_idx],
                                   opt.ionoopt == IONOOPT_IFLC_AUTO || !stat,
                                   0);
            fill_result_diag(result, &diag, ionoNames[model_idx]);
            if(opt.ionoopt==IONOOPT_BDS_B1I)
                fill_bdsk_trace(result,nav,spp_epoch[0].time,&sol,spp_epoch,n_epoch,azel,&spp_context,ssat,stat);
            else if(opt.ionoopt==IONOOPT_NEQUICK||opt.ionoopt==IONOOPT_NTCMG)
                ionospp_ion_describe(nav,SYS_GAL,ION_RECORD_GAL,0,spp_epoch[0].time,result->ion_input_trace,sizeof(result->ion_input_trace));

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
                /* Preserve the exact satellite set used by this epoch's
                 * successful least-squares solution.  The post-processing
                 * E6 experiment uses this field to form a strict common
                 * geometry subset across ionospheric models. */
                fill_used_satellites(result, ssat);
                fill_result_velocity(result, &sol);
                result->time = sol.time;
                strncpy(result->time_str, time_str(sol.time, 3), sizeof(result->time_str) - 1);
                strncpy(result->model_name, ionoNames[model_idx], sizeof(result->model_name) - 1);
            } else {
                set_result_error_with_diag(result, msg, &diag, ionoNames[model_idx]);
                strncpy(result->model_name, ionoNames[model_idx], sizeof(result->model_name) - 1);
            }

        }

        i += n_epoch;
        epoch_idx++;

    }

    // Report calculation completion.
    ionospp_post_progress(hooks, epoch_count, epoch_count,
                    selected_model_count, selected_model_count);

    *results = result_series;
    *num_epochs = epoch_count;
    *num_models = n_models;
    ret = 1;

cleanup:
    if(roti_noise)fclose(roti_noise);
    g_batch_navsys_mask = SYS_ALL;
    ionospp_roti_close(&roti_session);
    freeobs(&original_obs);
    if (!ret && result_series) {
        free_result_rows(result_series,n_models,epoch_count);
    }
    freeobs(&obs);
    health_index.clear();
    freenav(nav, 0xFF);
    if (sbs.msgs) free(sbs.msgs);
    if (nav) free(nav);
    if (azel) free(azel);
    if (ssat) free(ssat);

    ionospp_cleanup_prepared_rinex(obs_cleanup, obs_cleanup_count);

    return ret;
}

#endif

#endif
