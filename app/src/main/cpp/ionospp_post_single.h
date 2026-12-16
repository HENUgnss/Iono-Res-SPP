#ifndef IONOSPP_POST_SINGLE_H
#define IONOSPP_POST_SINGLE_H
#include <memory>
#include <new>

IONOSPP_DRIVER_API int run_spp_calculation(const char *obs_file, const char *nav_file, 
                               int ionoopt, const char *cnav_path, const char *tec_path,
                               const char *sbas_path, const char *dcb_path,
                               int external_dcb_mode, double elmask_deg,
                               SppResult *result)
#if defined(IONOSPP_ANDROID_CPP_SOLVER) && !defined(IONOSPP_DRIVER_IMPLEMENTATION)
;
#else
{
    std::unique_ptr<prcopt_t> opt_storage(new (std::nothrow) prcopt_t);
    if (!opt_storage) {
        strncpy(result->error_msg,"Failed to allocate processing options",sizeof(result->error_msg)-1);
        return 0;
    }
    prcopt_t &opt=*opt_storage;
    obs_t obs = {0};
    nav_t *nav = NULL;
    sta_t sta = {0};
    sol_t sol = {0};
    double *azel = NULL;
    ssat_t *ssat = NULL;
    sbs_t sbs = {0};
    int isbs = 0;
    int tec_loaded = 0;
    char msg[256] = {0};
    int ret = 0;

    strncpy(result->model_name,
            iono_model_name_from_opt(ionoopt == IONOOPT_RT_GIM ?
                                     IONOOPT_TEC : ionoopt),
            sizeof(result->model_name) - 1);

    // Allocate memory.
    nav = (nav_t *)calloc(1, sizeof(nav_t));
    azel = (double *)calloc(MAXOBS * 2, sizeof(double));
    ssat = (ssat_t *)calloc(MAXSAT, sizeof(ssat_t));
    if (!nav || !azel || !ssat) {
        LOGE("Failed to allocate memory");
        goto cleanup;
    }

    // Read the observation file.
    if (!readrnx(obs_file, 1, "", &obs, nav, &sta)) {
        LOGE("Failed to read observation file: %s", obs_file);
        strncpy(result->error_msg, "Failed to read observation file", sizeof(result->error_msg) - 1);
        goto cleanup;
    }

    if(!ionospp_metadata_load(if_metadata_path,&obs)) {
        strncpy(result->error_msg,"Observation metadata identity/format mismatch",sizeof(result->error_msg)-1);
        goto cleanup;
    }

    // Read the navigation file.
    if (!nav_file || strlen(nav_file) == 0) {
        strncpy(result->error_msg, "Navigation file is required for offline SPP", sizeof(result->error_msg) - 1);
        goto cleanup;
    }
    if (!readrnx(nav_file, 1, "", NULL, nav, NULL)) {
        LOGE("Failed to read navigation file: %s", nav_file);
        strncpy(result->error_msg, "Failed to read navigation file", sizeof(result->error_msg) - 1);
        goto cleanup;
    } else {
        uniqnav(nav);
    }
    if (nav->n <= 0 && nav->ng <= 0 && nav->nc <= 0 && nav->ne <= 0) {
        strncpy(result->error_msg, "No ephemeris found in navigation file", sizeof(result->error_msg) - 1);
        goto cleanup;
    }
    /*
     * Match RTKLIB's post-processing session semantics: load code-bias inputs
     * once, in DCB-then-IONEX order, and keep the resulting nav->cbias state
     * common to every ionosphere option. IONOOPT_OFF disables only the
     * propagation-delay model; it must not disable DCB/TGD code handling.
     */
    external_dcb_mode = sanitize_external_dcb_mode(external_dcb_mode);
    if (load_postprocessed_external_dcb(nav, obs_file, nav_file, dcb_path,
                                         external_dcb_mode, msg, sizeof(msg), NULL) <= 0) {
        strncpy(result->error_msg, msg[0] ? msg : "Failed to load external DCB",
                sizeof(result->error_msg) - 1);
        goto cleanup;
    }
    if (tec_path && strlen(tec_path) > 0) {
        if (readtec(tec_path, nav, 0) == 0) {
            LOGE("Failed to read TEC file: %s", tec_path);
        } else {
            tec_loaded = nav->nt > 0;
            LOGI("Loaded common postprocessed code-bias state after IONEX: %s",
                 tec_path);
        }
    }
    LOGI("Postprocessed single SPP code-bias policy=common-session external_dcb=%s "
         "model=%s ionex=%s tec_loaded=%d",
         external_dcb_mode_name(external_dcb_mode),
         iono_model_name_from_opt(ionoopt == IONOOPT_RT_GIM ?
                                  IONOOPT_TEC : ionoopt),
         tec_path && strlen(tec_path) > 0 ? tec_path : "none", tec_loaded);

    if (obs.n <= 0) {
        LOGE("No observation data");
        goto cleanup;
    }

    // Configure processing options.
    memcpy(&opt, &prcopt_default, sizeof(prcopt_t));
    apply_if_policy(&opt);
    opt.mode = PMODE_SINGLE;
    opt.nf = NFREQ;
    opt.tropopt = TROPOPT_SAAS;
    opt.sateph = EPHOPT_BRDC;
    if (ionoopt == IONOOPT_RT_GIM) ionoopt = IONOOPT_TEC;
    opt.ionoopt = ionoopt;
    opt.elmin = sanitize_elmask_deg(elmask_deg) * D2R;
    opt.navsys = navsys_for_iono_model(opt.ionoopt);

    if (opt.ionoopt == IONOOPT_TEC) {
        if (!tec_path || strlen(tec_path) == 0) {
            strncpy(result->error_msg, "GIM correction requires an IONEX file", sizeof(result->error_msg) - 1);
            goto cleanup;
        }
        if (!tec_loaded) {
            strncpy(result->error_msg, "Failed to read TEC grid data", sizeof(result->error_msg) - 1);
            goto cleanup;
        }
    }

    // Check data required by the selected model.
    if(opt.ionoopt==IONOOPT_BDS_B1I)
        fill_bdsk_trace(result,nav,obs.n?obs.data[0].time:(gtime_t){0},NULL,NULL,0,NULL,NULL,NULL,0);
    if (opt.ionoopt == IONOOPT_BDS_B1I &&
        !ionospp_ion_parameters(nav,SYS_CMP,ION_RECORD_BDSK,0,obs.n?obs.data[0].time:(gtime_t){0},(double[9]){0})) {
        snprintf(result->error_msg,sizeof(result->error_msg),
                "BDSK parameters unavailable at observation epoch: %.180s",result->ion_input_trace);
        result->failure_stage = SPP_STAGE_IONOSPHERE;
        result->failure_code = SPP_FAILURE_IONO_PRODUCT_UNAVAILABLE;
        result->integrity_status = SPP_INTEGRITY_FAILED;
        goto cleanup;
    }
    if(opt.ionoopt==IONOOPT_NEQUICK||opt.ionoopt==IONOOPT_NTCMG){
        gtime_t epoch=obs.n?obs.data[0].time:(gtime_t){0};
        ionospp_ion_describe(nav,SYS_GAL,ION_RECORD_GAL,0,epoch,result->ion_input_trace,sizeof(result->ion_input_trace));
        if(!ionospp_ion_parameters(nav,SYS_GAL,ION_RECORD_GAL,0,epoch,(double[9]){0})){
            snprintf(result->error_msg,sizeof(result->error_msg),"%s Galileo parameters unavailable: %.180s",
                     iono_model_name_from_opt(opt.ionoopt),result->ion_input_trace);
            result->failure_stage=SPP_STAGE_IONOSPHERE;result->failure_code=SPP_FAILURE_IONO_PRODUCT_UNAVAILABLE;
            result->integrity_status=SPP_INTEGRITY_FAILED;goto cleanup;
        }
    }
    if(opt.ionoopt==IONOOPT_BDGIM&&(!cnav_path||!*cnav_path))ClearBrdParas();
    if (opt.ionoopt == IONOOPT_BDGIM &&
        !ionospp_ion_parameters(nav,SYS_CMP,ION_RECORD_BDGIM,0,obs.n?obs.data[0].time:(gtime_t){0},(double[9]){0})) {
        int valid_hours;
        if (!cnav_path || strlen(cnav_path) == 0) {
            ClearBrdParas();
            strncpy(result->error_msg, "BDGIM requires a CNAV parameter file",
                    sizeof(result->error_msg) - 1);
            result->failure_stage = SPP_STAGE_IONOSPHERE;
            result->failure_code = SPP_FAILURE_IONO_PRODUCT_UNAVAILABLE;
            result->integrity_status = SPP_INTEGRITY_FAILED;
            goto cleanup;
        }
        strncpy(PPP_Glo.cnavPath, cnav_path, MAXSTRPATH - 1);
        PPP_Glo.cnavPath[MAXSTRPATH - 1] = '\0';
        valid_hours = ReadBrdParasToMem(PPP_Glo.cnavPath);
        if (valid_hours <= 0) {
            LOGE("Failed to read any complete BDGIM hourly parameter set: %s",
                 PPP_Glo.cnavPath);
            strncpy(result->error_msg,
                    "CNAV file has no complete BDGIM BDS1/BDS2/BDS3 hourly parameter set",
                    sizeof(result->error_msg) - 1);
            result->failure_stage = SPP_STAGE_IONOSPHERE;
            result->failure_code = SPP_FAILURE_IONO_PRODUCT_UNAVAILABLE;
            result->integrity_status = SPP_INTEGRITY_FAILED;
            goto cleanup;
        }
        LOGI("Loaded BDGIM CNAV parameters: valid_hours=%d mask=0x%06X file=%s",
             valid_hours, GetBrdParasValidHourMask(), PPP_Glo.cnavPath);
    }

    // Initialize NeQuick data when required.
    if (opt.ionoopt == IONOOPT_NEQUICK && PPP_Glo.neqData == NULL) {
        PPP_Glo.neqData = (NeQuickInputData_st *)calloc(1, sizeof(NeQuickInputData_st));
        if (PPP_Glo.neqData == NULL) {
            LOGE("Failed to allocate memory for NeQuick-G data");
            goto cleanup;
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

    if (opt.ionoopt == IONOOPT_SBAS) {
        if (!sbas_path || strlen(sbas_path) == 0) {
            strncpy(result->error_msg, "SBAS model requires .sbs/.ems or RINEX-B file", sizeof(result->error_msg) - 1);
            goto cleanup;
        }
        if (!load_sbas_messages_to_nav(sbas_path, nav, &sbs)) {
            strncpy(result->error_msg, "Failed to read SBAS file (.sbs/.ems/RINEX-B)", sizeof(result->error_msg) - 1);
            goto cleanup;
        }
        isbs = 0;
    }

    {
        int iobs = 0;
        int epoch_idx = 0;
        int solved = 0;
        char last_msg[256] = {0};

    /* Try successive epochs so a low-quality first epoch does not fail the entire run. */
        while (iobs < obs.n) {
            int n_epoch = 1;
            obsd_t *obs_epoch = &obs.data[iobs];
            obsd_t *spp_epoch = obs_epoch;
            int stat;
            spp_diag_t diag;

            while (iobs + n_epoch < obs.n &&
                   timediff(obs.data[iobs + n_epoch].time, obs_epoch[0].time) < DTTOL) {
                n_epoch++;
            }
            if (opt.ionoopt == IONOOPT_SBAS) {
                apply_sbas_corrections_until(&sbs, &isbs, obs_epoch[0].time, nav);
            }

        /* Initialize the solution. */
            memset(&sol, 0, sizeof(sol_t));
            sol.time = spp_epoch[0].time;
            sol.stat = SOLQ_NONE;
            if (norm(sta.pos, 3) > 100.0) {
                int k;
                for (k = 0; k < 3; k++) {
                    sol.rr[k] = sta.pos[k];
                }
            }

            memset(azel, 0, MAXOBS * 2 * sizeof(double));
            memset(ssat, 0, MAXSAT * sizeof(ssat_t));
            memset(msg, 0, sizeof(msg));

            bds_b1i_policy_t bp;bds_b1i_get_policy(&bp);
            ionospp_spp_context_t *detail_context=(opt.ionoopt==IONOOPT_IF12||opt.ionoopt==IONOOPT_IFLC_AUTO||(opt.ionoopt==IONOOPT_BDS_B1I&&bp.trace_detail))?
                (ionospp_spp_context_t *)calloc(1,sizeof(ionospp_spp_context_t)):NULL;
            if(detail_context)detail_context->selector_domain=IONOSPP_SPP_DOMAIN_POSTPROCESSED;
            stat = spp_with_context(spp_epoch,n_epoch,nav,&opt,&sol,azel,ssat,msg,detail_context);
            spp_get_last_diag(&diag);
            log_spp_diag_if_needed(&diag, iono_model_name_from_opt(opt.ionoopt),
                                   opt.ionoopt == IONOOPT_IFLC_AUTO || !stat, 1);
            fill_result_diag(result, &diag, iono_model_name_from_opt(opt.ionoopt));
            if(opt.ionoopt==IONOOPT_BDS_B1I)
                fill_bdsk_trace(result,nav,spp_epoch[0].time,&sol,spp_epoch,n_epoch,azel,detail_context,ssat,stat);
            else if(opt.ionoopt==IONOOPT_NEQUICK||opt.ionoopt==IONOOPT_NTCMG)
                ionospp_ion_describe(nav,SYS_GAL,ION_RECORD_GAL,0,spp_epoch[0].time,result->ion_input_trace,sizeof(result->ion_input_trace));
            if(detail_context&&(opt.ionoopt==IONOOPT_IF12||opt.ionoopt==IONOOPT_IFLC_AUTO)){
                int size=n_epoch*2048+3;free(result->signal_diagnostics);result->signal_diagnostics=(char *)calloc(size,1);
                if(result->signal_diagnostics)ionospp_signal_diagnostics(spp_epoch,n_epoch,nav,detail_context,ssat,stat,result->signal_diagnostics,size);
            }
            free(detail_context);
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
                result->error_msg[0] = '\0';
                result->nsat = solution_total_nsat(&sol);
                result->gdop = sol.dop[0];
                result->pdop = sol.dop[1];
                result->hdop = sol.dop[2];
                result->vdop = sol.dop[3];
                result->clock_bias = sol.dtr[0];
                fill_used_satellites(result, ssat);
                fill_result_velocity(result, &sol);
                result->time = sol.time;
                strncpy(result->time_str, time_str(sol.time, 3), sizeof(result->time_str) - 1);

                strncpy(result->model_name, iono_model_name_from_opt(ionoopt),
                        sizeof(result->model_name) - 1);
                ret = 1;
                solved = 1;
                break;
            }

            set_result_error_with_diag(result, msg, &diag, iono_model_name_from_opt(opt.ionoopt));
            strncpy(last_msg, result->error_msg, sizeof(last_msg) - 1);
            iobs += n_epoch;
            epoch_idx++;
        }

        if (!solved) {
            if (last_msg[0]) {
                snprintf(result->error_msg, sizeof(result->error_msg),
                         "Failed on all epochs, last error: %s", last_msg);
            } else {
                strncpy(result->error_msg, "Failed on all epochs: no valid SPP solution", sizeof(result->error_msg) - 1);
            }
            ret = 0;
        }
    }

cleanup:
    freeobs(&obs);
    if (nav) freenav(nav, 0xFF);
    if (sbs.msgs) free(sbs.msgs);
    if (nav) free(nav);
    if (azel) free(azel);
    if (ssat) free(ssat);

    return ret;
}
#endif

#endif
