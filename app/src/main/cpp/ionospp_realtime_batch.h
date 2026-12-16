#ifndef IONOSPP_REALTIME_BATCH_H
#define IONOSPP_REALTIME_BATCH_H

typedef struct {
    const char *nav_file, *cnav_path, *tec_path, *dcb_path;
    int64_t time_ns, full_bias_ns;
    double bias_ns;
    const int *models, *systems, *svids, *frequencies, *codes;
    const double *range, *phase, *isb, *isb_std;
    const float *doppler, *doppler_std, *cn0, *range_std;
    const unsigned char *isb_valid;
    int isb_system, strict, model_count, signal_count;
    double seed[3], snr, elevation;
} ionospp_realtime_batch_input;

typedef void (*ionospp_realtime_result_sink)(void *context, int index, int success, SppResult *result);

/* The Android JNI adapter holds the positioning engine mutex. */
IONOSPP_DRIVER_API int ionospp_realtime_batch_execute(const ionospp_realtime_batch_input *input,
    int *statuses, long long *elapsed, ionospp_realtime_result_sink sink, void *context)
#if defined(IONOSPP_ANDROID_CPP_SOLVER) && !defined(IONOSPP_DRIVER_IMPLEMENTATION)
;
#else
{
    int i;
    SppResult *result = (SppResult *)calloc(1, sizeof(*result));
    if (!result) return 0;
    free_realtime_nav_snapshot();
    free_realtime_obs_snapshot();
    g_realtime_batch_nav_capture = 1;
    g_realtime_batch_ntrip_eph = 0;
    g_realtime_batch_ntrip_geph = 0;
    g_realtime_batch_android_eph = 0;
    g_realtime_batch_sbas_fresh_igp = 0;
    g_realtime_batch_nav_source_mask = 0;

    for (i = 0; i < input->model_count; ++i) {
        struct timespec started, ended;
#ifdef CLOCK_BOOTTIME
        const clockid_t clock_id = CLOCK_BOOTTIME;
#else
        const clockid_t clock_id = CLOCK_MONOTONIC;
#endif
        double seed[3];
        const int model = input->models[i];
        const int slot = realtime_model_seed_slot(model);
        int success;
        memcpy(seed, input->seed, sizeof(seed));
        if (!input->strict && slot >= 0 && g_realtime_model_seeds[slot].valid)
            memcpy(seed, g_realtime_model_seeds[slot].rr, sizeof(seed));
        memset(result, 0, sizeof(*result));
        clock_gettime(clock_id, &started);
        init_global();
        success = run_spp_from_raw(input->nav_file, model, input->cnav_path, input->tec_path,
            input->dcb_path, input->time_ns, input->full_bias_ns, input->bias_ns, input->systems,
            input->svids, input->frequencies, input->range, input->phase, input->doppler,
            input->doppler_std, input->cn0, input->range_std, input->isb, input->isb_std,
            input->isb_valid, input->isb_system, seed, input->snr, input->elevation,
            input->codes, input->signal_count, result);
        clock_gettime(clock_id, &ended);
        elapsed[i] = ((int64_t)ended.tv_sec - (int64_t)started.tv_sec) * 1000LL +
                     ((int64_t)ended.tv_nsec - (int64_t)started.tv_nsec) / 1000000LL;
        statuses[i] = success ? REALTIME_MODEL_SUCCESS : realtime_model_failure_status(result);
        if (!input->strict && !g_realtime_defer_model_seeds && success && slot >= 0 &&
            valid_realtime_seed(&result->x) &&
            result->integrity_status != SPP_INTEGRITY_UNMONITORED &&
            result->integrity_status != SPP_INTEGRITY_FAILED) {
            g_realtime_model_seeds[slot].valid = 1;
            memcpy(g_realtime_model_seeds[slot].rr, &result->x, sizeof(seed));
        }
        if (sink) sink(context, i, success, result);
        free_result_extras(result);
    }
    g_realtime_batch_nav_capture = 0;
    free_realtime_nav_snapshot();
    free_realtime_obs_snapshot();
    free(result);
    return i;
}
#endif

#endif
