package com.ionores.spp;

import android.os.SystemClock;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.FileWriter;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.TimeZone;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.ThreadPoolExecutor;
import java.util.concurrent.TimeUnit;

/** Records complete realtime SPP epochs and per-model outcomes for scientific analysis. */
public final class RealtimeSppResearchLogger {
    public static final int SCHEMA_VERSION = 17;

    public static final class SessionConfig {
        public String sessionId = "";
        public String appVersion = "";
        public String sourceFingerprint = "";
        public String buildUtc = "";
        public String nativeAbi = "";
        public String realtimeChainVersion = BuildConfig.REALTIME_CHAIN_VERSION;
        public String if12Policy=If12Options.defaults().description();
        public String deviceManufacturer = "";
        public String deviceModel = "";
        public String androidVersion = "";
        public int androidSdk;
        public int ionoModelId;
        public String ionoModelName = "";
        public boolean multiModelResearchEnabled;
        public int[] selectedModelIds = new int[0];
        public boolean fullGnssTrackingEnabled;
        public String realtimeGimProduct = "";
        public String navigationSource = "";
        public String navigationFile = "";
        public String cnavFile = "";
        public String ionexFile = "";
        public String ntripEndpoint = "";
        public String ntripCredentialRevision = "";
        public boolean ntripCredentialsVerified;
        public long ntripVerifiedAtUtcMs;
        public double snrMaskDbHz;
        public double elevationMaskDeg;
        public int warmupEpochs;
        public long minimumIntervalMs;
        public long realtimeLatencyBudgetMs = 1000L;
        public boolean controlledComparisonEnabled;
        public boolean modelPreflightEnabled = true;
    }

    private final Object lock = new Object();
    /* Result production is normally 1 Hz. An unbounded queue avoids the old
     * DiscardOldestPolicy behavior, which could silently lose research rows. */
    private final ThreadPoolExecutor writerExecutor = new ThreadPoolExecutor(
            1, 1, 0L, TimeUnit.MILLISECONDS, new LinkedBlockingQueue<>(),
            runnable -> {
                Thread thread = new Thread(runnable, "IonoSpp-ResearchWriter");
                thread.setDaemon(true);
                return thread;
            });

    private BufferedWriter solutionsWriter;
    private BufferedWriter failuresWriter;
    private BufferedWriter epochsWriter;
    private BufferedWriter modelResultsWriter;
    private BufferedWriter eventsWriter;
    private BufferedWriter navSnapshotsWriter;
    private BufferedWriter signalDiagnosticsWriter;
    private BufferedWriter rawMetadataWriter;
    private final Set<Integer> firstValidInputModels=new LinkedHashSet<>();
    private File sessionDirectory;
    private File manifestFile;
    private SessionProductArchive productArchive;
    private final Set<String> archivedProductEvents=new LinkedHashSet<>();
    private final Set<String> failedProductEvents=new LinkedHashSet<>();
    private double[] bdskPolicy;
    private SessionConfig config;
    private long startedAtMillis;
    private long startedAtElapsedNanos;
    private long epochCount;
    private long supersededEpochCount;
    private long primarySuccessCount;
    private long primaryFailureCount;
    private long primaryIntegrityEligibleCount;
    private final long[] nativePrimaryCounts = BuildConfig.CPP_CORE ? new long[5] : null;
    private long epochsWithAnySelectedModelSuccess;
    private long epochsWithAllSelectedModelsSuccess;
    private long epochsWithAllAvailableSelectedModelsSuccess;
    private final Map<Integer, ModelStatistics> modelStatistics = new LinkedHashMap<>();
    private long writeErrorCount;
    private long closeTimeoutCount;
    private final Set<String> writtenNavSnapshotIds = new LinkedHashSet<>();
    private String completionState = "idle";

    private static final class ModelStatistics {
        final int modelId;
        long attemptCount;
        long successCount;
        long integrityEligibleCount;
        long solveFailedCount;
        long inputUnavailableCount;
        long deadlineExceededCount;
        long supersededCount;

        ModelStatistics(int modelId) {
            this.modelId = modelId;
        }
    }

    public void start(@NonNull File directory, long timestampMs,
                      @NonNull SessionConfig sessionConfig) throws IOException {
        synchronized (lock) {
            closeFilesLocked();
            if (!directory.exists() && !directory.mkdirs()) {
                throw new IOException("Unable to create session directory: " + directory);
            }
            sessionDirectory = directory;
            manifestFile = new File(directory, "manifest.json");
            productArchive=new SessionProductArchive(directory, BuildConfig.CPP_CORE);
            archivedProductEvents.clear();failedProductEvents.clear();
            recoverManifestIfNeeded(manifestFile);
            config = copy(sessionConfig);
            bdskPolicy = null; // Snapshot the current policy for each new session.
            config.selectedModelIds = BuildConfig.CPP_CORE
                    ? CppRealtimeAdmission.selectModels(config.ionoModelId, config.selectedModelIds,
                    config.multiModelResearchEnabled)
                    : RealtimeIonoModelCatalog.normalizeSelection(config.ionoModelId, config.selectedModelIds,
                    config.multiModelResearchEnabled);
            startedAtMillis = timestampMs;
            startedAtElapsedNanos = SystemClock.elapsedRealtimeNanos();
            epochCount = 0L;
            supersededEpochCount = 0L;
            primarySuccessCount = 0L;
            primaryFailureCount = 0L;
            primaryIntegrityEligibleCount = 0L;
            if (nativePrimaryCounts != null) java.util.Arrays.fill(nativePrimaryCounts, 0L);
            epochsWithAnySelectedModelSuccess = 0L;
            epochsWithAllSelectedModelsSuccess = 0L;
            epochsWithAllAvailableSelectedModelsSuccess = 0L;
            modelStatistics.clear();
            for (int modelId : config.selectedModelIds) {
                modelStatistics.put(modelId, new ModelStatistics(modelId));
            }
            writeErrorCount = 0L;
            closeTimeoutCount = 0L;
            writtenNavSnapshotIds.clear();
            firstValidInputModels.clear();
            completionState = "recording";
            rawMetadataWriter=new BufferedWriter(new FileWriter(new File(directory,"raw_observation_metadata.jsonl"),false));
            signalDiagnosticsWriter=new BufferedWriter(new FileWriter(new File(directory,"signal_diagnostics.csv"),false));
            signalDiagnosticsWriter.write("schema_version,session_id,epoch_id,attempt_id,model_id,nsat,used_satellite_hash,degradation_reasons,residual_dof,health_unknown,ion_input_trace,gim_product_sha256,gim_trace,signal_plans_json,bdsk_quality_flags,bdsk_diagnostics_json,solver_diagnostics_json,predicted_horizontal_sigma_m,predicted_vertical_sigma_m\n");
            solutionsWriter = new BufferedWriter(new FileWriter(
                    new File(directory, "solutions.csv"), false));
            failuresWriter = new BufferedWriter(new FileWriter(
                    new File(directory, "failures.csv"), false));
            epochsWriter = new BufferedWriter(new FileWriter(
                    new File(directory, "epochs.csv"), false));
            modelResultsWriter = new BufferedWriter(new FileWriter(
                    new File(directory, "model_results.csv"), false));
            eventsWriter = new BufferedWriter(new FileWriter(
                    new File(directory, "events.csv"), false));
            navSnapshotsWriter = new BufferedWriter(new FileWriter(
                    new File(directory, "nav_snapshots.csv"), false));
            solutionsWriter.write("schema_version,session_id,attempt_id,gps_week,gps_tow_seconds,android_time_nanos,android_full_bias_nanos,android_bias_nanos,observation_gpst,solve_started_utc_ms,solved_at_utc_ms,model_id,model_name,state,native_ok,numerical_success,integrity_eligible,solution_quality,solution_status,nsat,x_m,y_m,z_m,latitude_deg,longitude_deg,ellipsoidal_height_m,gdop,pdop,hdop,vdop,clock_bias_s,vx_mps,vy_mps,vz_mps,speed_mps,clock_drift_sps,clock_drift_mps,solve_elapsed_ms,doppler_status,doppler_available,doppler_used,doppler_missing,doppler_rms_mps,doppler_max_residual_mps,used_gps,used_glo,used_gal,used_bds,used_qzss,input_slots,filtered_slots,unique_input_sats,unique_filtered_sats,drop_low_cn0,drop_bad_pseudorange,drop_duplicate_frequency,drop_quarantined_satellite,if_sf_classification,if_sf_suspect,if_seed_retry,if_sf_delta_m,if_sf_horizontal_m,if_sf_vertical_m,if_sf_limit_m,iflc_bds_modern,iflc_bds_legacy,iflc_bds_b1c_b2a,iflc_bds_b1i_b2a,iflc_bds_b1i_b3i,iflc_bds_b1i_b2i,error,diagnostic,nav_snapshot_id,nav_transport_state,nav_snapshot_state,nav_source_mask,message\n");
            failuresWriter.write("schema_version,session_id,attempt_id,gps_week,gps_tow_seconds,android_time_nanos,android_full_bias_nanos,android_bias_nanos,observation_gpst,solved_at_utc_ms,model_id,model_name,state,native_ok,error,diagnostic,nav_snapshot_id,nav_transport_state,nav_snapshot_state,epoch_stats\n");
            epochsWriter.write("schema_version,session_id,epoch_id,epoch_sequence,attempt_id,gps_week,gps_tow_seconds,android_time_nanos,android_full_bias_nanos,android_bias_nanos,hardware_clock_discontinuity_count,solved_at_utc_ms,input_slots,normalized_slots,unique_input_sats,unique_solver_sats,solve_pipeline_elapsed_ms,selected_models,numerically_successful_models,integrity_eligible_models,nav_snapshot_id,nav_transport_state,nav_snapshot_state,disposition,superseded_by_epoch_sequence,callback_received_elapsed_ns,epoch_built_elapsed_ns,engine_submitted_elapsed_ns,ingress_started_elapsed_ns,admitted_elapsed_ns,queue_entered_elapsed_ns,solve_started_elapsed_ns,native_batch_started_elapsed_ns,native_batch_finished_elapsed_ns,result_ready_elapsed_ns,dispatch_posted_elapsed_ns,listener_delivered_elapsed_ns,deadline_elapsed_ns,deadline_missed,solve_overrun,strict_comparison,seed_x_m,seed_y_m,seed_z_m,candidate_observation_hash,common_time_offset_ns,effective_bias_ns,time_aligned_slots,time_rejected_slots\n");
            modelResultsWriter.write("schema_version,session_id,epoch_id,attempt_id,model_id,model_name,selected,status,numerical_success,integrity_eligible,solution_quality,native_ok,x_m,y_m,z_m,latitude_deg,longitude_deg,ellipsoidal_height_m,nsat,gdop,pdop,hdop,vdop,clock_bias_s,elapsed_ms,error_code,failure_stage,integrity_status,nav_snapshot_sequence,nav_source_mask,robust_iterations,robust_downweighted,robust_excluded,excluded_satellites,used_satellites,used_satellite_hash,spp_isb_glo_m,spp_isb_gal_m,spp_isb_bds_m,worst_sat,worst_standardized_residual,global_test_statistic,global_test_threshold,if_sf_classification,if_sf_suspect,if_seed_retry,if_sf_delta_m,if_sf_horizontal_m,if_sf_vertical_m,if_sf_limit_m,iflc_bds_modern,iflc_bds_legacy,iflc_bds_b1c_b2a,iflc_bds_b1i_b2a,iflc_bds_b1i_b3i,iflc_bds_b1i_b2i,qzs_if_plan_valid,qzs_if_reject_no_pair,qzs_if_reject_no_eph,qzs_if_reject_clock_ref,qzs_if_reject_missing_bias,qzs_if_reject_signal_health,qzs_if_reject_variance,error,diagnostic\n");
            eventsWriter.write("schema_version,session_id,elapsed_ns,utc_ms,event_type,detail\n");
            navSnapshotsWriter.write("schema_version,session_id,nav_snapshot_id,first_seen_elapsed_ns,first_seen_utc_ms,transport_state,snapshot_state,source_mask,summary\n");
            solutionsWriter.flush();
            failuresWriter.flush();
            epochsWriter.flush();
            modelResultsWriter.flush();
            eventsWriter.flush();
            navSnapshotsWriter.flush();
            writeManifestLocked(null);
        }
    }

    public void logResult(@NonNull RealtimeSppEngine.ResultEvent event) {
        if (!isRecording()) return;
        enqueue(() -> logResultNow(event));
    }

    /** Runs on the serial solver BEFORE native opens the product. On archive
     * failure keep positioning with the original input, with an explicit event. */
    @NonNull public String archiveGimProduct(@NonNull String path,@NonNull String sha256,int week,double tow) {
        synchronized(lock){
            if(!"recording".equals(completionState)||productArchive==null||eventsWriter==null)return path;
            try {
                SessionProductArchive.Entry p=productArchive.archive(path,sha256,System.currentTimeMillis(),week,tow);
                if(archivedProductEvents.add(p.sha256)){
                    row(eventsWriter,SCHEMA_VERSION,config.sessionId,SystemClock.elapsedRealtimeNanos(),p.firstUseUtcMs,
                        "GIM_PRODUCT_ARCHIVED","sha256="+p.sha256+" path="+p.relativePath+" bytes="+p.bytes+" first_week="+week+" first_tow="+tow+" original="+path);
                    eventsWriter.flush();writeManifestLocked(null);
                }
                return p.file.getAbsolutePath();
            } catch(IOException e){
                if(failedProductEvents.add(path+"|"+sha256)){
                    writeErrorCount++;
                    try{row(eventsWriter,SCHEMA_VERSION,config.sessionId,SystemClock.elapsedRealtimeNanos(),System.currentTimeMillis(),
                        "GIM_PRODUCT_ARCHIVE_FAILED","path="+path+" sha256="+sha256+" reason="+e.getMessage());eventsWriter.flush();}
                    catch(IOException ignored){writeErrorCount++;}
                }
                return path;
            }
        }
    }

    /** Bind the callback to this session so a drained old solve cannot archive
     * its product into a later recording that reuses the same logger. */
    @NonNull public RealtimeSppEngine.ProductArchive productArchiver(){
        synchronized(lock){
            final SessionProductArchive expected=productArchive;
            return (path,hash,week,tow)->{
                synchronized(lock){
                    if(expected!=productArchive)return path;
                    return archiveGimProduct(path,hash,week,tow);
                }
            };
        }
    }

    public void logEvent(@NonNull String type, @NonNull String detail) {
        logEventAtElapsed(type, detail, SystemClock.elapsedRealtimeNanos());
    }

    public void logEventAtElapsed(@NonNull String type, @NonNull String detail,
                                  long eventElapsedNanos) {
        if (!isRecording()) return;
        final long eventUtcMillis = utcFromElapsed(eventElapsedNanos);
        enqueue(() -> {
            synchronized (lock) {
                if (eventsWriter == null || config == null) return;
                try {
                    row(eventsWriter, SCHEMA_VERSION, config.sessionId,
                            eventElapsedNanos, eventUtcMillis, type, detail);
                    eventsWriter.flush();
                } catch (IOException e) {
                    writeErrorCount++;
                }
            }
        });
    }

    private void logResultNow(@NonNull RealtimeSppEngine.ResultEvent event) {
        synchronized (lock) {
            if (solutionsWriter == null || config == null) return;
            if (event.state == RealtimeSppEngine.State.COMPLETED) {
                try {
                    row(eventsWriter, SCHEMA_VERSION, config.sessionId,
                            event.listenerDeliveredElapsedNanos,
                            utcFromElapsed(event.listenerDeliveredElapsedNanos),
                            event.state.name(), event.message);
                    eventsWriter.flush();
                } catch (IOException e) {
                    writeErrorCount++;
                }
                return;
            }
            SppResult r = event.result;
            RealtimeSppEngine.EpochStats stats = event.stats != null
                    ? event.stats : new RealtimeSppEngine.EpochStats();
            final boolean success;
            final boolean integrityEligible;
            if (BuildConfig.CPP_CORE) {
                int flags = ResearchText.resultFlags(event.nativeOk, r);
                success = (flags & ResearchText.NUMERICAL_SUCCESS) != 0;
                integrityEligible = (flags & ResearchText.INTEGRITY_ELIGIBLE) != 0;
            } else {
                success = event.nativeOk != 0 && r != null && r.isSuccess();
                integrityEligible = success && r.isIntegrityEligible();
            }
            SppResult solved = success ? r : null;
            String modelName = RealtimeIonoModelCatalog.shortName(config.ionoModelId);
            String error = r != null && !empty(r.errorMsg)
                    ? r.errorMsg : (success ? "" : event.message);
            boolean superseded = event.disposition
                    == RealtimeSppEngine.EpochDisposition.SUPERSEDED;
            boolean refreshManifest;
            if (BuildConfig.CPP_CORE) {
                refreshManifest = ResearchText.countPrimaryResult(nativePrimaryCounts,
                        superseded, success, integrityEligible);
            } else {
                epochCount++;
                if (superseded) {
                    supersededEpochCount++;
                } else {
                    if (success) primarySuccessCount++;
                    else primaryFailureCount++;
                    if (integrityEligible) primaryIntegrityEligibleCount++;
                }
                refreshManifest = epochCount % 30L == 0L;
            }
            updateModelStatistics(event);
            try {
                writeNavSnapshotIfNeeded(event);
                String epochId = BuildConfig.CPP_CORE
                        ? ResearchText.realtimeEpochId(event.gpsWeek, event.gpsTowSeconds, event.epochTimeNanos)
                        : epochId(event);
                if (BuildConfig.CPP_CORE) {
                    epochsWriter.write(ResearchText.realtimeEpochRow(SCHEMA_VERSION, config.sessionId,
                            epochId, event, stats, utcFromElapsed(event.resultReadyElapsedNanos)));
                    epochsWriter.newLine();
                } else row(epochsWriter, SCHEMA_VERSION, config.sessionId, epochId,
                        event.epochSequence,
                        event.attemptId > 0L ? event.attemptId : null,
                        event.gpsWeek >= 0 ? event.gpsWeek : null,
                        finite(event.gpsTowSeconds), event.epochTimeNanos,
                        event.epochFullBiasNanos, finite(event.epochBiasNanos),
                        event.hardwareClockDiscontinuityCount,
                        utcOrNull(event.resultReadyElapsedNanos),
                        stats.inputSlots, stats.filteredSlots, stats.uniqueInputSats,
                        stats.uniqueFilteredSats, event.elapsedMs,
                        event.selectedModelCount, event.successfulModelCount,
                        event.integrityEligibleModelCount, event.navSnapshotId,
                        event.navTransportState, event.navSnapshotState,
                        event.disposition != null ? event.disposition.name() : "SOLVED",
                        event.supersededByEpochSequence > 0L
                                ? event.supersededByEpochSequence : null,
                        positive(event.callbackReceivedElapsedNanos),
                        positive(event.epochBuiltElapsedNanos),
                        positive(event.engineSubmittedElapsedNanos),
                        positive(event.ingressStartedElapsedNanos),
                        positive(event.admittedElapsedNanos),
                        positive(event.queueEnteredElapsedNanos),
                        positive(event.solveStartedElapsedNanos),
                        positive(event.nativeBatchStartedElapsedNanos),
                        positive(event.nativeBatchFinishedElapsedNanos),
                        positive(event.resultReadyElapsedNanos),
                        positive(event.dispatchPostedElapsedNanos),
                        positive(event.listenerDeliveredElapsedNanos),
                        positive(event.deadlineElapsedNanos),
                        event.deadlineMissed ? 1 : 0,
                        event.solveOverrun ? 1 : 0,
                        event.strictComparison ? 1 : 0,
                        finite(event.seedX), finite(event.seedY), finite(event.seedZ),
                        event.candidateObservationHash,event.epochCommonTimeOffsetNanos,
                        event.epochBiasNanos-event.epochCommonTimeOffsetNanos,event.timeAlignedSlots,event.timeRejectedSlots);
                writeModelRows(event, epochId);
                if (BuildConfig.CPP_CORE) {
                    writeNativeSolution(event, stats, r, modelName, error, success, integrityEligible);
                } else row(solutionsWriter,
                        SCHEMA_VERSION, config.sessionId,
                        event.attemptId > 0L ? event.attemptId : null,
                        event.gpsWeek >= 0 ? event.gpsWeek : null,
                        finite(event.gpsTowSeconds), event.epochTimeNanos,
                        event.epochFullBiasNanos, finite(event.epochBiasNanos),
                        r != null ? r.timeStr : "",
                        utcOrNull(event.solveStartedElapsedNanos),
                        utcOrNull(event.resultReadyElapsedNanos),
                        config.ionoModelId, modelName,
                        event.state != null ? event.state.name() : "",
                        event.nativeOk, success ? 1 : 0, integrityEligible ? 1 : 0,
                        event.solutionQuality,
                        r != null ? r.status : null, r != null ? r.nsat : null,
                        d(solved, r != null ? r.x : Double.NaN),
                        d(solved, r != null ? r.y : Double.NaN),
                        d(solved, r != null ? r.z : Double.NaN),
                        d(solved, r != null ? r.lat : Double.NaN),
                        d(solved, r != null ? r.lon : Double.NaN),
                        d(solved, r != null ? r.height : Double.NaN),
                        d(solved, r != null ? r.gdop : Double.NaN),
                        d(solved, r != null ? r.pdop : Double.NaN),
                        d(solved, r != null ? r.hdop : Double.NaN),
                        d(solved, r != null ? r.vdop : Double.NaN),
                        d(solved, r != null ? r.clockBias : Double.NaN),
                        d(solved, r != null ? r.vx : Double.NaN),
                        d(solved, r != null ? r.vy : Double.NaN),
                        d(solved, r != null ? r.vz : Double.NaN),
                        d(solved, r != null ? r.speed : Double.NaN),
                        d(solved, r != null ? r.clockDrift : Double.NaN),
                        d(solved, r != null ? r.clockDriftMps : Double.NaN),
                        event.elapsedMs, r != null ? r.dopplerStatusName() : "",
                        r != null ? r.dopplerAvail : null,
                        r != null ? r.dopplerUsed : null,
                        r != null ? r.dopplerMissing : null,
                        d(solved, r != null ? r.dopplerRms : Double.NaN),
                        d(solved, r != null ? r.dopplerMaxResidual : Double.NaN),
                        r != null ? r.usedGps : null, r != null ? r.usedGlo : null,
                        r != null ? r.usedGal : null, r != null ? r.usedBds : null,
                        r != null ? r.usedQzs : null,
                        stats.inputSlots, stats.filteredSlots, stats.uniqueInputSats,
                        stats.uniqueFilteredSats, stats.dropLowCn0,
                        stats.dropBadPseudorange, stats.dropDuplicateFreq,
                        stats.dropQuarantinedSatellite,
                        r != null ? r.ifSfClassification : null,
                        r != null ? r.ifSfSuspect : null,
                        r != null ? r.ifSeedRetry : null,
                        d(r, r != null ? r.ifSfDeltaM : Double.NaN),
                        d(r, r != null ? r.ifSfHorizontalM : Double.NaN),
                        d(r, r != null ? r.ifSfVerticalM : Double.NaN),
                        d(r, r != null ? r.ifSfDiagnosticLimitM : Double.NaN),
                        r != null ? r.iflcBdsModern : null,
                        r != null ? r.iflcBdsLegacy : null,
                        r != null ? r.iflcBdsB1cB2a : null,
                        r != null ? r.iflcBdsB1iB2a : null,
                        r != null ? r.iflcBdsB1iB3i : null,
                        r != null ? r.iflcBdsB1iB2i : null,
                        error, r != null ? r.diagMsg : "", event.navSnapshotId,
                        event.navTransportState, event.navSnapshotState,
                        event.navSourceMask, event.message);
                solutionsWriter.flush();
                epochsWriter.flush();
                modelResultsWriter.flush();
                signalDiagnosticsWriter.flush();

                if (!success && failuresWriter != null) {
                    if (BuildConfig.CPP_CORE) {
                        failuresWriter.write(ResearchText.realtimeFailureRow(SCHEMA_VERSION, config.sessionId,
                                event, utcFromElapsed(event.resultReadyElapsedNanos), config.ionoModelId, modelName, error));
                        failuresWriter.newLine();
                    } else row(failuresWriter,
                            SCHEMA_VERSION, config.sessionId,
                            event.attemptId > 0L ? event.attemptId : null,
                            event.gpsWeek >= 0 ? event.gpsWeek : null,
                            finite(event.gpsTowSeconds), event.epochTimeNanos,
                            event.epochFullBiasNanos, finite(event.epochBiasNanos),
                            r != null ? r.timeStr : "",
                            utcOrNull(event.resultReadyElapsedNanos),
                            config.ionoModelId, modelName,
                            event.state != null ? event.state.name() : "",
                            event.nativeOk, error, r != null ? r.diagMsg : "",
                            event.navSnapshotId, event.navTransportState,
                            event.navSnapshotState,
                            event.stats != null ? event.stats.compact() : "");
                    failuresWriter.flush();
                }
                if (refreshManifest) writeManifestLocked(null);
            } catch (IOException e) {
                writeErrorCount++;
            }
        }
    }

    private void writeNativeSolution(RealtimeSppEngine.ResultEvent event, RealtimeSppEngine.EpochStats stats,
                                     SppResult result, String modelName, String error,
                                     boolean success, boolean integrityEligible) throws IOException {
        String[] epochFields = {
                Integer.toString(SCHEMA_VERSION), config.sessionId,
                event.attemptId > 0L ? Long.toString(event.attemptId) : null,
                event.gpsWeek >= 0 ? Integer.toString(event.gpsWeek) : null,
                fixed(event.gpsTowSeconds), Long.toString(event.epochTimeNanos),
                Long.toString(event.epochFullBiasNanos), fixed(event.epochBiasNanos),
                result != null ? result.timeStr : "",
                numberText(utcOrNull(event.solveStartedElapsedNanos)),
                numberText(utcOrNull(event.resultReadyElapsedNanos)),
                Integer.toString(config.ionoModelId), modelName,
                event.state != null ? event.state.name() : "",
                Integer.toString(event.nativeOk), success ? "1" : "0",
                integrityEligible ? "1" : "0", event.solutionQuality
        };
        String[] counters = {
                Long.toString(event.elapsedMs),
                Integer.toString(stats.inputSlots), Integer.toString(stats.filteredSlots),
                Integer.toString(stats.uniqueInputSats), Integer.toString(stats.uniqueFilteredSats),
                Integer.toString(stats.dropLowCn0), Integer.toString(stats.dropBadPseudorange),
                Integer.toString(stats.dropDuplicateFreq), Integer.toString(stats.dropQuarantinedSatellite)
        };
        String[] tail = {error, result != null ? result.diagMsg : "", event.navSnapshotId,
                event.navTransportState, event.navSnapshotState, Integer.toString(event.navSourceMask),
                event.message};
        solutionsWriter.write(ResearchText.realtimeSolutionRow(epochFields, result, success, counters, tail));
        solutionsWriter.newLine();
    }

    private static String numberText(@Nullable Long value) {
        return value == null ? null : value.toString();
    }

    private void writeNavSnapshotIfNeeded(@NonNull RealtimeSppEngine.ResultEvent event) throws IOException {
        if (navSnapshotsWriter == null) return;
        if (BuildConfig.CPP_CORE) {
            if (!ResearchText.shouldWriteNavigation(event.navSnapshotId, writtenNavSnapshotIds)) return;
            navSnapshotsWriter.write(ResearchText.realtimeNavigationRow(SCHEMA_VERSION,
                    config.sessionId, event, utcFromElapsed(event.resultReadyElapsedNanos)));
            navSnapshotsWriter.newLine();
        } else {
            if (empty(event.navSnapshotId) || writtenNavSnapshotIds.contains(event.navSnapshotId)) return;
            row(navSnapshotsWriter, SCHEMA_VERSION, config.sessionId, event.navSnapshotId,
                positive(event.resultReadyElapsedNanos),
                utcFromElapsed(event.resultReadyElapsedNanos),
                event.navTransportState, event.navSnapshotState,
                event.navSourceMask, event.navSummary);
        }
        navSnapshotsWriter.flush();
        writtenNavSnapshotIds.add(event.navSnapshotId);
    }

    public void close() {
        close("completed");
    }

    public void close(@NonNull String state) {
        if (writerExecutor.isShutdown()) {
            closeNow(state);
            return;
        }
        CountDownLatch closed = new CountDownLatch(1);
        writerExecutor.execute(() -> {
            try {
                closeNow(state);
            } finally {
                closed.countDown();
            }
        });
        try {
            if (!closed.await(5000L, TimeUnit.MILLISECONDS)) {
                closeTimeoutCount++;
                writeClosePendingMarker(state);
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            closeTimeoutCount++;
            writeClosePendingMarker(state);
        }
    }

    public void shutdown() {
        close("service_destroyed");
        /* A timed-out close remains queued and is allowed to drain. Abrupt
         * shutdownNow() was the cause of manifests left permanently recording. */
        writerExecutor.shutdown();
    }

    @Nullable
    public File getSessionDirectory() {
        synchronized (lock) {
            return sessionDirectory;
        }
    }

    public boolean isRecording() {
        synchronized (lock) {
            return solutionsWriter != null && "recording".equals(completionState);
        }
    }

    /** RawEpoch is normalized and immutable before provider dispatch. Freeze
     * serialization before queuing, then reject callbacks from an older session. */
    public void logRawObservation(@NonNull GnssRawMeasurementHelper.RawEpoch epoch) {
        final String session,payload;
        synchronized(lock){if(config==null||rawMetadataWriter==null)return;session=config.sessionId;}
        try{payload=RawEpochMetadata.encodeForApp(epoch);}catch(Exception error){logEvent("RAW_METADATA_FAILED",error.toString());return;}
        enqueue(()->{synchronized(lock){if(config==null||!session.equals(config.sessionId)||rawMetadataWriter==null)return;
            try{rawMetadataWriter.write(payload);rawMetadataWriter.newLine();rawMetadataWriter.flush();}
            catch(IOException error){writeErrorCount++;}}});
    }

    private void enqueue(@NonNull Runnable task) {
        if (!writerExecutor.isShutdown()) writerExecutor.execute(task);
    }

    private void closeNow(@NonNull String state) {
        synchronized (lock) {
            if (solutionsWriter == null && failuresWriter == null) return;
            completionState = state;
            try {
                if (solutionsWriter != null) solutionsWriter.flush();
                if (failuresWriter != null) failuresWriter.flush();
                if (epochsWriter != null) epochsWriter.flush();
                if (modelResultsWriter != null) modelResultsWriter.flush();
                if (signalDiagnosticsWriter != null) signalDiagnosticsWriter.flush();
                if(rawMetadataWriter!=null)rawMetadataWriter.flush();
                if (eventsWriter != null) eventsWriter.flush();
                if (navSnapshotsWriter != null) navSnapshotsWriter.flush();
            } catch (IOException e) {
                writeErrorCount++;
            }
            closeFilesLocked();
            /* Publish the completed manifest only after every CSV stream has
             * been flushed and closed, so "completed" never points at an open
             * result file. */
            writeManifestLocked(System.currentTimeMillis());
            File marker = sessionDirectory != null
                    ? new File(sessionDirectory, "close_pending.marker") : null;
            if (marker != null && marker.exists()) marker.delete();
        }
    }

    private void closeFilesLocked() {
        closeQuietly(solutionsWriter);
        closeQuietly(failuresWriter);
        closeQuietly(epochsWriter);
        closeQuietly(modelResultsWriter);
        closeQuietly(eventsWriter);
        closeQuietly(navSnapshotsWriter);
        closeQuietly(signalDiagnosticsWriter);
        closeQuietly(rawMetadataWriter);rawMetadataWriter=null;
        solutionsWriter = null;
        failuresWriter = null;
        epochsWriter = null;
        modelResultsWriter = null;
        eventsWriter = null;
        navSnapshotsWriter = null;
        signalDiagnosticsWriter = null;
    }

    private void writeManifestLocked(@Nullable Long endedAtMillis) {
        if (manifestFile == null || config == null) return;
        if (bdskPolicy == null) bdskPolicy = new IonoSppNative().getBdsKPolicy();
        File temporary = new File(manifestFile.getParentFile(), manifestFile.getName() + ".tmp");
        try {
            try (FileOutputStream stream = new FileOutputStream(temporary, false);
                 BufferedWriter writer = new BufferedWriter(new OutputStreamWriter(
                         stream, StandardCharsets.UTF_8))) {
                if (BuildConfig.CPP_CORE) {
                    writer.write(nativeManifest(endedAtMillis));
                } else {
            writer.write("{\n");
            json(writer, "schema_version", SCHEMA_VERSION, true);
            json(writer, "session_id", config.sessionId, true);
            json(writer, "state", completionState, true);
            json(writer, "started_at_utc_ms", startedAtMillis, true);
            json(writer, "started_at_utc", utc(startedAtMillis), true);
            json(writer, "started_at_elapsed_ns", startedAtElapsedNanos, true);
            json(writer, "latency_clock", "SystemClock.elapsedRealtimeNanos/CLOCK_BOOTTIME", true);
            json(writer, "ended_at_utc_ms", endedAtMillis, true);
            json(writer, "ended_at_utc", endedAtMillis != null ? utc(endedAtMillis) : null, true);
            json(writer, "ended_at_elapsed_ns",
                    endedAtMillis != null ? SystemClock.elapsedRealtimeNanos() : null, true);
            json(writer, "app_version", config.appVersion, true);
            json(writer, "source_fingerprint", config.sourceFingerprint, true);
            json(writer, "build_utc", config.buildUtc, true);
            json(writer, "native_abi", config.nativeAbi, true);
            json(writer, "realtime_chain_version", config.realtimeChainVersion, true);
            json(writer,"if12_policy",config.if12Policy,true);
            json(writer,"raw_observation_metadata","raw_observation_metadata.jsonl v1; SHA256 per normalized epoch; independent of OBS/NAV export",true);
            json(writer,"observation_metadata","optional .if12meta v1; SHA256 bound to OBS; exact normalized ranges and Android fields",true);
            json(writer,"time_alignment_policy","median_offset_rate_extrapolation_max_1ms",true);
            json(writer,"qzss_missing_full_sigma_policy","engineering_prior_20ns_source_bit_64",true);
            json(writer,"callback_snapshot_policy","immutable_parcel_at_provider_ingress",true);
            json(writer, "device_manufacturer", config.deviceManufacturer, true);
            json(writer, "device_model", config.deviceModel, true);
            json(writer, "android_version", config.androidVersion, true);
            json(writer, "android_sdk", config.androidSdk, true);
            json(writer, "iono_model_id", config.ionoModelId, true);
            json(writer, "iono_model_name", config.ionoModelName, true);
            if (bdskPolicy != null && bdskPolicy.length == 4) {
                json(writer, "bdsk_max_hold_seconds", bdskPolicy[0], true);
                json(writer, "bdsk_require_time", bdskPolicy[1] != 0, true);
                json(writer, "bdsk_require_service_area", bdskPolicy[2] != 0, true);
                json(writer, "bdsk_detailed_diagnostics", bdskPolicy[3] != 0, true);
                json(writer, "bdsk_expiry_basis", "ENGINEERING_POLICY", true);
            }
            json(writer, "multi_model_research_enabled", config.multiModelResearchEnabled, true);
            json(writer, "selected_model_ids", joinModelIds(config.selectedModelIds), true);
            json(writer, "full_gnss_tracking_enabled", config.fullGnssTrackingEnabled, true);
            json(writer, "realtime_gim_product", config.realtimeGimProduct, true);
            json(writer, "navigation_source", config.navigationSource, true);
            json(writer, "navigation_file", config.navigationFile, true);
            json(writer, "cnav_file", config.cnavFile, true);
            json(writer, "ionex_file", config.ionexFile, true);
            writer.write("  \"gim_archived_products\": [");
            if(productArchive!=null){int index=0;for(SessionProductArchive.Entry p:productArchive.entries()){
                if(index++>0)writer.write(",");
                writer.write("{\"sha256\":\""+p.sha256+"\",\"path\":\""+jsonEscape(p.relativePath)+"\",\"original_path\":\""+jsonEscape(p.originalPath)+
                        "\",\"bytes\":"+p.bytes+",\"first_use_utc_ms\":"+p.firstUseUtcMs+",\"first_gps_week\":"+p.firstGpsWeek+",\"first_gps_tow\":"+p.firstGpsTow+"}");
            }}
            writer.write("],\n");
            json(writer, "realtime_external_bias_policy", "DISABLED", true);
            json(writer, "realtime_receiver_calibration_policy", "DISABLED", true);
            json(writer, "ntrip_endpoint", config.ntripEndpoint, true);
            json(writer, "ntrip_credential_revision", config.ntripCredentialRevision, true);
            json(writer, "ntrip_credentials_verified", config.ntripCredentialsVerified, true);
            json(writer, "ntrip_verified_at_utc_ms", config.ntripVerifiedAtUtcMs, true);
            json(writer, "ntrip_verified_at_utc",
                    config.ntripVerifiedAtUtcMs > 0L ? utc(config.ntripVerifiedAtUtcMs) : null, true);
            json(writer, "snr_mask_db_hz", config.snrMaskDbHz, true);
            json(writer, "elevation_mask_deg", config.elevationMaskDeg, true);
            json(writer, "warmup_epochs", config.warmupEpochs, true);
            json(writer, "minimum_interval_ms", config.minimumIntervalMs, true);
            json(writer, "realtime_latency_budget_ms",
                    config.realtimeLatencyBudgetMs, true);
            json(writer, "controlled_comparison_enabled",
                    config.controlledComparisonEnabled, true);
            json(writer, "comparison_mode",
                    config.controlledComparisonEnabled ? "STRICT" : "OPERATIONAL", true);
            json(writer, "common_seed_policy",
                    config.controlledComparisonEnabled ? "SF_INTEGRITY_MEDIAN" : "PER_MODEL_NATIVE", true);
            json(writer, "cross_epoch_quarantine_enabled",
                    !config.controlledComparisonEnabled, true);
            json(writer, "realtime_code_bias_policy",
                    "BROADCAST_OR_DEVICE_FULL_ISB_GPS_L1CA", true);
            json(writer, "model_preflight_enabled", config.modelPreflightEnabled, true);
            json(writer, "epoch_count", epochCount, true);
            json(writer, "superseded_epoch_count", supersededEpochCount, true);
            json(writer, "selected_model_count", modelStatistics.size(), true);
            json(writer, "primary_attempt_count", epochCount - supersededEpochCount, true);
            json(writer, "primary_success_count", primarySuccessCount, true);
            json(writer, "primary_integrity_eligible_count",
                    primaryIntegrityEligibleCount, true);
            json(writer, "primary_failure_count", primaryFailureCount, true);
            json(writer, "epochs_with_any_selected_model_success",
                    epochsWithAnySelectedModelSuccess, true);
            json(writer, "epochs_with_all_selected_models_success",
                    epochsWithAllSelectedModelsSuccess, true);
            json(writer, "epochs_with_all_available_selected_models_success",
                    epochsWithAllAvailableSelectedModelsSuccess, true);
            writeModelStatisticsJson(writer);
            json(writer, "close_timeout_count", closeTimeoutCount, true);
            json(writer, "write_error_count", writeErrorCount, false);
            writer.write("}\n");
                }
                writer.flush();
                stream.getFD().sync();
            }
            commitManifest(temporary, manifestFile);
        } catch (IOException e) {
            writeErrorCount++;
        }
    }

    private String nativeManifest(@Nullable Long endedAtMillis) {
        var archive = new java.util.ArrayList<String>();
        if (productArchive != null) {
            for (SessionProductArchive.Entry product : productArchive.entries()) {
                archive.add(ResearchText.archivedGimJson(product.sha256, product.relativePath,
                        product.originalPath, product.bytes, product.firstUseUtcMs,
                        product.firstGpsWeek, Double.toString(product.firstGpsTow)));
            }
        }
        var models = new java.util.ArrayList<String>(modelStatistics.size());
        for (ModelStatistics statistics : modelStatistics.values()) {
            models.add(ResearchText.modelStatisticsJson(statistics.modelId,
                    RealtimeIonoModelCatalog.shortName(statistics.modelId), statistics.attemptCount,
                    statistics.successCount, statistics.integrityEligibleCount, statistics.solveFailedCount,
                    statistics.inputUnavailableCount, statistics.deadlineExceededCount, statistics.supersededCount));
        }
        return ResearchText.realtimeManifest(SCHEMA_VERSION, config, completionState,
                new long[]{startedAtMillis, startedAtElapsedNanos,
                        endedAtMillis == null ? 0 : endedAtMillis,
                endedAtMillis == null ? 0 : SystemClock.elapsedRealtimeNanos(),
                endedAtMillis == null ? 0 : 1},
                new String[]{utc(startedAtMillis), endedAtMillis == null ? null : utc(endedAtMillis),
                        config.ntripVerifiedAtUtcMs > 0 ? utc(config.ntripVerifiedAtUtcMs) : null},
                bdskPolicy, new long[]{nativePrimaryCounts[0], nativePrimaryCounts[1], nativePrimaryCounts[2],
                nativePrimaryCounts[3], nativePrimaryCounts[4], epochsWithAnySelectedModelSuccess,
                epochsWithAllSelectedModelsSuccess, epochsWithAllAvailableSelectedModelsSuccess,
                closeTimeoutCount, writeErrorCount}, archive.toArray(new String[0]), models.toArray(new String[0]));
    }

    private static void recoverManifestIfNeeded(@NonNull File target) {
        File backup = new File(target.getParentFile(), target.getName() + ".bak");
        File temporary = new File(target.getParentFile(), target.getName() + ".tmp");
        if (!target.exists() && backup.exists()) backup.renameTo(target);
        if (target.exists() && backup.exists()) backup.delete();
        if (target.exists() && temporary.exists()) temporary.delete();
    }

    private void writeClosePendingMarker(@NonNull String requestedState) {
        File directory = sessionDirectory;
        if (directory == null) return;
        File marker = new File(directory, "close_pending.marker");
        try (FileOutputStream stream = new FileOutputStream(marker, false)) {
            String detail = "requested_state=" + requestedState + "\n"
                    + "utc_ms=" + System.currentTimeMillis() + "\n";
            stream.write(detail.getBytes(StandardCharsets.UTF_8));
            stream.getFD().sync();
        } catch (IOException ignored) {
        }
    }

    private static void commitManifest(@NonNull File temporary,
                                       @NonNull File target) throws IOException {
        /* On Android/Linux rename replaces atomically. The backup path keeps
         * the operation recoverable on host filesystems where renameTo refuses
         * to replace an existing destination (notably Windows unit tests). */
        if (temporary.renameTo(target)) return;
        File backup = new File(target.getParentFile(), target.getName() + ".bak");
        if (backup.exists() && !backup.delete()) {
            throw new IOException("Unable to clear stale manifest backup");
        }
        if (target.exists() && !target.renameTo(backup)) {
            throw new IOException("Unable to preserve previous manifest");
        }
        if (!temporary.renameTo(target)) {
            if (backup.exists()) backup.renameTo(target);
            throw new IOException("Unable to commit manifest");
        }
        if (backup.exists() && !backup.delete()) backup.deleteOnExit();
    }

    private void updateModelStatistics(@NonNull RealtimeSppEngine.ResultEvent event) {
        if (BuildConfig.CPP_CORE) {
            updateNativeModelStatistics(event);
            return;
        }
        if (event.disposition == RealtimeSppEngine.EpochDisposition.SUPERSEDED) {
            for (ModelStatistics statistics : modelStatistics.values()) {
                RealtimeSppEngine.ModelOutcome outcome = findOutcome(event, statistics.modelId);
                if (outcome != null && outcome.status == RealtimeSppEngine.ModelStatus.SUPERSEDED) {
                    statistics.supersededCount++;
                }
            }
            return;
        }
        boolean anySuccess = false;
        boolean allSuccess = !modelStatistics.isEmpty();
        boolean anyAvailable = false;
        boolean allAvailableSuccess = true;
        for (ModelStatistics statistics : modelStatistics.values()) {
            RealtimeSppEngine.ModelOutcome outcome = findOutcome(event, statistics.modelId);
            if (outcome == null && statistics.modelId == config.ionoModelId &&
                    event.modelOutcomes.isEmpty()) {
                outcome = legacyPrimaryOutcome(event, statistics.modelId);
            }
            RealtimeSppEngine.ModelStatus status = outcome != null && outcome.status != null
                    ? outcome.status : RealtimeSppEngine.ModelStatus.SOLVE_FAILED;
            statistics.attemptCount++;
            switch (status) {
                case SUCCESS:
                    anyAvailable = true;
                    statistics.successCount++;
                    if (outcome != null && outcome.integrityEligible) {
                        statistics.integrityEligibleCount++;
                    }
                    anySuccess = true;
                    break;
                case INPUT_UNAVAILABLE:
                    statistics.inputUnavailableCount++;
                    allSuccess = false;
                    break;
                case DEADLINE_EXCEEDED:
                    anyAvailable = true;
                    statistics.deadlineExceededCount++;
                    allSuccess = false;
                    allAvailableSuccess = false;
                    break;
                case SUPERSEDED:
                    anyAvailable = true;
                    statistics.supersededCount++;
                    allSuccess = false;
                    allAvailableSuccess = false;
                    break;
                case SOLVE_FAILED:
                case NOT_SELECTED:
                default:
                    anyAvailable = true;
                    statistics.solveFailedCount++;
                    allSuccess = false;
                    allAvailableSuccess = false;
                    break;
            }
        }
        if (anySuccess) epochsWithAnySelectedModelSuccess++;
        if (allSuccess) epochsWithAllSelectedModelsSuccess++;
        if (anyAvailable && allAvailableSuccess) {
            epochsWithAllAvailableSelectedModelsSuccess++;
        }
    }

    private void updateNativeModelStatistics(RealtimeSppEngine.ResultEvent event) {
        boolean superseded = event.disposition == RealtimeSppEngine.EpochDisposition.SUPERSEDED;
        int size = modelStatistics.size();
        int[] statuses = new int[size];
        boolean[] eligible = new boolean[size];
        long[] delta = new long[size * 7];
        int i = 0;
        for (ModelStatistics statistics : modelStatistics.values()) {
            RealtimeSppEngine.ModelOutcome outcome = findOutcome(event, statistics.modelId);
            if (!superseded && outcome == null && statistics.modelId == config.ionoModelId
                    && event.modelOutcomes.isEmpty()) outcome = legacyPrimaryOutcome(event, statistics.modelId);
            statuses[i] = outcome == null || outcome.status == null
                    ? RealtimeSppEngine.ModelStatus.SOLVE_FAILED.ordinal() : outcome.status.ordinal();
            eligible[i++] = outcome != null && outcome.integrityEligible;
        }
        int aggregate = ResearchText.tallyModelStatistics(delta, statuses, eligible, superseded);
        i = 0;
        for (ModelStatistics statistics : modelStatistics.values()) {
            statistics.attemptCount += delta[i++];
            statistics.successCount += delta[i++];
            statistics.integrityEligibleCount += delta[i++];
            statistics.solveFailedCount += delta[i++];
            statistics.inputUnavailableCount += delta[i++];
            statistics.deadlineExceededCount += delta[i++];
            statistics.supersededCount += delta[i++];
        }
        if ((aggregate & 1) != 0) epochsWithAnySelectedModelSuccess++;
        if ((aggregate & 2) != 0) epochsWithAllSelectedModelsSuccess++;
        if ((aggregate & 4) != 0) epochsWithAllAvailableSelectedModelsSuccess++;
    }

    private void writeModelStatisticsJson(@NonNull BufferedWriter writer) throws IOException {
        writer.write("  \"model_statistics\": [\n");
        int index = 0;
        for (ModelStatistics statistics : modelStatistics.values()) {
            if (index++ > 0) writer.write(",\n");
            double successRate = statistics.attemptCount > 0L
                    ? 100.0 * statistics.successCount / statistics.attemptCount : 0.0;
            double eligibleRate = statistics.attemptCount > 0L
                    ? 100.0 * statistics.integrityEligibleCount / statistics.attemptCount : 0.0;
            writer.write("    {\"model_id\": " + statistics.modelId
                    + ", \"model_name\": \""
                    + jsonEscape(RealtimeIonoModelCatalog.shortName(statistics.modelId))
                    + "\", \"attempt_count\": " + statistics.attemptCount
                    + ", \"success_count\": " + statistics.successCount
                     + ", \"success_rate_percent\": "
                     + String.format(Locale.US, "%.6f", successRate)
                    + ", \"integrity_eligible_count\": "
                    + statistics.integrityEligibleCount
                    + ", \"integrity_eligible_rate_percent\": "
                    + String.format(Locale.US, "%.6f", eligibleRate)
                    + ", \"solve_failed_count\": " + statistics.solveFailedCount
                    + ", \"input_unavailable_count\": "
                    + statistics.inputUnavailableCount
                    + ", \"deadline_exceeded_count\": "
                    + statistics.deadlineExceededCount
                    + ", \"superseded_count\": "
                    + statistics.supersededCount + "}");
        }
        writer.write("\n  ],\n");
    }

    private void writeModelRows(@NonNull RealtimeSppEngine.ResultEvent event,
                                @NonNull String epochId) throws IOException {
        int[] catalogue = RealtimeIonoModelCatalog.allIds();
        boolean wroteSupersededEvent = false;
        for (int modelId : catalogue) {
            RealtimeSppEngine.ModelOutcome outcome = findOutcome(event, modelId);
            boolean selected = outcome != null;
            if (outcome == null && modelId == config.ionoModelId &&
                    event.modelOutcomes.isEmpty()) {
                outcome = legacyPrimaryOutcome(event, modelId);
                selected = true;
            }
            RealtimeSppEngine.ModelStatus status = selected
                    ? outcome.status : RealtimeSppEngine.ModelStatus.NOT_SELECTED;
            SppResult result = selected ? outcome.result : null;
            boolean success = status == RealtimeSppEngine.ModelStatus.SUCCESS && (BuildConfig.CPP_CORE
                    ? (ResearchText.resultFlags(outcome.nativeOk, result) & ResearchText.NUMERICAL_SUCCESS) != 0
                    : outcome.nativeOk != 0 && result != null && result.isSuccess());
            String error = result != null && !empty(result.errorMsg)
                    ? result.errorMsg : "";
            if (BuildConfig.CPP_CORE) {
                String[] fields = {Integer.toString(SCHEMA_VERSION), config.sessionId, epochId,
                        event.attemptId > 0L ? Long.toString(event.attemptId) : null, Integer.toString(modelId),
                        RealtimeIonoModelCatalog.shortName(modelId), selected ? "1" : "0", status.name(),
                        success ? "1" : "0", selected && outcome.integrityEligible ? "1" : "0",
                        selected ? outcome.solutionQuality : "NOT_SELECTED", selected ? Integer.toString(outcome.nativeOk) : "0"};
                modelResultsWriter.write(ResearchText.realtimeModelRow(fields, result, success,
                        selected ? Long.toString(outcome.elapsedMs) : null, selected ? outcome.errorCode : "",
                        stableTextHash(result != null ? result.usedSatellites : ""), error));
                modelResultsWriter.newLine();
            } else row(modelResultsWriter, SCHEMA_VERSION, config.sessionId, epochId,
                    event.attemptId > 0L ? event.attemptId : null, modelId,
                    RealtimeIonoModelCatalog.shortName(modelId), selected ? 1 : 0,
                    status.name(), success ? 1 : 0,
                    selected && outcome.integrityEligible ? 1 : 0,
                    selected ? outcome.solutionQuality : "NOT_SELECTED",
                    selected ? outcome.nativeOk : 0,
                    d(success ? result : null, result != null ? result.x : Double.NaN),
                    d(success ? result : null, result != null ? result.y : Double.NaN),
                    d(success ? result : null, result != null ? result.z : Double.NaN),
                    d(success ? result : null, result != null ? result.lat : Double.NaN),
                    d(success ? result : null, result != null ? result.lon : Double.NaN),
                    d(success ? result : null, result != null ? result.height : Double.NaN),
                    result != null ? result.nsat : null,
                    d(success ? result : null, result != null ? result.gdop : Double.NaN),
                    d(success ? result : null, result != null ? result.pdop : Double.NaN),
                    d(success ? result : null, result != null ? result.hdop : Double.NaN),
                    d(success ? result : null, result != null ? result.vdop : Double.NaN),
                    d(success ? result : null, result != null ? result.clockBias : Double.NaN),
                    selected ? outcome.elapsedMs : null,
                    selected ? outcome.errorCode : "",
                    result != null ? result.failureStage : null,
                    result != null ? result.integrityStatus : null,
                    result != null ? result.navSnapshotSequence : null,
                    result != null ? result.navSourceMask : null,
                    result != null ? result.robustIterations : null,
                    result != null ? result.robustDownweighted : null,
                    result != null ? result.robustExcluded : null,
                    result != null ? result.excludedSatellites : "",
                    result != null ? result.usedSatellites : "",
                    stableTextHash(result != null ? result.usedSatellites : ""),
                    d(result, result != null ? result.sppIsbGloM : Double.NaN),
                    d(result, result != null ? result.sppIsbGalM : Double.NaN),
                    d(result, result != null ? result.sppIsbBdsM : Double.NaN),
                    result != null ? result.worstSat : null,
                    d(result, result != null ? result.worstStandardizedResidual : Double.NaN),
                    d(result, result != null ? result.globalTestStatistic : Double.NaN),
                    d(result, result != null ? result.globalTestThreshold : Double.NaN),
                    result != null ? result.ifSfClassification : null,
                    result != null ? result.ifSfSuspect : null,
                    result != null ? result.ifSeedRetry : null,
                    d(result, result != null ? result.ifSfDeltaM : Double.NaN),
                    d(result, result != null ? result.ifSfHorizontalM : Double.NaN),
                    d(result, result != null ? result.ifSfVerticalM : Double.NaN),
                    d(result, result != null ? result.ifSfDiagnosticLimitM : Double.NaN),
                    result != null ? result.iflcBdsModern : null,
                    result != null ? result.iflcBdsLegacy : null,
                    result != null ? result.iflcBdsB1cB2a : null,
                    result != null ? result.iflcBdsB1iB2a : null,
                    result != null ? result.iflcBdsB1iB3i : null,
                    result != null ? result.iflcBdsB1iB2i : null,
                    result != null ? result.iflcQzsPlanValid : null,
                    result != null ? result.iflcQzsRejectNoPair : null,
                    result != null ? result.iflcQzsRejectNoEph : null,
                    result != null ? result.iflcQzsRejectClockRef : null,
                    result != null ? result.iflcQzsRejectMissingBias : null,
                    result != null ? result.iflcQzsRejectSignalHealth : null,
                    result != null ? result.iflcQzsRejectVariance : null,
                    error,
                    result != null ? result.diagMsg : "");
            if(selected&&result!=null&&signalDiagnosticsWriter!=null) {
                if (BuildConfig.CPP_CORE) {
                    signalDiagnosticsWriter.write(ResearchText.realtimeSignalDiagnosticRow(SCHEMA_VERSION,
                            config.sessionId, epochId, event.attemptId, modelId, stableTextHash(result.usedSatellites),
                            result, success ? result.positionSigmaForApp(false) : Double.NaN,
                            success ? result.positionSigmaForApp(true) : Double.NaN));
                    signalDiagnosticsWriter.newLine();
                } else row(signalDiagnosticsWriter,SCHEMA_VERSION,config.sessionId,epochId,event.attemptId,modelId,
                        result.nsat,stableTextHash(result.usedSatellites),result.degradationReasons,result.residualDof,
                        result.healthUnknown,result.ionInputTrace,result.gimProductSha256,result.gimTrace,result.signalDiagnostics,
                        result.bdskQualityFlags,result.bdskDiagnostics,result.solverDiagnostics,
                        success ? finite(result.positionSigmaForApp(false)) : null,
                        success ? finite(result.positionSigmaForApp(true)) : null);
                String firstInput = null;
                if (BuildConfig.CPP_CORE) {
                    firstInput = ResearchText.firstModelInputDetail(modelId, epochId,
                            result.ionInputTrace, firstValidInputModels);
                } else if ((result.ionInputTrace.contains("state=VALID") ||
                        result.ionInputTrace.contains("state=SELECTED")) && firstValidInputModels.add(modelId)) {
                    firstInput = "model="+modelId+" epoch="+epochId+" "+result.ionInputTrace;
                }
                if (firstInput != null)
                    row(eventsWriter,SCHEMA_VERSION,config.sessionId,SystemClock.elapsedRealtimeNanos(),
                            event.solvedAtMillis,"MODEL_INPUT_FIRST_AVAILABLE", firstInput);
            }
            if (status == RealtimeSppEngine.ModelStatus.DEADLINE_EXCEEDED) {
                // Legacy schema compatibility only.
            } else if (status == RealtimeSppEngine.ModelStatus.SUPERSEDED) {
                wroteSupersededEvent = true;
            }
        }
        if (wroteSupersededEvent && eventsWriter != null) {
            row(eventsWriter, SCHEMA_VERSION, config.sessionId,
                    positive(event.resultReadyElapsedNanos),
                    utcFromElapsed(event.resultReadyElapsedNanos),
                    "SUPERSEDED", event.message);
            eventsWriter.flush();
        }
    }

    @Nullable
    private static RealtimeSppEngine.ModelOutcome findOutcome(
            @NonNull RealtimeSppEngine.ResultEvent event, int modelId) {
        for (RealtimeSppEngine.ModelOutcome outcome : event.modelOutcomes) {
            if (outcome != null && outcome.modelId == modelId) return outcome;
        }
        return null;
    }

    @NonNull
    private static RealtimeSppEngine.ModelOutcome legacyPrimaryOutcome(
            @NonNull RealtimeSppEngine.ResultEvent event, int modelId) {
        RealtimeSppEngine.ModelOutcome outcome = new RealtimeSppEngine.ModelOutcome();
        outcome.modelId = modelId;
        outcome.result = event.result;
        outcome.nativeOk = event.nativeOk;
        outcome.elapsedMs = event.elapsedMs;
        int flags = BuildConfig.CPP_CORE ? ResearchText.resultFlags(event.nativeOk, event.result) : 0;
        boolean success = BuildConfig.CPP_CORE ? (flags & ResearchText.NUMERICAL_SUCCESS) != 0
                : event.nativeOk != 0 && event.result != null && event.result.isSuccess();
        outcome.status = success
                ? RealtimeSppEngine.ModelStatus.SUCCESS
                : RealtimeSppEngine.ModelStatus.SOLVE_FAILED;
        outcome.integrityEligible = BuildConfig.CPP_CORE ? (flags & ResearchText.INTEGRITY_ELIGIBLE) != 0
                : event.nativeOk != 0 && RealtimeSppEngine.eligibleForPositionSeed(event.result);
        outcome.solutionQuality = BuildConfig.CPP_CORE ? event.solutionQuality
                : event.result != null ? event.result.solutionQualityName() : "FAILED";
        outcome.errorCode = outcome.status == RealtimeSppEngine.ModelStatus.SUCCESS
                ? "" : outcome.status.name();
        return outcome;
    }

    @NonNull
    private static String epochId(@NonNull RealtimeSppEngine.ResultEvent event) {
        if (event.gpsWeek >= 0 && Double.isFinite(event.gpsTowSeconds)) {
            return String.format(Locale.US, "%d:%.3f", event.gpsWeek,
                    event.gpsTowSeconds);
        }
        return "android:" + event.epochTimeNanos;
    }

    @NonNull
    private static String joinModelIds(@Nullable int[] ids) {
        if (ids == null || ids.length == 0) return "";
        StringBuilder builder = new StringBuilder();
        for (int id : ids) {
            if (builder.length() > 0) builder.append(',');
            builder.append(id);
        }
        return builder.toString();
    }

    private static void row(@NonNull BufferedWriter writer,
                            @Nullable Object... values) throws IOException {
        if (BuildConfig.CPP_CORE) {
            writer.write(ResearchText.realtimeRecordRow(values));
            writer.newLine();
            return;
        }
        for (int i = 0; i < values.length; i++) {
            if (i > 0) writer.write(',');
            writer.write(csv(values[i]));
        }
        writer.newLine();
    }

    @NonNull
    private static String csv(@Nullable Object value) {
        if (value == null) return "";
        if (value instanceof String) {
            String text = ((String) value).replace("\"", "\"\"")
                    .replace('\r', ' ').replace('\n', ' ');
            return "\"" + text + "\"";
        }
        if (value instanceof Double) {
            return fixed((Double) value);
        }
        return String.valueOf(value);
    }

    private static String fixed(double value) {
        return Double.isFinite(value) ? String.format(Locale.US, "%.12f", value) : "";
    }

    @Nullable
    private static Double finite(double value) {
        return Double.isFinite(value) ? value : null;
    }

    @Nullable
    private static Double d(@Nullable SppResult result, double value) {
        return result != null ? finite(value) : null;
    }

    private static boolean empty(@Nullable String value) {
        return value == null || value.trim().isEmpty();
    }

    private static void json(@NonNull BufferedWriter writer, @NonNull String key,
                             @Nullable Object value, boolean comma) throws IOException {
        writer.write("  \"" + jsonEscape(key) + "\": ");
        if (value == null) writer.write("null");
        else if (value instanceof Number || value instanceof Boolean) writer.write(String.valueOf(value));
        else writer.write("\"" + jsonEscape(String.valueOf(value)) + "\"");
        writer.write(comma ? ",\n" : "\n");
    }

    @NonNull
    private static String jsonEscape(@NonNull String value) {
        return value.replace("\\", "\\\\").replace("\"", "\\\"")
                .replace("\r", "\\r").replace("\n", "\\n").replace("\t", "\\t");
    }

    @NonNull
    private static SessionConfig copy(@NonNull SessionConfig source) {
        SessionConfig target = new SessionConfig();
        target.sessionId = source.sessionId;
        target.appVersion = source.appVersion;
        target.sourceFingerprint = source.sourceFingerprint;
        target.buildUtc = source.buildUtc;
        target.nativeAbi = source.nativeAbi;
        target.realtimeChainVersion = source.realtimeChainVersion;
        target.if12Policy=source.if12Policy;
        target.deviceManufacturer = source.deviceManufacturer;
        target.deviceModel = source.deviceModel;
        target.androidVersion = source.androidVersion;
        target.androidSdk = source.androidSdk;
        target.ionoModelId = source.ionoModelId;
        target.ionoModelName = source.ionoModelName;
        target.multiModelResearchEnabled = source.multiModelResearchEnabled;
        target.selectedModelIds = source.selectedModelIds != null
                ? source.selectedModelIds.clone() : new int[0];
        target.fullGnssTrackingEnabled = source.fullGnssTrackingEnabled;
        target.realtimeGimProduct = source.realtimeGimProduct;
        target.navigationSource = source.navigationSource;
        target.navigationFile = source.navigationFile;
        target.cnavFile = source.cnavFile;
        target.ionexFile = source.ionexFile;
        target.ntripEndpoint = source.ntripEndpoint;
        target.ntripCredentialRevision = source.ntripCredentialRevision;
        target.ntripCredentialsVerified = source.ntripCredentialsVerified;
        target.ntripVerifiedAtUtcMs = source.ntripVerifiedAtUtcMs;
        target.snrMaskDbHz = source.snrMaskDbHz;
        target.elevationMaskDeg = source.elevationMaskDeg;
        target.warmupEpochs = source.warmupEpochs;
        target.minimumIntervalMs = source.minimumIntervalMs;
        target.realtimeLatencyBudgetMs = source.realtimeLatencyBudgetMs;
        target.controlledComparisonEnabled = source.controlledComparisonEnabled;
        target.modelPreflightEnabled = source.modelPreflightEnabled;
        return target;
    }

    @NonNull
    private static String utc(long timestampMs) {
        SimpleDateFormat format = new SimpleDateFormat(
                "yyyy-MM-dd'T'HH:mm:ss.SSS'Z'", Locale.US);
        format.setTimeZone(TimeZone.getTimeZone("UTC"));
        return format.format(new Date(timestampMs));
    }

    private long utcFromElapsed(long elapsedNanos) {
        if (BuildConfig.CPP_CORE) {
            return ResearchText.utcAtElapsed(elapsedNanos, startedAtElapsedNanos, startedAtMillis,
                    System.currentTimeMillis());
        }
        if (elapsedNanos <= 0L || startedAtElapsedNanos <= 0L) {
            return System.currentTimeMillis();
        }
        return startedAtMillis + (elapsedNanos - startedAtElapsedNanos) / 1_000_000L;
    }

    @Nullable
    private Long utcOrNull(long elapsedNanos) {
        return elapsedNanos > 0L ? utcFromElapsed(elapsedNanos) : null;
    }

    @Nullable
    private static Long positive(long value) {
        return value > 0L ? value : null;
    }

    @NonNull
    private static String stableTextHash(@Nullable String value) {
        byte[] bytes = (value != null ? value : "").getBytes(StandardCharsets.UTF_8);
        if (BuildConfig.CPP_CORE) return IonoSppNative.realtimeSignalHash(bytes);
        long hash = 0xcbf29ce484222325L;
        for (byte current : bytes) {
            hash ^= current & 0xffL;
            hash *= 0x100000001b3L;
        }
        return Long.toUnsignedString(hash, 16);
    }

    private static void closeQuietly(@Nullable BufferedWriter writer) {
        if (writer == null) return;
        try {
            writer.close();
        } catch (IOException ignored) {
        }
    }
}
