package com.ionores.spp;

import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.util.Log;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.RejectedExecutionException;

public class RealtimeSppEngine {
    private static double[] selectBias(double[] values,int[] selected) {
        if(values==null)return null;
        double[] out=new double[selected.length];int j=0;
        for(int i:selected)out[j++]=i<values.length?values[i]:Double.NaN;
        return out;
    }
    private static final String TAG = "RealtimeSppEngine";
    private static final long[] NO_QUARANTINE = new long[0];
    private final Map<String, String> productHashes = new HashMap<>();

    private static native String productHashNative(byte[] path);

    private static String computeProductHash(String path) throws java.io.IOException {
        return SessionProductArchive.sha256(new java.io.File(path));
    }

    private String productHash(String path) {
        if (path == null || path.isEmpty()) return "";
        if (BuildConfig.CPP_CORE) {
            return productHashNative(path.getBytes(java.nio.charset.StandardCharsets.UTF_8));
        }
        java.io.File f = new java.io.File(path);
        String key = path + "|" + f.length() + "|" + f.lastModified();
        boolean preciseIdentity = false;
        if (android.os.Build.VERSION.SDK_INT >= 27) {
            try {
                android.system.StructStat stat = android.system.Os.stat(path);
                key += "|" + stat.st_dev + "|" + stat.st_ino + "|" + stat.st_mtim.tv_sec
                        + "|" + stat.st_mtim.tv_nsec + "|" + stat.st_ctim.tv_sec + "|" + stat.st_ctim.tv_nsec;
                preciseIdentity = true;
            } catch (Exception ignored) {}
        }
        if (preciseIdentity && productHashes.containsKey(key)) return productHashes.get(key);
        try {
            String value = computeProductHash(path);
            if (productHashes.size() > 8) productHashes.clear();
            productHashes.put(key, value);
            return value;
        } catch (java.io.IOException error) {
            return "UNAVAILABLE";
        }
    }

    public enum State {
        IDLE,
        WAITING_OBS,
        WAITING_NAV,
        WARMING_UP,
        SOLVING,
        STOPPING,
        COMPLETED,
        OK,
        DEGRADED,
        ERROR
    }

    public enum ModelStatus {
        SUCCESS,
        SOLVE_FAILED,
        INPUT_UNAVAILABLE,
        /** Epoch was waiting in the single pending slot and was replaced. */
        SUPERSEDED,
        /** Retained for reading schema <= 8 logs; no longer emitted. */
        DEADLINE_EXCEEDED,
        NOT_SELECTED
    }

    public enum EpochDisposition {
        SOLVED,
        SUPERSEDED
    }

    public interface NavStatusProvider {
        @NonNull String getSummary();
        boolean isReady(@NonNull String summary);
    }

    public interface TecPathProvider {
        @Nullable String getTecPath();
        @NonNull String getSummary();
    }
    public interface ProductArchive {
        @NonNull String archive(@NonNull String path,@NonNull String sha256,int gpsWeek,double gpsTow);
    }

    public interface Listener {
        void onEngineStatus(@NonNull State state, @NonNull String message, @Nullable EpochStats stats);
        void onEngineResult(@NonNull ResultEvent event);
    }

    public static class Config {
        public String navFilePath = "";
        public If12Options if12Options=If12Options.defaults();
        public int ionoModel = IonoSppNative.IONO_OFF;
        public boolean multiModelResearchEnabled;
        public int[] researchModelIds = new int[0];
        public boolean fullTrackingResearchEnabled;
        public String cnavPath = null;
        /** File assistance is a session choice, never inherited implicitly
         * from a file selected for postprocessing. */
        public boolean cnavFileAssistanceEnabled;
        public double cnavCoverageStartGpsSeconds,cnavCoverageEndGpsSeconds;
        public boolean sbasAllowTestData,sbasRequireMt10;
        public String tecPath = null;
        public TecPathProvider tecPathProvider = null;
        public ProductArchive productArchive = null;
        public RealtimeGimManager.Product rtGimProduct = RealtimeGimManager.Product.IRTG;
        public double snrMaskDbHz = 25.0;
        public double elMaskDeg = 15.0;
        public int warmupEpochs = 1;
        public long minIntervalMs = 1000L;
        /** Freshness/compute budget. A late result remains a numerical result. */
        public long realtimeLatencyBudgetMs = 1000L;
        /** STRICT research comparison. Ordinary realtime positioning defaults
         * to OPERATIONAL so product feedback, per-model seeds and quarantine
         * remain available unless the researcher explicitly enables STRICT. */
        public boolean controlledComparisonEnabled;
        /** Skip models whose required live product is known to be unavailable. */
        public boolean modelPreflightEnabled = true;
        public NavStatusProvider navStatusProvider;
    }

    public static class ModelOutcome {
        public int modelId;
        public ModelStatus status = ModelStatus.SOLVE_FAILED;
        public int nativeOk;
        public long elapsedMs;
        public SppResult result;
        public String errorCode = "";
        public boolean integrityEligible;
        public String solutionQuality = "FAILED";
    }

    public static class EpochStats {
        public int inputSlots;
        public int filteredSlots;
        public int uniqueInputSats;
        public int uniqueFilteredSats;
        public int dropLowCn0;
        public int dropBadPseudorange;
        public int dropDuplicateFreq;
        public int dropQuarantinedSatellite;
        public int gps;
        public int glo;
        public int gal;
        public int bds;
        public int qzs;
        public int bdsB1iCodeFallback;
        public int bdsB2aCodeFallback;
        public int bdsUnsupportedCode;

        @NonNull
        public String compact() {
            return String.format(Locale.US,
                    "in=%d,filtered=%d,unique=%d,drop_cn0=%d,drop_pr=%d,drop_dup=%d,drop_quarantine=%d,G=%d,R=%d,E=%d,C=%d,J=%d,bds_code[b1i=%d,b2a=%d,reject=%d]",
                    inputSlots, filteredSlots, uniqueFilteredSats, dropLowCn0, dropBadPseudorange,
                    dropDuplicateFreq, dropQuarantinedSatellite, gps, glo, gal, bds, qzs,
                    bdsB1iCodeFallback, bdsB2aCodeFallback, bdsUnsupportedCode);
        }
    }

    public static class ResultEvent {
        public State state;
        public int nativeOk;
        public SppResult result;
        public EpochStats stats;
        /** Monotonic solve-attempt number within the current realtime session. */
        public long attemptId;
        /** Android GNSS clock values for lossless reconstruction of the observation epoch. */
        public long epochTimeNanos;
        public long epochFullBiasNanos;
        public double epochBiasNanos;
        public double epochCommonTimeOffsetNanos;
        public int timeAlignedSlots,timeRejectedSlots;
        public int hardwareClockDiscontinuityCount;
        /** Observation epoch expressed directly in GPS time for later RTK alignment. */
        public int gpsWeek = -1;
        public double gpsTowSeconds = Double.NaN;
        public long elapsedMs;
        public long epochSequence;
        @NonNull public EpochDisposition disposition = EpochDisposition.SOLVED;
        public long supersededByEpochSequence;
        public long callbackReceivedElapsedNanos;
        public long epochBuiltElapsedNanos;
        public long engineSubmittedElapsedNanos;
        public long ingressStartedElapsedNanos;
        public long admittedElapsedNanos;
        public long queueEnteredElapsedNanos;
        public long solveStartedElapsedNanos;
        public long nativeBatchStartedElapsedNanos;
        public long nativeBatchFinishedElapsedNanos;
        public long resultReadyElapsedNanos;
        public long dispatchPostedElapsedNanos;
        public long listenerDeliveredElapsedNanos;
        public long deadlineElapsedNanos;
        public boolean deadlineMissed;
        public boolean solveOverrun;
        public boolean strictComparison;
        public double seedX = Double.NaN;
        public double seedY = Double.NaN;
        public double seedZ = Double.NaN;
        @NonNull public String candidateObservationHash = "";
        public long solvedAtMillis;
        public String message;
        public String navSummary;
        /** Selected-model outcomes for the same immutable observation epoch. */
        public List<ModelOutcome> modelOutcomes = new ArrayList<>();
        public int selectedModelCount;
        public int successfulModelCount;
        public int integrityEligibleModelCount;
        @NonNull public String solutionQuality = "FAILED";
        @NonNull public String navSnapshotId = "";
        @NonNull public String navTransportState = "UNKNOWN";
        @NonNull public String navSnapshotState = "UNKNOWN";
        public int navSnapshotSequence;
        public int navSourceMask;
    }

    static final class GpsTime {
        final int week;
        final double towSeconds;

        GpsTime(int week, double towSeconds) {
            this.week = week;
            this.towSeconds = towSeconds;
        }
    }

    private final IonoSppNative nativeLib;
    private final Handler mainHandler = new Handler(Looper.getMainLooper());
    private final ExecutorService ingressExecutor = Executors.newSingleThreadExecutor();
    private final ExecutorService solverExecutor = Executors.newSingleThreadExecutor();
    private final CppRealtimeAdmission cppAdmission;
    private volatile boolean running;
    private volatile boolean acceptingEpochs;
    private volatile boolean solving;
    private boolean stopping;
    private boolean finishing;
    private PendingSolve pendingSolve;
    private Listener listener;
    private Config config;
    private long lastEpochBucket = Long.MIN_VALUE;
    private int consecutiveReadyEpochs;
    private long sessionGeneration;
    private long solveAttemptSequence;
    private long realtimeEpochSequence;
    private double lastSolutionX = Double.NaN;
    private double lastSolutionY = Double.NaN;
    private double lastSolutionZ = Double.NaN;
    private boolean nativeSessionResetPending;
    @Nullable private Integer solvedClockDiscontinuity;
    private final SatelliteFaultMemory satelliteFaultMemory = new SatelliteFaultMemory();

    public RealtimeSppEngine(@NonNull IonoSppNative nativeLib) {
        this.nativeLib = nativeLib;
        cppAdmission = BuildConfig.CPP_CORE ? new CppRealtimeAdmission() : null;
    }

    public synchronized void start(@NonNull Config cfg, @NonNull Listener l) {
        stopInternal(false);
        config = copyConfig(cfg);
        nativeLib.configureRealtimeSbasPolicy(config.sbasAllowTestData,config.sbasRequireMt10);
        nativeLib.resetSbasPool();
        listener = l;
        running = true;
        acceptingEpochs = true;
        solving = false;
        stopping = false;
        finishing = false;
        pendingSolve = null;
        lastEpochBucket = Long.MIN_VALUE;
        consecutiveReadyEpochs = 0;
        solveAttemptSequence = 0L;
        realtimeEpochSequence = 0L;
        clearLastSolution();
        nativeSessionResetPending = true;
        solvedClockDiscontinuity=null;
        satelliteFaultMemory.clear();

        postStatus(State.WAITING_OBS, "Realtime SPP: waiting for raw GNSS epochs", null);
    }

    public synchronized void stop() {
        if (!running || stopping) return;
        acceptingEpochs = false;
        stopping = true;
        postStatus(State.STOPPING, "Realtime SPP: draining accepted epochs", null);
        try {
            ingressExecutor.execute(this::finishWhenSolverDrained);
        } catch (RejectedExecutionException ignored) {
            stopInternal(true);
        }
    }

    /** Immediate lifecycle abort used only when startup rolls back or the service is destroyed. */
    public synchronized void abort() {
        stopInternal(false);
    }

    private void finishWhenSolverDrained() {
        long sessionId;
        synchronized (this) {
            if (!running || !stopping || isSolverBusy() || finishing) return;
            finishing = true;
            sessionId = sessionGeneration;
        }
        try {
            solverExecutor.execute(() -> finishOnSolver(sessionId));
        } catch (RejectedExecutionException ignored) {
            finishOnSolver(sessionId);
        }
    }

    private void finishOnSolver(long sessionId) {
        ResultEvent terminal = new ResultEvent();
        terminal.solvedAtMillis = System.currentTimeMillis();
        terminal.result = new SppResult();
        synchronized (this) {
            if (sessionId != sessionGeneration) return;
        }
        terminal.state = State.COMPLETED;
        terminal.message = "Realtime SPP completed";
        postResult(terminal, sessionId);
        synchronized (this) {
            if (sessionId != sessionGeneration) return;
            running = false;
            acceptingEpochs = false;
            solving = false;
            stopping = false;
            finishing = false;
            pendingSolve = null;
        }
        postStatus(terminal.state, terminal.message, null);
    }

    private void stopInternal(boolean notify) {
        sessionGeneration++;
        running = false;
        acceptingEpochs = false;
        solving = false;
        stopping = false;
        finishing = false;
        pendingSolve = null;
        if (cppAdmission != null) cppAdmission.reset();
        consecutiveReadyEpochs = 0;
        lastEpochBucket = Long.MIN_VALUE;
        clearLastSolution();
        if (notify) postStatus(State.IDLE, "Realtime SPP stopped", null);
    }

    public void shutdown() {
        synchronized (this) {
            stopInternal(false);
            if (cppAdmission != null) cppAdmission.close();
        }
        ingressExecutor.shutdownNow();
        solverExecutor.shutdown();
    }

    public boolean isRunning() {
        return running;
    }

    public void submitEpoch(@NonNull GnssRawMeasurementHelper.RawEpoch epoch) {
        if (!running || !acceptingEpochs) return;
        final long generation;
        synchronized (this) {
            if (!running || !acceptingEpochs) return;
            generation = sessionGeneration;
            epoch.realtimeEpochSequence = ++realtimeEpochSequence;
            epoch.engineSubmittedElapsedNanos = SystemClock.elapsedRealtimeNanos();
        }
        try {
            ingressExecutor.execute(() -> processEpoch(epoch, generation));
        } catch (RejectedExecutionException ignored) {
        }
    }

    private synchronized void processEpoch(
            @NonNull GnssRawMeasurementHelper.RawEpoch epoch, long generation) {
        Config cfg = config;
        if (!running || cfg == null || generation != sessionGeneration) return;
        epoch.ingressStartedElapsedNanos = SystemClock.elapsedRealtimeNanos();
        if (cppAdmission != null) {
            if (!cppAdmission.firstInBucket(epoch.timeNanos, epoch.fullBiasNanos,
                    epoch.effectiveBiasNanos(), cfg.minIntervalMs)) return;
        } else {
            long bucket = epochBucket(epoch, cfg.minIntervalMs);
            if (bucket == lastEpochBucket) return;
            lastEpochBucket = bucket;
        }

        Set<Long> quarantined = cppAdmission != null || cfg.controlledComparisonEnabled
                ? Collections.emptySet() : satelliteFaultMemory.quarantinedSatellites();
        long[] nativeQuarantine = cppAdmission == null ? null
                : cfg.controlledComparisonEnabled ? NO_QUARANTINE : cppAdmission.quarantined();
        FilteredEpoch filtered = filterEpoch(epoch, cfg.snrMaskDbHz, quarantined, nativeQuarantine);
        EpochStats stats = filtered.stats;
        final int ready;
        if (cppAdmission != null) ready = cppAdmission.observeSatellites(stats.uniqueFilteredSats);
        else {
            consecutiveReadyEpochs = stats.uniqueFilteredSats < 4 ? 0 : consecutiveReadyEpochs + 1;
            ready = consecutiveReadyEpochs;
        }
        if (ready == 0) {
            postStatus(State.WAITING_OBS,
                    "Realtime SPP: need at least 4 usable satellites | " + stats.compact(), stats);
            return;
        }

        int warmup = Math.max(1, cfg.warmupEpochs);
        boolean warmingUp = cppAdmission != null
                ? CppRealtimeAdmission.warmupRemaining(ready, cfg.warmupEpochs) > 0 : ready < warmup;
        if (warmingUp) {
            postStatus(State.WARMING_UP,
                    "Realtime SPP: warming up " + ready + "/" + warmup
                            + " | " + stats.compact(), stats);
            return;
        }

        String navPath = cfg.navFilePath != null ? cfg.navFilePath : "";
        String navSummary = "";
        if (navPath.isEmpty() && cfg.navStatusProvider != null) {
            navSummary = cfg.navStatusProvider.getSummary();
            if (!cfg.navStatusProvider.isReady(navSummary)) {
                postStatus(State.WAITING_NAV,
                        "Realtime SPP: waiting for broadcast ephemeris | " + navSummary, stats);
                return;
            }
        }

        filtered.epoch.admittedElapsedNanos = SystemClock.elapsedRealtimeNanos();
        filtered.epoch.queueEnteredElapsedNanos = filtered.epoch.admittedElapsedNanos;

        int offer = cppAdmission != null ? cppAdmission.offer()
                : !solving ? CppRealtimeAdmission.START_SOLVE
                : pendingSolve == null ? CppRealtimeAdmission.KEEP_PENDING
                : CppRealtimeAdmission.REPLACE_PENDING;
        if (offer != CppRealtimeAdmission.START_SOLVE) {
            PendingSolve dropped = pendingSolve;
            pendingSolve = new PendingSolve(filtered.epoch, stats, navSummary);
            if (dropped != null) {
                postResult(buildSupersededEvent(dropped, filtered.epoch.realtimeEpochSequence), generation);
            }
            postStatus(State.DEGRADED,
                    "Realtime SPP: solver busy, keeping newest epoch | " + stats.compact(), stats);
            return;
        }
        if (cppAdmission == null) solving = true;
        solveAsync(filtered.epoch, stats, navSummary, generation);
    }

    private boolean isSolverBusy() { return cppAdmission == null ? solving : cppAdmission.busy(); }

    private void solveAsync(@NonNull GnssRawMeasurementHelper.RawEpoch epoch,
                            @NonNull EpochStats stats,
                            @NonNull String navSummary, long sessionId) {
        final Config cfg;
        synchronized (this) {
            if (sessionId != sessionGeneration || !running || config == null) return;
            cfg = config;
        }
        postStatus(State.SOLVING, "Realtime SPP: solving | " + stats.compact(), stats);
        solverExecutor.execute(() -> {
            final long attemptId = nextSolveAttemptId(sessionId);
            final long solveStartedElapsedNanos = SystemClock.elapsedRealtimeNanos();
            long nativeBatchStartedElapsedNanos = 0L;
            long nativeBatchFinishedElapsedNanos = 0L;
            SppResult result = new SppResult();
            List<ModelOutcome> eventOutcomeBuffer = new ArrayList<>();
            ModelOutcome[] cppOutcomes = null;
            int batchOk = 1;
            int ok = 0;
            String err = null;
            double initialX;
            double initialY;
            double initialZ;
            boolean resetNativeSession;
            synchronized (RealtimeSppEngine.this) {
                if (sessionId != sessionGeneration) return;
                if (cppAdmission != null) {
                    double[] seed = cppAdmission.beginSolve(epoch.hardwareClockDiscontinuityCount,
                            epoch.coarseEcefX, epoch.coarseEcefY, epoch.coarseEcefZ);
                    initialX = seed[0];
                    initialY = seed[1];
                    initialZ = seed[2];
                    resetNativeSession = seed[3] != 0;
                } else {
                    if (solvedClockDiscontinuity != null &&
                            solvedClockDiscontinuity != epoch.hardwareClockDiscontinuityCount) {
                        clearLastSolution();
                        nativeSessionResetPending = true;
                        satelliteFaultMemory.clear();
                    }
                    solvedClockDiscontinuity = epoch.hardwareClockDiscontinuityCount;
                    boolean seeded = validEcef(lastSolutionX, lastSolutionY, lastSolutionZ);
                    initialX = seeded ? lastSolutionX : epoch.coarseEcefX;
                    initialY = seeded ? lastSolutionY : epoch.coarseEcefY;
                    initialZ = seeded ? lastSolutionZ : epoch.coarseEcefZ;
                    resetNativeSession = nativeSessionResetPending;
                    nativeSessionResetPending = false;
                }
            }
            try {
                if (resetNativeSession) nativeLib.resetRealtimeSppSession();
                String tecPath = cfg.tecPathProvider != null
                        ? cfg.tecPathProvider.getTecPath()
                        : cfg.tecPath;
                int[] selectedModelIds = selectedModels(cfg.ionoModel,
                        cfg.researchModelIds, cfg.multiModelResearchEnabled);
                if(tecPath!=null&&!tecPath.isEmpty()&&cfg.productArchive!=null){
                    boolean usesGim = cppAdmission != null ? IonoSppNative.realtimeUsesGim(selectedModelIds)
                            : Arrays.stream(selectedModelIds).anyMatch(model ->
                            model == IonoSppNative.IONO_TEC || model == IonoSppNative.IONO_RT_GIM);
                    GpsTime inputTime = gpsTimeForEpoch(epoch);
                    if(usesGim&&inputTime!=null)tecPath=cfg.productArchive.archive(tecPath,productHash(tecPath),inputTime.week,inputTime.towSeconds);
                }
                final int[] modelIds;
                final String[] preflightFailures;
                if (cppAdmission != null) {
                    preflightFailures = cfg.modelPreflightEnabled
                            ? CppRealtimeAdmission.preflightNative(selectedModelIds,
                            cfg.navFilePath != null && !cfg.navFilePath.isEmpty(),
                            cfg.cnavPath != null && !cfg.cnavPath.isEmpty(),
                            tecPath != null && !tecPath.isEmpty(), navSummary, true) : null;
                    int[] indexes = CppRealtimeAdmission.runnableIndexes(
                            selectedModelIds.length, preflightFailures);
                    modelIds = new int[indexes.length];
                    for (int i = 0; i < indexes.length; i++) modelIds[i] = selectedModelIds[indexes[i]];
                } else {
                    List<Integer> runnableModels = new ArrayList<>();
                    preflightFailures = new String[selectedModelIds.length];
                    for (int i = 0; i < selectedModelIds.length; i++) {
                        int modelId = selectedModelIds[i];
                        String unavailable = cfg.modelPreflightEnabled
                                ? modelUnavailableReason(modelId, cfg, tecPath, navSummary) : "";
                        // GPSK is verified against the same snapshot as the solve.
                        if (unavailable.isEmpty() || modelId == IonoSppNative.IONO_KLOBUCHAR) {
                            runnableModels.add(modelId);
                        } else {
                            preflightFailures[i] = unavailable;
                        }
                    }
                    modelIds = new int[runnableModels.size()];
                    for (int i = 0; i < modelIds.length; i++) modelIds[i] = runnableModels.get(i);
                }
                SppResult[] modelResults = new SppResult[modelIds.length];
                int[] modelStatuses = new int[modelIds.length];
                long[] modelElapsed = new long[modelIds.length];
                for (int i = 0; i < modelResults.length; i++) {
                    modelResults[i] = new SppResult();
                }
                nativeBatchStartedElapsedNanos = SystemClock.elapsedRealtimeNanos();
                final String frozenGimHash=productHash(tecPath);
                if (cppAdmission != null) IonoSppNative.deferRealtimeModelSeeds(true);
                try {
                    batchOk = modelIds.length == 0 ? 1 : nativeLib.runRealtimeSppBatchV4(
                             cfg.navFilePath != null ? cfg.navFilePath : "",
                            modelIds, cfg.cnavPath, tecPath,
                             epoch,
                             cfg.controlledComparisonEnabled,
                             initialX, initialY, initialZ, cfg.snrMaskDbHz, cfg.elMaskDeg,
                             modelResults, modelStatuses,
                             modelElapsed,cfg.if12Options,cfg.cnavCoverageStartGpsSeconds,cfg.cnavCoverageEndGpsSeconds);
                } finally {
                    if (cppAdmission != null) IonoSppNative.deferRealtimeModelSeeds(false);
                }
                nativeBatchFinishedElapsedNanos = SystemClock.elapsedRealtimeNanos();
                final String currentGimHash = productHash(tecPath);
                if (cppAdmission != null) {
                    IonoSppNative.applyRtGimIdentity(modelResults, frozenGimHash, currentGimHash);
                    boolean[] verifiedEligibility;
                    synchronized (this) {
                        if (sessionId != sessionGeneration) return;
                        verifiedEligibility = IonoSppNative.evaluateVerifiedRealtimeResults(modelIds,
                                modelStatuses, modelResults, batchOk != 0 && !cfg.controlledComparisonEnabled);
                    }
                    cppOutcomes = CppRealtimeAdmission.mergeResults(selectedModelIds, modelIds,
                            preflightFailures, modelResults, modelStatuses, modelElapsed, verifiedEligibility);
                    Collections.addAll(eventOutcomeBuffer, cppOutcomes);
                } else {
                    ModelOutcome primary = mergeLegacyResults(selectedModelIds, modelIds,
                            preflightFailures, modelResults, modelStatuses, modelElapsed,
                            frozenGimHash, currentGimHash, cfg.ionoModel, eventOutcomeBuffer);
                    if (primary != null) {
                        result = primary.result;
                        ok = primary.nativeOk;
                    }
                    if (batchOk == 0 && (result.errorMsg == null || result.errorMsg.isEmpty())) {
                        result.errorMsg = "Realtime multi-model batch was not executed";
                    }
                }
            } catch (Throwable t) {
                if (nativeBatchStartedElapsedNanos > 0L && nativeBatchFinishedElapsedNanos == 0L) {
                    nativeBatchFinishedElapsedNanos = SystemClock.elapsedRealtimeNanos();
                }
                err = t.getMessage() != null ? t.getMessage() : t.getClass().getSimpleName();
                result.errorMsg = err;
                Log.e(TAG, "runSppFromRaw failed", t);
            }
            ResultEvent event = new ResultEvent();
            event.attemptId = attemptId;
            event.epochSequence = epoch.realtimeEpochSequence;
            event.disposition = EpochDisposition.SOLVED;
            event.nativeOk = ok;
            event.result = result;
            event.stats = stats;
            event.strictComparison = cfg.controlledComparisonEnabled;
            event.seedX = initialX;
            event.seedY = initialY;
            event.seedZ = initialZ;
            event.candidateObservationHash = observationHashForApp(epoch);
            event.epochTimeNanos = epoch.timeNanos;
            event.epochFullBiasNanos = epoch.fullBiasNanos;
            event.epochBiasNanos = epoch.biasNanos;
            setTimeAlignmentDiagnostics(event,epoch);
            event.hardwareClockDiscontinuityCount = epoch.hardwareClockDiscontinuityCount;
            copyEpochTiming(epoch, event);
            event.solveStartedElapsedNanos = solveStartedElapsedNanos;
            event.nativeBatchStartedElapsedNanos = nativeBatchStartedElapsedNanos;
            event.nativeBatchFinishedElapsedNanos = nativeBatchFinishedElapsedNanos;
            GpsTime gpsTime = gpsTimeForEpoch(epoch);
            if (gpsTime != null) {
                event.gpsWeek = gpsTime.week;
                event.gpsTowSeconds = gpsTime.towSeconds;

            }
            event.navSummary = navSummary;
            event.modelOutcomes.addAll(eventOutcomeBuffer);
            if (cppAdmission != null) {
                CppRealtimeAdmission.finishEvent(event, cppOutcomes, cfg.ionoModel, batchOk);
                setNavigationDiagnostics(event, null, navSummary);
                result = event.result;
            } else {
                finishLegacyEvent(event);
            }
            event.resultReadyElapsedNanos = SystemClock.elapsedRealtimeNanos();
            event.elapsedMs = nanosToMillis(event.resultReadyElapsedNanos
                    - event.solveStartedElapsedNanos);
            event.solvedAtMillis = System.currentTimeMillis();
            if (cppAdmission != null) {
                event.deadlineElapsedNanos = CppRealtimeAdmission.latencyDeadline(
                        event.callbackReceivedElapsedNanos, cfg.realtimeLatencyBudgetMs);
                event.solveOverrun = CppRealtimeAdmission.latencyExceeded(
                        nativeBatchStartedElapsedNanos, nativeBatchFinishedElapsedNanos,
                        cfg.realtimeLatencyBudgetMs);
            } else {
                long budgetNanos = millisToNanosSaturated(cfg.realtimeLatencyBudgetMs);
                if (event.callbackReceivedElapsedNanos > 0L) {
                    event.deadlineElapsedNanos = saturatedAdd(
                            event.callbackReceivedElapsedNanos, budgetNanos);
                }
                event.solveOverrun = nativeBatchStartedElapsedNanos > 0L
                        && nativeBatchFinishedElapsedNanos >= nativeBatchStartedElapsedNanos
                        && nativeBatchFinishedElapsedNanos - nativeBatchStartedElapsedNanos > budgetNanos;
            }
            event.message = event.state == State.OK || event.state == State.DEGRADED
                    ? "Realtime SPP: " + event.solutionQuality + ", nsat=" + result.nsat
                    + ", " + event.elapsedMs + " ms"
                    : event.state == State.WAITING_NAV ? "Waiting for ionosphere model input: " + result.errorMsg
                    : "Realtime SPP: failed: " + (result.errorMsg != null ? result.errorMsg : err);
            PendingSolve next;
            boolean finishAfterResult;
            synchronized (this) {
                if (sessionId != sessionGeneration) return;
                /* Keep only an integrity-eligible finite SPP coordinate as the
                 * next WLS linearisation point. This supplies the next WLS initial position. */
                if (cppAdmission != null) {
                    cppAdmission.recordResults(cfg.controlledComparisonEnabled, cfg.ionoModel, event.modelOutcomes);
                } else if (cfg.controlledComparisonEnabled) {
                    updateStrictCommonSeed(event.modelOutcomes);
                } else {
                    satelliteFaultMemory.observe(event.modelOutcomes);
                    if (event.state == State.OK && validEcef(result.x, result.y, result.z)) {
                        lastSolutionX = result.x;
                        lastSolutionY = result.y;
                        lastSolutionZ = result.z;
                    }
                }
                boolean hasNext = cppAdmission == null ? pendingSolve != null : cppAdmission.finishSolve();
                next = hasNext ? pendingSolve : null;
                pendingSolve = null;
                if (cppAdmission == null) solving = hasNext;
                finishAfterResult = stopping && next == null;
            }
            postResult(event, sessionId);
            if (next != null) {
                solveAsync(next.epoch, next.stats, next.navSummary, sessionId);
            } else if (finishAfterResult) {
                finishWhenSolverDrained();
            }
        });
    }

    /** Only integrity-eligible solutions may seed the next WLS epoch. */
    static boolean eligibleForPositionSeed(SppResult result) {
        return result != null && result.isIntegrityEligible();
    }

    private synchronized long nextSolveAttemptId(long sessionId) {
        if (sessionId != sessionGeneration) return 0L;
        return ++solveAttemptSequence;
    }

    /** A symmetric shared seed prevents the UI-selected primary model from
     * changing the next STRICT epoch's linearisation point. */
    private void updateStrictCommonSeed(@NonNull List<ModelOutcome> outcomes) {
        List<Double> xs = new ArrayList<>();
        List<Double> ys = new ArrayList<>();
        List<Double> zs = new ArrayList<>();
        for (ModelOutcome outcome : outcomes) {
            if (outcome == null || outcome.status != ModelStatus.SUCCESS
                    || !outcome.integrityEligible || outcome.result == null
                    || outcome.modelId == IonoSppNative.IONO_IF12
                    || outcome.modelId == IonoSppNative.IONO_IFLC_AUTO) {
                continue;
            }
            SppResult candidate = outcome.result;
            if (!validEcef(candidate.x, candidate.y, candidate.z)) continue;
            xs.add(candidate.x);
            ys.add(candidate.y);
            zs.add(candidate.z);
        }
        if (xs.size() < 3) return;
        Collections.sort(xs);
        Collections.sort(ys);
        Collections.sort(zs);
        lastSolutionX = median(xs);
        lastSolutionY = median(ys);
        lastSolutionZ = median(zs);
    }

    private static double median(@NonNull List<Double> values) {
        int middle = values.size() / 2;
        return (values.size() & 1) != 0 ? values.get(middle)
                : 0.5 * (values.get(middle - 1) + values.get(middle));
    }

    private static void copyEpochTiming(@NonNull GnssRawMeasurementHelper.RawEpoch epoch,
                                        @NonNull ResultEvent event) {
        event.callbackReceivedElapsedNanos = epoch.callbackReceivedElapsedNanos;
        event.epochBuiltElapsedNanos = epoch.epochBuiltElapsedNanos;
        event.engineSubmittedElapsedNanos = epoch.engineSubmittedElapsedNanos;
        event.ingressStartedElapsedNanos = epoch.ingressStartedElapsedNanos;
        event.admittedElapsedNanos = epoch.admittedElapsedNanos;
        event.queueEnteredElapsedNanos = epoch.queueEnteredElapsedNanos;
    }

    private static long nanosToMillis(long nanos) {
        return nanos <= 0L ? 0L : nanos / 1_000_000L;
    }

    private static long millisToNanosSaturated(long millis) {
        long safe = Math.max(1L, millis);
        return safe > Long.MAX_VALUE / 1_000_000L
                ? Long.MAX_VALUE : safe * 1_000_000L;
    }

    private static long saturatedAdd(long a, long b) {
        return a > Long.MAX_VALUE - b ? Long.MAX_VALUE : a + b;
    }

    @NonNull
    private static String observationHashForApp(@NonNull GnssRawMeasurementHelper.RawEpoch epoch) {
        if (BuildConfig.CPP_CORE) return IonoSppNative.realtimeObservationHash(epoch.count,
                epoch.constTypes, epoch.svids, epoch.freqIndex, epoch.codeIndicator);
        return observationHash(epoch);
    }

    static String observationHash(@NonNull GnssRawMeasurementHelper.RawEpoch epoch) {
        long hash = 0xcbf29ce484222325L;
        int n = Math.max(0, epoch.count);
        for (int i = 0; i < n; i++) {
            hash = fnv1a(hash, value(epoch.constTypes, i, 0));
            hash = fnv1a(hash, value(epoch.svids, i, 0));
            hash = fnv1a(hash, value(epoch.freqIndex, i, -1));
            hash = fnv1a(hash, value(epoch.codeIndicator, i, 0));
        }
        return Long.toUnsignedString(hash, 16);
    }

    private static long fnv1a(long hash, int value) {
        for (int shift = 0; shift < 32; shift += 8) {
            hash ^= (value >>> shift) & 0xffL;
            hash *= 0x100000001b3L;
        }
        return hash;
    }

    @NonNull
    private ResultEvent buildSupersededEvent(@NonNull PendingSolve dropped,
                                              long supersededByEpochSequence) {
        ResultEvent event = new ResultEvent();
        event.attemptId = 0L;
        event.epochSequence = dropped.epoch.realtimeEpochSequence;
        event.disposition = EpochDisposition.SUPERSEDED;
        event.supersededByEpochSequence = supersededByEpochSequence;
        Config cfg = config;
        event.strictComparison = cfg != null && cfg.controlledComparisonEnabled;
        event.candidateObservationHash = observationHashForApp(dropped.epoch);
        event.nativeOk = 0;
        event.stats = dropped.stats;
        event.epochTimeNanos = dropped.epoch.timeNanos;
        event.epochFullBiasNanos = dropped.epoch.fullBiasNanos;
        event.epochBiasNanos = dropped.epoch.biasNanos;
        setTimeAlignmentDiagnostics(event,dropped.epoch);
        event.hardwareClockDiscontinuityCount =
                dropped.epoch.hardwareClockDiscontinuityCount;
        copyEpochTiming(dropped.epoch, event);
        event.resultReadyElapsedNanos = SystemClock.elapsedRealtimeNanos();
        event.elapsedMs = dropped.epoch.queueEnteredElapsedNanos > 0L
                ? nanosToMillis(event.resultReadyElapsedNanos
                - dropped.epoch.queueEnteredElapsedNanos) : 0L;
        event.solvedAtMillis = System.currentTimeMillis();
        event.navSummary = dropped.navSummary;
        setNavigationDiagnostics(event, null, dropped.navSummary);
        event.message = "Realtime SPP: pending epoch superseded by epoch "
                + supersededByEpochSequence;
        GpsTime gps = gpsTimeForEpoch(dropped.epoch);
        if (gps != null) {
            event.gpsWeek = gps.week;
            event.gpsTowSeconds = gps.towSeconds;
        }
        int primary = cfg != null ? cfg.ionoModel : IonoSppNative.IONO_OFF;
        int[] ids = selectedModels(primary,
                cfg != null ? cfg.researchModelIds : null,
                cfg != null && cfg.multiModelResearchEnabled);
        if (cppAdmission != null) {
            Collections.addAll(event.modelOutcomes, CppRealtimeAdmission.supersededOutcomes(ids, event));
            return event;
        }
        event.state = State.DEGRADED;
        event.navSnapshotState = "NOT_SOLVED";
        event.result = new SppResult();
        event.result.errorMsg = "Pending epoch superseded by a newer epoch";
        for (int id : ids) {
            ModelOutcome outcome = new ModelOutcome();
            outcome.modelId = id;
            outcome.status = ModelStatus.SUPERSEDED;
            outcome.errorCode = "SUPERSEDED";
            outcome.result = new SppResult();
            outcome.result.errorMsg = event.result.errorMsg;
            event.modelOutcomes.add(outcome);
        }
        event.selectedModelCount = ids.length;
        return event;
    }

    @NonNull
    private static ModelStatus fromNativeModelStatus(int status) {
        if (status == IonoSppNative.REALTIME_MODEL_SUCCESS) return ModelStatus.SUCCESS;
        if (status == IonoSppNative.REALTIME_MODEL_INPUT_UNAVAILABLE) {
            return ModelStatus.INPUT_UNAVAILABLE;
        }
        return ModelStatus.SOLVE_FAILED;
    }

    private static ModelOutcome mergeLegacyResults(int[] selected, int[] runnable, String[] failures,
            SppResult[] results, int[] statuses, long[] elapsed, String frozenHash, String currentHash,
            int primaryModel, List<ModelOutcome> outcomes) {
        Map<Integer, Integer> indexes = new HashMap<>();
        for (int i = 0; i < runnable.length; i++) indexes.put(runnable[i], i);
        ModelOutcome primary = null;
        boolean unchanged = frozenHash.equals(currentHash);
        for (int i = 0; i < selected.length; i++) {
            ModelOutcome outcome = new ModelOutcome();
            outcome.modelId = selected[i];
            Integer index = indexes.get(outcome.modelId);
            if (index == null) {
                outcome.result = unavailableResult(failures[i]);
                outcome.status = ModelStatus.INPUT_UNAVAILABLE;
            } else {
                outcome.result = results[index];
                outcome.elapsedMs = elapsed[index];
                outcome.nativeOk = statuses[index] == IonoSppNative.REALTIME_MODEL_SUCCESS ? 1 : 0;
                outcome.status = fromNativeModelStatus(statuses[index]);
            }
            if (!outcome.result.gimTrace.isEmpty()) {
                outcome.result.gimProductSha256 = unchanged ? frozenHash : "UNAVAILABLE_INPUT_CHANGED";
                if (!unchanged || "UNAVAILABLE".equals(frozenHash)) {
                    outcome.result.degradationReasons |= SppResult.DEGRADED_IONOSPHERE_INPUT;
                    outcome.result.integrityStatus = SppResult.INTEGRITY_UNMONITORED;
                    outcome.result.gimTrace += " input_identity_unverified=1";
                }
            }
            outcome.errorCode = modelErrorCode(outcome);
            outcome.integrityEligible = outcome.nativeOk != 0 && eligibleForPositionSeed(outcome.result);
            outcome.solutionQuality = outcome.result.solutionQualityName();
            outcomes.add(outcome);
            if (outcome.modelId == primaryModel) primary = outcome;
        }
        return primary;
    }

    private static void finishLegacyEvent(ResultEvent event) {
        SppResult nav = event.result;
        event.selectedModelCount = event.modelOutcomes.size();
        for (ModelOutcome outcome : event.modelOutcomes) {
            if (outcome.status == ModelStatus.SUCCESS) event.successfulModelCount++;
            if (outcome.integrityEligible) event.integrityEligibleModelCount++;
            if (nav.navSnapshotSequence <= 0 && outcome.result.navSnapshotSequence > 0)
                nav = outcome.result;
        }
        event.navSnapshotSequence = nav.navSnapshotSequence;
        event.navSourceMask = nav.navSourceMask;
        setNavigationDiagnostics(event, nav, event.navSummary);
        event.navSnapshotState = event.navSourceMask != 0 ? "USABLE" : "EMPTY_OR_UNAVAILABLE";
        boolean success = event.nativeOk != 0 && event.result.isSuccess();
        event.solutionQuality = event.result.solutionQualityName();
        event.state = success ? eligibleForPositionSeed(event.result) ? State.OK : State.DEGRADED
                : event.result.failureCode == SppResult.FAILURE_IONO_PRODUCT_UNAVAILABLE
                ? State.WAITING_NAV : State.ERROR;
    }

    @NonNull
    static String modelErrorCode(@NonNull ModelOutcome outcome) {
        if (outcome.status == ModelStatus.SUCCESS) return "";
        if (outcome.result != null && outcome.result.failureCode != SppResult.FAILURE_NONE) {
            return outcome.result.failureCodeName();
        }
        String message = outcome.result != null ? outcome.result.errorMsg : null;
        if (message == null || message.isEmpty()) return outcome.status.name();
        String lower = message.toLowerCase(Locale.US);
        if (lower.contains("ephemeris")) return "EPHEMERIS_UNAVAILABLE";
        if (lower.contains("bdgim") || lower.contains("cnav")) return "BDGIM_INPUT_UNAVAILABLE";
        if (lower.contains("ionex") ||
                (lower.contains("rt-gim") &&
                        (lower.contains("unavailable") || lower.contains("not ready") ||
                                lower.contains("missing")))) {
            return "IONEX_UNAVAILABLE";
        }
        if (lower.contains("sbas")) return "SBAS_INPUT_UNAVAILABLE";
        if (lower.contains("satellite")) return "INSUFFICIENT_SATELLITES";
        if (lower.contains("chi-square")) return "QUALITY_CHI_SQUARE";
        if (lower.contains("busy")) return "ENGINE_BUSY";
        return outcome.status.name();
    }

    @NonNull
    private static SppResult unavailableResult(@Nullable String reason) {
        SppResult result = new SppResult();
        result.failureStage = 6; // SPP_STAGE_IONOSPHERE in the native contract.
        result.failureCode = SppResult.FAILURE_IONO_PRODUCT_UNAVAILABLE;
        result.integrityStatus = SppResult.INTEGRITY_FAILED;
        result.errorMsg = reason != null ? reason : "model input unavailable";
        result.ionInputTrace=reason!=null&&reason.contains("ionosphere")?"state=MISSING "+reason:"";
        return result;
    }

    /** Cheap Java-side product gate. Native remains authoritative, but models
     * known to be unavailable no longer allocate a complete solver workspace. */
    @NonNull
    static String modelUnavailableReason(int modelId, @NonNull Config cfg,
                                         @Nullable String tecPath,
                                         @Nullable String navSummary) {
        boolean hasRinexNav = cfg.navFilePath != null && !cfg.navFilePath.isEmpty();
        switch (modelId) {
            case IonoSppNative.IONO_KLOBUCHAR:
                // Only a positively known absence is a cheap preflight. Unknown,
                // external, regional and dated availability remain native decisions.
                return !hasRinexNav && (cfg.cnavPath==null||cfg.cnavPath.isEmpty())
                        && summaryInt(navSummary,"gps_iono",-1)==0
                        && summaryInt(navSummary,"qzs_iono",-1)==0
                        ? "GPS broadcast ionosphere parameters unavailable (preflight): state=MISSING" : "";
            case IonoSppNative.IONO_TEC:
            case IonoSppNative.IONO_RT_GIM:
                return tecPath == null || tecPath.isEmpty()
                        ? "IONEX product unavailable (preflight)" : "";
            case IonoSppNative.IONO_SBAS:
                return summaryInt(navSummary, "fresh_igp", 0) < 3
                        ? "SBAS fresh IGP set unavailable (preflight)" : "";
            case IonoSppNative.IONO_BDGIM:
                if (hasRinexNav || (cfg.cnavPath != null && !cfg.cnavPath.isEmpty())) return "";
                return summaryInt(navSummary, "cnav1_valid", 0) == 0
                        && summaryInt(navSummary, "cnav2_valid", 0) == 0
                        ? "BDGIM parameters unavailable (preflight)" : "";
            case IonoSppNative.IONO_BDS_B1I:
                return !hasRinexNav && summaryInt(navSummary, "bds_iono", 0) == 0
                        ? "BDS broadcast ionosphere parameters unavailable (preflight)" : "";
            case IonoSppNative.IONO_NEQUICK:
            case IonoSppNative.IONO_NTCMG:
                return !hasRinexNav && summaryInt(navSummary, "gal_iono", 0) == 0
                        ? "Galileo broadcast ionosphere parameters unavailable (preflight)" : "";
            default:
                return "";
        }
    }

    static int summaryInt(@Nullable String summary, @NonNull String key, int fallback) {
        if (summary == null || summary.isEmpty()) return fallback;
        String marker = key + "=";
        int start = summary.indexOf(marker);
        if (start < 0) return fallback;
        start += marker.length();
        int end = start;
        while (end < summary.length()) {
            char c = summary.charAt(end);
            if ((c < '0' || c > '9') && c != '-') break;
            end++;
        }
        try {
            return end > start ? Integer.parseInt(summary.substring(start, end)) : fallback;
        } catch (NumberFormatException ignored) {
            return fallback;
        }
    }

    @NonNull
    static String summaryValue(@Nullable String summary, @NonNull String key,
                               @NonNull String fallback) {
        if (summary == null || summary.isEmpty()) return fallback;
        String marker = key + "=";
        int start = summary.indexOf(marker);
        if (start < 0) return fallback;
        start += marker.length();
        int end = summary.indexOf(',', start);
        if (end < 0) end = summary.length();
        String value = summary.substring(start, end).trim();
        return value.isEmpty() ? fallback : value;
    }

    private static void setNavigationDiagnostics(ResultEvent event, SppResult result, String summary) {
        if (BuildConfig.CPP_CORE) {
            event.navTransportState = CppRealtimeAdmission.transportState(summary);
            event.navSnapshotId = CppRealtimeAdmission.snapshotId(
                    event.navSnapshotSequence, event.navSourceMask, event.navTransportState);
        } else {
            event.navTransportState = summaryValue(summary, "state", "UNKNOWN");
            event.navSnapshotId = navigationSnapshotId(result, summary);
        }
    }

    @NonNull
    static String navigationSnapshotId(@Nullable SppResult result,
                                       @Nullable String summary) {
        if (result != null && result.navSnapshotSequence > 0) {
            return "native-" + result.navSnapshotSequence + "-src-" + result.navSourceMask;
        }
        return "preflight-" + summaryValue(summary, "state", "UNKNOWN");
    }

    private int[] selectedModels(int primary, int[] requested, boolean multi) {
        return RealtimeIonoModelCatalog.selectForApp(primary, requested, multi);
    }

    @Nullable
    private GpsTime gpsTimeForEpoch(GnssRawMeasurementHelper.RawEpoch epoch) {
        if (cppAdmission == null)
            return computeGpsTime(epoch.timeNanos, epoch.fullBiasNanos, epoch.effectiveBiasNanos());
        double[] nativeTime = CppRealtimeAdmission.gpsTime(epoch.timeNanos, epoch.fullBiasNanos,
                epoch.effectiveBiasNanos());
        return nativeTime == null ? null : new GpsTime((int) nativeTime[0], nativeTime[1]);
    }

    @Nullable
    static GpsTime computeGpsTime(long timeNanos, long fullBiasNanos,
                                  double biasNanos) {
        if (!Double.isFinite(biasNanos)) return null;
        final double nanosPerSecond = 1_000_000_000.0;
        final double secondsPerWeek = 604_800.0;
        final long delta;
        try {delta=Math.subtractExact(timeNanos,fullBiasNanos);}catch(ArithmeticException overflow){return null;}
        double gpsSeconds = Math.floorDiv(delta,1_000_000_000L)
                +(Math.floorMod(delta,1_000_000_000L)-biasNanos)/nanosPerSecond;
        if (!Double.isFinite(gpsSeconds) || gpsSeconds < 0.0) return null;
        int week = (int) Math.floor(gpsSeconds / secondsPerWeek);
        double tow = gpsSeconds - week * secondsPerWeek;
        // Protect CSV epoch keys against a floating-point value just outside the week.
        if (tow >= secondsPerWeek) {
            week++;
            tow -= secondsPerWeek;
        } else if (tow < 0.0) {
            week--;
            tow += secondsPerWeek;
        }
        return new GpsTime(week, tow);
    }

    /** Stable GNSS-time bucket used as the sole realtime solve-rate gate. */
    static long epochBucket(@NonNull GnssRawMeasurementHelper.RawEpoch epoch,
                            long intervalMs) {
        long safeIntervalMs = Math.max(1L, intervalMs);
        GpsTime gps = computeGpsTime(epoch.timeNanos, epoch.fullBiasNanos,
                epoch.effectiveBiasNanos());
        if (gps != null) {
            double absoluteMs = (gps.week * 604_800.0 + gps.towSeconds) * 1000.0;
            if (Double.isFinite(absoluteMs) && absoluteMs >= 0.0) {
                return (long) Math.floor(absoluteMs / safeIntervalMs);
            }
        }
        long intervalNanos = safeIntervalMs > Long.MAX_VALUE / 1_000_000L
                ? Long.MAX_VALUE : safeIntervalMs * 1_000_000L;
        return Math.floorDiv(epoch.timeNanos, Math.max(1L, intervalNanos));
    }

    private void postStatus(@NonNull State state, @NonNull String message, @Nullable EpochStats stats) {
        Listener l = listener;
        if (l == null) return;
        mainHandler.post(() -> {
            Listener current = listener;
            if (current != null) current.onEngineStatus(state, message, stats);
        });
    }

    private void postResult(@NonNull ResultEvent event, long sessionId) {
        event.dispatchPostedElapsedNanos = SystemClock.elapsedRealtimeNanos();
        mainHandler.post(() -> {
            synchronized (RealtimeSppEngine.this) {
                if (sessionId != sessionGeneration) return;
            }
            event.listenerDeliveredElapsedNanos = SystemClock.elapsedRealtimeNanos();
            boolean solved = event.disposition == EpochDisposition.SOLVED;
            event.deadlineMissed = cppAdmission != null ? CppRealtimeAdmission.deadlineMissed(
                    solved, event.deadlineElapsedNanos, event.listenerDeliveredElapsedNanos)
                    : solved
                    && event.deadlineElapsedNanos > 0L
                    && event.listenerDeliveredElapsedNanos > event.deadlineElapsedNanos;
            Listener current = listener;
            if (current != null) current.onEngineResult(event);
        });
    }

    static Config copyConfig(@NonNull Config in) {
        Config out = new Config();
        out.navFilePath = in.navFilePath;
        out.if12Options=in.if12Options;
        out.ionoModel = in.ionoModel;
        out.multiModelResearchEnabled = in.multiModelResearchEnabled;
        out.researchModelIds = in.researchModelIds != null
                ? in.researchModelIds.clone() : new int[0];
        out.fullTrackingResearchEnabled = in.fullTrackingResearchEnabled;
        out.cnavFileAssistanceEnabled=in.cnavFileAssistanceEnabled;
        out.cnavPath = in.cnavFileAssistanceEnabled?in.cnavPath:null;
        out.cnavCoverageStartGpsSeconds=in.cnavCoverageStartGpsSeconds;
        out.cnavCoverageEndGpsSeconds=in.cnavCoverageEndGpsSeconds;
        out.sbasAllowTestData=in.sbasAllowTestData;out.sbasRequireMt10=in.sbasRequireMt10;
        out.tecPath = in.tecPath;
        out.tecPathProvider = in.tecPathProvider;
        out.productArchive = in.productArchive;
        out.rtGimProduct = in.rtGimProduct;
        out.snrMaskDbHz = in.snrMaskDbHz;
        out.elMaskDeg = in.elMaskDeg;
        out.warmupEpochs = in.warmupEpochs;
        out.minIntervalMs = in.minIntervalMs;
        out.realtimeLatencyBudgetMs = in.realtimeLatencyBudgetMs;
        out.controlledComparisonEnabled = in.controlledComparisonEnabled;
        out.modelPreflightEnabled = in.modelPreflightEnabled;
        out.navStatusProvider = in.navStatusProvider;
        return out;
    }

    private static class FilteredEpoch {
        GnssRawMeasurementHelper.RawEpoch epoch;
        EpochStats stats;
    }

    private static final class PendingSolve {
        final GnssRawMeasurementHelper.RawEpoch epoch;
        final EpochStats stats;
        final String navSummary;

        PendingSolve(@NonNull GnssRawMeasurementHelper.RawEpoch epoch,
                     @NonNull EpochStats stats, @NonNull String navSummary) {
            this.epoch = epoch;
            this.stats = stats;
            this.navSummary = navSummary;
        }
    }

    private static FilteredEpoch filterEpoch(@NonNull GnssRawMeasurementHelper.RawEpoch in,
                                             double cn0Mask) {
        return filterEpoch(in, cn0Mask, Collections.emptySet(), null);
    }

    private static FilteredEpoch filterEpoch(@NonNull GnssRawMeasurementHelper.RawEpoch in,
                                             double cn0Mask,
                                             @NonNull Set<Long> quarantinedSatellites,
                                             @Nullable long[] nativeQuarantine) {
        int n = Math.max(0, in.count);
        EpochStats stats = new EpochStats();
        stats.inputSlots = n;
        stats.bdsB1iCodeFallback = in.bdsB1iCodeFallback;
        stats.bdsB2aCodeFallback = in.bdsB2aCodeFallback;
        stats.bdsUnsupportedCode = in.bdsUnsupportedCode;
        int[] selected = nativeQuarantine != null ? selectNativeSignals(in, cn0Mask, nativeQuarantine, stats)
                : selectJavaSignals(in, cn0Mask, quarantinedSatellites, stats);
        int kept = selected.length;
        stats.filteredSlots = kept;

        GnssRawMeasurementHelper.RawEpoch out = new GnssRawMeasurementHelper.RawEpoch();
        out.callbackReceivedElapsedNanos = in.callbackReceivedElapsedNanos;
        out.epochBuiltElapsedNanos = in.epochBuiltElapsedNanos;
        out.realtimeEpochSequence = in.realtimeEpochSequence;
        out.engineSubmittedElapsedNanos = in.engineSubmittedElapsedNanos;
        out.ingressStartedElapsedNanos = in.ingressStartedElapsedNanos;
        out.admittedElapsedNanos = in.admittedElapsedNanos;
        out.queueEnteredElapsedNanos = in.queueEnteredElapsedNanos;
        out.timeNanos = in.timeNanos;
        out.fullBiasNanos = in.fullBiasNanos;
        out.biasNanos = in.biasNanos;
        out.commonTimeOffsetNanos=in.commonTimeOffsetNanos;out.timeAlignmentApplied=in.timeAlignmentApplied;
        out.rawTimeOffsetNanos=selectBias(in.rawTimeOffsetNanos,selected);
        out.rawPseudorangeRateMps=selectBias(in.rawPseudorangeRateMps,selected);
        if(in.timeAlignmentFlags!=null){out.timeAlignmentFlags=new int[kept];int t=0;
            for(int q:selected)out.timeAlignmentFlags[t++]=q<in.timeAlignmentFlags.length?in.timeAlignmentFlags[q]:0;}

        out.hardwareClockDiscontinuityCount = in.hardwareClockDiscontinuityCount;
        out.isbReferenceConstellation = in.isbReferenceConstellation;
        out.isbReferenceHz=in.isbReferenceHz;out.isbReferenceCode=in.isbReferenceCode;
        out.biasDeviceProfile=in.biasDeviceProfile;
        out.rawFullIsbSeconds=selectBias(in.rawFullIsbSeconds,selected);
        out.rawFullIsbSigmaSeconds=selectBias(in.rawFullIsbSigmaSeconds,selected);
        out.rawSatelliteIsbSeconds=selectBias(in.rawSatelliteIsbSeconds,selected);
        out.rawSatelliteIsbSigmaSeconds=selectBias(in.rawSatelliteIsbSigmaSeconds,selected);
        out.signalCarrierHz=selectBias(in.signalCarrierHz,selected);
        if(in.rawBiasPresent!=null){out.rawBiasPresent=new int[kept];int t=0;
            for(int q:selected)out.rawBiasPresent[t++]=q<in.rawBiasPresent.length?in.rawBiasPresent[q]:0;}
        out.coarseEcefX = in.coarseEcefX;
        out.coarseEcefY = in.coarseEcefY;
        out.coarseEcefZ = in.coarseEcefZ;
        out.bdsB1iCodeFallback = in.bdsB1iCodeFallback;
        out.bdsB2aCodeFallback = in.bdsB2aCodeFallback;
        out.bdsUnsupportedCode = in.bdsUnsupportedCode;
        out.count = kept;
        out.constTypes = new int[kept];
        out.svids = new int[kept];
        out.freqIndex = new int[kept];
        out.pseudorangeM = new double[kept];
        out.pseudorangeUncertaintyM = new float[kept];
        out.pseudorangeUncertaintyState=new int[kept];out.timeAlignmentUncertaintyM=new float[kept];
        out.satelliteIsbSeconds = new double[kept];
        out.satelliteIsbUncertaintySeconds = new double[kept];
        out.satelliteIsbValid = new boolean[kept];
        out.carrierPhaseCyc = new double[kept];
        out.dopplerHz = new float[kept];
        out.pseudorangeRateUncertaintyMps = new float[kept];
        out.cn0DbHz = new float[kept];
        out.codeIndicator = new int[kept];
        int j = 0;
        for (int i : selected) {
            out.pseudorangeUncertaintyState[j]=in.pseudorangeUncertaintyState!=null?in.pseudorangeUncertaintyState[i]:0;
            out.timeAlignmentUncertaintyM[j]=in.timeAlignmentUncertaintyM!=null?in.timeAlignmentUncertaintyM[i]:0;
            out.constTypes[j] = in.constTypes[i];
            out.svids[j] = in.svids[i];
            out.freqIndex[j] = in.freqIndex[i];
            out.pseudorangeM[j] = in.pseudorangeM[i];
            out.pseudorangeUncertaintyM[j] =
                    in.pseudorangeUncertaintyM != null &&
                    i < in.pseudorangeUncertaintyM.length ?
                    in.pseudorangeUncertaintyM[i] : 0.0f;
            out.satelliteIsbSeconds[j] =
                    in.satelliteIsbSeconds != null &&
                    i < in.satelliteIsbSeconds.length ?
                    in.satelliteIsbSeconds[i] : 0.0;
            out.satelliteIsbUncertaintySeconds[j] =
                    in.satelliteIsbUncertaintySeconds != null &&
                    i < in.satelliteIsbUncertaintySeconds.length ?
                    in.satelliteIsbUncertaintySeconds[i] : 0.0;
            out.satelliteIsbValid[j] =
                    in.satelliteIsbValid != null &&
                    i < in.satelliteIsbValid.length &&
                    in.satelliteIsbValid[i];
            out.carrierPhaseCyc[j] = in.carrierPhaseCyc != null && i < in.carrierPhaseCyc.length ? in.carrierPhaseCyc[i] : 0.0;
            out.dopplerHz[j] = in.dopplerHz != null && i < in.dopplerHz.length ? in.dopplerHz[i] : 0f;
            out.pseudorangeRateUncertaintyMps[j] =
                    in.pseudorangeRateUncertaintyMps != null
                            && i < in.pseudorangeRateUncertaintyMps.length
                            ? in.pseudorangeRateUncertaintyMps[i] : 0f;
            out.cn0DbHz[j] = in.cn0DbHz != null && i < in.cn0DbHz.length ? in.cn0DbHz[i] : 0f;
            out.codeIndicator[j] = in.codeIndicator != null && i < in.codeIndicator.length ? in.codeIndicator[i] : 0;
            j++;
        }
        FilteredEpoch fe = new FilteredEpoch();
        fe.epoch = out;
        fe.stats = stats;
        return fe;
    }

    private static int[] selectNativeSignals(GnssRawMeasurementHelper.RawEpoch in, double mask,
                                             long[] quarantined, EpochStats stats) {
        int[] result = IonoSppNative.selectRealtimeSignals(stats.inputSlots, mask,
                in.constTypes, in.svids, in.freqIndex, in.codeIndicator, in.pseudorangeM,
                in.cn0DbHz, in.pseudorangeUncertaintyM, in.satelliteIsbValid,
                in.carrierPhaseCyc, in.dopplerHz, quarantined);
        if (result == null) throw new IllegalArgumentException("Invalid raw epoch for native selection");
        stats.uniqueInputSats = result[0];
        stats.uniqueFilteredSats = result[1];
        stats.dropBadPseudorange = result[2];
        stats.dropLowCn0 = result[3];
        stats.dropDuplicateFreq = result[4];
        stats.dropQuarantinedSatellite = result[5];
        stats.gps = result[6];
        stats.glo = result[7];
        stats.gal = result[8];
        stats.bds = result[9];
        stats.qzs = result[10];
        return Arrays.copyOfRange(result, 11, result.length);
    }

    private static int[] selectJavaSignals(GnssRawMeasurementHelper.RawEpoch in, double mask,
                                           Set<Long> quarantined, EpochStats stats) {
        stats.uniqueInputSats = countUniqueSatellites(in.constTypes, in.svids, stats.inputSlots);
        Map<Long, Integer> bestBySlot = new HashMap<>();
        for (int i = 0; i < stats.inputSlots; i++) {
            double pr = value(in.pseudorangeM, i, Double.NaN);
            float cn0 = value(in.cn0DbHz, i, 0f);
            int system = value(in.constTypes, i, 0);
            int svid = value(in.svids, i, 0);
            int slot = value(in.freqIndex, i, -1);
            if (quarantined.contains(satelliteKey(system, svid))) {
                stats.dropQuarantinedSatellite++;
                continue;
            }
            if (!Double.isFinite(pr) || pr < 1.0e7 || pr > 6.0e7) {
                stats.dropBadPseudorange++;
                continue;
            }
            if (!isCn0Accepted(cn0, mask)) {
                stats.dropLowCn0++;
                continue;
            }
            long key = (((long) system) << 48)
                    ^ ((value(in.codeIndicator, i, 0) & 0xffffL) << 32)
                    ^ (((long) svid) << 16) ^ (slot & 0xffffL);
            Integer previous = bestBySlot.get(key);
            if (previous != null) stats.dropDuplicateFreq++;
            if (previous == null || isBetterSignal(in, i, previous)) bestBySlot.put(key, i);
        }
        List<Integer> ordered = new ArrayList<>(bestBySlot.values());
        ordered.sort(Comparator.comparingInt((Integer i) -> in.constTypes[i])
                .thenComparingInt(i -> in.svids[i]).thenComparingInt(i -> in.freqIndex[i])
                .thenComparingInt(i -> value(in.codeIndicator, i, 0)));
        int[] selected = new int[ordered.size()];
        Set<Long> satellites = new HashSet<>();
        for (int i = 0; i < selected.length; i++) {
            int index = ordered.get(i);
            selected[i] = index;
            addConstellation(stats, in.constTypes[index]);
            satellites.add(satelliteKey(in.constTypes[index], in.svids[index]));
        }
        stats.uniqueFilteredSats = satellites.size();
        return selected;
    }

    private static void setTimeAlignmentDiagnostics(ResultEvent event,GnssRawMeasurementHelper.RawEpoch epoch){
        event.epochCommonTimeOffsetNanos=epoch.commonTimeOffsetNanos;
        if (BuildConfig.CPP_CORE) {
            int[] counts = CppRealtimeAdmission.timeAlignmentCounts(epoch.timeAlignmentFlags);
            event.timeAlignedSlots = counts[0];
            event.timeRejectedSlots = counts[1];
            return;
        }
        if(epoch.timeAlignmentFlags!=null)for(int f:epoch.timeAlignmentFlags){
            if((f&1)!=0)event.timeAlignedSlots++;if((f&2)!=0)event.timeRejectedSlots++;
        }
    }

    static boolean isCn0Accepted(float cn0, double cn0Mask) {
        return Float.isFinite(cn0) && cn0 > 0.0f && cn0 >= Math.max(0.0, cn0Mask);
    }

    private static long satelliteKey(int constellation, int svid) {
        return (((long) constellation) << 32) ^ (svid & 0xffffffffL);
    }

    /** Cross-model, cross-epoch fault memory. A satellite is quarantined only
     * after at least three models agree on its exclusion for three recent epochs;
     * scores decay automatically to avoid permanent blacklisting. */
    static final class SatelliteFaultMemory {
        private static final int QUARANTINE_SCORE = 6;
        private static final int QUARANTINE_EPOCHS = 10;
        private final Map<Long, Integer> scores = new HashMap<>();
        private final Map<Long, Long> quarantineUntil = new HashMap<>();
        private long epochSequence;

        synchronized void clear() {
            scores.clear();
            quarantineUntil.clear();
            epochSequence = 0L;
        }

        synchronized void observe(@NonNull List<ModelOutcome> outcomes) {
            epochSequence++;
            Map<Long, Integer> consensus = new HashMap<>();
            for (ModelOutcome outcome : outcomes) {
                if (outcome == null || outcome.result == null) continue;
                Set<Long> perModel = parseSatelliteIds(outcome.result.excludedSatellites);
                for (long key : perModel) {
                    consensus.put(key, consensus.getOrDefault(key, 0) + 1);
                }
            }
            Set<Long> existing = new HashSet<>(scores.keySet());
            for (long key : existing) {
                int decayed = Math.max(0, scores.getOrDefault(key, 0) - 1);
                if (decayed == 0) scores.remove(key);
                else scores.put(key, decayed);
            }
            for (Map.Entry<Long, Integer> entry : consensus.entrySet()) {
                if (entry.getValue() < 3) continue;
                int score = scores.getOrDefault(entry.getKey(), 0) + 3;
                scores.put(entry.getKey(), score);
                if (score >= QUARANTINE_SCORE) {
                    quarantineUntil.put(entry.getKey(), epochSequence + QUARANTINE_EPOCHS);
                }
            }
            quarantineUntil.entrySet().removeIf(entry -> entry.getValue() < epochSequence);
        }

        @NonNull
        synchronized Set<Long> quarantinedSatellites() {
            Set<Long> active = new HashSet<>();
            for (Map.Entry<Long, Long> entry : quarantineUntil.entrySet()) {
                if (entry.getValue() >= epochSequence) active.add(entry.getKey());
            }
            return active;
        }

        synchronized boolean isQuarantinedForTest(int constellation, int svid) {
            return quarantinedSatellites().contains(satelliteKey(constellation, svid));
        }

        @NonNull
        private static Set<Long> parseSatelliteIds(@Nullable String text) {
            Set<Long> out = new HashSet<>();
            if (text == null || text.trim().isEmpty()) return out;
            for (String token : text.toUpperCase(Locale.US).split("[,;\\s]+")) {
                if (token.isEmpty()) continue;
                if (Character.isDigit(token.charAt(0))) {
                    try {
                        int sat = Integer.parseInt(token);
                        if (sat >= 1 && sat <= 32) out.add(satelliteKey(1, sat));
                        else if (sat <= 59) out.add(satelliteKey(3, sat - 32));
                        else if (sat <= 95) out.add(satelliteKey(6, sat - 59));
                        else if (sat <= 102) out.add(satelliteKey(4, 192 + sat - 95));
                        else if (sat <= 165) out.add(satelliteKey(5, sat - 102));
                    } catch (NumberFormatException ignored) {
                    }
                    continue;
                }
                if (token.length() < 2) continue;
                int constellation;
                switch (token.charAt(0)) {
                    case 'G': constellation = 1; break;
                    case 'R': constellation = 3; break;
                    case 'J': constellation = 4; break;
                    case 'C': constellation = 5; break;
                    case 'E': constellation = 6; break;
                    default: continue;
                }
                try {
                    int end = 1;
                    while (end < token.length() && Character.isDigit(token.charAt(end))) end++;
                    if (end > 1) out.add(satelliteKey(constellation,
                            Integer.parseInt(token.substring(1, end))));
                } catch (NumberFormatException ignored) {
                }
            }
            return out;
        }
    }

    @NonNull
    static GnssRawMeasurementHelper.RawEpoch normalizeForTest(
            @NonNull GnssRawMeasurementHelper.RawEpoch epoch, double cn0Mask) {
        return filterEpoch(epoch, cn0Mask).epoch;
    }

    /** Chooses duplicate signals independently of Android collection order. */
    private static boolean isBetterSignal(@NonNull GnssRawMeasurementHelper.RawEpoch epoch,
                                          int candidate, int incumbent) {
        float candidateStd = value(epoch.pseudorangeUncertaintyM, candidate, 0.0f);
        float incumbentStd = value(epoch.pseudorangeUncertaintyM, incumbent, 0.0f);
        double candidateRankStd = candidateStd > 0.0f && Float.isFinite(candidateStd)
                ? candidateStd : Double.POSITIVE_INFINITY;
        double incumbentRankStd = incumbentStd > 0.0f && Float.isFinite(incumbentStd)
                ? incumbentStd : Double.POSITIVE_INFINITY;
        int cmp = Double.compare(candidateRankStd, incumbentRankStd);
        if (cmp != 0) return cmp < 0;

        float candidateCn0 = value(epoch.cn0DbHz, candidate, 0.0f);
        float incumbentCn0 = value(epoch.cn0DbHz, incumbent, 0.0f);
        cmp = -Float.compare(candidateCn0, incumbentCn0);
        if (cmp != 0) return cmp < 0;

        boolean candidateIsb = value(epoch.satelliteIsbValid, candidate, false);
        boolean incumbentIsb = value(epoch.satelliteIsbValid, incumbent, false);
        if (candidateIsb != incumbentIsb) return candidateIsb;

        int candidateCode = value(epoch.codeIndicator, candidate, 0);
        int incumbentCode = value(epoch.codeIndicator, incumbent, 0);
        if ((candidateCode > 0) != (incumbentCode > 0)) return candidateCode > 0;
        if (candidateCode != incumbentCode) return candidateCode < incumbentCode;

        double candidatePr = value(epoch.pseudorangeM, candidate, Double.NaN);
        double incumbentPr = value(epoch.pseudorangeM, incumbent, Double.NaN);
        cmp = Double.compare(candidatePr, incumbentPr);
        if (cmp != 0) return cmp < 0;
        double candidatePhase = value(epoch.carrierPhaseCyc, candidate, 0.0);
        double incumbentPhase = value(epoch.carrierPhaseCyc, incumbent, 0.0);
        cmp = Double.compare(candidatePhase, incumbentPhase);
        if (cmp != 0) return cmp < 0;
        return Float.compare(value(epoch.dopplerHz, candidate, 0.0f),
                value(epoch.dopplerHz, incumbent, 0.0f)) < 0;
    }

    private static int value(@Nullable int[] values, int index, int fallback) {
        return values != null && index >= 0 && index < values.length ? values[index] : fallback;
    }

    private static float value(@Nullable float[] values, int index, float fallback) {
        return values != null && index >= 0 && index < values.length ? values[index] : fallback;
    }

    private static double value(@Nullable double[] values, int index, double fallback) {
        return values != null && index >= 0 && index < values.length ? values[index] : fallback;
    }

    private static boolean value(@Nullable boolean[] values, int index, boolean fallback) {
        return values != null && index >= 0 && index < values.length ? values[index] : fallback;
    }

    private void clearLastSolution() {
        lastSolutionX = Double.NaN;
        lastSolutionY = Double.NaN;
        lastSolutionZ = Double.NaN;
    }

    private static boolean validEcef(double x, double y, double z) {
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(z)) {
            return false;
        }
        double norm = Math.sqrt(x * x + y * y + z * z);
        return norm > 6.0e6 && norm < 7.0e6;
    }

    private static int countUniqueSatellites(int[] constTypes, int[] svids, int count) {
        if (constTypes == null || svids == null || count <= 0) return 0;
        int n = Math.min(count, Math.min(constTypes.length, svids.length));
        Set<Long> satSet = new HashSet<>();
        for (int i = 0; i < n; i++) {
            long key = (((long) constTypes[i]) << 32) | (svids[i] & 0xffffffffL);
            satSet.add(key);
        }
        return satSet.size();
    }

    private static void addConstellation(@NonNull EpochStats stats, int constType) {
        switch (constType) {
            case android.location.GnssStatus.CONSTELLATION_GPS:
                stats.gps++;
                break;
            case android.location.GnssStatus.CONSTELLATION_GLONASS:
                stats.glo++;
                break;
            case android.location.GnssStatus.CONSTELLATION_GALILEO:
                stats.gal++;
                break;
            case android.location.GnssStatus.CONSTELLATION_BEIDOU:
                stats.bds++;
                break;
            case android.location.GnssStatus.CONSTELLATION_QZSS:
                stats.qzs++;
                break;
            default:
                break;
        }
    }
}
