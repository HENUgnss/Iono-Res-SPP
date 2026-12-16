package com.ionores.spp;

import java.util.List;

/** JNI state owned by RealtimeSppEngine and accessed under its monitor. */
final class CppRealtimeAdmission implements AutoCloseable {
    static final int START_SOLVE = 0;
    static final int KEEP_PENDING = 1;
    static final int REPLACE_PENDING = 2;

    private long handle = create();

    CppRealtimeAdmission() {
        if (handle == 0) throw new OutOfMemoryError("Could not allocate realtime admission state");
    }

    void reset() { if (handle != 0) resetNative(handle); }
    boolean firstInBucket(long time, long fullBias, double bias, long intervalMs) {
        return firstInBucketNative(handle, time, fullBias, bias, intervalMs);
    }
    int observeSatellites(int count) { return observeSatellitesNative(handle, count); }
    int offer() { return offerNative(handle); }
    boolean finishSolve() { return finishSolveNative(handle); }
    boolean busy() { return handle != 0 && busyNative(handle); }
    double[] beginSolve(int segment, double x, double y, double z) {
        return beginSolveNative(handle, segment, x, y, z);
    }
    long[] quarantined() { return quarantinedNative(handle); }

    void recordResults(boolean strict, int primary, List<RealtimeSppEngine.ModelOutcome> outcomes) {
        int count = outcomes.size();
        int[] models = new int[count];
        boolean[] eligible = new boolean[count];
        double[] coordinates = new double[count * 3];
        String[] excluded = new String[count];
        for (int i = 0; i < count; i++) {
            RealtimeSppEngine.ModelOutcome outcome = outcomes.get(i);
            models[i] = outcome.modelId;
            SppResult result = outcome.result;
            if (result == null) continue;
            eligible[i] = outcome.status == RealtimeSppEngine.ModelStatus.SUCCESS
                    && outcome.integrityEligible;
            coordinates[3 * i] = result.x;
            coordinates[3 * i + 1] = result.y;
            coordinates[3 * i + 2] = result.z;
            excluded[i] = result.excludedSatellites;
        }
        recordResultsNative(handle, strict, primary, models, eligible, coordinates, excluded);
    }

    @Override public void close() {
        destroy(handle);
        handle = 0;
    }

    private static native long create();
    private static native void destroy(long handle);
    private static native void resetNative(long handle);
    private static native boolean firstInBucketNative(long handle, long time, long fullBias,
                                                       double bias, long intervalMs);
    private static native int observeSatellitesNative(long handle, int count);
    private static native int offerNative(long handle);
    private static native boolean finishSolveNative(long handle);
    private static native boolean busyNative(long handle);
    private static native double[] beginSolveNative(long handle, int segment, double x, double y, double z);
    private static native void recordResultsNative(long handle, boolean strict, int primary, int[] models,
                                                    boolean[] eligible, double[] xyz, String[] excluded);
    private static native long[] quarantinedNative(long handle);
    static native double[] gpsTime(long time, long fullBias, double bias);
    static native boolean navigationReady(String summary);
    static native int[] selectModels(int primary, int[] requested, boolean multi);
    static native int[] runnableIndexes(int count, String[] failures);
    static native int[] modelSummary(int[] models, int[] statuses, boolean[] eligible, int primary);
    static native RealtimeSppEngine.ModelOutcome[] mergeResults(int[] selected, int[] runnable,
            String[] failures, SppResult[] results, int[] statuses, long[] elapsed, boolean[] eligible);
    static native void finishEvent(RealtimeSppEngine.ResultEvent event,
            RealtimeSppEngine.ModelOutcome[] outcomes, int primary, int batchOk);
    static native RealtimeSppEngine.ModelOutcome[] supersededOutcomes(int[] models,
            RealtimeSppEngine.ResultEvent event);
    static native boolean deadlineMissed(boolean solved, long deadline, long delivered);
    static native int warmupRemaining(int ready, int target);
    static native int[] timeAlignmentCounts(int[] flags);
    static native String transportState(String summary);
    static native String snapshotId(int sequence, int sources, String transport);
    static native long latencyDeadline(long received, long budgetMs);
    static native boolean latencyExceeded(long start, long end, long budgetMs);
    static String[] preflight(int[] models, boolean rinex, boolean cnav, boolean ionex, String summary) {
        return preflightNative(models, rinex, cnav, ionex, summary, false);
    }
    static native String[] preflightNative(int[] models, boolean rinex, boolean cnav, boolean ionex,
                                            String summary, boolean attemptGps);
}
