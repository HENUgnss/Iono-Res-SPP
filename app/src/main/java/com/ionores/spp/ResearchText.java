package com.ionores.spp;

import java.util.Locale;

/** Android number formatting and JNI bindings for the research export formats. */
final class ResearchText {
    static {
        IonoSppNative.ensureLoaded();
    }

    private ResearchText() {}

    static native String csvRow(String[] fields, boolean[] quoted);
    static native String realtimeRecordRow(Object[] fields);
    static native String rawMeasurementLine(Object[] measurement, Object[] reference);
    static native String rawIngressLine(long sequence, long utc, long elapsed, String hash);
    static native String rawCallbackRow(String type, Object[] values);
    static native String rawNmeaRow(String sentence, long timestamp);
    static native String rawSignalSupportRow(int system, int svid, double carrier,
            String attribute, int device, java.util.Set<String> seen);
    static native String navigationMetadata(long sequence, long utc, long elapsed, int sdk,
            long writeUtc, long writeElapsed, long ingress, String hash);
    static native String rawSppResult(long utc, String state, int ok, boolean success,
            SppResult result, long elapsed, String navigation, String message);
    static native String debugEpochRow(long time, String state, RealtimeSppEngine.EpochStats stats,
                                       String message);
    static native String debugSppRow(long time, int ok, SppResult result, long elapsed,
                                     String message);
    static native String navigationLine(int svid, int type, int status, int message, int submessage,
                                        byte[] payload);
    static native String postPositionRecord(SppResult result);
    static native String iflcStateLine(String modelName, SppResult result);
    static native String iflcDiagnosticLine(String modelName, SppResult result);
    static native String firstIonInputTrace(SppResult[] results);
    static native String postManifest(String[] metadata, int[] counts, double elevation, boolean absolute);
    static native String realtimeManifest(int schema, RealtimeSppResearchLogger.SessionConfig config,
            String state, long[] clock, String[] utc, double[] bdsk, long[] counts,
            String[] products, String[] modelStatistics);
    static native String realtimeEpochRow(int schema, String session, String epoch,
            RealtimeSppEngine.ResultEvent event, RealtimeSppEngine.EpochStats stats, long readyUtc);
    static native String realtimeFailureRow(int schema, String session,
            RealtimeSppEngine.ResultEvent event, long readyUtc, int model, String modelName, String error);
    static native String realtimeNavigationRow(int schema, String session,
            RealtimeSppEngine.ResultEvent event, long readyUtc);
    static native String realtimeEpochId(int week, double tow, long androidTime);
    static native String firstModelInputDetail(int model, String epoch, String trace,
                                               java.util.Set<Integer> seen);
    static native boolean countPrimaryResult(long[] counts, boolean superseded,
                                             boolean success, boolean integrityEligible);
    static final int NUMERICAL_SUCCESS = 1, INTEGRITY_ELIGIBLE = 2;
    static native int resultFlags(int nativeOk, SppResult result);
    static native boolean shouldWriteNavigation(String snapshotId, java.util.Set<String> written);
    static native long utcAtElapsed(long elapsedNs, long startedNs, long startedUtc, long fallbackUtc);

    private static String diagnosticNumber(double value, int precision) {
        return String.format(Locale.US, "%." + precision + "f", value);
    }

    private static String postPositionNumbers(double lat, double lon, double height,
                                              int quality, int satellites, double pdop) {
        return String.format(Locale.US, " %14.9f %14.9f %11.4f %6d %3d %7.3f",
                lat, lon, height, quality, satellites, pdop);
    }
    static native String jsonMember(String key, String value, boolean literal, boolean comma);
    static native String rawEpochPayload(GnssRawMeasurementHelper.RawEpoch epoch);
    static native String rawEpochRecord(String payload, byte[] utf8Payload);
    static native String sha256(byte[] bytes);
    static native String realtimeSolutionRow(String[] epochFields, SppResult result, boolean success,
                                              String[] counters, String[] tail);
    static native String realtimeModelRow(String[] modelFields, SppResult result, boolean success,
                                           String elapsed, String errorCode, String satelliteHash, String error);
    static native String realtimeSignalDiagnosticRow(int schema, String session, String epoch, long attempt,
            int model, String satelliteHash, SppResult result, double horizontal, double vertical);
    static native String postEpochRow(String runId, int epoch, int model, String modelName,
                                     boolean common, SppResult result, double[] errors,
                                     String[] provenance);
    static native String postCommonRow(String runId, int epoch, int week, double tow, String time,
                                       boolean common, String[] names, SppResult[] rows);
    static native String postSummaryRow(String runId, boolean common, String name,
                                        int[] counts, String reference, boolean absolute,
                                        double[] metrics, double[] baselines);
    static native String modelStatisticsJson(int modelId, String name, long attempts,
                                             long successes, long eligible, long failed,
                                             long unavailable, long deadlines, long superseded);
    static native String archivedGimJson(String hash, String relativePath, String originalPath,
                                         long bytes, long utcMillis, int week, String tow);
    static native int tallyModelStatistics(long[] counts, int[] statuses, boolean[] eligible,
                                           boolean supersededEpoch);

    static String fixed(double value) {
        return String.format(Locale.US, "%.9f", value);
    }

    static String percentage(double value) {
        return String.format(Locale.US, "%.6f", value);
    }

    static String realtimeNumber(double value) {
        return String.format(Locale.US, "%.12f", value);
    }
}
