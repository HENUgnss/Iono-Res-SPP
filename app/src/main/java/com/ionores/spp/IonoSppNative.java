package com.ionores.spp;

public class IonoSppNative {
    static {
        System.loadLibrary("ionospp");
    }
    static void ensureLoaded() {}
    static native boolean validAndroidNavEnvelope(int constellation, int svid, int submessage,
                                                   int payloadLength);
    static native String recordAndroidNavDiagnostic(int constellation, long[] counters, int phase,
            int reportedType, int result, int svid, int submessage, int channels, int updates,
            boolean clockValid);
    static native void recordGpsNavDiagnostic(long[] counters, int type, int result);
    static native String gpsNavDiagnosticSummary(long[] counters, String lnav, String pool);

    static native boolean normalizeRawEpoch(java.nio.ByteBuffer input, java.nio.ByteBuffer output);
    static native boolean normalizeAndroidRawEpoch(java.nio.ByteBuffer input, java.nio.ByteBuffer output,
            String referenceCodeType, String[] codeTypes);
    static native boolean alignRealtimeEpoch(GnssRawMeasurementHelper.RawEpoch epoch);
    static native double[] realtimeCoarseEcef(double latitude, double longitude, double altitude,
                                             float accuracy, boolean hasAccuracy);
    static native boolean realtimeCoarseSeedFresh(long sampledAt, long now);
    static native boolean realtimeUsesGim(int[] models);
    static native int[] rtGimCacheEvictions(long[] modified, boolean[] protectedPaths, int limit);
    static native String[] rtGimDownloadNames(String today, String alias, String previous);
    static native String rtGimDatedName(String prefix, long epochMillis);
    static native boolean rtGimReuseArchive(boolean regularFile, long bytes, long modified,
                                            long expectedBytes, long expectedModified);
    static native boolean rtGimValidArchiveHash(String hash);
    static native int rtGimPendingAction(int flags, boolean hasActive, int revision);
    static native int rtGimBeforeInstall(int revision, boolean downloaded, boolean activeUsable);
    static native long rtGimRefreshInterval(long requested);
    static native boolean rtGimNotifyRefresh(boolean updated, boolean success, boolean fallback);
    static native boolean rtGimCacheFilename(String prefix, String name);

    private static boolean normalizeEpochForApp(GnssRawMeasurementHelper.RawEpoch epoch) {
        return BuildConfig.CPP_CORE ? alignRealtimeEpoch(epoch)
                : GnssRawMeasurementHelper.normalizeEpochTime(epoch);
    }
    static native int resolveMeasurementLeapSecond(int reported, int broadcast, long time, long fullBias);
    static native void observeLnavClock(long time, long fullBias);
    static native void ensureLnavLiveAnchor(long wallMillis);
    static native int lnavBroadcastLeap();
    static native void setRecordedLnavWeek(int week, boolean reset);
    static native double[] analyzePostSpp(SppResult[][] series, int modelMask, double[] reference);
    static native double[] postSppPositionErrors(double x, double y, double z,
                                                  double refX, double refY, double refZ,
                                                  double latDeg, double lonDeg);
    static native double[] postEcefToGeodetic(double x, double y, double z);
    static native void realtimeLocalEn(double lat, double lon, double height, double refLat,
                                      double refLon, double refHeight, double[] output);
    static native double[] postDailyReference(SppResult[][] results);
    static native String[] postStationCandidates(java.io.BufferedReader reader, String fileName)
            throws java.io.IOException;
    static native String[] postFilenameCandidates(String fileName);
    static native String[] postStationCandidatesFromFile(byte[] path, String fileName);
    static native double[] postChartStats(float[] values);
    static native double[] postChartSamples(SppResult[] series, double[] reference);
    static native String realtimeObservationHash(int count, int[] systems, int[] svids,
                                                 int[] slots, int[] codes);
    static native double realtimePositionSigma(boolean vertical, double lat, double lon,
            double xx, double yy, double zz, double xy, double yz, double zx);
    static native boolean realtimeModelInputAvailable(String trace);
    static native String realtimeSignalHash(byte[] utf8);
    static native String[] recordedSignalCode(int system, double hz, int attribute, int device);
    static native int feedNavicL5(int svid, int status, int subframe, byte[] data,
                                 long elapsedNanos, long utcMillis);
    static native int postSingleInputAction(int model, boolean sbasSelected, boolean sbasExists,
            boolean ionexSelected, boolean ionexExists, boolean preparing);
    static native int postBatchInputIssueNative(int models, int outputs, int systems, int mode,
            int weight, double elevation, boolean ionex, boolean cnav, boolean sbas, boolean background);
    static native void validateRotiBatch(int dcbMode, double elevation, int models, int systems,
                                         int outputs, int mode, int qc, int weight, int monitor,
                                         boolean background);
    static native double[] postSinexReference(byte[] path, String[] candidates, String[] stationName);
    static native double[] postTextReference(java.io.BufferedReader reader, String[] candidates,
                                             String[] stationName) throws java.io.IOException;
    static native boolean isPostObservationName(String name);
    static native int[] matchPostFileNames(int type, String observation, String[] names);
    static native double validateRtGim(String path, int interval, long[] metadata,
                                      String[] labels) throws java.io.IOException;
    static native int rtGimAvailability(long first, long last, long now, boolean readable);
    static native boolean rtGimDownloadRequired(boolean force, int activeFlags);
    static native boolean rtGimStopAtToday(int candidateFlags, boolean fallbackActive);
    static native boolean rtGimTryPreviousDay(boolean fallbackActive, int[] candidateFlags);
    static native boolean rtGimMatchesRemote(String url, long modified, long length,
                                              String cachedUrl, long cachedModified, long cachedLength,
                                              int cachedFlags, boolean pendingOnly);
    static native int rtGimInstallAction(int revision, int candidateFlags, long candidateLast,
                                        boolean hasPending, long pendingLast);
    static native int rtGimInstallResult(int action, boolean activeUsable);
    static native int rtGimNewestKnown(boolean hasActive, boolean hasPending, int pendingRevision);
    static native int selectRtGimCandidate(long[] metadata, String[] hashes, String[] paths,
                                           boolean preferActive);
    static native int compareRtGimRevision(long candidateLast, String candidateHash, String candidatePath,
                                          long knownLast, String knownHash, String knownPath);
    static native int[] selectRtGimCache(long[] metadata, long now);
    static native void applyRtGimIdentity(SppResult[] results, String frozenHash, String currentHash);
    static native void deferRealtimeModelSeeds(boolean defer);
    static native boolean[] evaluateVerifiedRealtimeResults(int[] models, int[] statuses,
                                                            SppResult[] results, boolean commit);
    static native double[] getRealtimeModelSeed(int model);
    static native int feedBeiDouAndroidMessage(int svid, int type, int status, int messageId,
                                               int submessage, byte[] data, long elapsed,
                                               String manufacturer, String model);
    static final int COMPRESSION_PLAIN = 0;
    static final int COMPRESSION_GZIP = 1;
    static final int COMPRESSION_Z = 2;
    static native int detectCompression(String path);
    static native boolean expandCompressedFile(String input, String output, int compression);

    static native int invalidIf12Pair(int[] pairs);
    static native int[] defaultIf12Pairs();

    static native int rawObservationDevice(String manufacturer, String model);
    static native int[] selectRealtimeSignals(int count, double cn0Mask, int[] systems, int[] svids,
            int[] slots, int[] codes, double[] ranges, float[] cn0, float[] sigmas,
            boolean[] isb, double[] phase, float[] doppler, long[] quarantine);
    static native double rawCodeRange(int constellation, long timeNanos, long fullBiasNanos,
                                      double biasNanos, double offsetNanos,
                                      long transmitterNanos, int leapSeconds);

    // Ionospheric processing-strategy constants. Numeric values form the
    // JNI/result-file contract and must remain stable when public labels change.
    public static final int IONO_OFF = 0;
    public static final int IONO_KLOBUCHAR = 1;
    public static final int IONO_IF12 = 2;
    public static final int IONO_TEC = 5;
    public static final int IONO_BDGIM = 9;
    public static final int IONO_NEQUICK = 10;
    public static final int IONO_NTCMG = 11;
    public static final int IONO_SBAS = 12;
    public static final int IONO_IFLC_AUTO = 13;
    public static final int IONO_RT_GIM = 14;
    public static final int IONO_BDS_B1I = 15;

    /** Shared realtime/post BDSK policy. Default: 7200 s hold; legacy headers and
     * regional extrapolation remain visible with quality flags. Session-wide;
     * call before starting a solve. The hold limit is an engineering policy. */
    public native boolean setBdsKPolicy(double maxHoldSeconds, boolean requireTime,
            boolean requireServiceArea, boolean detailedDiagnostics);
    /** Atomic snapshot: hold seconds, require time, require region, detail. */
    public native double[] getBdsKPolicy();

    public static String ionoModelName(int model) {
        switch (model) {
            case IONO_OFF: return "OFF";
            case IONO_KLOBUCHAR: return "GPSK";
            case IONO_IF12: return "IF12";
            case IONO_TEC: return "GIM";
            case IONO_BDGIM: return "BDGIM";
            case IONO_NEQUICK: return "NeQuick-G";
            case IONO_NTCMG: return "NTCM-G";
            case IONO_SBAS: return "SBAS";
            case IONO_IFLC_AUTO: return "IFLC-Auto";
            case IONO_RT_GIM: return "RT-GIM";
            case IONO_BDS_B1I: return "BDSK";
            default: return "UNKNOWN-" + model;
        }
    }
    public static final int BATCH_OUTPUT_SPP = 1;

    // Post-processed external legacy .dcb loading policy. This is independent
    // from IONEX-header P1-P2 DCB, which remains common to every SPP model.
    public static final int EXTERNAL_DCB_DISABLED = 0;
    public static final int EXTERNAL_DCB_SELECTED_ONLY = 1;
    public static final int EXTERNAL_DCB_AUTO = 2;

    // Native navigation-system masks used by post-processed constellation
    // decomposition experiments.  QZSS/IRNSS are retained in FULL for
    // backwards-compatible global runs.
    public static final int NAVSYS_GPS = 0x01;
    public static final int NAVSYS_GLO = 0x04;
    public static final int NAVSYS_GAL = 0x08;
    public static final int NAVSYS_QZS = 0x10;
    public static final int NAVSYS_BDS = 0x20;
    public static final int NAVSYS_IRN = 0x40;
    public static final int NAVSYS_FULL = NAVSYS_GPS | NAVSYS_GLO | NAVSYS_GAL |
            NAVSYS_QZS | NAVSYS_BDS | NAVSYS_IRN;

    public static String externalDcbModeName(int mode) {
        switch (mode) {
            case EXTERNAL_DCB_SELECTED_ONLY: return "SELECTED_ONLY";
            case EXTERNAL_DCB_AUTO: return "AUTO";
            case EXTERNAL_DCB_DISABLED:
            default: return "DISABLED";
        }
    }

    /**
     * Runs an SPP calculation.
     * @param obsFile path to the RINEX observation file
     * @param navFile path to the RINEX navigation file, or null
     * @param ionoModel ionospheric processing strategy
     * @param cnavPath path to the CNAV file required by BDGIM, or null
     * @param tecPath path to the IONEX file required by the GIM correction, or null
     * @param sbasPath path to an .sbs, .ems, or RINEX-B SBAS message file, or null
     * @param result output result object
     * @return 1 on success, otherwise 0
     */
    public native int runSpp(String obsFile, String navFile, int ionoModel,
                             String cnavPath, String tecPath, String sbasPath,
                             String dcbPath, int externalDcbMode,
                             double elMaskDeg, SppResult result);

    /**
     * Runs single-epoch realtime SPP from raw GNSS measurements. Multi-frequency
     * slots allow one satellite to populate P[0], P[1], and P[2].
     * @param navFile RINEX navigation path (.n/.g/.l/.j, etc.), or null/empty to rely on decoded NTRIP RTCM broadcast ephemerides
     * @param ionoModel ionospheric processing strategy, matching {@link #runSpp}
     * @param cnavPath CNAV path required by BDGIM, or null
     * @param timeNanos GnssClock.getTimeNanos()
     * @param fullBiasNanos GnssClock.getFullBiasNanos()
     * @param biasNanos GnssClock.getBiasNanos()
     * @param constTypes constellation type for each observation slot
     * @param svids satellite PRN/slot values
     * @param freqIndex Native frequency indexes matching satwavelen(): GPS/QZSS 0=L1, 1=L2, 2=L5; Galileo 0=E1, 2=E5a; BeiDou 0=B1, 1=B2, 2=B3
     * @param pseudorangeM pseudoranges in meters
     * @param carrierPhaseCyc carrier phases in cycles, or null
     * @param dopplerHz Doppler values in Hz, or null
     * @param cn0DbHz C/N0 values in dB-Hz, or null
     * @param snrMaskDbHz realtime SNR filtering threshold in dB-Hz
     * @param codeIndicator observation codes such as CODE_L1C, matching ionospp_gnss.h
     * @param count number of observation slots; one satellite may have multiple slots
     * @param result output result object
     * @return 1 on success, otherwise 0
     */
    public native int runSppFromRaw(String navFile, int ionoModel, String cnavPath,
                                    String tecPath, String dcbPath,
                                    long timeNanos, long fullBiasNanos, double biasNanos,
                                    int[] constTypes, int[] svids, int[] freqIndex,
                                    double[] pseudorangeM, double[] carrierPhaseCyc, float[] dopplerHz, float[] cn0DbHz,
                                    double snrMaskDbHz, double elMaskDeg,
                                    int[] codeIndicator, int count,
                                     SppResult result);

    /**
     * Raw-observation V2. Adds per-signal code uncertainty and Android satellite
     * ISB metadata while retaining {@link #runSppFromRaw} for ABI compatibility.
     */
    public native int runSppFromRawV2(String navFile, int ionoModel, String cnavPath,
                                      String tecPath, String dcbPath,
                                      long timeNanos, long fullBiasNanos, double biasNanos,
                                      int[] constTypes, int[] svids, int[] freqIndex,
            double[] pseudorangeM, double[] carrierPhaseCyc,
            float[] dopplerHz, float[] pseudorangeRateUncertaintyMps, float[] cn0DbHz,
                                      float[] pseudorangeUncertaintyM,
                                      double[] satelliteIsbSeconds,
                                      double[] satelliteIsbUncertaintySeconds,
                                       boolean[] satelliteIsbValid,
                                       int isbReferenceConstellation,
                                       double initialX, double initialY, double initialZ,
                                       double snrMaskDbHz, double elMaskDeg,
                                      int[] codeIndicator, int count,
                                      SppResult result);

    public static final int REALTIME_MODEL_SUCCESS = 1;
    public static final int REALTIME_MODEL_SOLVE_FAILED = 2;
    public static final int REALTIME_MODEL_INPUT_UNAVAILABLE = 3;

    /**
     * Solves one immutable raw epoch with the selected models while holding the
     * native SPP lock once. Models are evaluated sequentially in the supplied
     * order and all receive the same raw arrays. In strict-comparison mode all
     * models also receive the same initial position; operational mode may use
     * each model's previous valid solution.
     */
    public native int runRealtimeSppBatchV3(
            String navFile, int[] modelIds, String cnavPath,
            String tecPath, String dcbPath,
            long timeNanos, long fullBiasNanos, double biasNanos,
            int[] constTypes, int[] svids, int[] freqIndex,
            double[] pseudorangeM, double[] carrierPhaseCyc,
            float[] dopplerHz, float[] pseudorangeRateUncertaintyMps, float[] cn0DbHz,
            float[] pseudorangeUncertaintyM,
             double[] satelliteIsbSeconds, double[] satelliteIsbUncertaintySeconds,
             boolean[] satelliteIsbValid,
             int isbReferenceConstellation,
             boolean strictComparison,
             double initialX, double initialY, double initialZ,
            double snrMaskDbHz, double elMaskDeg,
            int[] codeIndicator, int count,
            SppResult[] results, int[] modelStatuses, long[] modelElapsedMs);

    private native boolean setRawBiasContext(GnssRawMeasurementHelper.RawEpoch epoch);
    private native boolean setIfPolicyContext(int[] pairs,boolean legacy,boolean bound,String metadataPath);
    private native boolean setRealtimeCnavCoverage(double startGps,double endGps);
    private void beginIfPolicy(If12Options options,String metadataPath) {
        if(options==null||!setIfPolicyContext(options.pairs(),options.legacyCompatibility,
                options.covarianceBound,metadataPath))throw new IllegalArgumentException("Invalid IF12 policy");
    }
    private void endIfPolicy(){setIfPolicyContext(null,false,false,null);}
    /** Legacy/research calibration API. Realtime never consults these models. */
    @Deprecated
    public native String loadReceiverBiasModel(String path);
    /** 1 cleared; 0 engine busy, previous model retained. */
    public native int clearReceiverBiasModel();
    public native String getReceiverBiasModelSummary();
    public native String receiverBiasProfileId(String deviceBuildHalProfile);

    public int runRealtimeSppBatchV4(String navFile,int[] modelIds,String cnavPath,String tecPath,
            GnssRawMeasurementHelper.RawEpoch epoch,boolean strictComparison,
            double x,double y,double z,double snr,double elevation,
            SppResult[] results,int[] statuses,long[] elapsed) {
        return runRealtimeSppBatchV4(navFile,modelIds,cnavPath,tecPath,epoch,strictComparison,
                x,y,z,snr,elevation,results,statuses,elapsed,If12Options.defaults());
    }

    public int runRealtimeSppBatchV4(String navFile,int[] modelIds,String cnavPath,String tecPath,
            GnssRawMeasurementHelper.RawEpoch epoch,boolean strictComparison,
            double x,double y,double z,double snr,double elevation,
            SppResult[] results,int[] statuses,long[] elapsed,If12Options options) {
        return runRealtimeSppBatchV4(navFile,modelIds,cnavPath,tecPath,epoch,strictComparison,
                x,y,z,snr,elevation,results,statuses,elapsed,options,0,0);
    }
    /** Coverage start is BDT midnight expressed as GPST seconds since GPS
     * epoch; (0,0) explicitly retains FILE_INPUT/TIME_UNKNOWN semantics. */
    public int runRealtimeSppBatchV4(String navFile,int[] modelIds,String cnavPath,String tecPath,
            GnssRawMeasurementHelper.RawEpoch epoch,boolean strictComparison,
            double x,double y,double z,double snr,double elevation,
            SppResult[] results,int[] statuses,long[] elapsed,If12Options options,
            double coverageStartGps,double coverageEndGps) {
        if (!normalizeEpochForApp(epoch) || !setRawBiasContext(epoch)) return 0;
        try {
            if(!setRealtimeCnavCoverage(coverageStartGps,coverageEndGps))
                throw new IllegalArgumentException("Invalid BDT daily file coverage");
            beginIfPolicy(options,null);
            return runRealtimeSppBatchV3(navFile,modelIds,cnavPath,tecPath,null,
                epoch.timeNanos,epoch.fullBiasNanos,epoch.effectiveBiasNanos(),epoch.constTypes,epoch.svids,
                epoch.freqIndex,epoch.pseudorangeM,epoch.carrierPhaseCyc,epoch.dopplerHz,
                epoch.pseudorangeRateUncertaintyMps,epoch.cn0DbHz,epoch.pseudorangeUncertaintyM,
                epoch.satelliteIsbSeconds,epoch.satelliteIsbUncertaintySeconds,epoch.satelliteIsbValid,
                epoch.isbReferenceConstellation,strictComparison,x,y,z,snr,elevation,
                epoch.codeIndicator,epoch.count,results,statuses,elapsed);
        } finally { setRawBiasContext(null);endIfPolicy();setRealtimeCnavCoverage(0,0); }
    }

    public int runSppConfigured(String obs,String nav,int model,String cnav,String tec,String sbas,
            String dcb,int dcbMode,double elevation,SppResult result,If12Options options) {
        try {
            beginIfPolicy(options,ObservationMetadata.verifiedCompanionForApp(obs));
            return runSpp(obs,nav,model,cnav,tec,sbas,dcb,dcbMode,elevation,result);
        } finally {endIfPolicy();}
    }

    public int runSppBatchConfigured(String obs,String nav,String cnav,String tec,String sbas,
            String dcb,int dcbMode,double elevation,int models,int systems,int outputs,
            SppResult[][] results,If12Options options) {
        try {
            beginIfPolicy(options,ObservationMetadata.verifiedCompanionForApp(obs));
            return runSppBatch(obs,nav,cnav,tec,sbas,dcb,dcbMode,elevation,models,systems,outputs,results);
        } finally {endIfPolicy();}
    }

    /** Export raw ranges, then optional metadata; neither path changes solve inputs. */
    public int logAndroidRinexObsWithMetadata(GnssRawMeasurementHelper.RawEpoch e) {
        if(!normalizeEpochForApp(e)||!setRawBiasContext(e))return 0;
        try{return logAndroidRinexObs(e.timeNanos,e.fullBiasNanos,e.effectiveBiasNanos(),
                e.constTypes,e.svids,e.freqIndex,e.codeIndicator,e.pseudorangeM,e.carrierPhaseCyc,
                e.dopplerHz,e.cn0DbHz,e.count,e.hardwareClockDiscontinuityCount);}
        finally{setRawBiasContext(null);}
    }

    /** Compatibility overload: the legacy DCB argument is ignored by realtime. */
    @Deprecated
    public int runRealtimeSppBatchV4(String navFile,int[] modelIds,String cnavPath,String tecPath,
            String unusedLegacyDcbPath,GnssRawMeasurementHelper.RawEpoch epoch,boolean strictComparison,
            double x,double y,double z,double snr,double elevation,
            SppResult[] results,int[] statuses,long[] elapsed) {
        return runRealtimeSppBatchV4(navFile,modelIds,cnavPath,tecPath,epoch,strictComparison,
                x,y,z,snr,elevation,results,statuses,elapsed);
    }

    /**
     * Calculates every epoch with every model while checking data availability dynamically.
     * @param obsFile path to the RINEX observation file
     * @param navFile path to the RINEX navigation file, or null
     * @param cnavPath path to the CNAV file required by BDGIM, or null
     * @param tecFile path to the IONEX file required by the GIM correction, or null
     * @param sbasFile path to an .sbs, .ems, or RINEX-B SBAS message file, or null
     * @param resultArrays result arrays grouped by ionospheric processing strategy
     * @return 1 on success, otherwise 0
     */
    public native int runSppBatch(String obsFile, String navFile, String cnavPath,
                                  String tecFile, String sbasFile, String dcbFile,
                                  int externalDcbMode, double elMaskDeg,
                                  int modelMask, int navSysMask, int outputMask,
                                  SppResult[][] resultArrays);

    /** Requests cooperative cancellation at the next batch epoch boundary. */
    public native void cancelSppBatch();

    public static final int ROTI_OFF = 0, ROTI_MONITOR = 1,
            ROTI_GATE_ONLY = 2, ROTI_AUGMENT = 3;
    public static final int ROTI_QC_ORI_MW_GF = 2, ROTI_QC_MW_GF = 3,
            ROTI_QC_ADAPTIVE_GF_DI = 4, ROTI_QC_ADAPTIVE_GF_ROTI = 5;
    public static final int ROTI_QC_DEFAULT = ROTI_QC_ORI_MW_GF;

    static boolean isSupportedRotiQc(int profile) {
        return profile >= ROTI_QC_ORI_MW_GF && profile <= ROTI_QC_ADAPTIVE_GF_ROTI;
    }
    /** Stable retained IDs; deleted model IDs are rejected rather than remapped. */
    public static final int ROTI_WEIGHT_NONE=0, ROTI_WEIGHT_DISTURBANCE_WLS=4,
            ROTI_WEIGHT_QUIET_WLS=5, ROTI_WEIGHT_EQUAL_ROWS=6;
    public static final int ROTI_WEIGHT_DEFAULT=ROTI_WEIGHT_DISTURBANCE_WLS;
    public static boolean isRotiWeightingProfile(int p) {return p>=4&&p<=6;}
    public static boolean isSupportedRotiWeight(int p) {return p==0||isRotiWeightingProfile(p);}
    public static boolean usesPreciseRotiConfiguration(int p) {return isRotiWeightingProfile(p);}
    public static final int ROTI_MONITOR_CURRENT_30S_300S=0, ROTI_MONITOR_PAPER_1S_60S=1;

    public static final int ROTI_MONITOR_DELTA_TEC_5S_300S = 4;
    /** 5-second delta-TEC monitoring and code-noise weighting for GPS IF12 SPP. */
    public native int runSppBatchV5(String obsFile, String navFile, String cnavPath,
            String tecFile, String sbasFile, String dcbFile, int externalDcbMode,
            double elMaskDeg, int modelMask, int navSysMask, int outputMask,
            int rotiMode, int qcProfile, int weightProfile,
            int monitorProfile, String diagnosticDirectory, SppResult[][] resultArrays);
    /** Precise orbit and clock products + explicit station/met data + optional independently fitted model. */
    public native int runSppBatchV6(String obsFile,String navFile,String cnavPath,
            String tecFile,String sbasFile,String dcbFile,int externalDcbMode,
            double elMaskDeg,int modelMask,int navSysMask,int outputMask,
            int rotiMode,int qcProfile,int weightProfile,
            int monitorProfile,String configuration,String diagnosticDirectory,SppResult[][] results);
    native int runRotiBatchNative(String obsFile, String navFile, String cnavPath, String tecFile,
            String sbasFile, String dcbFile, int externalDcbMode, double elMaskDeg, int modelMask,
            int navSysMask, int outputMask, int rotiMode, int qcProfile, int weightProfile,
            int monitorProfile, String configuration, String diagnosticDirectory, SppResult[][] results,
            org.json.JSONArray dcbLoadOrder);
    public native String runRotiPreciseConfigurationSelfTest(String configuration);
    public native String runRotiSelfTest();
    /** Verification harness; integer/factor injections stay inside native tests. */
    public native String runRotiFileSelfTest(String observation,String navigation,String directory);

    /**
     * Starts the NTRIP RTCM3 monitor used to verify receipt of broadcast-ephemeris
     * message types 1019, 1020, 1042, 1044, 1045, and 1046.
     * @param host caster host
     * @param port caster port; CDDIS requires TLS on 443
     * @param mountPoint mount point without a leading slash
     * @param user optional username
     * @param password optional password
     * @param ntripVersion Ntrip-Version HTTP header value, such as Ntrip/2.0; null selects the native default
     * @return 1 on success, otherwise 0
     */
    public native int startRtcmBroadcastMonitor(String host, int port, String mountPoint, String user, String password,
                                              String ntripVersion);

    /** Stops NTRIP RTCM3 monitoring. */
    public native void stopRtcmBroadcastMonitor();

    /**
     * Returns a monitoring summary containing fields such as
     * running, connected, eph_total, ssr_total, and per-message-type counters.
     */
    public native String getRtcmBroadcastMonitorSummary();

    /** Clears statistics and the RTCM framing buffer before Java starts a TLS stream. */
    public native void resetRtcmBroadcastMonitorSession();

    public native void setRtcmBroadcastMonitorConnected(int connected);

    /** Sets the credential-free Java/TLS connection state in the shared summary. */
    public native void setRtcmBroadcastMonitorState(String state);

    /** Records one Java/TLS connection attempt in the shared research summary. */
    public native void noteRtcmBroadcastMonitorConnectAttempt();

    /** Records one Java/TLS reconnect/backoff transition. */
    public native void noteRtcmBroadcastMonitorReconnect();

    /** Updates the shared NTRIP error without exposing credentials or request headers. */
    public native void setRtcmBroadcastMonitorLastError(String error);

    /** Feeds raw bytes into the RTCM3 parser shared with the native monitoring thread. */
    public native void feedRtcmBroadcastMonitor(byte[] data, int offset, int length);

    /** Sets the realtime SPP debug output path, one line per epoch; null or empty disables output. */
    public native void setSppDebugDumpPath(String path);

    /** Starts a realtime SPP session with an independent IF-pair history. */
    public native void resetRealtimeSppSession();

    /** Native numerical regression check used by instrumentation tests. */
    public native String runSppIntegritySelfTest();

    /** Native BDS IFLC admission/variance regression check used by instrumentation tests. */
    public native String runBdsIflcIsbSelfTest();

    /** Native QZSS L1C/L5Q Full-ISB regression check. */
    public native String runQzssIflcIsbSelfTest();

    /** Realtime GIM native-cache state and RMS-fallback diagnostics. */
    public native String getGimCacheSummary();

    /** Exports the current decoded RTCM ephemeris-pool snapshot. */
    public native int dumpRtcmNavSnapshot(String path);

    /** RTCM navigation pool summary: counts by system, stale/healthy totals, latest ages. */
    public native String getRtcmNavPoolSummary();

    /** Feed one decoded Android GPS L1 C/A ephemeris into the native realtime nav pool. */
    public native int feedGpsL1CaEphemeris(int prn, int week, int iode, int iodc,
                                           int sva, int svh, int code, int flag,
                                           double toes, double toc, double a, double e,
                                           double i0, double omg0, double omg, double m0,
                                           double deln, double omgd, double idot,
                                           double crc, double crs, double cuc, double cus,
                                           double cic, double cis,
                                           double f0, double f1, double f2,
                                           double tgd, double fit,double transmittedTow);

    /** Feed GPS L1 C/A subframe 4 page 18 Klobuchar coefficients into the native nav pool. */
    public native int feedGpsL1CaIonosphericModel(double alpha0, double alpha1, double alpha2, double alpha3,
                                                  double beta0, double beta1, double beta2, double beta3);
    public native int feedLnavIonosphere(int constellation,int svid,int region,int week,
            double transmittedTow,double[] coefficients);
    /** Verified logical-message interface. Epoch is exact GPST transmission
     * time, never wall time or a coarse CNAV2 ITOW anchor. Models 1=Klobuchar,
     * 2=BDSK, 3=Galileo, 4=BDGIM; QZSS regions 1=JAPN, 2=WIDE. */
    public native int feedBroadcastIonosphere(int constellation,int svid,int model,int region,
            String family,int gpsWeek,double transmittedTow,double[] coefficients);

    /** Feed one decoded Android QZSS L1 C/A LNAV ephemeris. */
    public native int feedQzssL1CaEphemeris(int svid, int week, int iode, int iodc,
                                            int sva, int healthRaw, int ephemerisStatus,
                                            int l2pFlag, double toes, double toc, double ttr,
                                            double a, double e, double i0, double omg0,
                                            double omg, double m0, double deln, double omgd,
                                            double idot, double crc, double crs, double cuc,
                                            double cus, double cic, double cis, double f0,
                                            double f1, double f2, double tgd, double fit);

    /** Feed QZSS LNAV wide-area Klobuchar coefficients. */
    public native int feedQzssL1CaIonosphericModel(double alpha0, double alpha1,
                                                   double alpha2, double alpha3,
                                                   double beta0, double beta1,
                                                   double beta2, double beta3);

    /** Feed one raw Android Galileo I/NAV page (compact 228-bit or Xiaomi 240-bit layout). */
    /** Recognized logical MSB-first layouts only; unknown HAL packing is rejected. */
    public native int feedGpsModernNavMessage(int svid, int type, int status, int submessageId,
                                             byte[] data, long elapsedRealtimeNanos);
    public native int feedGalileoFNavMessage(int svid, int status, int messageId, int submessageId,
            byte[] data, long elapsedRealtimeNanos);
    public native int feedGalileoINavMessage(int svid, int status, int messageId, int submessageId,
                                              byte[] data, long elapsedRealtimeNanos);

    /** Feed one raw Android BeiDou B1I D1 or D2 subframe. */
    public native int feedBeiDouLegacyMtkCompatMessage(int svid,int type,int status,int messageId,
                                                       int submessageId,byte[] data,long elapsedRealtimeNanos);
    public native int feedBeiDouNavMessage(int svid, int type, int status, int messageId,
                                           int submessageId, byte[] data, long elapsedRealtimeNanos);

    /** Feed one raw Android GLONASS L1 C/A 85-bit string in its 11-byte HAL layout. */
    public native int feedGlonassL1CaMessage(int svid, int status, int messageId,
                                             int submessageId, byte[] data,
                                             long elapsedRealtimeNanos);

    /** Supply the GLONASS decoder with a GPST anchor and per-slot FDMA carrier frequencies. */
    public native int feedGlonassMeasurementContext(int gpsWeek, double gpsTow,
                                                     int[] svids,
                                                     double[] carrierFrequencyHz,
                                                     long elapsedRealtimeNanos);

    /** Reset GLONASS string assembly, time/channel context, and decoded Android GLONASS ephemerides. */
    public native void resetGlonassDecoder();

    /** Legacy caller-validated, transmit-timed research API. Android callbacks
     * must use V2 so reception estimates are not labelled transmit epochs. */
    @Deprecated
    public native int feedSbasMessage(int svid, int status, int messageType, byte[] data,
                                      int gpsWeek, int tow, long elapsedRealtimeNanos);
    /** Android receipt time, with ingress identity and optional alignment sigma
     * (-1 unknown); native validates the complete 250-bit frame and CRC. */
    public native int feedSbasMessageV2(int svid,int status,int messageType,byte[] data,
            int gpsWeek,double receptionTow,long ingressElapsedNanos,long ingressSequence,
            double alignmentSigmaSeconds);
    /** Explicit non-SoL test mode / MT10-required research policy. Changes
     * discard prior source states; ordinary realtime uses false,false. */
    public native void configureRealtimeSbasPolicy(boolean allowTest,boolean requireMt10);

    /** Reset the persistent realtime SBAS MT18/MT26 ionosphere pool. */
    public native void resetSbasPool();

    /** Android hardware navigation pool summary. */
    public native String getAndroidNavPoolSummary();

    /** Starts RTCM/Android decoded navigation output in mixed RINEX 4.02. */
    public native int startRtcmRinexNavLogger(String path);
    public native int startAndroidRinexNavLogger(String path);
    public native void stopAndroidRinexNavLogger();
    public native int startAndroidRinexObsLogger(String path);
    public native void stopAndroidRinexObsLogger();
    /** RINEX 3.05 raw ranges, before Full ISB or SPP filtering. */
    public native int logAndroidRinexObs(long timeNanos,long fullBiasNanos,double biasNanos,
            int[] constTypes,int[] svids,int[] freqIndex,int[] codes,double[] ranges,
            double[] phases,float[] doppler,float[] cn0,int count,int discontinuity);

    /** Stops realtime RTCM-to-RINEX navigation output. */
    public native void stopRtcmRinexNavLogger();
}
