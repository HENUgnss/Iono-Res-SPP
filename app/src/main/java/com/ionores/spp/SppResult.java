package com.ionores.spp;

public class SppResult {
    public static final int DOPPLER_UNAVAILABLE = 0;
    public static final int DOPPLER_OK = 1;
    public static final int DOPPLER_INSUFFICIENT = 2;
    public static final int DOPPLER_LSQ_ERROR = 3;
    public static final int DOPPLER_NO_CONVERGE = 4;
    public static final int DOPPLER_FILE_ABSENT = 0;
    public static final int DOPPLER_FILE_PRESENT = 1;
    public static final int FAILURE_NONE = 0;
    public static final int FAILURE_NO_EPHEMERIS = 1;
    public static final int FAILURE_INSUFFICIENT_OBSERVATIONS = 2;
    public static final int FAILURE_UNDERDETERMINED = 3;
    public static final int FAILURE_NO_REDUNDANCY = 4;
    public static final int FAILURE_LSQ_SINGULAR = 5;
    public static final int FAILURE_ITERATION_DIVERGED = 6;
    public static final int FAILURE_GLOBAL_TEST_FAILED = 7;
    public static final int FAILURE_PDOP_EXCEEDED = 8;
    public static final int FAILURE_ROBUST_EXHAUSTED = 9;
    public static final int FAILURE_IF_NO_PAIR = 10;
    public static final int FAILURE_IF_VARIANCE_INVALID = 11;
    public static final int FAILURE_IF_SF_INCONSISTENT = 12;
    public static final int FAILURE_IONO_PRODUCT_UNAVAILABLE = 13;
    public static final int FAILURE_ENGINE_BUSY = 14;
    public static final int FAILURE_DETECTED_NOT_IDENTIFIABLE = 15;
    public static final int FAILURE_STAGE_NONE = 0;
    public static final int FAILURE_STAGE_OBSERVATION_ADMISSION = 1;
    public static final int FAILURE_STAGE_EPHEMERIS = 2;
    public static final int FAILURE_STAGE_MEASUREMENT_MODEL = 3;
    public static final int FAILURE_STAGE_ESTIMATION = 4;
    public static final int FAILURE_STAGE_INTEGRITY = 5;
    public static final int FAILURE_STAGE_IONOSPHERE = 6;
    public static final int INTEGRITY_NOT_EVALUATED = 0;
    public static final int INTEGRITY_MONITORED = 1;
    public static final int INTEGRITY_UNMONITORED = 2;
    public static final int INTEGRITY_ROBUST = 3;
    public static final int INTEGRITY_FAILED = 4;
    public static final int NAV_SOURCE_RINEX = 1;
    public static final int NAV_SOURCE_ANDROID = 2;
    public static final int NAV_SOURCE_RTCM = 4;
    public static final int IF_SF_NOT_EVALUATED = 0;
    public static final int IF_SF_PASS = 1;
    public static final int IF_SF_SOFT = 2;
    public static final int IF_SF_HARD = 3;

    public double x, y, z;
    /** Stable index and attempt metadata for post-processed batch exports. */
    public int epochIndex;
    public int attempted;
    public int gpsWeek;
    public double gpsTow;
    public double lat, lon, height;
    public int status;
    public int nsat;
    public double gdop, pdop, hdop, vdop;
    public double clockBias;
    public double vx, vy, vz;
    public double speed;
    public double clockDrift;
    public double clockDriftMps;
    public double dopplerWlsClockDriftMps;
    /** Native SPP/Doppler normal-equation covariance in ECEF coordinates. */
    public double sppPositionVarianceX;
    public double sppPositionVarianceY;
    public double sppPositionVarianceZ;
    public double sppPositionCovarianceXY;
    public double sppPositionCovarianceYZ;
    public double sppPositionCovarianceZX;
    public double sppVelocityVarianceX;
    public double sppVelocityVarianceY;
    public double sppVelocityVarianceZ;
    public double sppVelocityCovarianceXY;
    public double sppVelocityCovarianceYZ;
    public double sppVelocityCovarianceZX;
    public double sppClockBiasVarianceM2;
    public double sppClockDriftVarianceM2ps2;
    public double sppIsbGloM;
    public double sppIsbGalM;
    public double sppIsbBdsM;
    public double sppIsbGloVarianceM2;
    public double sppIsbGalVarianceM2;
    public double sppIsbBdsVarianceM2;
    public String timeStr;
    public String modelName;
    public String errorMsg;

    public String diagMsg;
    public int diagNobs;
    public int diagNoEph;
    public int diagPrangeFail;
    public int diagNoIflcPair;
    public int diagIonocorrFail;
    public int diagValsolFail;
    public int diagNv;
    public int diagNx;
    public int diagIter;
    public int diagStat;
    public int failureStage;
    public int failureCode;
    public int integrityStatus;
    /** Sequence of the immutable native navigation snapshot used by this batch. */
    public int navSnapshotSequence;
    /** Bit mask of navigation sources contributing to that snapshot. */
    public int navSourceMask;
    public int robustIterations;
    public int robustDownweighted;
    public int robustExcluded;
    public int worstSat;
    public double worstStandardizedResidual;
    public double globalTestStatistic;
    public double globalTestThreshold;
    public String excludedSatellites;
    /** Comma-separated native GNSS satellite IDs actually accepted by SPP. */
    public String usedSatellites;
    /** JSON per-satellite plans; observed entries are code:raw-bias-presence-mask. */
    public String signalDiagnostics = "";
    public String solverDiagnostics = "";
    public String ionInputTrace = "";
    public String bdskDiagnostics = "";
    public int bdskQualityFlags;
    public String gimTrace = "";
    public String gimProductSha256 = "";
    public int degradationReasons;
    public int residualDof;
    public int healthUnknown;
    public static final int DEGRADED_LOW_REDUNDANCY=1;
    public static final int DEGRADED_NO_PROTECTION=2;
    public static final int DEGRADED_IF_SF_SOFT=4;
    public static final int DEGRADED_ENGINEERING=8;
    public static final int DEGRADED_TRACE_MISMATCH=16;
    public static final int DEGRADED_IONOSPHERE_INPUT=64;
    public int candidateGps;
    public int candidateGlo;
    public int candidateGal;
    public int candidateBds;
    public int candidateQzs;
    public int noIflcPairGps;
    public int noIflcPairGlo;
    public int noIflcPairGal;
    public int noIflcPairBds;
    public int noIflcPairQzs;
    public int noEphGps;
    public int noEphGlo;
    public int noEphGal;
    public int noEphBds;
    public int noEphQzs;
    public int bdsObs;
    public int bdsSlot0P;
    public int bdsSlot1P;
    public int bdsSlot2P;
    public int bdsCodeC2;
    public int bdsCodeC6;
    public int bdsCodeC7;
    public int bdsPair26;
    public int bdsPair27;
    public int iflcPlanValid;
    public int iflcRejectNoPair;
    public int iflcRejectNoEph;
    public int iflcRejectClockRef;
    public int iflcRejectMissingBias;
    public int iflcRejectSignalHealth;
    public int iflcRejectVariance;
    /** GPS IFLC-Auto satellites using the standard-RINEX post-only zero-DCB fallback. */
    public int iflcPostDcbFallback;
    public int iflcQzsPlanValid;
    public int iflcQzsRejectNoPair;
    public int iflcQzsRejectNoEph;
    public int iflcQzsRejectClockRef;
    public int iflcQzsRejectMissingBias;
    public int iflcQzsRejectSignalHealth;
    public int iflcQzsRejectVariance;
    public int ifSfClassification;
    public int ifSfSuspect;
    public int ifSeedRetry;
    public double ifSfDeltaM;
    public double ifSfHorizontalM;
    public double ifSfVerticalM;
    public double ifSfDiagnosticLimitM;
    public int iflcGalFnav;
    public int iflcGalInav;
    public int iflcBdsModern;
    public int iflcBdsLegacy;
    public int iflcBdsB1cB2a;
    public int iflcBdsB1iB2a;
    public int iflcBdsB1iB3i;
    public int iflcBdsB1iB2i;
    public int iflcBdsLegacyFallback;
    public int usedGps;
    public int usedGlo;
    public int usedGal;
    public int usedBds;
    public int usedQzs;
    public int dopplerAvail;
    public int dopplerUsed;
    public int dopplerMissing;
    public int dopplerLsqFail;
    public int dopplerStatus;
    public int dopplerRaw;
    public int dopplerFileCapability;
    public double dopplerRms;
    public double dopplerMaxResidual;

    public SppResult() {
        timeStr = "";
        modelName = "";
        errorMsg = "";
        diagMsg = "";
        excludedSatellites = "";
        usedSatellites = "";
    }

    public boolean isSuccess() {
        return failureCode == FAILURE_NONE && (errorMsg == null || errorMsg.isEmpty());
    }

    /** Stochastic-model ENU standard deviations, never a protection level or
     * an externally certified accuracy. H is sqrt(var(E)+var(N)). */
    public double positionHorizontalSigmaM(){return positionSigma(false);}
    public double positionVerticalSigmaM(){return positionSigma(true);}
    double positionSigmaForApp(boolean vertical) {
        if (!BuildConfig.CPP_CORE) return positionSigma(vertical);
        return isSuccess() ? IonoSppNative.realtimePositionSigma(vertical, lat, lon,
                sppPositionVarianceX, sppPositionVarianceY, sppPositionVarianceZ,
                sppPositionCovarianceXY, sppPositionCovarianceYZ, sppPositionCovarianceZX) : Double.NaN;
    }

    private double positionSigma(boolean vertical){
        double trace=sppPositionVarianceX+sppPositionVarianceY+sppPositionVarianceZ;
        if(!isSuccess()||!Double.isFinite(lat)||!Double.isFinite(lon)||!(trace>0))return Double.NaN;
        double phi=Math.toRadians(lat),lambda=Math.toRadians(lon);
        double x=Math.cos(phi)*Math.cos(lambda),y=Math.cos(phi)*Math.sin(lambda),z=Math.sin(phi);
        double up=x*x*sppPositionVarianceX+y*y*sppPositionVarianceY+z*z*sppPositionVarianceZ+
                2*x*y*sppPositionCovarianceXY+2*y*z*sppPositionCovarianceYZ+2*z*x*sppPositionCovarianceZX;
        double value=vertical?up:trace-up;
        return Double.isFinite(value)&&value>=0?Math.sqrt(value):Double.NaN;
    }

    public boolean isIntegrityEligible() {
        return isSuccess() && (integrityStatus == INTEGRITY_MONITORED
                || integrityStatus == INTEGRITY_ROBUST);
    }
    public String degradationReasonSummary() {
        java.util.ArrayList<String> reasons=new java.util.ArrayList<>();
        if((degradationReasons&DEGRADED_LOW_REDUNDANCY)!=0)reasons.add("insufficient check redundancy");
        if((degradationReasons&DEGRADED_NO_PROTECTION)!=0)reasons.add("single-frequency check unavailable");
        if((degradationReasons&DEGRADED_IF_SF_SOFT)!=0)reasons.add("single/dual-frequency disagreement");
        if((degradationReasons&DEGRADED_ENGINEERING)!=0)reasons.add("approximate navigation uncertainty");
        if((degradationReasons&DEGRADED_TRACE_MISMATCH)!=0)reasons.add("satellite record mismatch");
        if((degradationReasons&DEGRADED_IONOSPHERE_INPUT)!=0)reasons.add("ionosphere input quality requires review");
        return String.join("; ",reasons);
    }

    public String solutionQualityName() {
        if (!isSuccess()) return "FAILED";
        if ((degradationReasons&DEGRADED_IONOSPHERE_INPUT)!=0) return "DEGRADED_IONOSPHERE_INPUT";
        if (integrityStatus == INTEGRITY_ROBUST) return "OK_ROBUST";
        if (integrityStatus == INTEGRITY_MONITORED) return "OK_MONITORED";
        return "DEGRADED_UNMONITORED";
    }

    public String failureCodeName() {
        switch (failureCode) {
            case FAILURE_NO_EPHEMERIS: return "NO_EPHEMERIS";
            case FAILURE_INSUFFICIENT_OBSERVATIONS: return "INSUFFICIENT_OBSERVATIONS";
            case FAILURE_UNDERDETERMINED: return "UNDERDETERMINED";
            case FAILURE_NO_REDUNDANCY: return "NO_REDUNDANCY";
            case FAILURE_LSQ_SINGULAR: return "LSQ_SINGULAR";
            case FAILURE_ITERATION_DIVERGED: return "ITERATION_DIVERGED";
            case FAILURE_GLOBAL_TEST_FAILED: return "GLOBAL_TEST_FAILED";
            case FAILURE_PDOP_EXCEEDED: return "PDOP_EXCEEDED";
            case FAILURE_ROBUST_EXHAUSTED: return "ROBUST_EXHAUSTED";
            case FAILURE_IF_NO_PAIR: return "NO_USABLE_IF_PAIR";
            case FAILURE_IF_VARIANCE_INVALID: return "IF_VARIANCE_INVALID";
            case FAILURE_IF_SF_INCONSISTENT: return "IF_SF_INCONSISTENT";
            case FAILURE_IONO_PRODUCT_UNAVAILABLE: return "IONO_PRODUCT_UNAVAILABLE";
            case FAILURE_ENGINE_BUSY: return "ENGINE_BUSY";
            case FAILURE_DETECTED_NOT_IDENTIFIABLE: return "DETECTED_NOT_IDENTIFIABLE";
            case FAILURE_NONE:
            default: return "";
        }
    }

    public String failureStageName() {
        switch (failureStage) {
            case FAILURE_STAGE_OBSERVATION_ADMISSION: return "OBSERVATION_ADMISSION";
            case FAILURE_STAGE_EPHEMERIS: return "EPHEMERIS";
            case FAILURE_STAGE_MEASUREMENT_MODEL: return "MEASUREMENT_MODEL";
            case FAILURE_STAGE_ESTIMATION: return "ESTIMATION";
            case FAILURE_STAGE_INTEGRITY: return "INTEGRITY";
            case FAILURE_STAGE_IONOSPHERE: return "IONOSPHERE";
            case FAILURE_STAGE_NONE:
            default: return "";
        }
    }

    public boolean hasDopplerVelocity() {
        return dopplerStatus == DOPPLER_OK && dopplerUsed >= 4;
    }

    public String dopplerStatusName() {
        switch (dopplerStatus) {
            case DOPPLER_OK:
                return "ok";
            case DOPPLER_INSUFFICIENT:
                return "insufficient";
            case DOPPLER_LSQ_ERROR:
                return "lsq_error";
            case DOPPLER_NO_CONVERGE:
                return "no_converge";
            case DOPPLER_UNAVAILABLE:
            default:
                return "unavailable";
        }
    }

    public boolean hasPositionObservationUpdate() {
        return status > 0 && isSuccess();
    }

    public boolean isRenderablePosition() {
        return status > 0 && isSuccess();
    }

}
