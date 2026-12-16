package com.ionores.spp;

import android.annotation.SuppressLint;
import android.content.Context;
import android.location.GnssClock;
import android.location.GnssMeasurement;
import android.location.GnssMeasurementsEvent;
import android.location.GnssNavigationMessage;
import android.location.GnssStatus;
import android.location.Location;
import android.location.LocationManager;
import android.os.Build;
import android.os.Handler;
import android.os.Looper;
import android.os.SystemClock;
import android.util.Log;

import androidx.annotation.NonNull;
import androidx.annotation.RequiresApi;

import java.lang.reflect.Method;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

/**
 * Converts a {@link GnssMeasurementsEvent} into a single-epoch {@link RawEpoch}
 * for {@code runSppFromRaw}.
 * Supports modern and legacy dual-frequency signals in native P[0]...P[4],
 * strict Android CodeType mapping, and epoch-consistency filtering.
 * Receives events from {@link GnssMeasurementProvider} as a {@link MeasurementListener}
 * and does not register Android callbacks itself.
 * Requires API 24+ and device support for raw GNSS measurements.
 */
@RequiresApi(Build.VERSION_CODES.N)
public class GnssRawMeasurementHelper implements MeasurementListener {

    private static final String TAG = "GnssRawHelper";
    private static final double CLIGHT = 299792458.0;
    private static final double GPS_WEEK_SEC = 604800.0;
    private static final double DAY_NANOS = 86400.0e9;
    private static final int DEFAULT_GPS_UTC_LEAP_SECOND = 18;
    /** Drops measurements whose reception time differs from the epoch reference by more than this value in nanoseconds. */
    private static final long MAX_EPOCH_NS = 1_000_000L; // 1 ms, including TimeOffsetNanos
    private static final double MIN_VALID_PSEUDORANGE_M = 1.0e7;
    private static final double MAX_VALID_PSEUDORANGE_M = 6.0e7;
    private static final double CARRIER_TOL_HZ = 1e6;
    private static final long COARSE_LOCATION_MAX_AGE_MS = 60_000L;
    /* Some Android HALs, including the Redmi K60 Ultra QZSS implementation,
     * publish FullInterSignalBiasNanos but omit its optional uncertainty. The
     * bias itself is still the Android-defined composite correction. Use a
     * conservative 20 ns sigma (about 6 m before IF amplification) rather
     * than discarding an otherwise correctable second frequency. */
    static final double MISSING_FULL_ISB_SIGMA_SECONDS = 20.0e-9;
    private static final double REFERENCE_FULL_ISB_SIGMA_SECONDS = 1.0e-12;

    /** Observation-code constants matching ionospp_gnss.h for JNI and IF12 processing. */
    public static final int CODE_L1C = 1;
    public static final int CODE_L1P = 2;
    public static final int CODE_L1B = 11;
    public static final int CODE_L1X = 12;
    public static final int CODE_L2C = 14;
    public static final int CODE_L2X = 18;
    public static final int CODE_L2P = 19;
    public static final int CODE_L5Q = 25;
    public static final int CODE_L5I = 24;
    public static final int CODE_L5X = 26;
    public static final int CODE_L7Q = 28;  /* E5b/B2Q (GAL/BDS) */
    public static final int CODE_L7I = 27;
    public static final int CODE_L7X = 29;
    public static final int CODE_L6I = 42;  /* BDS B3I */
    public static final int CODE_L6Q = 43;
    public static final int CODE_L6X = 33;
    public static final int CODE_L2I = 40;  /* BDS B1I */
    public static final int CODE_L2Q = 41;
    public static final int CODE_L1I = 47;  /* BDS B1I (alt) */
    public static final int CODE_L1Q = 48;
    public static final int CODE_L1D = 56;  /* BDS B1C data */
    public static final int CODE_L5D = 57;  /* BDS B2a data */
    public static final int CODE_L5P = 58;  /* BDS B2a pilot */

    private final Context context;
    private final LocationManager locationManager;
    private final Handler mainHandler;
    private Listener listener;
    private long navMessageCount;
    private boolean loggedBdsB1iCodeFallback;
    private boolean loggedBdsB2aCodeFallback;
    private static final class CoarseLocation {
        final double[] ecef;
        final long elapsedMs;

        CoarseLocation(double[] ecef, long elapsedMs) {
            this.ecef = ecef;
            this.elapsedMs = elapsedMs;
        }
    }

    private volatile CoarseLocation coarseLocation;
    private final ReceiverProfile receiverProfile = new ReceiverProfile();

    private void postStatus(boolean available, @NonNull String message) {
        mainHandler.post(() -> {
            if (listener != null) listener.onStatusChanged(available, message);
        });
    }

    /**
     * Single-epoch observations used by {@code runSppFromRaw}.
     * Each entry is an observation slot (satellite plus frequency). One satellite may
     * have multiple slots, such as L1 and L5; native code merges them into
     * {@code obsd_t.P[0]/P[1]/P[2]} by satellite.
     */
    public static class RawEpoch {
        /** Monotonic Android timestamps used only for realtime-chain latency. */
        public long callbackReceivedElapsedNanos;
        public long epochBuiltElapsedNanos;
        /** Assigned by RealtimeSppEngine; distinct from a solve-attempt id. */
        public long realtimeEpochSequence;
        public long engineSubmittedElapsedNanos;
        public long ingressStartedElapsedNanos;
        public long admittedElapsedNanos;
        public long queueEnteredElapsedNanos;
        public long timeNanos;
        public long fullBiasNanos;
        public double biasNanos;
        /** Original per-signal offset and rate. NaN rate means unavailable. */
        public double[] rawTimeOffsetNanos, rawPseudorangeRateMps;
        /** 1 = aligned to common epoch, 2 = rejected; device raw fields are unchanged in Raw logs. */
        public int[] timeAlignmentFlags;
        public double commonTimeOffsetNanos;
        public boolean timeAlignmentApplied;
        public double effectiveBiasNanos(){return biasNanos-commonTimeOffsetNanos;}

        public int hardwareClockDiscontinuityCount;
        public int[] constTypes;
        public int[] svids;
        /** Native frequency slot 0...4, following {@code satwavelen()}. */
        public int[] freqIndex;
        public double[] pseudorangeM;
        /** Device 1-sigma; presence is independent of a valid reported zero. */
        public float[] pseudorangeUncertaintyM;
        /** 0 legacy inference, 1 absent, 2 reported (including zero), 3 invalid. */
        public int[] pseudorangeUncertaintyState;
        /** Engineering time-extrapolation sigma, never a device Pstd report. */
        public float[] timeAlignmentUncertaintyM;
        /** Android Full ISB in seconds. Satellite-only ISB is not a composite
         * receiver correction and must not be marked valid for this JNI field. */
        public double[] satelliteIsbSeconds;
        /** 1-sigma uncertainty of the selected Android ISB in seconds. */
        public double[] satelliteIsbUncertaintySeconds;
        public boolean[] satelliteIsbValid;
        /** GnssClock reference constellation used by the Android ISB fields. */
        public int isbReferenceConstellation;
        public double isbReferenceHz = Double.NaN;
        public int isbReferenceCode;
        public String biasDeviceProfile;
        public double[] rawFullIsbSeconds, rawFullIsbSigmaSeconds;
        public double[] rawSatelliteIsbSeconds, rawSatelliteIsbSigmaSeconds, signalCarrierHz;
        public int[] rawBiasPresent;
        public double[] carrierPhaseCyc;
        public float[] dopplerHz;
        /** 1-sigma pseudorange-rate uncertainty in m/s; zero means unavailable. */
        public float[] pseudorangeRateUncertaintyMps;
        /** C/N0 in dB-Hz, used to populate {@code obsd_t.SNR} and apply optional native SNR filtering. */
        public float[] cn0DbHz;
        /** Observation code, such as CODE_L1C, matching ionospp_gnss.h. */
        public int[] codeIndicator;
        /** Number of observation slots; one satellite may occupy multiple slots. */
        public int count;
        /** Frequency-qualified Xiaomi/MediaTek BDS CodeType compatibility mappings. */
        public int bdsB1iCodeFallback;
        public int bdsB2aCodeFallback;
        /** Known BDS carriers rejected because their CodeType is unsupported. */
        public int bdsUnsupportedCode;
        /** Optional coarse Android location converted to WGS-84 ECEF metres. */
        public double coarseEcefX = Double.NaN;
        public double coarseEcefY = Double.NaN;
        public double coarseEcefZ = Double.NaN;
    }

    private static native void accumulateReceiverObservation(long[] totals, int count, int[] systems,
            int[] svids, int[] bands, boolean[] bias, Set<Integer> seenSystems, Set<String> seenBands);
    private static native String receiverProfileSummary(int api, long[] totals,
            String constellations, String bands);
    private static String receiverRate(double percent) {
        return String.format(Locale.US, "%.1f", percent);
    }

    /** Empirical runtime capability profile; it is based on signals actually delivered by the HAL. */
    public static final class ReceiverProfile {
        private int epochs;
        private int maxSignalSlots;
        private int maxUniqueSatellites;
        private long totalSignals;
        private long signalsWithIsb;
        private final long[] nativeTotals = BuildConfig.CPP_CORE ? new long[5] : null;
        private final Set<Integer> constellations = new HashSet<>();
        private final Set<String> bands = new HashSet<>();

        synchronized void observe(@NonNull RawEpoch epoch) {
            if (BuildConfig.CPP_CORE) {
                accumulateReceiverObservation(nativeTotals, epoch.count, epoch.constTypes, epoch.svids,
                        epoch.freqIndex, epoch.satelliteIsbValid, constellations, bands);
                return;
            }
            epochs++;
            maxSignalSlots = Math.max(maxSignalSlots, epoch.count);
            Map<Long, Set<Integer>> satelliteBands = new HashMap<>();
            for (int i = 0; i < epoch.count; i++) {
                int constellation = epoch.constTypes[i];
                int svid = epoch.svids[i];
                int frequency = epoch.freqIndex[i];
                constellations.add(constellation);
                bands.add(constellation + ":" + frequency);
                totalSignals++;
                if (epoch.satelliteIsbValid != null &&
                        i < epoch.satelliteIsbValid.length && epoch.satelliteIsbValid[i]) {
                    signalsWithIsb++;
                }
                long key = (((long) constellation) << 32) | (svid & 0xffffffffL);
                satelliteBands.computeIfAbsent(key, ignored -> new HashSet<>()).add(frequency);
            }
            maxUniqueSatellites = Math.max(maxUniqueSatellites, satelliteBands.size());
        }

        synchronized void reset() {
            epochs = 0;
            maxSignalSlots = 0;
            maxUniqueSatellites = 0;
            totalSignals = 0L;
            signalsWithIsb = 0L;
            if (nativeTotals != null) java.util.Arrays.fill(nativeTotals, 0L);
            constellations.clear();
            bands.clear();
        }

        public synchronized int getEpochs() {
            return nativeTotals == null ? epochs : (int) nativeTotals[0];
        }

        @NonNull
        public synchronized String summary() {
            if (BuildConfig.CPP_CORE)
                return receiverProfileSummary(Build.VERSION.SDK_INT, nativeTotals,
                        constellations.toString(), bands.toString());
            double isbRate = totalSignals > 0 ? (100.0 * signalsWithIsb / totalSignals) : 0.0;
            return String.format(Locale.US,
                    "api=%d,epochs=%d,max_signal_slots=%d,max_unique_satellites=%d,constellations=%s,bands=%s,composite_isb_rate=%.1f%%,isb_policy=full_only_gps_l1ca_reference,missing_full_isb_sigma_ns=20.0",
                    Build.VERSION.SDK_INT, epochs, maxSignalSlots, maxUniqueSatellites,
                    constellations, bands, isbRate);
        }
    }

    public interface Listener {
        void onRawEpoch(@NonNull RawEpoch epoch);
        void onStatusChanged(boolean available, String message);
    }

    public GnssRawMeasurementHelper(@NonNull Context context) {
        this.context = context.getApplicationContext();
        this.locationManager = (LocationManager) this.context.getSystemService(Context.LOCATION_SERVICE);
        this.mainHandler = new Handler(Looper.getMainLooper());
    }

    /** Reports raw-measurement support on API 24+ and checks the API 30+ hardware capability through reflection. */
    public static boolean isSupported(@NonNull Context context) {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.N) return false;
        LocationManager lm = (LocationManager) context.getApplicationContext().getSystemService(Context.LOCATION_SERVICE);
        if (lm == null) return false;
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
            try {
                Method method = LocationManager.class.getMethod("hasGnssCapability", int.class);
                return Boolean.TRUE.equals(method.invoke(lm, 1)); // 1 = GNSS_CAPABILITY_MEASUREMENTS
            } catch (Throwable ignored) {
                return true;
            }
        }
        return true;
    }

    /** Sets the listener that receives RawEpoch values injected by {@link GnssMeasurementProvider}. */
    public void setListener(Listener l) {
        this.listener = l;
    }

    /** Compatibility entry point; callback registration remains the responsibility of {@link GnssMeasurementProvider}. */
    @SuppressLint("MissingPermission")
    public void start(@NonNull Listener l) {
        setListener(l);
    }

    public void stop() {
        setListener(null);
        navMessageCount = 0L;
        loggedBdsB1iCodeFallback = false;
        loggedBdsB2aCodeFallback = false;
    }

    public boolean isActive() {
        return listener != null;
    }

    @Override
    public void onGnssMeasurementsReceived(GnssMeasurementsEvent event) {
        handleMeasurements(event,SystemClock.elapsedRealtimeNanos());
    }

    @Override
    public void onGnssMeasurementsSnapshot(GnssCallbackSnapshot snapshot){
        handleMeasurements(snapshot.measurementsEvent(),snapshot.elapsedNanos);
    }

    private void handleMeasurements(GnssMeasurementsEvent event,long callbackReceivedElapsedNanos){
        int measCount = 0;
        if (event != null && event.getMeasurements() != null) {
            for (GnssMeasurement m : event.getMeasurements()) { measCount++; }
        }
        Log.d(TAG, "[RealtimeSPP] Raw measurement event received, count=" + measCount);

        Listener l = listener;
        if (l == null) {
            Log.d(TAG, "[RealtimeSPP] Ignored: listener is null (realtime SPP is stopped)");
            return;
        }
        RawEpoch epoch = event == null ? null : buildRawEpoch(event);
        if (epoch == null || epoch.count <= 0) {
            Log.d(TAG, "[RealtimeSPP] Epoch was not built: epoch=" + (epoch == null ? "null" : "count=" + epoch.count));
            return;
        }
        epoch.callbackReceivedElapsedNanos = callbackReceivedElapsedNanos;
        epoch.epochBuiltElapsedNanos = SystemClock.elapsedRealtimeNanos();
        receiverProfile.observe(epoch);
        Log.d(TAG, "[RealtimeSPP] Epoch built, count=" + epoch.count + "; submitting onRawEpoch");
        // Keep raw-epoch ingress off the main thread so UI rendering cannot delay SPP.
        Listener current = listener;
        if (current != null) current.onRawEpoch(epoch);
    }

    public void resetReceiverProfile() {
        receiverProfile.reset();
    }

    @NonNull
    public ReceiverProfile getReceiverProfile() {
        return receiverProfile;
    }

    @Override
    public void onGnssMeasurementsStatusChanged(int status) {
        Listener l = listener;
        if (l == null) return;
        String msg;
        boolean ok;
        switch (status) {
            case GnssMeasurementsEvent.Callback.STATUS_READY:
                msg = "GNSS raw measurements are ready";
                ok = true;
                break;
            case GnssMeasurementsEvent.Callback.STATUS_LOCATION_DISABLED:
                msg = "Enable location/GPS";
                ok = false;
                break;
            case GnssMeasurementsEvent.Callback.STATUS_NOT_SUPPORTED:
                msg = "This device does not support raw GNSS measurements";
                ok = false;
                break;
            case GnssMeasurementsEvent.Callback.STATUS_NOT_ALLOWED:
                msg = "Permission denied or operation not allowed";
                ok = false;
                break;
            default:
                msg = "Status: " + status;
                ok = false;
        }
        mainHandler.post(() -> {
            if (listener != null) listener.onStatusChanged(ok, msg);
        });
    }

    @Override
    public void onListenerRegistration(String listenerName, boolean success) {}

    @Override
    public void onGnssNavigationMessageReceived(GnssNavigationMessage message) {
        navMessageCount++;
        Log.d(TAG, "[RealtimeSPP] Navigation message received: count=" + navMessageCount
                + " svid=" + message.getSvid()
                + " type=" + message.getType()
                + " status=" + message.getStatus()
                + " msgId=" + message.getMessageId()
                + " subMsgId=" + message.getSubmessageId()
                + " dataLen=" + (message.getData() != null ? message.getData().length : 0));
    }

    @Override
    public void onGnssNavigationMessageStatusChanged(int status) {
        Log.d(TAG, "[RealtimeSPP] Navigation-message status changed: status=" + status);
    }

    @Override
    public void onGnssStatusChanged(GnssStatus status) {}

    @Override
    public void onNmeaReceived(long timestampNanos, String nmea) {}

    @Override
    public void onLocationChanged(Location location) {
        if (location == null) return;
        double latitude = location.getLatitude(), longitude = location.getLongitude();
        double altitude = location.hasAltitude() ? location.getAltitude() : Double.NaN;
        double[] ecef;
        if (BuildConfig.CPP_CORE) {
            ecef = IonoSppNative.realtimeCoarseEcef(latitude, longitude, altitude,
                    location.getAccuracy(), location.hasAccuracy());
        } else {
            if (!Double.isFinite(latitude) || !Double.isFinite(longitude)
                    || (location.hasAccuracy() && location.getAccuracy() > 10_000.0f)) return;
            ecef = geodeticToEcef(latitude, longitude, Double.isFinite(altitude) ? altitude : 0.0);
        }
        if (ecef != null) coarseLocation = new CoarseLocation(ecef, SystemClock.elapsedRealtime());
    }

    /**
     * Converts a GnssMeasurementsEvent into a single RawEpoch. It prefers
     * L1/B1/E1/G1, retains supported second frequencies including E5b and G2,
     * filters measurements to
     * within 10 ms of the epoch reference, and emits multi-frequency slots for
     * native P[0]...P[4] population.
     */
    private RawEpoch buildRawEpoch(GnssMeasurementsEvent event) {
        GnssClock clock = event.getClock();
        Iterable<GnssMeasurement> measurements = event.getMeasurements();
        if (clock == null || measurements == null) {
            if (clock == null) Log.d(TAG, "[RealtimeSPP] buildRawEpoch: clock==null");
            else Log.d(TAG, "[RealtimeSPP] buildRawEpoch: measurements==null");
            postStatus(false, "Waiting for the GNSS clock and measurements...");
            return null;
        }
        if (!clock.hasFullBiasNanos() || clock.getFullBiasNanos() == Long.MIN_VALUE) {
            Log.d(TAG, "[RealtimeSPP] buildRawEpoch: !hasFullBiasNanos()");
            postStatus(false, "GNSS clock is not ready (waiting for FullBiasNanos)");
            return null;
        }

        long timeNanos = clock.getTimeNanos();
        long fullBiasNanos = clock.getFullBiasNanos();
        double biasNanos = clock.hasBiasNanos() ? clock.getBiasNanos() : 0.0;
        int isbReferenceConstellation = getReferenceConstellationForIsb(clock);
        if (BuildConfig.CPP_CORE) {
            IonoSppNative.observeLnavClock(timeNanos, fullBiasNanos);
            return buildCppEpoch(clock, event.getMeasurements(), biasNanos, isbReferenceConstellation);
        }
        GnssTimeContext.updateFromClock(clock);

        // First pass: collect valid pseudoranges and reception times used for epoch consistency.
        List<MeasSlot> candidates = new ArrayList<>();
        int skipNoSv = 0, missingRate = 0, skipBadState = 0, skipInvalidPr = 0;
        int skipInvalidSvid = 0, skipUnsupportedSignal = 0;
        int skipUnsupportedBdsCode = 0;
        boolean loggedFirstInvalid = false;
        for (GnssMeasurement m : measurements) {
            if(!Double.isFinite(getTimeOffsetNanos(m)))continue;
            if (!hasReceivedSvTimeNanos(m)) { skipNoSv++; continue; }
            if (!hasUsableMeasurementState(m)) { skipBadState++; continue; }
            int constType = m.getConstellationType();
            int svid = m.getSvid();
            if (constType == GnssStatus.CONSTELLATION_GLONASS
                    && (svid < 1 || svid > 24)) {
                skipInvalidSvid++;
                continue;
            }
            double pr = computePseudorangeByConstellation(m, clock);
            if (!Double.isFinite(pr) || pr < MIN_VALID_PSEUDORANGE_M
                    || pr > MAX_VALID_PSEUDORANGE_M) {
                if (!loggedFirstInvalid) {
                    logPseudorangeDetail(m, clock, pr);
                    loggedFirstInvalid = true;
                }
                /* Constellation and receiver clocks are not interchangeable.
                 * Reject an invalid time base instead of manufacturing a range. */
                skipInvalidPr++;
                continue;
            }
            long tRxNs = receptionTimeNanos(m, clock);
            double carrierHz = m.hasCarrierFrequencyHz() ? m.getCarrierFrequencyHz() : 0.0;
            String codeType = getCodeType(m);
            int[] fc = mapForDevice(constType, carrierHz, codeType, Build.MANUFACTURER, Build.MODEL);
            if (fc == null) {
                skipUnsupportedSignal++;
                if (constType == GnssStatus.CONSTELLATION_BEIDOU &&
                        isKnownBdsCarrier(carrierHz)) {
                    skipUnsupportedBdsCode++;
                }
                continue;
            }
            int bdsFallback = bdsCodeFallbackKind(constType, carrierHz, codeType);
            if(constType==GnssStatus.CONSTELLATION_QZSS&&fc[1]==9)
                svid=GnssSignalRegistry.normalizeQzssLnavSvid(svid);
            double cp = 0.0;
            if (isAdrValid(m)) {
                double lam = carrierWavelength(m);
                if (lam > 0) cp = m.getAccumulatedDeltaRangeMeters() / lam;
            }
            float dop = 0f;
            double lam = carrierWavelength(m);
            boolean hasRate = hasPseudorangeRate(m);
            if (hasRate && lam > 0)
                dop = (float) (-m.getPseudorangeRateMetersPerSecond() / lam);
            else missingRate++;
            float rateStdMps = hasRate ? pseudorangeRateUncertaintyMetersPerSecond(m) : 0.0f;
            float prStdM = pseudorangeUncertaintyMeters(m);
            InterSignalBias isb = interSignalBias(m);
            candidates.add(new MeasSlot(constType, svid, fc[0], fc[1], bdsFallback, pr, cp,
                    dop, (float) m.getCn0DbHz(), prStdM, rateStdMps, isb.seconds,
                    isb.uncertaintySeconds, isb.valid, tRxNs));
            MeasSlot raw = candidates.get(candidates.size()-1);
            raw.hz = carrierHz;
            raw.offset=getTimeOffsetNanos(m);
            raw.rate=hasRate?m.getPseudorangeRateMetersPerSecond():Double.NaN;
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
                raw.full = invokeDouble(m,"getFullInterSignalBiasNanos") * 1e-9;
                raw.fullSigma = invokeDouble(m,"getFullInterSignalBiasUncertaintyNanos") * 1e-9;
                raw.satellite = invokeDouble(m,"getSatelliteInterSignalBiasNanos") * 1e-9;
                raw.satelliteSigma = invokeDouble(m,"getSatelliteInterSignalBiasUncertaintyNanos") * 1e-9;
                raw.present = (invokeBoolean(m,"hasFullInterSignalBiasNanos")?1:0)
                    | (invokeBoolean(m,"hasFullInterSignalBiasUncertaintyNanos")?2:0)
                    | (invokeBoolean(m,"hasSatelliteInterSignalBiasNanos")?4:0)
                    | (invokeBoolean(m,"hasSatelliteInterSignalBiasUncertaintyNanos")?8:0);
            }
        }

        if (candidates.isEmpty()) {
            Log.d(TAG, "[RealtimeSPP] buildRawEpoch: no valid slots | skipNoSv=" + skipNoSv
                    + " missingRate=" + missingRate + " skipBadState=" + skipBadState
                    + " skipInvalidSvid=" + skipInvalidSvid
                    + " skipInvalidPr=" + skipInvalidPr
                    + " skipUnsupportedSignal=" + skipUnsupportedSignal
                    + " skipUnsupportedBdsCode=" + skipUnsupportedBdsCode);
            postStatus(false, "Waiting for valid observations (pseudorange/signal/SV time)...");
            return null;
        }

        // Retain only measurements within MAX_EPOCH_NS of the epoch reference.
        long refTime = medianReceptionTimeNanos(candidates);
        List<MeasSlot> sameEpoch = new ArrayList<>();
        for (MeasSlot s : candidates) {
            if (Math.abs(s.tRxNanos - refTime) <= MAX_EPOCH_NS)
                sameEpoch.add(s);
        }
        if (sameEpoch.isEmpty()) return null;

        int n = sameEpoch.size();
        RawEpoch epoch = allocateEpoch(n);
        epoch.timeNanos = timeNanos;
        epoch.fullBiasNanos = fullBiasNanos;
        epoch.biasNanos = biasNanos;
        epoch.hardwareClockDiscontinuityCount = clock.getHardwareClockDiscontinuityCount();
        epoch.bdsUnsupportedCode = skipUnsupportedBdsCode;
        epoch.isbReferenceConstellation = isbReferenceConstellation;
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R && clock.hasReferenceCarrierFrequencyHzForIsb()
                && clock.hasReferenceCodeTypeForIsb()) {
            epoch.isbReferenceHz = clock.getReferenceCarrierFrequencyHzForIsb();
            int[] ref = GnssSignalRegistry.map(isbReferenceConstellation,epoch.isbReferenceHz,
                    clock.getReferenceCodeTypeForIsb());
            epoch.isbReferenceCode = ref == null ? 0 : ref[1];
        }
        for (int i = 0; i < n; i++) {
            MeasSlot s = sameEpoch.get(i);
            epoch.constTypes[i] = s.constType;
            epoch.svids[i] = s.svid;
            epoch.freqIndex[i] = s.freqIndex;
            epoch.pseudorangeM[i] = s.pr;
            epoch.rawTimeOffsetNanos[i]=s.offset;epoch.rawPseudorangeRateMps[i]=s.rate;
            epoch.pseudorangeUncertaintyState[i] = s.prStdM == -1 ? 1 :
                    !Float.isFinite(s.prStdM) || s.prStdM < 0 ? 3 : 2;
            epoch.pseudorangeUncertaintyM[i] = s.prStdM == -1 ? 0 : s.prStdM;
            epoch.satelliteIsbSeconds[i] = s.satIsbSeconds;
            epoch.satelliteIsbUncertaintySeconds[i] = s.satIsbUncertaintySeconds;
            epoch.satelliteIsbValid[i] = s.satIsbValid &&
                    epoch.isbReferenceCode == CODE_L1C &&
                    isSupportedIsbReference(isbReferenceConstellation,epoch.isbReferenceHz,"C");
            epoch.rawFullIsbSeconds[i]=s.full;epoch.rawFullIsbSigmaSeconds[i]=s.fullSigma;
            epoch.rawSatelliteIsbSeconds[i]=s.satellite;epoch.rawSatelliteIsbSigmaSeconds[i]=s.satelliteSigma;
            epoch.signalCarrierHz[i]=s.hz;epoch.rawBiasPresent[i]=s.present;
            epoch.carrierPhaseCyc[i] = s.cp;
            epoch.dopplerHz[i] = s.dop;
            epoch.pseudorangeRateUncertaintyMps[i] = s.rateStdMps;
            epoch.cn0DbHz[i] = s.cn0;
            epoch.codeIndicator[i] = s.code;
            if (s.bdsFallback == BDS_FALLBACK_B1I_GENERIC) {
                epoch.bdsB1iCodeFallback++;
            } else if (s.bdsFallback == BDS_FALLBACK_B2A_Q) {
                epoch.bdsB2aCodeFallback++;
            }
        }
        logBdsFallback(epoch);
        return normalizeEpochTime(epoch)?epoch:null;
    }

    private RawEpoch allocateEpoch(int n) {
        RawEpoch epoch = new RawEpoch();
        epoch.count = n;
        epoch.constTypes = new int[n];
        epoch.svids = new int[n];
        epoch.freqIndex = new int[n];
        epoch.codeIndicator = new int[n];
        epoch.pseudorangeM = new double[n];
        epoch.rawTimeOffsetNanos = new double[n];
        epoch.rawPseudorangeRateMps = new double[n];
        epoch.pseudorangeUncertaintyM = new float[n];
        epoch.pseudorangeUncertaintyState = new int[n];
        epoch.satelliteIsbSeconds = new double[n];
        epoch.satelliteIsbUncertaintySeconds = new double[n];
        epoch.satelliteIsbValid = new boolean[n];
        epoch.rawFullIsbSeconds = new double[n];
        epoch.rawFullIsbSigmaSeconds = new double[n];
        epoch.rawSatelliteIsbSeconds = new double[n];
        epoch.rawSatelliteIsbSigmaSeconds = new double[n];
        epoch.signalCarrierHz = new double[n];
        epoch.rawBiasPresent = new int[n];
        epoch.carrierPhaseCyc = new double[n];
        epoch.dopplerHz = new float[n];
        epoch.pseudorangeRateUncertaintyMps = new float[n];
        epoch.cn0DbHz = new float[n];
        epoch.biasDeviceProfile = biasDeviceProfile(context);
        CoarseLocation coarse = coarseLocation;
        if (coarse != null) {
            long now = SystemClock.elapsedRealtime();
            boolean fresh = BuildConfig.CPP_CORE ? IonoSppNative.realtimeCoarseSeedFresh(coarse.elapsedMs, now)
                    : coarse.elapsedMs > 0L && now >= coarse.elapsedMs
                    && now - coarse.elapsedMs <= COARSE_LOCATION_MAX_AGE_MS;
            if (fresh) {
                epoch.coarseEcefX = coarse.ecef[0];
                epoch.coarseEcefY = coarse.ecef[1];
                epoch.coarseEcefZ = coarse.ecef[2];
            }
        }
        return epoch;
    }

    private void logBdsFallback(RawEpoch epoch) {
        if (epoch.bdsB1iCodeFallback > 0 && !loggedBdsB1iCodeFallback) {
            loggedBdsB1iCodeFallback = true;
            Log.i(TAG, "[RealtimeSPP] BDS compatibility: mapping exact B1I "
                    + "1561.098 MHz CodeType C/empty to CODE_L2I");
        }
        if (epoch.bdsB2aCodeFallback > 0 && !loggedBdsB2aCodeFallback) {
            loggedBdsB2aCodeFallback = true;
            Log.i(TAG, "[RealtimeSPP] BDS compatibility: mapping exact B2a "
                    + "1176.450 MHz CodeType Q to CODE_L5P");
        }
    }

    // Wire layout is versioned in ionospp_raw_epoch.h. Android supplies HAL values;
    // all signal selection, code/phase conversion and epoch alignment run in C++.
    private RawEpoch buildCppEpoch(GnssClock clock, java.util.Collection<GnssMeasurement> measurements,
                                   double biasNanos, int referenceSystem) {
        int n = measurements.size();
        java.nio.ByteBuffer input = java.nio.ByteBuffer.allocateDirect(Math.addExact(56, Math.multiplyExact(120, n)))
                .order(java.nio.ByteOrder.LITTLE_ENDIAN);
        java.nio.ByteBuffer output = java.nio.ByteBuffer.allocateDirect(Math.addExact(32, Math.multiplyExact(144, n)))
                .order(java.nio.ByteOrder.LITTLE_ENDIAN);
        boolean apiHasIsb = Build.VERSION.SDK_INT >= Build.VERSION_CODES.R;
        boolean hasReference = apiHasIsb && clock.hasReferenceCarrierFrequencyHzForIsb()
                && clock.hasReferenceCodeTypeForIsb();
        double referenceHz = hasReference ? clock.getReferenceCarrierFrequencyHzForIsb() : Double.NaN;
        String referenceCodeType = hasReference ? clock.getReferenceCodeTypeForIsb() : null;
        String[] codeTypes = new String[n];
        int leap = IonoSppNative.resolveMeasurementLeapSecond(
                clock.hasLeapSecond() ? clock.getLeapSecond() : -1,
                IonoSppNative.lnavBroadcastLeap(), clock.getTimeNanos(), clock.getFullBiasNanos());
        input.putInt(1).putInt(n).putInt(leap)
                .putInt(IonoSppNative.rawObservationDevice(Build.MANUFACTURER, Build.MODEL))
                .putLong(clock.getTimeNanos()).putLong(clock.getFullBiasNanos())
                .putDouble(biasNanos).putDouble(referenceHz)
                .putInt(referenceSystem).putInt(0);
        int index = 0;
        for (GnssMeasurement m : measurements) {
            codeTypes[index++] = getCodeType(m);
            int fields = hasReceivedSvTimeNanos(m) ? 1 : 0;
            long sigma = 0;
            try {
                sigma = m.getReceivedSvTimeUncertaintyNanos();
                fields |= 2;
            } catch (Throwable ignored) {}
            if (hasPseudorangeRate(m)) fields |= 4;
            if (apiHasIsb) {
                if (invokeBoolean(m, "hasFullInterSignalBiasNanos")) fields |= 8;
                if (invokeBoolean(m, "hasFullInterSignalBiasUncertaintyNanos")) fields |= 16;
                if (invokeBoolean(m, "hasSatelliteInterSignalBiasNanos")) fields |= 32;
                if (invokeBoolean(m, "hasSatelliteInterSignalBiasUncertaintyNanos")) fields |= 64;
            }
            int adrState;
            try {
                adrState = m.getAccumulatedDeltaRangeState();
            } catch (Throwable ignored) {
                adrState = 0;
            }
            input.putInt(m.getConstellationType()).putInt(m.getSvid()).putInt(m.getState())
                    .putInt(adrState).putInt(0).putInt(fields)
                    .putLong((fields & 1) != 0 ? m.getReceivedSvTimeNanos() : 0).putLong(sigma)
                    .putDouble(getTimeOffsetNanos(m))
                    .putDouble(m.hasCarrierFrequencyHz() ? m.getCarrierFrequencyHz() : 0)
                    .putDouble((adrState & GnssMeasurement.ADR_STATE_VALID) != 0
                            ? m.getAccumulatedDeltaRangeMeters() : 0)
                    .putDouble((fields & 4) != 0 ? m.getPseudorangeRateMetersPerSecond() : Double.NaN)
                    .putDouble((fields & 4) != 0 ? readPseudorangeRateUncertainty(m) : 0)
                    .putDouble(m.getCn0DbHz())
                    .putDouble(apiHasIsb ? invokeDouble(m, "getFullInterSignalBiasNanos") : Double.NaN)
                    .putDouble(apiHasIsb ? invokeDouble(m, "getFullInterSignalBiasUncertaintyNanos") : Double.NaN)
                    .putDouble(apiHasIsb ? invokeDouble(m, "getSatelliteInterSignalBiasNanos") : Double.NaN)
                    .putDouble(apiHasIsb ? invokeDouble(m, "getSatelliteInterSignalBiasUncertaintyNanos") : Double.NaN);
        }
        if (!IonoSppNative.normalizeAndroidRawEpoch(input, output, referenceCodeType, codeTypes)) {
            Log.w(TAG, "C++ rejected the raw epoch wire record");
            return null;
        }
        int count = output.getInt();
        if (count == 0) {
            postStatus(false, "Waiting for valid observations (pseudorange/signal/SV time)...");
            return null;
        }
        RawEpoch epoch = allocateEpoch(count);
        epoch.timeNanos = clock.getTimeNanos();
        epoch.fullBiasNanos = clock.getFullBiasNanos();
        epoch.biasNanos = biasNanos;
        epoch.hardwareClockDiscontinuityCount = clock.getHardwareClockDiscontinuityCount();
        epoch.bdsB1iCodeFallback = output.getInt();
        epoch.bdsB2aCodeFallback = output.getInt();
        epoch.bdsUnsupportedCode = output.getInt();
        epoch.isbReferenceConstellation = referenceSystem;
        epoch.isbReferenceHz = referenceHz;
        epoch.isbReferenceCode = output.getInt();
        output.getInt(); // reserved
        epoch.commonTimeOffsetNanos = output.getDouble();
        epoch.timeAlignmentApplied = true;
        epoch.timeAlignmentFlags = new int[count];
        epoch.timeAlignmentUncertaintyM = new float[count];
        for (int i = 0; i < count; i++) {
            epoch.constTypes[i] = output.getInt();
            epoch.svids[i] = output.getInt();
            epoch.freqIndex[i] = output.getInt();
            epoch.codeIndicator[i] = output.getInt();
            epoch.pseudorangeUncertaintyState[i] = output.getInt();
            epoch.rawBiasPresent[i] = output.getInt();
            epoch.timeAlignmentFlags[i] = output.getInt();
            epoch.satelliteIsbValid[i] = output.getInt() != 0;
            epoch.cn0DbHz[i] = output.getFloat();
            epoch.pseudorangeUncertaintyM[i] = output.getFloat();
            epoch.dopplerHz[i] = output.getFloat();
            epoch.pseudorangeRateUncertaintyMps[i] = output.getFloat();
            epoch.timeAlignmentUncertaintyM[i] = output.getFloat();
            output.getFloat(); // reserved
            epoch.pseudorangeM[i] = output.getDouble();
            epoch.carrierPhaseCyc[i] = output.getDouble();
            epoch.signalCarrierHz[i] = output.getDouble();
            epoch.rawTimeOffsetNanos[i] = output.getDouble();
            epoch.rawPseudorangeRateMps[i] = output.getDouble();
            epoch.rawFullIsbSeconds[i] = output.getDouble();
            epoch.rawFullIsbSigmaSeconds[i] = output.getDouble();
            epoch.rawSatelliteIsbSeconds[i] = output.getDouble();
            epoch.rawSatelliteIsbSigmaSeconds[i] = output.getDouble();
            epoch.satelliteIsbSeconds[i] = output.getDouble();
            epoch.satelliteIsbUncertaintySeconds[i] = output.getDouble();
        }
        logBdsFallback(epoch);
        return epoch;
    }

    /** Bring the code and phase of every frequency to one reception epoch.
     * PR(t+dt)=PR(t)+PRrate*dt; L(t+dt)=L(t)-D*dt. A 1 ms bound,
     * a 100 m/s^2 acceleration bound and rate uncertainty limit extrapolation.
     * No-rate observations requiring extrapolation are rejected, never retimed silently. */
    public static boolean normalizeEpochTime(RawEpoch e){
        if(e==null||e.count<=0)return false;
        if(e.timeAlignmentApplied){
            if(!Double.isFinite(e.commonTimeOffsetNanos)||e.pseudorangeM==null)return false;
            for(int i=0;i<Math.min(e.count,e.pseudorangeM.length);i++)if(Double.isFinite(e.pseudorangeM[i]))return true;
            return false;
        }
        if(e.rawTimeOffsetNanos==null){e.timeAlignmentApplied=true;return true;}
        int n=e.count;
        if(e.rawTimeOffsetNanos.length<n||e.pseudorangeM==null||e.pseudorangeM.length<n)return false;
        double[] offsets=java.util.Arrays.stream(e.rawTimeOffsetNanos,0,n).filter(Double::isFinite).sorted().toArray();
        if(offsets.length==0)return false;
        double common=offsets[offsets.length/2];
        double[] p=e.pseudorangeM.clone(),l=e.carrierPhaseCyc==null?null:e.carrierPhaseCyc.clone();
        float[] alignment=new float[n];
        int[] flags=new int[n];int valid=0;
        for(int i=0;i<n;i++){
            double delta=common-e.rawTimeOffsetNanos[i],dt=delta*1e-9;
            if(!Double.isFinite(delta)||Math.abs(delta)>MAX_EPOCH_NS){p[i]=Double.NaN;flags[i]=2;continue;}
            if(delta!=0){
                double rate=e.rawPseudorangeRateMps!=null&&i<e.rawPseudorangeRateMps.length?e.rawPseudorangeRateMps[i]:Double.NaN;
                if(!Double.isFinite(rate)){p[i]=Double.NaN;flags[i]=2;continue;}
                p[i]+=rate*dt;
                if(l!=null&&i<l.length&&l[i]!=0){
                    if(e.dopplerHz==null||i>=e.dopplerHz.length||!Float.isFinite(e.dopplerHz[i]))l[i]=0;
                    else l[i]-=e.dopplerHz[i]*dt;
                }
                double rs=e.pseudorangeRateUncertaintyMps!=null&&i<e.pseudorangeRateUncertaintyMps.length?e.pseudorangeRateUncertaintyMps[i]:0;
                if(!Double.isFinite(rs)||rs<=0)rs=5; // explicit engineering rate-sigma prior
                alignment[i]=(float)Math.hypot(rs*dt,50*dt*dt);flags[i]=1;
            }
            if(Double.isFinite(p[i]))valid++;
        }
        e.pseudorangeM=p;e.carrierPhaseCyc=l;e.timeAlignmentUncertaintyM=alignment;
        e.timeAlignmentFlags=flags;e.commonTimeOffsetNanos=common;e.timeAlignmentApplied=true;
        return valid>0;
    }

    /** One observation slot; a satellite may have multiple slots, such as L1 and L5. */
    private static class MeasSlot {
        int constType, svid, freqIndex, code, bdsFallback;
        double pr, cp, offset, rate;
        float dop, cn0, prStdM, rateStdMps;
        double satIsbSeconds;
        double satIsbUncertaintySeconds;
        boolean satIsbValid;
        long tRxNanos;
        double full=Double.NaN,fullSigma=Double.NaN,satellite=Double.NaN,satelliteSigma=Double.NaN,hz;
        int present;
        MeasSlot(int c, int s, int f, int cd, int bdsFallback,
                 double p, double cp, float d,
                 float cno, float prStdM, float rateStdMps, double satIsbSeconds,
                 double satIsbUncertaintySeconds, boolean satIsbValid, long t) {
            constType = c; svid = s; freqIndex = f; code = cd; pr = p;
            this.bdsFallback = bdsFallback;
            this.cp = cp; dop = d; cn0 = cno; this.prStdM = prStdM;
            this.rateStdMps = rateStdMps;
            this.satIsbSeconds = satIsbSeconds;
            this.satIsbUncertaintySeconds = satIsbUncertaintySeconds;
            this.satIsbValid = satIsbValid;
            tRxNanos = t;
        }
    }

    private static float pseudorangeUncertaintyMeters(GnssMeasurement m) {
        try {
            double meters = m.getReceivedSvTimeUncertaintyNanos() * (CLIGHT * 1e-9);
            if (!Double.isFinite(meters) || meters < 0.0) return Float.NaN;
            return (float) meters;
        } catch (Throwable ignored) {
            return -1.0f;
        }
    }

    private static double readPseudorangeRateUncertainty(GnssMeasurement measurement) {
        try {
            return measurement.getPseudorangeRateUncertaintyMetersPerSecond();
        } catch (RuntimeException unavailable) {
            return Double.NaN;
        }
    }

    private static float pseudorangeRateUncertaintyMetersPerSecond(GnssMeasurement m) {
        try {
            double value = m.getPseudorangeRateUncertaintyMetersPerSecond();
            return Double.isFinite(value) && value > 0.0 ? (float) value : 0.0f;
        } catch (Throwable ignored) {
            return 0.0f;
        }
    }

    static final class InterSignalBias {
        final double seconds;
        final double uncertaintySeconds;
        final boolean valid;
        final boolean full;

        InterSignalBias(double seconds, double uncertaintySeconds,
                        boolean valid, boolean full) {
            this.seconds = seconds;
            this.uncertaintySeconds = uncertaintySeconds;
            this.valid = valid;
            this.full = full;
        }
    }

    /** Selects the Android-defined composite correction. Full ISB already
     * includes receiver, time-system, group-delay and satellite code-bias
     * components. Satellite-only values remain in the raw log; they cannot
     * replace this receiver-inclusive field without a separate bias model. */
    static InterSignalBias selectInterSignalBias(
            boolean hasFull, double fullNanos,
            boolean hasFullUncertainty, double fullUncertaintyNanos,
            boolean hasSatellite, double satelliteNanos,
            boolean hasSatelliteUncertainty, double satelliteUncertaintyNanos) {
        if (hasFull && Double.isFinite(fullNanos)) {
            double sigmaSeconds;
            if (hasFullUncertainty && Double.isFinite(fullUncertaintyNanos)
                    && fullUncertaintyNanos >= 0.0) {
                sigmaSeconds = Math.max(fullUncertaintyNanos * 1e-9,
                        REFERENCE_FULL_ISB_SIGMA_SECONDS);
            } else {
                sigmaSeconds = MISSING_FULL_ISB_SIGMA_SECONDS;
            }
            return new InterSignalBias(fullNanos * 1e-9, sigmaSeconds,
                    true, true);
        }
        return new InterSignalBias(Double.NaN, Double.NaN, false, false);
    }

    static String biasDeviceProfile(Context context) {
        LocationManager lm=(LocationManager)context.getSystemService(Context.LOCATION_SERVICE);
        String profile=Build.FINGERPRINT;
        if(Build.VERSION.SDK_INT>=Build.VERSION_CODES.P && lm!=null)
            profile+="|"+lm.getGnssHardwareModelName()+"|"+lm.getGnssYearOfHardware();
        return profile;
    }

    private static InterSignalBias interSignalBias(GnssMeasurement m) {
        if (m == null || Build.VERSION.SDK_INT < Build.VERSION_CODES.R) {
            return new InterSignalBias(Double.NaN, Double.NaN, false, false);
        }
        boolean hasFull = invokeBoolean(m, "hasFullInterSignalBiasNanos");
        boolean hasFullUncertainty = invokeBoolean(
                m, "hasFullInterSignalBiasUncertaintyNanos");
        boolean hasSatellite = invokeBoolean(
                m, "hasSatelliteInterSignalBiasNanos");
        boolean hasSatelliteUncertainty = invokeBoolean(
                m, "hasSatelliteInterSignalBiasUncertaintyNanos");
        return selectInterSignalBias(
                hasFull, invokeDouble(m, "getFullInterSignalBiasNanos"),
                hasFullUncertainty,
                invokeDouble(m, "getFullInterSignalBiasUncertaintyNanos"),
                hasSatellite,
                invokeDouble(m, "getSatelliteInterSignalBiasNanos"),
                hasSatelliteUncertainty,
                invokeDouble(m, "getSatelliteInterSignalBiasUncertaintyNanos"));
    }

    private static boolean invokeBoolean(GnssMeasurement measurement,
                                         String methodName) {
        try {
            Method method = GnssMeasurement.class.getMethod(methodName);
            return Boolean.TRUE.equals(method.invoke(measurement));
        } catch (Throwable ignored) {
            return false;
        }
    }

    private static double invokeDouble(GnssMeasurement measurement,
                                       String methodName) {
        try {
            Method method = GnssMeasurement.class.getMethod(methodName);
            Object value = method.invoke(measurement);
            return value instanceof Number ? ((Number) value).doubleValue() : Double.NaN;
        } catch (Throwable ignored) {
            return Double.NaN;
        }
    }

    private static int getReferenceConstellationForIsb(GnssClock clock) {
        if (clock == null || Build.VERSION.SDK_INT < Build.VERSION_CODES.R) return 0;
        try {
            Method has = GnssClock.class.getMethod(
                    "hasReferenceConstellationTypeForIsb");
            if (!Boolean.TRUE.equals(has.invoke(clock))) return 0;
            Method get = GnssClock.class.getMethod(
                    "getReferenceConstellationTypeForIsb");
            Object value = get.invoke(clock);
            int constellation = value instanceof Number ? ((Number) value).intValue() : 0;
            if (!clock.hasReferenceCarrierFrequencyHzForIsb() ||
                    !clock.hasReferenceCodeTypeForIsb()) return 0;
            return constellation;
        } catch (Throwable ignored) {
            return 0;
        }
    }

    static boolean isSupportedIsbReference(int constellation, double frequencyHz, String code) {
        return constellation == GnssStatus.CONSTELLATION_GPS &&
                Double.isFinite(frequencyHz) && Math.abs(frequencyHz - 1.57542e9) <= CARRIER_TOL_HZ &&
                code != null && "C".equals(code.trim().toUpperCase(Locale.US));
    }

        /** Reception time in nanoseconds on the GPS time base, used for epoch consistency. */
    private static long receptionTimeNanos(GnssMeasurement m, GnssClock clock) {
        if (clock == null || !clock.hasFullBiasNanos()) return 0L;
        double biasSum = clock.getFullBiasNanos();
        if (clock.hasBiasNanos()) biasSum += clock.getBiasNanos();
        return Math.subtractExact(clock.getTimeNanos(), clock.getFullBiasNanos())
                + Math.round(getTimeOffsetNanos(m) - (clock.hasBiasNanos() ? clock.getBiasNanos() : 0.0));
    }

    private static long medianReceptionTimeNanos(List<MeasSlot> list) {
        if (list == null || list.isEmpty()) return 0L;
        List<Long> times = new ArrayList<>(list.size());
        for (MeasSlot s : list) times.add(s.tRxNanos);
        Collections.sort(times);
        int mid = times.size() / 2;
        return times.size() % 2 == 0 ? (times.get(mid - 1) + times.get(mid)) / 2 : times.get(mid);
    }

    private static double[] geodeticToEcef(double latitudeDeg,
                                            double longitudeDeg,
                                            double altitudeM) {
        final double a = 6378137.0;
        final double e2 = 6.6943799901413165e-3;
        double lat = Math.toRadians(latitudeDeg);
        double lon = Math.toRadians(longitudeDeg);
        double sinLat = Math.sin(lat);
        double cosLat = Math.cos(lat);
        double n = a / Math.sqrt(1.0 - e2 * sinLat * sinLat);
        return new double[]{
                (n + altitudeM) * cosLat * Math.cos(lon),
                (n + altitudeM) * cosLat * Math.sin(lon),
                (n * (1.0 - e2) + altitudeM) * sinLat
        };
    }

    /**
     * Selects a signal and returns the native frequency index used by {@code satwavelen()}.
     *
     * - GPS/QZSS: 0=L1,1=L2,2=L5
     * - GLO:     0=G1,1=G2
     * - GAL:     0=E1,2=E5a,4=E5b
     * - BDS:     0=B1C,1=B1I,2=B2a,3=B3I,4=B2I
     * @return [frequencyIndex, codeIndicator], or null when the carrier is excluded.
     */
    private static int[] mapCarrierToFreqAndCode(int constType, GnssMeasurement m) {
        double f = m.hasCarrierFrequencyHz() ? m.getCarrierFrequencyHz() : 0.0;
        if (f <= 0) return null;
        return mapCarrierAndCode(constType, f, getCodeType(m));
    }

    /** Pure mapping entry point kept package-visible for regression tests. */
    static int[] mapCarrierAndCode(int constType, double f, String codeType) {
        return GnssSignalRegistry.map(constType, f, codeType);
    }

    /** HAL compatibility is a device-scoped adapter; the standard registry stays strict. */
    static int[] mapForDevice(int system, double hz, String attribute,
                              String manufacturer, String model) {
        int[] standard = GnssSignalRegistry.map(system, hz, attribute);
        if (standard != null) return standard;
        String a = attribute == null ? "" : attribute.trim().toUpperCase(Locale.US);
        String device = model == null ? "" : model.trim().toUpperCase(Locale.US);
        boolean xiaomi = manufacturer != null &&
                (manufacturer.equalsIgnoreCase("Xiaomi") || manufacturer.equalsIgnoreCase("Redmi"));
        if (xiaomi && device.equals("MI 8") && system == 5 &&
                Math.abs(hz - 1561.098e6) < 10000 && (a.equals("C") || a.isEmpty()))
            return GnssSignalRegistry.map(system, hz, "I");
        if (xiaomi && (device.equals("23078RKD5C") || device.equals("REDMI K60 ULTRA")) &&
                system == 5 && Math.abs(hz - 1176.45e6) < 10000 && a.equals("Q"))
            return GnssSignalRegistry.map(system, hz, "P");
        return null;
    }

    private static final int BDS_FALLBACK_NONE = 0;
    private static final int BDS_FALLBACK_B1I_GENERIC = 1;
    private static final int BDS_FALLBACK_B2A_Q = 2;

    /** Returns a diagnostic category without weakening mapping on other bands. */
    static int bdsCodeFallbackKind(int constType, double f, String codeType) {
        if (constType != GnssStatus.CONSTELLATION_BEIDOU) return BDS_FALLBACK_NONE;
        String code = codeType == null ? "" : codeType.trim().toUpperCase(Locale.US);
        if (Math.abs(f - 1.561097984e9) <= CARRIER_TOL_HZ &&
                ("C".equals(code) || code.isEmpty())) {
            return BDS_FALLBACK_B1I_GENERIC;
        }
        if (Math.abs(f - 1.17645005e9) <= CARRIER_TOL_HZ && "Q".equals(code)) {
            return BDS_FALLBACK_B2A_Q;
        }
        return BDS_FALLBACK_NONE;
    }

    private static boolean isKnownBdsCarrier(double f) {
        return Math.abs(f - 1.575420032e9) <= CARRIER_TOL_HZ ||
                Math.abs(f - 1.561097984e9) <= CARRIER_TOL_HZ ||
                Math.abs(f - 1.17645005e9) <= CARRIER_TOL_HZ ||
                Math.abs(f - 1.26852e9) <= CARRIER_TOL_HZ ||
                Math.abs(f - 1.20714e9) <= CARRIER_TOL_HZ;
    }

    @NonNull
    private static String getCodeType(@NonNull GnssMeasurement measurement) {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.Q) return "";
        String codeType = measurement.getCodeType();
        return codeType == null ? "" : codeType;
    }

    /**
     * Calculates pseudorange in the constellation's time system.
     *
     * Android ReceivedSvTimeNanos normally uses the constellation time base:
     * GPS/Galileo and BeiDou use nanoseconds within the week, while GLONASS uses
     * nanoseconds within the day. The receiver time must be converted to the same
     * base before subtraction; otherwise multi-constellation pseudoranges can be invalid.
     */
    private static double computePseudorangeByConstellation(GnssMeasurement m, GnssClock clock) {
        if (clock == null) return Double.NaN;
        if (!hasReceivedSvTimeNanos(m)) return Double.NaN;
        if (!clock.hasFullBiasNanos()) return Double.NaN;

        final long timeNanos = clock.getTimeNanos();
        final long fullBiasNanos = clock.getFullBiasNanos();
        final double biasNanos = clock.hasBiasNanos() ? clock.getBiasNanos() : 0.0;
        final double timeOffsetNanos = getTimeOffsetNanos(m);

        // tRx_gnss = timeNanos + timeOffsetNanos - (fullBiasNanos + biasNanos)
        if (!clock.hasFullBiasNanos() || fullBiasNanos == Long.MIN_VALUE) return Double.NaN;
        if (BuildConfig.CPP_CORE) {
            int constellation = m.getConstellationType();
            int leapSeconds = constellation == GnssStatus.CONSTELLATION_GLONASS
                    ? resolveLeapSecond(clock) : 0;
            return IonoSppNative.rawCodeRange(constellation, timeNanos, fullBiasNanos, biasNanos,
                    timeOffsetNanos, m.getReceivedSvTimeNanos(), leapSeconds);
        }
        double tRxGnssNanos = receiverTimeModulo(timeNanos, fullBiasNanos,
                biasNanos, timeOffsetNanos, 604800000000000L);

        // tTx: constellation system time in ns (Android usually already provides constellation-time here)
        double tTxNanos = (double) m.getReceivedSvTimeNanos();

        final int constType = m.getConstellationType();
        double tRxNanos;
        if (constType == GnssStatus.CONSTELLATION_GPS || constType == GnssStatus.CONSTELLATION_GALILEO
                || constType == GnssStatus.CONSTELLATION_QZSS) {
            double weekNanos = 604800.0 * 1e9;
            tRxNanos = modPositive(tRxGnssNanos, weekNanos);
        } else if (constType == GnssStatus.CONSTELLATION_BEIDOU) {
            // BDT = GPST - 14s
            double weekNanos = 604800.0 * 1e9;
            tRxNanos = modPositive(modPositive(tRxGnssNanos, weekNanos) - 14.0 * 1e9,
                    weekNanos);
        } else if (constType == GnssStatus.CONSTELLATION_GLONASS) {
            return computeGlonassPseudorangeMeters(
                    tRxGnssNanos, tTxNanos, resolveLeapSecond(clock));
        } else {
            return Double.NaN;
        }

        return computeWeekPseudorangeMeters(tRxNanos,tTxNanos);
    }

    static double computeWeekPseudorangeMeters(double receiverNanos,double transmitterNanos) {
        final double week=604800.0e9;
        if(!Double.isFinite(receiverNanos)||!Double.isFinite(transmitterNanos)
                ||transmitterNanos<0||transmitterNanos>=week)return Double.NaN;
        double travel=modPositive(receiverNanos,week)-transmitterNanos;
        if(travel < -week/2)travel+=week;
        else if(travel > week/2)travel-=week;
        double range=travel*1e-9*CLIGHT;
        return range>=MIN_VALID_PSEUDORANGE_M&&range<=MAX_VALID_PSEUDORANGE_M?range:Double.NaN;
    }

    /** Converts GPST receiver time and GLONASS time-of-day into a code range. */
    static double computeGlonassPseudorangeMeters(double receiverGpsNanos,
                                                   double transmitterGloTodNanos,
                                                   int leapSecond) {
        if (!Double.isFinite(receiverGpsNanos)
                || !Double.isFinite(transmitterGloTodNanos)
                || !GnssTimeContext.isValidLeapSecond(leapSecond)) {
            return Double.NaN;
        }
        double receiverGloTodNanos = modPositive(
                receiverGpsNanos - leapSecond * 1.0e9 + 10800.0e9,
                DAY_NANOS);
        double transmitterTodNanos = modPositive(transmitterGloTodNanos, DAY_NANOS);
        double travelTimeNanos = receiverGloTodNanos - transmitterTodNanos;
        if (travelTimeNanos < -DAY_NANOS / 2.0) travelTimeNanos += DAY_NANOS;
        else if (travelTimeNanos > DAY_NANOS / 2.0) travelTimeNanos -= DAY_NANOS;
        double pseudorange = travelTimeNanos * 1.0e-9 * CLIGHT;
        return Double.isFinite(pseudorange) && pseudorange > 1.0e6 && pseudorange < 1.0e8
                ? pseudorange : Double.NaN;
    }

    static int resolveLeapSecond(GnssClock clock) {
        if (clock != null && clock.hasLeapSecond()) {
            int value = clock.getLeapSecond();
            if (GnssTimeContext.isValidLeapSecond(value)) return value;
        }
        Integer decoded = GnssTimeContext.getGpsUtcLeapSecond();
        if(decoded!=null&&GnssTimeContext.isValidLeapSecond(decoded))return decoded;
        if(clock!=null&&clock.hasFullBiasNanos())try {
            return GnssTimeContext.historicalLeapSecond(Math.subtractExact(clock.getTimeNanos(),clock.getFullBiasNanos()));
        } catch(ArithmeticException ignored) { }
        return DEFAULT_GPS_UTC_LEAP_SECOND;
    }

    /**
     * Calculates pseudorange from receiver-clock time difference multiplied by
     * the speed of light. This is valid when timeNanos and
     * getReceivedSvTimeNanos() share the same receiver-clock basis.
     */
    private static double computePseudorangeReceiverClock(GnssMeasurement m, long timeNanos) {
        double offsetNanos = getTimeOffsetNanos(m);
        double tofNanos = (double) timeNanos - m.getReceivedSvTimeNanos() - offsetNanos;
        return tofNanos * 1e-9 * CLIGHT;
    }

    /** Logs details for an invalid pseudorange to diagnose time-of-week calculation failures. */
    private void logPseudorangeDetail(GnssMeasurement m, GnssClock clock, double pr) {
        long timeNanos = clock != null ? clock.getTimeNanos() : 0L;
        long fullBiasNanos = (clock != null && clock.hasFullBiasNanos()) ? clock.getFullBiasNanos() : 0L;
        double biasNanos = (clock != null && clock.hasBiasNanos()) ? clock.getBiasNanos() : 0.0;
        double prByConst = (clock != null) ? computePseudorangeByConstellation(m, clock) : Double.NaN;
        double prRcv = computePseudorangeReceiverClock(m, timeNanos);
        Log.d(TAG, "[RealtimeSPP] Pseudorange detail Svid=" + m.getSvid()
                + " ConstType=" + m.getConstellationType()
                + " pr(constellation)=" + prByConst
                + " pr(receiver-clock fallback)=" + prRcv
                + " pr(final epoch value)=" + pr
                + " timeNanos=" + timeNanos
                + " fullBiasNanos=" + fullBiasNanos
                + " biasNanos=" + biasNanos
                + " receivedSvTimeNanos=" + m.getReceivedSvTimeNanos()
                + " timeOffsetNanos=" + getTimeOffsetNanos(m));
    }

    private static double carrierWavelength(GnssMeasurement m) {
        if (m.hasCarrierFrequencyHz()) {
            double f = m.getCarrierFrequencyHz();
            return f > 0 ? CLIGHT / f : 0.19;
        }
        return 0.19;
    }

    /** Subtract the integer clock bias before converting to double; preserve ns at epoch scale. */
    static double receiverTimeModulo(long time, long fullBias, double bias,
                                     double offset, long period) {
        if (fullBias == Long.MIN_VALUE || period <= 0 || !Double.isFinite(bias) ||
                !Double.isFinite(offset)) return Double.NaN;
        try {
            long delta = Math.subtractExact(time, fullBias);
            return modPositive((double)Math.floorMod(delta, period) + offset - bias, period);
        } catch (ArithmeticException overflow) { return Double.NaN; }
    }

    private static double modPositive(double x, double mod) {
        double r = x % mod;
        if (r < 0) r += mod;
        return r;
    }

    private static boolean isAdrValid(GnssMeasurement m) {
        try {
            return isAdrStateUsable(m.getAccumulatedDeltaRangeState());
        } catch (Throwable ignored) {
            // On rare legacy compatibility failures, omit ADR rather than use it without a valid state.
            return false;
        }
    }

    static boolean isAdrStateUsable(int state) {
        // Raw logs retain the original flags. Until an ambiguity-aware phase
        // consumer is available, omit unresolved half cycles from smoothing.
        // Code pseudorange remains independently eligible for SPP.
        return (state & GnssMeasurement.ADR_STATE_VALID) != 0
                && (state & (GnssMeasurement.ADR_STATE_RESET
                        | GnssMeasurement.ADR_STATE_CYCLE_SLIP)) == 0
                && ((state & GnssMeasurement.ADR_STATE_HALF_CYCLE_REPORTED) == 0
                    || (state & GnssMeasurement.ADR_STATE_HALF_CYCLE_RESOLVED) != 0);
    }

    // Optional API 29+ fields are accessed through reflection to keep lower compileSdk compatibility.
    private static boolean hasReceivedSvTimeNanos(GnssMeasurement m) {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.Q) return true;
        try {
            Method method = GnssMeasurement.class.getMethod("hasReceivedSvTimeNanos");
            return Boolean.TRUE.equals(method.invoke(m));
        } catch (Throwable ignored) {
            return true;
        }
    }

    private static boolean hasPseudorangeRate(GnssMeasurement m) {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.Q) return true;
        try {
            Method method = GnssMeasurement.class.getMethod("hasPseudorangeRate");
            return Boolean.TRUE.equals(method.invoke(m));
        } catch (Throwable ignored) {
            return true;
        }
    }

    private static boolean hasUsableMeasurementState(GnssMeasurement m) {
        return hasUsableMeasurementState(m.getConstellationType(), m.getState());
    }

    static boolean hasUsableMeasurementState(int constType, int state) {
        final int codeLock = GnssMeasurement.STATE_CODE_LOCK;
        final int towDecoded = GnssMeasurement.STATE_TOW_DECODED;
        final int gloTodDecoded = GnssMeasurement.STATE_GLO_TOD_DECODED;
        final int towKnown = GnssMeasurement.STATE_TOW_KNOWN;
        final int gloTodKnown = GnssMeasurement.STATE_GLO_TOD_KNOWN;
        // Mi 8 reports E1B/C or E1C secondary-code lock without the generic
        // CODE_LOCK bit. These are explicit Galileo code-lock states; still
        // require a resolved week time before forming a full pseudorange.
        int lockMask = codeLock;
        if (constType == GnssStatus.CONSTELLATION_GALILEO) {
            lockMask |= GnssMeasurement.STATE_GAL_E1BC_CODE_LOCK
                    | GnssMeasurement.STATE_GAL_E1C_2ND_CODE_LOCK;
        }
        final boolean locked = (state & lockMask) != 0;
        if (constType == GnssStatus.CONSTELLATION_GLONASS) {
            return locked
                    && (state & (gloTodDecoded | gloTodKnown)) != 0;
        }
        /* GPS/QZSS/BeiDou/Galileo require both code lock and an interpreted
         * week-time reference. A code lock alone is insufficient for SPP. */
        return locked && (state & (towDecoded | towKnown)) != 0;
    }

    private static double getTimeOffsetNanos(GnssMeasurement m) {
        if (m == null) return Double.NaN;
        try {return m.getTimeOffsetNanos();}
        catch (Throwable ignored) {return Double.NaN;}
    }
}
