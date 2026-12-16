package com.ionores.spp;

import android.location.GnssClock;
import android.location.GnssMeasurement;
import android.location.GnssMeasurementsEvent;
import android.location.GnssNavigationMessage;
import android.location.GnssStatus;
import android.os.SystemClock;
import android.util.Log;

import androidx.annotation.NonNull;

import java.util.Collection;
import java.util.Locale;

/** Receives Android GLONASS L1 C/A strings and supplies time/FDMA context to native. */
public final class AndroidGlonassNavMessageStore implements MeasurementListener {

    private static final String TAG = "AndroidGloNavStore";
    private static final double GPS_WEEK_SECONDS = 604800.0;
    private static final double NANOS_PER_SECOND = 1.0e9;

    private static final int FEED_ACCEPTED = 0x01;
    private static final int FEED_EPH_UPDATED = 0x02;
    private static final int FEED_LAYOUT_STANDARD = 0x04;
    private static final int FEED_LAYOUT_LEGACY = 0x08;
    private static final int FEED_DUPLICATE = 0x10;
    private static final int FEED_WAIT_CONTEXT = 0x20;

    private final IonoSppNative nativeLib;
    private final CppNavClock cppClock = BuildConfig.CPP_CORE ? new CppNavClock() : null;
    private final long[] cppStats = BuildConfig.CPP_CORE ? new long[13] : null;
    private int clockDiscontinuity = Integer.MIN_VALUE;
    private long totalMessages;
    private long acceptedMessages;
    private long rejectedMessages;
    private long standardLayoutMessages;
    private long legacyLayoutMessages;
    private long duplicateMessages;
    private long waitContextMessages;
    private long ephemerisUpdates;
    private long measurementContexts;
    private long channelMeasurements;
    private long contextEphemerisUpdates;
    private long clockUnavailable;
    private int lastFeedResult;
    private volatile String lastStatus = "android_glo_nav=idle";

    public AndroidGlonassNavMessageStore(@NonNull IonoSppNative nativeLib) {
        this.nativeLib = nativeLib;
    }

    @Override
    public synchronized void onGnssNavigationMessageReceived(GnssNavigationMessage message) {
        if (message == null || message.getType() != GnssNavigationMessage.TYPE_GLO_L1CA) return;
        int svid = message.getSvid();
        int submessageId = message.getSubmessageId();
        byte[] data = message.getData();
        if (BuildConfig.CPP_CORE) {
            boolean valid = IonoSppNative.validAndroidNavEnvelope(GnssStatus.CONSTELLATION_GLONASS,
                    svid, submessageId, data == null ? -1 : data.length);
            int result = valid ? nativeLib.feedGlonassL1CaMessage(svid, message.getStatus(),
                    message.getMessageId(), submessageId, data, SystemClock.elapsedRealtimeNanos()) : 0;
            updateCppDiagnostics(valid ? 0 : 1, result, 0, 0);
            if (!valid || (result & FEED_ACCEPTED) == 0) Log.w(TAG, lastStatus);
            else if ((result & FEED_EPH_UPDATED) != 0) Log.i(TAG, lastStatus);
            return;
        }
        totalMessages++;
        boolean invalid = svid < 1 || svid > 24 || submessageId < 1 || submessageId > 15 ||
                        data == null || data.length != 11;
        if (invalid) {
            rejectedMessages++;
            lastStatus = buildSummary();
            Log.w(TAG, String.format(Locale.US,
                    "GLONASS input rejected R%02d messageId=%d string=%d dataLen=%d status=%d | %s",
                    svid, message.getMessageId(), submessageId,
                    data == null ? -1 : data.length, message.getStatus(), lastStatus));
            return;
        }

        lastFeedResult = nativeLib.feedGlonassL1CaMessage(
                svid, message.getStatus(), message.getMessageId(), submessageId,
                data, SystemClock.elapsedRealtimeNanos());
        if ((lastFeedResult & FEED_ACCEPTED) != 0) acceptedMessages++;
        else rejectedMessages++;
        if ((lastFeedResult & FEED_LAYOUT_STANDARD) != 0) standardLayoutMessages++;
        if ((lastFeedResult & FEED_LAYOUT_LEGACY) != 0) legacyLayoutMessages++;
        if ((lastFeedResult & FEED_DUPLICATE) != 0) duplicateMessages++;
        if ((lastFeedResult & FEED_WAIT_CONTEXT) != 0) waitContextMessages++;
        if ((lastFeedResult & FEED_EPH_UPDATED) != 0) ephemerisUpdates++;
        lastStatus = buildSummary();

        if ((lastFeedResult & FEED_EPH_UPDATED) != 0) {
            Log.i(TAG, String.format(Locale.US,
                    "Decoded GLONASS ephemeris R%02d messageId=%d result=0x%02X | %s",
                    svid, message.getMessageId(), lastFeedResult, lastStatus));
        } else if ((lastFeedResult & FEED_ACCEPTED) == 0) {
            Log.w(TAG, String.format(Locale.US,
                    "GLONASS string rejected R%02d messageId=%d string=%d status=%d result=0x%02X | %s",
                    svid, message.getMessageId(), submessageId, message.getStatus(),
                    lastFeedResult, lastStatus));
        }
    }

    @Override
    public synchronized void onGnssMeasurementsReceived(GnssMeasurementsEvent event) {
        if (event == null) return;
        GnssClock clock = event.getClock();
        Collection<GnssMeasurement> measurements = event.getMeasurements();
        if (clock == null || !clock.hasFullBiasNanos()) {
            if (BuildConfig.CPP_CORE) updateCppDiagnostics(2, 0, 0, 0);
            else clockUnavailable++;
            return;
        }
        if (cppClock != null) {
            feedCppContext(clock, measurements);
            return;
        }
        int discontinuity = clock.getHardwareClockDiscontinuityCount();
        if (clockDiscontinuity != Integer.MIN_VALUE && discontinuity != clockDiscontinuity) {
            nativeLib.resetGlonassDecoder();
            Log.i(TAG, "GNSS clock discontinuity changed; GLONASS decoder reset");
        }
        clockDiscontinuity = discontinuity;

        double biasNanos = clock.getFullBiasNanos();
        if (clock.hasBiasNanos()) biasNanos += clock.getBiasNanos();
        double gpsSeconds = (clock.getTimeNanos() - biasNanos) / NANOS_PER_SECOND;
        int gpsWeek = (int) Math.floor(gpsSeconds / GPS_WEEK_SECONDS);
        double gpsTow = gpsSeconds - gpsWeek * GPS_WEEK_SECONDS;
        if (gpsWeek <= 0 || gpsTow < 0.0 || gpsTow >= GPS_WEEK_SECONDS) {
            clockUnavailable++;
            return;
        }

        int capacity = measurements != null ? measurements.size() : 0;
        int[] svids = new int[capacity];
        double[] frequencies = new double[capacity];
        int count = 0;
        if (measurements != null) {
            for (GnssMeasurement measurement : measurements) {
                if (measurement.getConstellationType() != GnssStatus.CONSTELLATION_GLONASS ||
                        measurement.getSvid() < 1 || measurement.getSvid() > 24 ||
                        !measurement.hasCarrierFrequencyHz()) continue;
                double frequency = measurement.getCarrierFrequencyHz();
                if (!Double.isFinite(frequency) || frequency <= 0.0) continue;
                svids[count] = measurement.getSvid();
                frequencies[count] = frequency;
                count++;
            }
        }
        if (count != capacity) {
            int[] compactSvids = new int[count];
            double[] compactFrequencies = new double[count];
            System.arraycopy(svids, 0, compactSvids, 0, count);
            System.arraycopy(frequencies, 0, compactFrequencies, 0, count);
            svids = compactSvids;
            frequencies = compactFrequencies;
        }
        int updates = nativeLib.feedGlonassMeasurementContext(
                gpsWeek, gpsTow, svids, frequencies, SystemClock.elapsedRealtimeNanos());
        recordContext(count, updates);
    }

    private void feedCppContext(GnssClock clock, Collection<GnssMeasurement> measurements) {
        int capacity = measurements == null ? 0 : measurements.size();
        int[] svids = new int[capacity];
        double[] frequencies = new double[capacity];
        int index = 0;
        if (measurements != null) {
            for (GnssMeasurement measurement : measurements) {
                if (measurement.getConstellationType() == GnssStatus.CONSTELLATION_GLONASS &&
                        measurement.hasCarrierFrequencyHz()) {
                    svids[index] = measurement.getSvid();
                    frequencies[index] = measurement.getCarrierFrequencyHz();
                    index++;
                }
            }
        }
        int[] result = CppNavClock.updateGlonass(cppClock.handle,
                clock.getTimeNanos(), clock.getFullBiasNanos(),
                clock.hasBiasNanos() ? clock.getBiasNanos() : 0.0,
                clock.getHardwareClockDiscontinuityCount(), SystemClock.elapsedRealtimeNanos(),
                svids, frequencies);
        if (result != null && result[1] != 0) {
            Log.i(TAG, "GNSS clock discontinuity changed; GLONASS decoder reset");
        }
        if (result == null || result[0] == 0) {
            updateCppDiagnostics(2, 0, 0, 0);
            return;
        }
        updateCppDiagnostics(3, 0, result[2], result[3]);
    }

    private void updateCppDiagnostics(int phase, int result, int channels, int updates) {
        String summary = IonoSppNative.recordAndroidNavDiagnostic(GnssStatus.CONSTELLATION_GLONASS,
                cppStats, phase, 0, result, 0, 0, channels, updates, false);
        if (phase != 2) lastStatus = summary;
    }

    private void recordContext(int count, int updates) {
        measurementContexts++;
        channelMeasurements += count;
        contextEphemerisUpdates += Math.max(0, updates);
        ephemerisUpdates += Math.max(0, updates);
        lastStatus = buildSummary();
    }

    public synchronized void reset() {
        if (cppClock != null) CppNavClock.resetGlonass(cppClock.handle);
        else {
            nativeLib.resetGlonassDecoder();
            clockDiscontinuity = Integer.MIN_VALUE;
        }
        lastStatus = buildSummary();
    }

    synchronized void close() {
        if (cppClock != null) cppClock.close();
    }

    @NonNull
    public synchronized String getSummary() {
        return lastStatus;
    }

    @NonNull
    private String buildSummary() {
        if (BuildConfig.CPP_CORE)
            return IonoSppNative.recordAndroidNavDiagnostic(GnssStatus.CONSTELLATION_GLONASS,
                    cppStats, -1, 0, 0, 0, 0, 0, 0, false);
        return String.format(Locale.US,
                "android_glo_nav=total=%d,accepted=%d,rejected=%d,standard=%d,legacy=%d,"
                        + "duplicates=%d,wait_context=%d,eph_updates=%d,measurement_contexts=%d,"
                        + "channel_measurements=%d,context_eph_updates=%d,clock_unavailable=%d,last_result=%d",
                totalMessages, acceptedMessages, rejectedMessages,
                standardLayoutMessages, legacyLayoutMessages, duplicateMessages,
                waitContextMessages, ephemerisUpdates, measurementContexts,
                channelMeasurements, contextEphemerisUpdates, clockUnavailable, lastFeedResult);
    }

    @Override
    public synchronized void onGnssNavigationMessageStatusChanged(int status) {
        lastStatus = "android_glo_nav_status=" + status + "," + buildSummary();
    }

    @Override public void onGnssMeasurementsStatusChanged(int status) {}
    @Override public void onGnssStatusChanged(GnssStatus status) {}
    @Override public void onNmeaReceived(long timestampNanos, String nmea) {}
    @Override public void onListenerRegistration(String listenerName, boolean success) {}
}
