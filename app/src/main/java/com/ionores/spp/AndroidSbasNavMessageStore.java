package com.ionores.spp;

import android.location.GnssClock;
import android.location.GnssMeasurementsEvent;
import android.location.GnssNavigationMessage;
import android.location.GnssStatus;
import android.os.SystemClock;
import android.os.Build;
import android.util.Log;

import androidx.annotation.NonNull;

import java.util.Locale;

/** Receives Android TYPE_SBS 250-bit messages and feeds the native SBAS pool. */
public final class AndroidSbasNavMessageStore implements MeasurementListener {

    private static final String TAG = "AndroidSbasStore";
    private static final double GPS_WEEK_SECONDS = 604800.0;
    private static final double NANOS_PER_SECOND = 1.0e9;
    private static final long MAX_CLOCK_AGE_NS = 10_000_000_000L;

    private static final int FEED_ACCEPTED = 0x01;
    private static final int FEED_MT18_UPDATED = 0x02;
    private static final int FEED_MT26_UPDATED = 0x04;
    private static final int FEED_PARITY_REBUILT = 0x08;
    private static final int FEED_IGNORED_TYPE = 0x10;

    private final IonoSppNative nativeLib;
    private final CppNavClock cppClock = BuildConfig.CPP_CORE ? new CppNavClock() : null;
    private final long[] cppStats = BuildConfig.CPP_CORE ? new long[13] : null;
    private int gpsWeek;
    private double gpsTowSeconds;
    private long clockElapsedRealtimeNs;
    private int clockDiscontinuity = Integer.MIN_VALUE;
    private boolean clockValid;
    private double clockUncertaintySeconds = -1;
    private long total;
    private long accepted;
    private long rejected;
    private long ignored;
    private long mt18;
    private long mt26;
    private long parityRebuilt;
    private long clockUnavailable;
    private long lengthRejected;
    private int lastSvid;
    private int lastType;
    private int lastResult;
    private volatile String lastStatus = "android_sbas=idle";

    public AndroidSbasNavMessageStore(@NonNull IonoSppNative nativeLib) {
        this.nativeLib = nativeLib;
    }

    @Override
    public synchronized void onGnssMeasurementsReceived(GnssMeasurementsEvent event) {
        handleClock(event,SystemClock.elapsedRealtimeNanos());
    }

    @Override
    public synchronized void onGnssMeasurementsSnapshot(GnssCallbackSnapshot snapshot) {
        handleClock(snapshot.measurementsEvent(),snapshot.elapsedNanos);
    }

    private void handleClock(GnssMeasurementsEvent event,long ingressNs) {
        if (event == null) return;
        GnssClock clock = event.getClock();
        if (cppClock != null) {
            updateCppClock(clock, ingressNs);
            return;
        }
        if (clock == null || !clock.hasFullBiasNanos()) {
            clockValid = false;
            return;
        }
        double gpsSeconds = SbasTimeAnchor.gpsSeconds(clock.getTimeNanos(),
                clock.getFullBiasNanos(),clock.hasBiasNanos()?clock.getBiasNanos():0);
        int week = (int) Math.floor(gpsSeconds / GPS_WEEK_SECONDS);
        double tow = gpsSeconds - week * GPS_WEEK_SECONDS;
        if (week <= 0 || tow < 0.0 || tow >= GPS_WEEK_SECONDS) {
            clockValid = false;
            return;
        }
        int discontinuity = clock.getHardwareClockDiscontinuityCount();
        if (clockDiscontinuity != Integer.MIN_VALUE && discontinuity != clockDiscontinuity) {
            nativeLib.resetSbasPool();
            Log.i(TAG, "GNSS clock discontinuity changed; realtime SBAS pool reset");
        }
        clockDiscontinuity = discontinuity;
        gpsWeek = week;
        gpsTowSeconds = tow;
        clockElapsedRealtimeNs = ingressNs;
        clockUncertaintySeconds = -1;
        if(Build.VERSION.SDK_INT>=29 && clock.hasElapsedRealtimeNanos()) {
            clockElapsedRealtimeNs=clock.getElapsedRealtimeNanos();
            if(clock.hasElapsedRealtimeUncertaintyNanos()) {
                double sigma=clock.getElapsedRealtimeUncertaintyNanos()*1e-9;
                if(Double.isFinite(sigma)&&sigma>=0)clockUncertaintySeconds=sigma;
            }
        }
        clockValid = true;
    }

    private void updateCppClock(GnssClock clock, long ingressNs) {
        boolean available = clock != null && clock.hasFullBiasNanos();
        boolean deviceElapsed = available && Build.VERSION.SDK_INT >= 29 &&
                clock.hasElapsedRealtimeNanos();
        int flags = CppNavClock.updateSbas(cppClock.handle, available,
                available ? clock.getTimeNanos() : 0,
                available ? clock.getFullBiasNanos() : 0,
                available && clock.hasBiasNanos() ? clock.getBiasNanos() : 0.0,
                available ? clock.getHardwareClockDiscontinuityCount() : 0,
                deviceElapsed ? clock.getElapsedRealtimeNanos() : ingressNs,
                deviceElapsed && clock.hasElapsedRealtimeUncertaintyNanos()
                        ? clock.getElapsedRealtimeUncertaintyNanos() : -1.0);
        clockValid = (flags & 1) != 0;
        if ((flags & 2) != 0) Log.i(TAG, "GNSS clock discontinuity changed; realtime SBAS pool reset");
    }

    @Override
    public synchronized void onGnssNavigationMessageReceived(GnssNavigationMessage message) {
        handleNavigation(message,SystemClock.elapsedRealtimeNanos(),0);
    }

    @Override
    public synchronized void onGnssNavigationSnapshot(GnssCallbackSnapshot snapshot) {
        handleNavigation(snapshot.navigationMessage(),snapshot.elapsedNanos,snapshot.sequence);
    }

    private void handleNavigation(GnssNavigationMessage message,long nowNs,long sequence) {
        if (message == null || message.getType() != GnssNavigationMessage.TYPE_SBS) return;
        byte[] data = message.getData();
        int type = message.getSubmessageId();
        int svid = message.getSvid();
        if (cppClock != null) {
            boolean valid = IonoSppNative.validAndroidNavEnvelope(GnssStatus.CONSTELLATION_SBAS,
                    svid, type, data == null ? -1 : data.length);
            double[] stamp = valid ? CppNavClock.feedSbas(cppClock.handle, svid,
                    message.getStatus(), type, data, nowNs, sequence) : null;
            int result = stamp == null ? 0 : (int) stamp[2];
            lastStatus = IonoSppNative.recordAndroidNavDiagnostic(GnssStatus.CONSTELLATION_SBAS,
                    cppStats, !valid ? 1 : stamp == null ? 2 : 0, 0, result, svid, type, 0, 0, clockValid);
            if (!valid || stamp != null && (result & FEED_ACCEPTED) == 0) Log.w(TAG, lastStatus);
            else if ((result & (FEED_MT18_UPDATED | FEED_MT26_UPDATED)) != 0) Log.i(TAG, lastStatus);
            return;
        }
        total++;
        lastSvid = svid;
        lastType = type;
        if (data == null || data.length != 32) {
            lengthRejected++;
            rejected++;
            lastStatus = buildSummary();
            Log.w(TAG, String.format(Locale.US,
                    "TYPE_SBS rejected: SVID=%d MT=%d dataLen=%d status=%d",
                    svid, type, data == null ? -1 : data.length, message.getStatus()));
            return;
        }

        double[] stamp = clockValid ? SbasTimeAnchor.extrapolate(gpsWeek, gpsTowSeconds,
                clockElapsedRealtimeNs, nowNs, MAX_CLOCK_AGE_NS) : null;
        if (stamp == null) {
            clockUnavailable++;
            rejected++;
            lastStatus = buildSummary();
            return;
        }

        int week = (int) stamp[0];
        double tow = stamp[1];
        lastResult = nativeLib.feedSbasMessageV2(
                svid, message.getStatus(), type, data, week, tow, nowNs, sequence, clockUncertaintySeconds);
        if ((lastResult & FEED_ACCEPTED) != 0) accepted++;
        else rejected++;
        if ((lastResult & FEED_MT18_UPDATED) != 0) mt18++;
        if ((lastResult & FEED_MT26_UPDATED) != 0) mt26++;
        if ((lastResult & FEED_PARITY_REBUILT) != 0) parityRebuilt++;
        if ((lastResult & FEED_IGNORED_TYPE) != 0) ignored++;
        lastStatus = buildSummary();

        if ((lastResult & (FEED_MT18_UPDATED | FEED_MT26_UPDATED)) != 0) {
            Log.i(TAG, String.format(Locale.US,
                    "TYPE_SBS decoded SVID=%d MT=%d week=%d tow=%.6f result=0x%02X | %s",
                    svid, type, week, tow, lastResult, lastStatus));
        } else if ((lastResult & FEED_ACCEPTED) == 0) {
            Log.w(TAG, String.format(Locale.US,
                    "TYPE_SBS decode rejected SVID=%d MT=%d status=%d result=0x%02X | %s",
                    svid, type, message.getStatus(), lastResult, lastStatus));
        }
    }

    @Override
    public synchronized void onGnssNavigationMessageStatusChanged(int status) {
        lastStatus = "android_sbas_nav_status=" + status + "," + buildSummary();
    }

    @NonNull
    public synchronized String getSummary() {
        return lastStatus;
    }

    synchronized void close() {
        if (cppClock != null) cppClock.close();
    }

    @NonNull
    private String buildSummary() {
        if (BuildConfig.CPP_CORE)
            return IonoSppNative.recordAndroidNavDiagnostic(GnssStatus.CONSTELLATION_SBAS,
                    cppStats, -1, 0, 0, 0, 0, 0, 0, clockValid);
        return String.format(Locale.US,
                "android_sbas=total=%d,accepted=%d,rejected=%d,ignored=%d,mt18=%d,mt26=%d,"
                        + "parity_rebuilt=%d,clock_unavailable=%d,length_rejected=%d,clock_valid=%d,"
                        + "last_svid=%d,last_type=%d,last_result=%d",
                total, accepted, rejected, ignored, mt18, mt26, parityRebuilt,
                clockUnavailable, lengthRejected, clockValid ? 1 : 0,
                lastSvid, lastType, lastResult);
    }

    @Override public void onGnssMeasurementsStatusChanged(int status) {}
    @Override public void onGnssStatusChanged(GnssStatus status) {}
    @Override public void onNmeaReceived(long timestampNanos, String nmea) {}
    @Override public void onListenerRegistration(String listenerName, boolean success) {}
}
