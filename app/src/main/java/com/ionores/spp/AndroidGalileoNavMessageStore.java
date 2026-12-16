package com.ionores.spp;

import android.location.GnssMeasurementsEvent;
import android.location.GnssNavigationMessage;
import android.location.GnssStatus;
import android.os.SystemClock;
import android.util.Log;

import androidx.annotation.NonNull;

import java.util.Locale;

/** Receives Android Galileo navigation messages and forwards I/NAV to native. */
public final class AndroidGalileoNavMessageStore implements MeasurementListener {

    private static final String TAG = "AndroidGalNavStore";

    private static final int FEED_ACCEPTED = 0x01;
    private static final int FEED_EPH_UPDATED = 0x02;
    private static final int FEED_ION_UPDATED = 0x04;
    private static final int FEED_LAYOUT_240 = 0x08;

    private final IonoSppNative nativeLib;
    private final long[] cppStats = BuildConfig.CPP_CORE ? new long[9] : null;
    private long totalMessages;
    private long inavMessages;
    private long fnavMessages;
    private long rejectedMessages;
    private long acceptedMessages;
    private long layout240Messages;
    private long ephemerisUpdates;
    private long ionosphereUpdates;
    private int lastFeedResult;
    private volatile String lastStatus = "android_gal_nav=idle";

    public AndroidGalileoNavMessageStore(@NonNull IonoSppNative nativeLib) {
        this.nativeLib = nativeLib;
    }

    @Override
    public void onGnssNavigationMessageReceived(GnssNavigationMessage message) {
        if (message == null) return;
        int type = message.getType();
        if (type != GnssNavigationMessage.TYPE_GAL_I
                && type != GnssNavigationMessage.TYPE_GAL_F) {
            return;
        }
        if (BuildConfig.CPP_CORE) {
            byte[] payload = message.getData();
            int svid = message.getSvid();
            int submessage = message.getSubmessageId();
            boolean inav = type == GnssNavigationMessage.TYPE_GAL_I;
            boolean valid = !inav || IonoSppNative.validAndroidNavEnvelope(GnssStatus.CONSTELLATION_GALILEO,
                    svid, submessage, payload == null ? -1 : payload.length);
            int result = !valid ? 0 : inav
                    ? nativeLib.feedGalileoINavMessage(svid, message.getStatus(), message.getMessageId(),
                            submessage, payload, SystemClock.elapsedRealtimeNanos())
                    : nativeLib.feedGalileoFNavMessage(svid, message.getStatus(), message.getMessageId(),
                            submessage, payload, SystemClock.elapsedRealtimeNanos());
            lastStatus = IonoSppNative.recordAndroidNavDiagnostic(GnssStatus.CONSTELLATION_GALILEO,
                    cppStats, valid ? 0 : 1, inav ? 0 : 1, result, svid, submessage, 0, 0, false);
            if (inav && (!valid || (result & FEED_ACCEPTED) == 0)) Log.w(TAG, lastStatus);
            else if (inav && (result & (FEED_EPH_UPDATED | FEED_ION_UPDATED)) != 0) Log.i(TAG, lastStatus);
            return;
        }
        totalMessages++;
        if (type == GnssNavigationMessage.TYPE_GAL_F) {
            fnavMessages++;
            byte[] payload = message.getData();
            lastFeedResult = nativeLib.feedGalileoFNavMessage(message.getSvid(), message.getStatus(),
                    message.getMessageId(), message.getSubmessageId(), payload, SystemClock.elapsedRealtimeNanos());
            if ((lastFeedResult & FEED_ACCEPTED) != 0) acceptedMessages++; else rejectedMessages++;
            if ((lastFeedResult & FEED_EPH_UPDATED) != 0) ephemerisUpdates++;
            if ((lastFeedResult & FEED_ION_UPDATED) != 0) ionosphereUpdates++;
            lastStatus = buildSummary();
            return;
        }

        inavMessages++;
        byte[] data = message.getData();
        int svid = message.getSvid();
        boolean invalid = svid < 1 || svid > 36 || data == null || data.length < 29;
        if (invalid) {
            rejectedMessages++;
            lastStatus = buildSummary();
            Log.w(TAG, String.format(Locale.US,
                    "Galileo I/NAV input rejected E%02d messageId=%d submessageId=%d dataLen=%d status=%d | %s",
                    svid, message.getMessageId(), message.getSubmessageId(),
                    data == null ? -1 : data.length, message.getStatus(), lastStatus));
            return;
        }
        lastFeedResult = nativeLib.feedGalileoINavMessage(
                svid, message.getStatus(), message.getMessageId(), message.getSubmessageId(),
                data, SystemClock.elapsedRealtimeNanos());
        if ((lastFeedResult & FEED_ACCEPTED) != 0) acceptedMessages++;
        else rejectedMessages++;
        if ((lastFeedResult & FEED_LAYOUT_240) != 0) layout240Messages++;
        if ((lastFeedResult & FEED_EPH_UPDATED) != 0) ephemerisUpdates++;
        if ((lastFeedResult & FEED_ION_UPDATED) != 0) ionosphereUpdates++;
        lastStatus = buildSummary();
        if ((lastFeedResult & FEED_EPH_UPDATED) != 0) {
            Log.i(TAG, String.format(Locale.US,
                    "Decoded Galileo I/NAV ephemeris E%02d messageId=%d submessageId=%d result=0x%02X | %s",
                    svid, message.getMessageId(), message.getSubmessageId(),
                    lastFeedResult, lastStatus));
        }
        if ((lastFeedResult & FEED_ION_UPDATED) != 0) {
            Log.i(TAG, String.format(Locale.US,
                    "Decoded Galileo NeQuick parameters E%02d messageId=%d submessageId=%d result=0x%02X | %s",
                    svid, message.getMessageId(), message.getSubmessageId(),
                    lastFeedResult, lastStatus));
        }
        if ((lastFeedResult & FEED_ACCEPTED) == 0) {
            Log.w(TAG, String.format(Locale.US,
                    "Galileo I/NAV decode rejected E%02d messageId=%d submessageId=%d dataLen=%d status=%d result=0x%02X | %s",
                    svid, message.getMessageId(), message.getSubmessageId(), data.length,
                    message.getStatus(), lastFeedResult, lastStatus));
        }
    }

    @Override
    public void onGnssNavigationMessageStatusChanged(int status) {
        lastStatus = "android_gal_nav_status=" + status + "," + buildSummary();
    }

    @NonNull
    public String getSummary() {
        return lastStatus;
    }

    @NonNull
    private String buildSummary() {
        if (BuildConfig.CPP_CORE)
            return IonoSppNative.recordAndroidNavDiagnostic(GnssStatus.CONSTELLATION_GALILEO,
                    cppStats, -1, 0, 0, 0, 0, 0, 0, false);
        return String.format(Locale.US,
                "android_gal_nav=total=%d,inav=%d,fnav=%d,accepted=%d,rejected=%d,layout240=%d,eph_updates=%d,iono_updates=%d,last_result=%d",
                totalMessages, inavMessages, fnavMessages, acceptedMessages,
                rejectedMessages, layout240Messages, ephemerisUpdates,
                ionosphereUpdates, lastFeedResult);
    }

    @Override
    public void onGnssMeasurementsReceived(GnssMeasurementsEvent event) {}

    @Override
    public void onGnssMeasurementsStatusChanged(int status) {}

    @Override
    public void onGnssStatusChanged(GnssStatus status) {}

    @Override
    public void onNmeaReceived(long timestampNanos, String nmea) {}

    @Override
    public void onListenerRegistration(String listenerName, boolean success) {}
}
