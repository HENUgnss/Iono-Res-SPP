package com.ionores.spp;

import android.location.GnssMeasurementsEvent;
import android.location.GnssNavigationMessage;
import android.location.GnssStatus;
import android.os.SystemClock;
import android.os.Build;
import android.util.Log;

import androidx.annotation.NonNull;

import java.util.Locale;

/** Receives Android BeiDou D1/D2/CNAV1/CNAV2 messages and forwards them to native. */
public final class AndroidBeiDouNavMessageStore implements MeasurementListener {

    private static final String TAG = "AndroidBdsNavStore";
    private static final int FEED_ACCEPTED = 0x01;
    private static final int FEED_EPH_UPDATED = 0x02;
    private static final int FEED_ION_UPDATED = 0x04;
    private static final int FEED_D1 = 0x08;
    private static final int FEED_D2 = 0x10;
    private static final int FEED_CNAV1 = 0x20;
    private static final int FEED_CNAV2 = 0x40;

    private final IonoSppNative nativeLib;
    private final long[] cppStats = BuildConfig.CPP_CORE ? new long[13] : null;
    private long totalMessages;
    private long d1Messages;
    private long d2Messages;
    private long cnav1Messages;
    private long cnav2Messages;
    private long acceptedMessages;
    private long rejectedMessages;
    private long ephemerisUpdates;
    private long ionosphereUpdates;
    private long payloadD1Messages;
    private long payloadD2Messages;
    private long d2ReportedAsD1Messages;
    private int lastFeedResult;
    private volatile String lastStatus = "android_bds_nav=idle";

    public AndroidBeiDouNavMessageStore(@NonNull IonoSppNative nativeLib) {
        this.nativeLib = nativeLib;
    }

    @Override
    public void onGnssNavigationMessageReceived(GnssNavigationMessage message) {
        if (message == null) return;
        int type = message.getType();
        if (type != GnssNavigationMessage.TYPE_BDS_D1
                && type != GnssNavigationMessage.TYPE_BDS_D2
                && type != GnssNavigationMessage.TYPE_BDS_CNAV1
                && type != GnssNavigationMessage.TYPE_BDS_CNAV2) return;

        if (BuildConfig.CPP_CORE) {
            int svid = message.getSvid();
            int submessage = message.getSubmessageId();
            int result = IonoSppNative.feedBeiDouAndroidMessage(svid, type, message.getStatus(),
                    message.getMessageId(), submessage, message.getData(),
                    SystemClock.elapsedRealtimeNanos(), Build.MANUFACTURER, Build.MODEL);
            lastStatus = IonoSppNative.recordAndroidNavDiagnostic(GnssStatus.CONSTELLATION_BEIDOU,
                    cppStats, result < 0 ? 1 : 0, type, result, svid, submessage, 0, 0, false);
            if (result < 0 || (result & FEED_ACCEPTED) == 0) Log.w(TAG, lastStatus);
            else if ((result & (FEED_EPH_UPDATED | FEED_ION_UPDATED)) != 0) Log.i(TAG, lastStatus);
            return;
        }

        totalMessages++;
        if (type == GnssNavigationMessage.TYPE_BDS_D1) d1Messages++;
        else if (type == GnssNavigationMessage.TYPE_BDS_D2) d2Messages++;
        else if (type == GnssNavigationMessage.TYPE_BDS_CNAV1) cnav1Messages++;
        else cnav2Messages++;
        byte[] data = message.getData();
        int svid = message.getSvid();
        boolean malformed = svid < 1 || svid > 63 || data == null ||
                        data.length != expectedLength(type, message.getSubmessageId());
        if (malformed) {
            rejectedMessages++;
            lastStatus = buildSummary();
            Log.w(TAG, String.format(Locale.US,
                    "BeiDou input rejected C%02d type=%d messageId=%d submessageId=%d dataLen=%d status=%d | %s",
                    svid, type, message.getMessageId(), message.getSubmessageId(),
                    data == null ? -1 : data.length, message.getStatus(), lastStatus));
            return;
        }

        if ((type == GnssNavigationMessage.TYPE_BDS_D1 || type == GnssNavigationMessage.TYPE_BDS_D2)
                && GnssDeviceProfile.mtkBdsD1Mislabel(Build.MANUFACTURER,Build.MODEL)) {
            lastFeedResult=nativeLib.feedBeiDouLegacyMtkCompatMessage(svid,type,message.getStatus(),
                    message.getMessageId(),message.getSubmessageId(),data,SystemClock.elapsedRealtimeNanos());
        } else {
            lastFeedResult = nativeLib.feedBeiDouNavMessage(
                    svid, type, message.getStatus(), message.getMessageId(),
                    message.getSubmessageId(), data, SystemClock.elapsedRealtimeNanos());
        }
        if ((lastFeedResult & FEED_ACCEPTED) != 0) acceptedMessages++;
        else rejectedMessages++;
        if ((lastFeedResult & FEED_EPH_UPDATED) != 0) ephemerisUpdates++;
        if ((lastFeedResult & FEED_ION_UPDATED) != 0) ionosphereUpdates++;
        if ((lastFeedResult & FEED_D1) != 0) payloadD1Messages++;
        if ((lastFeedResult & FEED_D2) != 0) payloadD2Messages++;
        if (type == GnssNavigationMessage.TYPE_BDS_D2
                && (lastFeedResult & FEED_D1) != 0) d2ReportedAsD1Messages++;
        lastStatus = buildSummary();

        String decodedType = decodedTypeName(type, lastFeedResult);

        if ((lastFeedResult & FEED_EPH_UPDATED) != 0) {
            Log.i(TAG, String.format(Locale.US,
                    "Decoded BeiDou ephemeris C%02d type=%s messageId=%d submessageId=%d result=0x%02X | %s",
                    svid, decodedType,
                    message.getMessageId(), message.getSubmessageId(), lastFeedResult, lastStatus));
        }
        if ((lastFeedResult & FEED_ION_UPDATED) != 0) {
            Log.i(TAG, String.format(Locale.US,
                    "Decoded BeiDou ionosphere/BDGIM parameters C%02d type=%s result=0x%02X | %s",
                    svid, decodedType,
                    lastFeedResult, lastStatus));
        }
        if ((lastFeedResult & FEED_ACCEPTED) == 0) {
            Log.w(TAG, String.format(Locale.US,
                    "BeiDou decode rejected C%02d type=%d messageId=%d submessageId=%d status=%d result=0x%02X | %s",
                    svid, type, message.getMessageId(), message.getSubmessageId(),
                    message.getStatus(), lastFeedResult, lastStatus));
        }
    }

    @Override
    public void onGnssNavigationMessageStatusChanged(int status) {
        lastStatus = "android_bds_nav_status=" + status + "," + buildSummary();
    }

    @NonNull
    public String getSummary() {
        return lastStatus;
    }

    @NonNull
    private String buildSummary() {
        if (BuildConfig.CPP_CORE)
            return IonoSppNative.recordAndroidNavDiagnostic(GnssStatus.CONSTELLATION_BEIDOU,
                    cppStats, -1, 0, 0, 0, 0, 0, 0, false);
        return String.format(Locale.US,
                "android_bds_nav=total=%d,d1=%d,d2=%d,cnav1=%d,cnav2=%d,accepted=%d,rejected=%d,eph_updates=%d,iono_updates=%d,payload_d1=%d,payload_d2=%d,d2_as_d1=%d,last_result=%d",
                totalMessages, d1Messages, d2Messages, cnav1Messages, cnav2Messages, acceptedMessages,
                rejectedMessages, ephemerisUpdates, ionosphereUpdates, payloadD1Messages,
                payloadD2Messages, d2ReportedAsD1Messages, lastFeedResult);
    }

    private static int expectedLength(int type, int submessageId) {
        if (type == GnssNavigationMessage.TYPE_BDS_D1
                || type == GnssNavigationMessage.TYPE_BDS_D2) return 40;
        if (type == GnssNavigationMessage.TYPE_BDS_CNAV2) return 36;
        if (type == GnssNavigationMessage.TYPE_BDS_CNAV1) {
            if (submessageId == 1) return 2;
            if (submessageId == 2) return 75;
            if (submessageId == 3) return 33;
        }
        return -1;
    }

    @NonNull
    private static String typeName(int type) {
        if (type == GnssNavigationMessage.TYPE_BDS_D1) return "D1";
        if (type == GnssNavigationMessage.TYPE_BDS_D2) return "D2";
        if (type == GnssNavigationMessage.TYPE_BDS_CNAV1) return "CNAV1";
        if (type == GnssNavigationMessage.TYPE_BDS_CNAV2) return "CNAV2";
        return Integer.toString(type);
    }

    @NonNull
    private static String decodedTypeName(int reportedType, int feedResult) {
        if (reportedType == GnssNavigationMessage.TYPE_BDS_D2
                && (feedResult & FEED_D1) != 0) return "D2->D1(payload)";
        return typeName(reportedType);
    }

    @Override public void onGnssMeasurementsReceived(GnssMeasurementsEvent event) {}
    @Override public void onGnssMeasurementsStatusChanged(int status) {}
    @Override public void onGnssStatusChanged(GnssStatus status) {}
    @Override public void onNmeaReceived(long timestampNanos, String nmea) {}
    @Override public void onListenerRegistration(String listenerName, boolean success) {}
}
