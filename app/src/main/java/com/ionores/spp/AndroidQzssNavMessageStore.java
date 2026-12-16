package com.ionores.spp;

import android.location.GnssMeasurementsEvent;
import android.location.GnssNavigationMessage;
import android.location.GnssStatus;
import android.os.Build;
import android.util.Log;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;
import androidx.annotation.RequiresApi;

import java.util.Arrays;
import java.util.Locale;
import java.util.concurrent.TimeUnit;

/**
 * Decodes Android QZSS L1 C/A LNAV messages.
 *
 * <p>QZSS LNAV deliberately has its own decoder instead of being labelled as GPS. The orbit
 * fields are GPS-like, but QZSS defines a two-hour ephemeris fit interval, a QZSS-specific
 * ephemeris status flag and signal-specific health bits.</p>
 */
@RequiresApi(Build.VERSION_CODES.N)
public final class AndroidQzssNavMessageStore implements MeasurementListener {
    private static final String TAG = "AndroidQzssNavStore";
    private static final int MIN_QZSS_SVID = 193;
    private static final int MAX_QZSS_SVID = 202;
    private static final int MAX_PENDING_ISSUES = 2;
    private static final int MESSAGE_BYTES = 40;

    private static final int SF1 = 1;
    private static final int SF2 = 2;
    private static final int SF3 = 4;
    private static final int COMPLETE_MASK = SF1 | SF2 | SF3;

    static final int FEED_ACCEPTED = 0x01;
    static final int FEED_EPH_UPDATED = 0x02;
    static final int FEED_ION_UPDATED = 0x04;
    static final int FEED_LAYOUT_STANDARD = 0x08;
    static final int FEED_LAYOUT_MTK_PARITY_FIRST = 0x10;

    private static final int TOW_INDEX = 30;
    private static final int TOW_LENGTH = 17;
    private static final int ALERT_INDEX = 47;
    private static final int DATA_ID_INDEX = 60;
    private static final int DATA_ID_LENGTH = 2;
    private static final int SV_ID_INDEX = 62;
    private static final int SV_ID_LENGTH = 6;

    private static final int WEEK_INDEX = 60;
    private static final int EPHEMERIS_STATUS_INDEX = 70;
    private static final int URA_INDEX = 72;
    private static final int HEALTH_INDEX = 76;
    private static final int IODC_MSB_INDEX = 82;
    private static final int L2P_FLAG_INDEX = 84;
    private static final int TGD_INDEX = 196;
    private static final int IODC_LSB_INDEX = 210;
    private static final int TOC_INDEX = 218;
    private static final int AF2_INDEX = 240;
    private static final int AF1_INDEX = 248;
    private static final int AF0_INDEX = 270;

    private static final int IODE_SF2_INDEX = 60;
    private static final int CRS_INDEX = 68;
    private static final int DELTA_N_INDEX = 90;
    private static final int M0_MSB_INDEX = 106;
    private static final int M0_LSB_INDEX = 120;
    private static final int CUC_INDEX = 150;
    private static final int E_MSB_INDEX = 166;
    private static final int E_LSB_INDEX = 180;
    private static final int CUS_INDEX = 210;
    private static final int SQRT_A_MSB_INDEX = 226;
    private static final int SQRT_A_LSB_INDEX = 240;
    private static final int TOE_INDEX = 270;

    private static final int CIC_INDEX = 60;
    private static final int OMG0_MSB_INDEX = 76;
    private static final int OMG0_LSB_INDEX = 90;
    private static final int CIS_INDEX = 120;
    private static final int I0_MSB_INDEX = 136;
    private static final int I0_LSB_INDEX = 150;
    private static final int CRC_INDEX = 180;
    private static final int OMG_MSB_INDEX = 196;
    private static final int OMG_LSB_INDEX = 210;
    private static final int OMGD_INDEX = 240;
    private static final int IODE_SF3_INDEX = 270;
    private static final int IDOT_INDEX = 278;

    private static final int IONO_SVID_WIDE_AREA = 56;
    private static final int IONO_A0_INDEX = 68;
    private static final int IONO_A1_INDEX = 76;
    private static final int IONO_A2_INDEX = 90;
    private static final int IONO_A3_INDEX = 98;
    private static final int IONO_B0_INDEX = 106;
    private static final int IONO_B1_INDEX = 120;
    private static final int IONO_B2_INDEX = 128;
    private static final int IONO_B3_INDEX = 136;

    private static final long GPS_EPOCH_UNIX_MS = TimeUnit.DAYS.toMillis(3657);
    private static final long GPS_WEEK_MS = TimeUnit.DAYS.toMillis(7);
    private static final int GPS_WEEK_CYCLE = 1024;

    private final IonoSppNative nativeLib;
    private final AndroidGpsNavMessageStore.LnavSession nativeSession;
    private final PartialEphemeris[][] pending =
            new PartialEphemeris[MAX_QZSS_SVID - MIN_QZSS_SVID + 1][256];
    private final String[] publishedKey = new String[MAX_QZSS_SVID - MIN_QZSS_SVID + 1];
    private final boolean[] published = new boolean[MAX_QZSS_SVID - MIN_QZSS_SVID + 1];
    private final long[] subframes = new long[6];
    private long total;
    private long accepted;
    private long rejected;
    private long statusUnknown;
    private long statusPassed;
    private long statusRebuilt;
    private long layoutStandard;
    private long layoutMtk;
    private long metadataMismatch;
    private long alertReject;
    private long issueTransitions;
    private long pendingEvictions;
    private long duplicates;
    private long complete;
    private long sanityReject;
    private long nativeOk;
    private long nativeFail;
    private long ionUpdates;
    private long ionDuplicates;
    private Integer lastIonHash;
    private long sequence;
    private int lastResult;
    private volatile String lastStatus = "android_qzss_nav=idle";

    public AndroidQzssNavMessageStore(@NonNull IonoSppNative nativeLib) {
        this(nativeLib, null);
    }

    AndroidQzssNavMessageStore(@NonNull IonoSppNative nativeLib,
                               @Nullable AndroidGpsNavMessageStore.LnavSession nativeSession) {
        this.nativeLib = nativeLib;
        this.nativeSession = nativeSession;
    }

    void close() { if (nativeSession != null) nativeSession.close(); }

    @Override
    public void onGnssNavigationMessageReceived(GnssNavigationMessage message) {
        if (message != null && nativeSession == null) GnssTimeContext.ensureLiveWeekAnchor();
        if (message == null || message.getType() != GnssNavigationMessage.TYPE_QZS_L1CA) return;
        if (nativeSession != null) IonoSppNative.ensureLnavLiveAnchor(System.currentTimeMillis());
        lastResult = processQzssL1CaForReplay(message.getSvid(), message.getStatus(),
                message.getMessageId(), message.getSubmessageId(), message.getData());
        if (nativeSession == null) lastStatus = buildSummary();
    }

    /** Package-visible deterministic replay entry. */
    int processQzssL1CaForReplay(int svid, int status, int messageId,
                                int metadataSubframe, @Nullable byte[] rawData) {
        if (nativeSession != null) return nativeSession.feed(svid, status, metadataSubframe, rawData);
        total++;
        svid=GnssSignalRegistry.normalizeQzssLnavSvid(svid);
        if (status == GnssNavigationMessage.STATUS_PARITY_PASSED) statusPassed++;
        else if (status == GnssNavigationMessage.STATUS_PARITY_REBUILT) statusRebuilt++;
        else {
            statusUnknown++;
            rejected++;
            return 0;
        }
        if (svid < MIN_QZSS_SVID || svid > MAX_QZSS_SVID || rawData == null
                || rawData.length != MESSAGE_BYTES) {
            rejected++;
            return 0;
        }
        AndroidGpsNavMessageStore.NormalizedLnav normalized =
                AndroidGpsNavMessageStore.normalizeL1Ca(rawData);
        if (normalized == null) {
            rejected++;
            return 0;
        }
        int result = FEED_ACCEPTED;
        accepted++;
        if (normalized.layout == AndroidGpsNavMessageStore.LnavLayout.STANDARD) {
            layoutStandard++;
            result |= FEED_LAYOUT_STANDARD;
        } else {
            layoutMtk++;
            result |= FEED_LAYOUT_MTK_PARITY_FIRST;
        }
        int subframe = normalized.subframe;
        if (metadataSubframe >= 1 && metadataSubframe <= 5
                && metadataSubframe != subframe) metadataMismatch++;
        subframes[subframe]++;
        if (bits(normalized.data, ALERT_INDEX, 1) != 0) {
            alertReject++;
            return result;
        }
        if (subframe <= 3) {
            PartialEphemeris eph = updateEphemeris(svid, subframe, normalized.data);
            if (eph.isComplete()) {
                if (!eph.isSane()) {
                    sanityReject++;
                    return result;
                }
                String key = eph.key();
                int index = svid - MIN_QZSS_SVID;
                if (key.equals(publishedKey[index])) {
                    duplicates++;
                    return result;
                }
                complete++;
                int ok = feedNative(eph);
                if (ok != 0) {
                    nativeOk++;
                    published[index] = true;
                    publishedKey[index] = key;
                    result |= FEED_EPH_UPDATED;
                } else {
                    nativeFail++;
                }
                Log.i(TAG, String.format(Locale.US,
                        "Decoded QZSS L1 C/A ephemeris J%02d iode=%d iodc=%d week=%d toe=%.0f health=0x%02X nativeOk=%d",
                        svid - 192, eph.iodeSf2, eph.iodc, eph.week, eph.toes,
                        eph.healthRaw, ok));
            }
        } else if ((subframe == 4 || subframe == 5)
                && bits(normalized.data, DATA_ID_INDEX, DATA_ID_LENGTH) == 3
                && bits(normalized.data, SV_ID_INDEX, SV_ID_LENGTH) == IONO_SVID_WIDE_AREA) {
            int ionResult = decodeWideAreaIonosphere(normalized.data,svid);
            if (ionResult > 0) {
                result |= FEED_ION_UPDATED;
                ionUpdates++;
            } else if (ionResult < 0) {
                ionDuplicates++;
            }
        }
        return result;
    }

    @NonNull
    private PartialEphemeris updateEphemeris(int svid, int subframe, byte[] data) {
        int issue = subframe == 1
                ? ((bits(data, IODC_MSB_INDEX, 2) << 8) | bits(data, IODC_LSB_INDEX, 8))
                : bits(data, subframe == 2 ? IODE_SF2_INDEX : IODE_SF3_INDEX, 8);
        int iode = issue & 0xFF;
        int satIndex = svid - MIN_QZSS_SVID;
        PartialEphemeris eph = pending[satIndex][iode];
        if (eph == null) {
            if (pendingCount(satIndex) > 0) issueTransitions++;
            prune(satIndex);
            eph = new PartialEphemeris(svid);
            pending[satIndex][iode] = eph;
        }
        eph.lastSeen = ++sequence;
        if (subframe == 1) decodeSubframe1(eph, data);
        else if (subframe == 2) decodeSubframe2(eph, data);
        else decodeSubframe3(eph, data);
        return eph;
    }

    private static void decodeSubframe1(PartialEphemeris eph, byte[] data) {
        eph.ttr = (bits(data, TOW_INDEX, TOW_LENGTH) * 6.0 + 604794.0) % 604800.0;
        eph.week = resolveGpsWeek(bits(data, WEEK_INDEX, 10));
        eph.ephemerisStatus = bits(data, EPHEMERIS_STATUS_INDEX, 1);
        eph.sva = bits(data, URA_INDEX, 4);
        eph.healthRaw = bits(data, HEALTH_INDEX, 6);
        eph.iodc = (bits(data, IODC_MSB_INDEX, 2) << 8)
                | bits(data, IODC_LSB_INDEX, 8);
        eph.l2pFlag = bits(data, L2P_FLAG_INDEX, 1);
        int tgdRaw = signed(bits(data, TGD_INDEX, 8), 8);
        eph.tgd = tgdRaw == -128 ? Double.NaN : tgdRaw * Math.scalb(1.0, -31);
        eph.toc = bits(data, TOC_INDEX, 16) * 16.0;
        eph.f2 = signed(bits(data, AF2_INDEX, 8), 8) * Math.scalb(1.0, -55);
        eph.f1 = signed(bits(data, AF1_INDEX, 16), 16) * Math.scalb(1.0, -43);
        eph.f0 = signed(bits(data, AF0_INDEX, 22), 22) * Math.scalb(1.0, -31);
        eph.mask |= SF1;
    }

    private static void decodeSubframe2(PartialEphemeris eph, byte[] data) {
        eph.iodeSf2 = bits(data, IODE_SF2_INDEX, 8);
        eph.crs = signed(bits(data, CRS_INDEX, 16), 16) * Math.scalb(1.0, -5);
        eph.deln = signed(bits(data, DELTA_N_INDEX, 16), 16)
                * Math.scalb(1.0, -43) * Math.PI;
        eph.m0 = signed32(join8And24(data, M0_MSB_INDEX, M0_LSB_INDEX))
                * Math.scalb(1.0, -31) * Math.PI;
        eph.cuc = signed(bits(data, CUC_INDEX, 16), 16) * Math.scalb(1.0, -29);
        eph.e = join8And24(data, E_MSB_INDEX, E_LSB_INDEX) * Math.scalb(1.0, -33);
        eph.cus = signed(bits(data, CUS_INDEX, 16), 16) * Math.scalb(1.0, -29);
        double sqrtA = join8And24(data, SQRT_A_MSB_INDEX, SQRT_A_LSB_INDEX)
                * Math.scalb(1.0, -19);
        eph.a = sqrtA * sqrtA;
        eph.toes = bits(data, TOE_INDEX, 16) * 16.0;
        eph.mask |= SF2;
    }

    private static void decodeSubframe3(PartialEphemeris eph, byte[] data) {
        eph.cic = signed(bits(data, CIC_INDEX, 16), 16) * Math.scalb(1.0, -29);
        eph.omg0 = signed32(join8And24(data, OMG0_MSB_INDEX, OMG0_LSB_INDEX))
                * Math.scalb(1.0, -31) * Math.PI;
        eph.cis = signed(bits(data, CIS_INDEX, 16), 16) * Math.scalb(1.0, -29);
        eph.i0 = signed32(join8And24(data, I0_MSB_INDEX, I0_LSB_INDEX))
                * Math.scalb(1.0, -31) * Math.PI;
        eph.crc = signed(bits(data, CRC_INDEX, 16), 16) * Math.scalb(1.0, -5);
        eph.omg = signed32(join8And24(data, OMG_MSB_INDEX, OMG_LSB_INDEX))
                * Math.scalb(1.0, -31) * Math.PI;
        eph.omgd = signed(bits(data, OMGD_INDEX, 24), 24)
                * Math.scalb(1.0, -43) * Math.PI;
        eph.iodeSf3 = bits(data, IODE_SF3_INDEX, 8);
        eph.idot = signed(bits(data, IDOT_INDEX, 14), 14)
                * Math.scalb(1.0, -43) * Math.PI;
        eph.mask |= SF3;
    }

    private int decodeWideAreaIonosphere(byte[] data,int svid) {
        int hash = Arrays.hashCode(data);
        if (lastIonHash != null && lastIonHash == hash) return -1;
        double a0 = signed(bits(data, IONO_A0_INDEX, 8), 8) * Math.scalb(1.0, -30);
        double a1 = signed(bits(data, IONO_A1_INDEX, 8), 8) * Math.scalb(1.0, -27);
        double a2 = signed(bits(data, IONO_A2_INDEX, 8), 8) * Math.scalb(1.0, -24);
        double a3 = signed(bits(data, IONO_A3_INDEX, 8), 8) * Math.scalb(1.0, -24);
        double b0 = signed(bits(data, IONO_B0_INDEX, 8), 8) * Math.scalb(1.0, 11);
        double b1 = signed(bits(data, IONO_B1_INDEX, 8), 8) * Math.scalb(1.0, 14);
        double b2 = signed(bits(data, IONO_B2_INDEX, 8), 8) * Math.scalb(1.0, 16);
        double b3 = signed(bits(data, IONO_B3_INDEX, 8), 8) * Math.scalb(1.0, 16);
        double tow=(bits(data,TOW_INDEX,TOW_LENGTH)*6.0+604794.0)%604800.0;
        int week=GnssTimeContext.navigationWeekForTow(tow);
        int ok=week<0?0:nativeLib.feedLnavIonosphere(4,svid,2,week,tow,
                new double[]{a0,a1,a2,a3,b0,b1,b2,b3});
        if (ok != 0) lastIonHash = hash;
        return ok;
    }

    private int feedNative(PartialEphemeris eph) {
        return nativeLib.feedQzssL1CaEphemeris(
                eph.svid, eph.week, eph.iodeSf2, eph.iodc, eph.sva, eph.healthRaw,
                eph.ephemerisStatus, eph.l2pFlag, eph.toes, eph.toc, eph.ttr,
                eph.a, eph.e, eph.i0, eph.omg0, eph.omg, eph.m0, eph.deln,
                eph.omgd, eph.idot, eph.crc, eph.crs, eph.cuc, eph.cus,
                eph.cic, eph.cis, eph.f0, eph.f1, eph.f2, eph.tgd, 2.0);
    }

    private int pendingCount(int satIndex) {
        int count = 0;
        for (PartialEphemeris eph : pending[satIndex]) if (eph != null) count++;
        return count;
    }

    private void prune(int satIndex) {
        if (pendingCount(satIndex) < MAX_PENDING_ISSUES) return;
        int oldest = -1;
        long oldestSequence = Long.MAX_VALUE;
        for (int i = 0; i < pending[satIndex].length; i++) {
            PartialEphemeris eph = pending[satIndex][i];
            if (eph != null && eph.lastSeen < oldestSequence) {
                oldest = i;
                oldestSequence = eph.lastSeen;
            }
        }
        if (oldest >= 0) {
            pending[satIndex][oldest] = null;
            pendingEvictions++;
        }
    }

    @NonNull
    public String getSummary() {
        return nativeSession == null ? buildSummary() : nativeSession.summary();
    }

    @NonNull
    private String buildSummary() {
        int completeSatellites = 0;
        int partialSatellites = 0;
        for (int s = 0; s < published.length; s++) {
            if (published[s]) completeSatellites++;
            boolean partial = false;
            for (PartialEphemeris eph : pending[s]) {
                if (eph != null && eph.mask != 0 && !eph.isComplete()) partial = true;
            }
            if (!published[s] && partial) partialSatellites++;
        }
        return String.format(Locale.US,
                "android_qzss_nav=total=%d,accepted=%d,rejected=%d,status_unknown=%d,status_passed=%d,status_rebuilt=%d,"
                        + "layout_standard=%d,layout_mtk_parity_first=%d,metadata_mismatch=%d,alert_reject=%d,"
                        + "sf1=%d,sf2=%d,sf3=%d,sf4=%d,sf5=%d,issue_transitions=%d,pending_evictions=%d,"
                        + "complete_satellites=%d,partial_satellites=%d,complete=%d,duplicates=%d,sanity_reject=%d,"
                        + "native_ok=%d,native_fail=%d,iono_updates=%d,iono_duplicates=%d,last_result=%d",
                total, accepted, rejected, statusUnknown, statusPassed, statusRebuilt,
                layoutStandard, layoutMtk, metadataMismatch, alertReject,
                subframes[1], subframes[2], subframes[3], subframes[4], subframes[5],
                issueTransitions, pendingEvictions, completeSatellites, partialSatellites,
                complete, duplicates, sanityReject, nativeOk, nativeFail,
                ionUpdates, ionDuplicates, lastResult);
    }

    @Override
    public void onGnssNavigationMessageStatusChanged(int status) {
        lastStatus = "android_qzss_nav_status=" + status + "," + buildSummary();
    }

    private static int bits(byte[] data, int index, int length) {
        return AndroidGpsNavMessageStore.extractBits(index, length, data);
    }

    private static int signed(int value, int length) {
        int shift = 32 - length;
        return value << shift >> shift;
    }

    private static long signed32(long value) {
        return (int) value;
    }

    private static long join8And24(byte[] data, int msbIndex, int lsbIndex) {
        return ((long) bits(data, msbIndex, 8) << 24) | (long) bits(data, lsbIndex, 24);
    }

    private static int resolveGpsWeek(int truncatedWeek) {
        return GnssTimeContext.resolveTruncatedWeek(truncatedWeek,10);
    }

    private static final class PartialEphemeris {
        final int svid;
        int mask;
        int week;
        int iodeSf2 = -1;
        int iodeSf3 = -1;
        int iodc = -1;
        int sva;
        int healthRaw;
        int ephemerisStatus;
        int l2pFlag;
        long lastSeen;
        double toes, toc, ttr, a, e, i0, omg0, omg, m0, deln, omgd, idot;
        double crc, crs, cuc, cus, cic, cis, f0, f1, f2, tgd;

        PartialEphemeris(int svid) {
            this.svid = svid;
        }

        boolean isComplete() {
            return (mask & COMPLETE_MASK) == COMPLETE_MASK
                    && iodeSf2 >= 0 && iodeSf3 >= 0 && iodc >= 0
                    && iodeSf2 == iodeSf3 && iodeSf2 == (iodc & 0xFF)
                    && week > 0 && a > 0.0;
        }

        boolean isSane() {
            return isComplete() && sva < 15
                    && toes >= 0.0 && toes < 604800.0
                    && toc >= 0.0 && toc < 604800.0
                    && ttr >= 0.0 && ttr < 604800.0
                    && a >= 3.5E7 && a <= 4.5E7
                    && e >= 0.0 && e < 0.2;
        }

        String key() {
            return week+":"+iodc+":"+iodeSf2+":"+toes+":"+healthRaw+":"+sva+":"+ephemerisStatus+":"+l2pFlag+":"+tgd+":"+toc+":"+f0+":"+f1+":"+f2;
        }
    }

    @Override public void onGnssMeasurementsReceived(GnssMeasurementsEvent event) {}
    @Override public void onGnssMeasurementsStatusChanged(int status) {}
    @Override public void onGnssStatusChanged(GnssStatus status) {}
    @Override public void onNmeaReceived(long timestampNanos, String nmea) {}
    @Override public void onListenerRegistration(String listenerName, boolean success) {}
}
