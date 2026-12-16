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

@RequiresApi(Build.VERSION_CODES.N)
public class AndroidGpsNavMessageStore implements MeasurementListener {
    private static final String TAG = "AndroidGpsNavStore";
    private static final int GPS_MAX_PRN = 32;
    private static final int L1_CA_MESSAGE_LENGTH_BYTES = 40;

    private static final int WORD_SIZE_BITS = 30;
    private static final int WORD_PADDING_BITS = 2;
    private static final int BYTE_AS_BITS = 8;
    private static final int WORD_COUNT = 10;
    private static final int GPS_PREAMBLE = 0x8B;
    private static final int PREAMBLE_INDEX = 0;
    private static final int PREAMBLE_LENGTH = 8;
    private static final int HOW_SUBFRAME_INDEX = 49;
    private static final int HOW_SUBFRAME_LENGTH = 3;
    private static final int MAX_PENDING_ISSUES_PER_PRN = 2;
    private static final long INTEGER_RANGE = 0xFFFFFFFFL;
    private static final int GPS_CYCLE_WEEKS = 1024;
    private static final long GPS_EPOCH_AS_UNIX_EPOCH_MS = TimeUnit.DAYS.toMillis(3657);
    private static final long GPS_CYCLE_MS = TimeUnit.DAYS.toMillis(7168);

    private static final int SUBFRAME_1 = 1;
    private static final int SUBFRAME_2 = 2;
    private static final int SUBFRAME_3 = 4;
    private static final int REQUIRED_EPH_MASK = SUBFRAME_1 | SUBFRAME_2 | SUBFRAME_3;

    static final int FEED_ACCEPTED = 0x01;
    static final int FEED_EPH_UPDATED = 0x02;
    static final int FEED_IONO_UPDATED = 0x04;
    static final int FEED_LAYOUT_STANDARD = 0x08;
    static final int FEED_LAYOUT_MTK_PARITY_FIRST = 0x10;

    private static final int IODC1_INDEX = 82;
    private static final int IODC1_LENGTH = 2;
    private static final int IODC2_INDEX = 210;
    private static final int IODC2_LENGTH = 8;
    private static final int WEEK_INDEX = 60;
    private static final int WEEK_LENGTH = 10;
    private static final int L2_CODE_INDEX = 70;
    private static final int L2_CODE_LENGTH = 2;
    private static final int URA_INDEX = 72;
    private static final int URA_LENGTH = 4;
    private static final int SV_HEALTH_INDEX = 76;
    private static final int SV_HEALTH_LENGTH = 6;
    private static final int TGD_INDEX = 196;
    private static final int TGD_LENGTH = 8;
    private static final int TOC_INDEX = 218;
    private static final int TOC_LENGTH = 16;
    private static final int AF2_INDEX = 240;
    private static final int AF2_LENGTH = 8;
    private static final int AF1_INDEX = 248;
    private static final int AF1_LENGTH = 16;
    private static final int AF0_INDEX = 270;
    private static final int AF0_LENGTH = 22;
    private static final int IODE1_INDEX = 60;
    private static final int IODE_LENGTH = 8;
    private static final int CRS_INDEX = 68;
    private static final int CRS_LENGTH = 16;
    private static final int DELTA_N_INDEX = 90;
    private static final int DELTA_N_LENGTH = 16;
    private static final int M0_INDEX8 = 106;
    private static final int M0_INDEX24 = 120;
    private static final int CUC_INDEX = 150;
    private static final int CUC_LENGTH = 16;
    private static final int E_INDEX8 = 166;
    private static final int E_INDEX24 = 180;
    private static final int CUS_INDEX = 210;
    private static final int CUS_LENGTH = 16;
    private static final int A_INDEX8 = 226;
    private static final int A_INDEX24 = 240;
    private static final int TOE_INDEX = 270;
    private static final int TOE_LENGTH = 16;
    private static final int IODE2_INDEX = 270;
    private static final int CIC_INDEX = 60;
    private static final int CIC_LENGTH = 16;
    private static final int O0_INDEX8 = 76;
    private static final int O0_INDEX24 = 90;
    private static final int O_INDEX8 = 196;
    private static final int O_INDEX24 = 210;
    private static final int ODOT_INDEX = 240;
    private static final int ODOT_LENGTH = 24;
    private static final int CIS_INDEX = 120;
    private static final int CIS_LENGTH = 16;
    private static final int I0_INDEX8 = 136;
    private static final int I0_INDEX24 = 150;
    private static final int CRC_INDEX = 180;
    private static final int CRC_LENGTH = 16;
    private static final int IDOT_INDEX = 278;
    private static final int IDOT_LENGTH = 14;
    private static final int IONOSPHERIC_PARAMETERS_PAGE_18_SV_ID = 56;
    private static final int PAGE_ID_INDEX = 62;
    private static final int PAGE_ID_LENGTH = 6;
    private static final int A0_INDEX = 68;
    private static final int A_B_LENGTH = 8;
    private static final int A1_INDEX = 76;
    private static final int A2_INDEX = 90;
    private static final int A3_INDEX = 98;
    private static final int B0_INDEX = 106;
    private static final int B1_INDEX = 120;
    private static final int B2_INDEX = 128;
    private static final int B3_INDEX = 136;
    private static final int WNF_LS_INDEX = 248;
    private static final int DELTA_T_LS_INDEX = 240;
    private static final int DN_LS_INDEX = 256;
    private static final int DELTA_TF_LS_INDEX = 270;

    private static final double POW_2_11 = Math.pow(2, 11);
    private static final double POW_2_14 = Math.pow(2, 14);
    private static final double POW_2_16 = Math.pow(2, 16);
    private static final double POW_2_4 = Math.pow(2, 4);
    private static final double POW_2_NEG_5 = Math.pow(2, -5);
    private static final double POW_2_NEG_24 = Math.pow(2, -24);
    private static final double POW_2_NEG_27 = Math.pow(2, -27);
    private static final double POW_2_NEG_19 = Math.pow(2, -19);
    private static final double POW_2_NEG_29 = Math.pow(2, -29);
    private static final double POW_2_NEG_30 = Math.pow(2, -30);
    private static final double POW_2_NEG_31 = Math.pow(2, -31);
    private static final double POW_2_NEG_33 = Math.pow(2, -33);
    private static final double POW_2_NEG_43 = Math.pow(2, -43);
    private static final double POW_2_NEG_55 = Math.pow(2, -55);

    private final IonoSppNative nativeLib;
    private final FrameDecoder frameDecoder;
    private final LnavSession nativeSession;
    private final long[] cppStats = new long[5];
    private final PartialGpsEphemeris[][] partialByPrnAndIssue =
            new PartialGpsEphemeris[GPS_MAX_PRN + 1][256];
    private final String[] lastPublishedKeyByPrn = new String[GPS_MAX_PRN + 1];
    private final boolean[] hasPublishedEphemeris = new boolean[GPS_MAX_PRN + 1];
    private final long[] subframeCounts = new long[6];
    private long totalMessages;
    private long gpsL1CaMessages;
    private long modernAccepted, modernRejected, modernEphemerides;
    private long ignoredNonGpsMessages;
    private long rejectedMessages;
    private long statusUnknown;
    private long statusPassed;
    private long statusRebuilt;
    private long layoutStandard;
    private long layoutMtkParityFirst;
    private long layoutReject;
    private long parityReject,issueConflictReject;
    private boolean verifiedParityFirstLayout;
    private long preambleReject;
    private long metadataMismatch;
    private long issueTransitions;
    private long pendingEvictions;
    private long duplicateSubframes;
    private long duplicateEphemerides;
    private long sanityRejects;
    private long decodedEphemeris;
    private long decodedIono;
    private long duplicateIono;
    private long nativeFeedOk;
    private long nativeFeedFail;
    private long nativeIonoOk;
    private long nativeIonoFail;
    private long receiveSequence;
    private Integer lastIonoModelHash;
    private volatile String lastStatus = "android_nav=idle";

    public AndroidGpsNavMessageStore(@NonNull IonoSppNative nativeLib) {
        this(nativeLib, null);
    }

    AndroidGpsNavMessageStore(@NonNull IonoSppNative nativeLib, @Nullable FrameDecoder decoder) {
        this(nativeLib, decoder, null);
    }

    AndroidGpsNavMessageStore(@NonNull IonoSppNative nativeLib, @Nullable FrameDecoder decoder,
                              @Nullable LnavSession nativeSession) {
        this.nativeLib = nativeLib;
        this.frameDecoder = decoder;
        this.nativeSession = nativeSession;
    }

    void close() { if (nativeSession != null) nativeSession.close(); }

    @Override
    public void onGnssNavigationMessageReceived(GnssNavigationMessage message) {
        if (nativeSession != null) {
            if (message != null) IonoSppNative.ensureLnavLiveAnchor(System.currentTimeMillis());
            int type = message != null ? message.getType() : -1;
            boolean modern = type >= 258 && type <= 260;
            int result = modern ? nativeLib.feedGpsModernNavMessage(message.getSvid(), type,
                    message.getStatus(), message.getSubmessageId(), message.getData(),
                    android.os.SystemClock.elapsedRealtimeNanos()) : 0;
            IonoSppNative.recordGpsNavDiagnostic(cppStats, type, result);
            if (isGpsL1Ca(message)) {
                try {
                    processGpsL1CaForReplay(message.getSvid(), message.getStatus(),
                            message.getSubmessageId(), message.getData());
                } catch (RuntimeException ex) {
                    Log.w(TAG, "GPS L1 C/A nav decode failed: " + ex.getMessage());
                }
            }
            return;
        }
        if (message != null) GnssTimeContext.ensureLiveWeekAnchor();
        totalMessages++;
        if (message != null && message.getType() >= 258 && message.getType() <= 260) {
            int result = nativeLib.feedGpsModernNavMessage(message.getSvid(), message.getType(),
                    message.getStatus(), message.getSubmessageId(), message.getData(),
                    android.os.SystemClock.elapsedRealtimeNanos());
            if ((result & FEED_ACCEPTED) != 0) modernAccepted++; else modernRejected++;
            if ((result & FEED_EPH_UPDATED) != 0) modernEphemerides++;
            lastStatus = buildSummary();
            return;
        }
        if (!isGpsL1Ca(message)) {
            ignoredNonGpsMessages++;
            lastStatus = buildSummary();
            return;
        }
        try {
            processGpsL1CaForReplay(message.getSvid(), message.getStatus(),
                    message.getSubmessageId(), message.getData());
        } catch (RuntimeException ex) {
            rejectedMessages++;
            Log.w(TAG, "GPS L1 C/A nav decode failed: " + ex.getMessage());
        }
        lastStatus = buildSummary();
    }

    @Override
    public void onGnssNavigationMessageStatusChanged(int status) {
        lastStatus = "android_nav_status=" + status + "," + buildSummary();
    }

    @Override
    public void onGnssMeasurementsReceived(GnssMeasurementsEvent event) {
        if (event == null) return;
        android.location.GnssClock clock = event.getClock();
        if (nativeSession == null) GnssTimeContext.updateFromClock(clock);
        else if (clock != null && clock.hasFullBiasNanos())
            IonoSppNative.observeLnavClock(clock.getTimeNanos(), clock.getFullBiasNanos());
    }

    @Override
    public void onGnssMeasurementsStatusChanged(int status) {}

    @Override
    public void onGnssStatusChanged(GnssStatus status) {}

    @Override
    public void onNmeaReceived(long timestampNanos, String nmea) {}

    @Override
    public void onListenerRegistration(String listenerName, boolean success) {}

    @NonNull
    public String getSummary() {
        String nativeSummary = nativeLib.getAndroidNavPoolSummary();
        if (nativeSession != null) {
            return IonoSppNative.gpsNavDiagnosticSummary(cppStats, nativeSession.summary(), nativeSummary);
        }
        return buildSummary() + ",modern_logical_accepted=" + modernAccepted
                + ",parity_reject="+parityReject+",issue_conflict_reject="+issueConflictReject
                + ",modern_layout_or_crc_rejected=" + modernRejected
                + ",modern_eph=" + modernEphemerides + "," + nativeSummary;
    }

    public boolean hasAnyCompleteEphemeris() {
        if (nativeSession != null) return cppStats[4] > 0 || nativeSession.hasEphemeris();
        if (modernEphemerides > 0) return true;
        for (int prn = 1; prn <= GPS_MAX_PRN; prn++) {
            if (hasPublishedEphemeris[prn]) return true;
        }
        return false;
    }

    /** Package-visible entry used by deterministic device-log replay tests. */
    int processGpsL1CaForReplay(int prn, int status, int metadataSubframe, @Nullable byte[] rawData) {
        if (nativeSession != null) return nativeSession.feed(prn, status, metadataSubframe, rawData);
        gpsL1CaMessages++;
        if (status == GnssNavigationMessage.STATUS_PARITY_PASSED) statusPassed++;
        else if (status == GnssNavigationMessage.STATUS_PARITY_REBUILT) statusRebuilt++;
        else statusUnknown++;

        if (prn < 1 || prn > GPS_MAX_PRN || rawData == null
                || rawData.length != L1_CA_MESSAGE_LENGTH_BYTES) {
            rejectedMessages++;
            return 0;
        }
        LnavLayout layout;
        int subframe;
        byte[] data;
        boolean parityFirstStructure;
        DecodedFrame decoded = frameDecoder == null ? null : frameDecoder.decode(rawData, verifiedParityFirstLayout);
        if (decoded == null) {
            NormalizedLnav normalized = normalizeL1Ca(rawData, verifiedParityFirstLayout);
            layout = normalized == null ? null : normalized.layout;
            subframe = normalized == null ? 0 : normalized.subframe;
            data = normalized == null ? null : normalized.data;
            parityFirstStructure = layout == null && isParityFirstStructure(rawData);
        } else {
            layout = decoded.layout;
            subframe = decoded.metadata[DecodedFrame.SUBFRAME];
            data = null;
            parityFirstStructure = decoded.metadata[DecodedFrame.PARITY_FIRST_STRUCTURE] != 0;
        }
        if (layout == null && parityFirstStructure) parityReject++;
        if (layout == LnavLayout.MTK_PARITY_FIRST) verifiedParityFirstLayout = true;
        if (layout == null || (status != GnssNavigationMessage.STATUS_PARITY_PASSED
                && status != GnssNavigationMessage.STATUS_PARITY_REBUILT)) {
            rejectedMessages++;
            layoutReject++;
            preambleReject++;
            return 0;
        }
        int result = FEED_ACCEPTED;
        if (layout == LnavLayout.STANDARD) {
            layoutStandard++;
            result |= FEED_LAYOUT_STANDARD;
        } else {
            layoutMtkParityFirst++;
            result |= FEED_LAYOUT_MTK_PARITY_FIRST;
        }
        if (metadataSubframe >= 1 && metadataSubframe <= 5 && metadataSubframe != subframe) {
            metadataMismatch++;
        }
        subframeCounts[subframe]++;

        if (subframe <= 3) {
            PartialGpsEphemeris eph = updateEphemeris(prn, subframe, data, decoded);
            if (eph.isComplete()) {
                if (!eph.isSane()) {
                    sanityRejects++;
                    return result;
                }
                String publicationKey = eph.publicationKey();
                if (publicationKey.equals(lastPublishedKeyByPrn[prn])) {
                    duplicateEphemerides++;
                    return result;
                }
                decodedEphemeris++;
                int ok = feedNative(eph);
                if (ok != 0) {
                    nativeFeedOk++;
                    hasPublishedEphemeris[prn] = true;
                    lastPublishedKeyByPrn[prn] = publicationKey;
                    result |= FEED_EPH_UPDATED;
                } else {
                    nativeFeedFail++;
                }
                Log.i(TAG, "Decoded GPS L1 C/A ephemeris G" + String.format(Locale.US, "%02d", prn)
                        + " layout=" + layout.logName
                        + " iode=" + eph.iodeSf2 + " iodc=" + eph.iodc
                        + " week=" + eph.week + " toe=" + (long) eph.toes
                        + " nativeOk=" + ok);
            }
        } else if (subframe == 4) {
            int ok = decoded == null ? decodeSubframe4Iono(data, prn)
                    : decoded.metadata[DecodedFrame.PAGE_18] == 0 ? -1
                    : publishIono(prn, decoded.metadata[DecodedFrame.PAGE_HASH], decoded.metadata[DecodedFrame.LEAP],
                            decoded.metadata[DecodedFrame.FUTURE_WEEK], decoded.metadata[DecodedFrame.FUTURE_DAY],
                            decoded.metadata[DecodedFrame.FUTURE_LEAP],
                            (decoded.metadata[DecodedFrame.SOW] + 604794.0) % 604800.0,
                            Arrays.copyOfRange(decoded.values, 23, 31));
            if (ok >= 0) {
                decodedIono++;
                if (ok != 0) {
                    nativeIonoOk++;
                    result |= FEED_IONO_UPDATED;
                } else {
                    nativeIonoFail++;
                }
            }
        }
        return result;
    }

    @NonNull
    private PartialGpsEphemeris updateEphemeris(int prn, int sub, byte[] data, DecodedFrame decoded) {
        int issue = decoded != null ? decoded.metadata[DecodedFrame.ISSUE] : sub == 1
                ? ((extractBits(IODC1_INDEX, IODC1_LENGTH, data) << 8)
                | extractBits(IODC2_INDEX, IODC2_LENGTH, data))
                : extractBits(sub == 2 ? IODE1_INDEX : IODE2_INDEX, IODE_LENGTH, data);
        int iode = sub == 1 ? issue & 0xFF : issue;
        PartialGpsEphemeris eph = partialByPrnAndIssue[prn][iode];
        if (eph == null) {
            if (pendingIssueCount(prn) > 0) issueTransitions++;
            prunePendingIssues(prn);
            eph = new PartialGpsEphemeris(prn);
            partialByPrnAndIssue[prn][iode] = eph;
        }
        double sow = decoded == null ? extractBits(30, 17, data) * 6.0 : decoded.metadata[DecodedFrame.SOW];
        // An issue number wraps. Do not assemble distant deliveries, or let
        // contradictory SF2/SF3 content replace an already accepted issue.
        if(eph.mask!=0 && Math.abs(Math.IEEEremainder(sow-eph.lastSow,604800.0))>21600.0){
            eph=new PartialGpsEphemeris(prn);partialByPrnAndIssue[prn][iode]=eph;
        }
        PartialGpsEphemeris incoming=new PartialGpsEphemeris(prn);
        applySubframe(incoming, sub, data, decoded);
        if((eph.knownMask&(1<<(sub-1)))!=0 &&
                (sub==1 ? eph.iodc==incoming.iodc && !eph.sameClock(incoming) : !eph.sameOrbitSubframe(incoming,sub))){
            issueConflictReject++;sanityRejects++;
            if(sub==1){eph.svh|=incoming.svh;eph.sva=Math.max(eph.sva,incoming.sva);}
            return eph;
        }
        if(eph.mask!=0 && Math.abs(Math.IEEEremainder(sow-eph.lastSow,604800.0))>120.0)eph.mask=0;
        eph.lastSow=sow;
        eph.knownMask|=1<<(sub-1);
        int hash = decoded == null ? Arrays.hashCode(data) : decoded.metadata[DecodedFrame.FRAME_HASH];
        if (eph.subframeHashes[sub] == hash) duplicateSubframes++;
        eph.subframeHashes[sub] = hash;
        eph.lastSeenSequence = ++receiveSequence;
        applySubframe(eph, sub, data, decoded);
        return eph;
    }

    private void applySubframe(PartialGpsEphemeris eph, int sub, byte[] data, DecodedFrame decoded) {
        if (decoded == null) {
            if (sub == 1) decodeSubframe1(eph, data);
            else if (sub == 2) decodeSubframe2(eph, data);
            else decodeSubframe3(eph, data);
            return;
        }
        int[] m = decoded.metadata;
        double[] p = decoded.values;
        switch (sub) {
            case 1:
                eph.iodc = m[DecodedFrame.ISSUE];
                eph.week = getGpsWeekWithRollover(m[DecodedFrame.WEEK_10]);
                eph.sva = m[DecodedFrame.URA];
                eph.svh = m[DecodedFrame.HEALTH];
                eph.code = m[DecodedFrame.CODE];
                eph.flag = m[DecodedFrame.FLAG];
                eph.toc = p[1];
                eph.f0 = p[17];
                eph.f1 = p[18];
                eph.f2 = p[19];
                eph.tgd = p[20];
                eph.ttr = p[22];
                break;
            case 2:
                eph.iodeSf2 = m[DecodedFrame.ISSUE];
                eph.toes = p[0];
                eph.a = p[2];
                eph.e = p[3];
                eph.m0 = p[7];
                eph.deln = p[8];
                eph.crs = p[12];
                eph.cuc = p[13];
                eph.cus = p[14];
                eph.fit = 4.0;
                break;
            case 3:
                eph.iodeSf3 = m[DecodedFrame.ISSUE];
                eph.i0 = p[4];
                eph.omg0 = p[5];
                eph.omg = p[6];
                eph.omgd = p[9];
                eph.idot = p[10];
                eph.crc = p[11];
                eph.cic = p[15];
                eph.cis = p[16];
                break;
        }
        eph.mask |= 1 << (sub - 1);
    }

    private void decodeSubframe1(PartialGpsEphemeris eph, byte[] rawData) {
        eph.iodc = (extractBits(IODC1_INDEX, IODC1_LENGTH, rawData) << 8)
                | extractBits(IODC2_INDEX, IODC2_LENGTH, rawData);
        eph.week = getGpsWeekWithRollover(extractBits(WEEK_INDEX, WEEK_LENGTH, rawData));
        eph.ttr = (extractBits(30,17,rawData)*6.0 + 604794.0) % 604800.0;
        eph.sva = extractBits(URA_INDEX, URA_LENGTH, rawData);
        eph.svh = extractBits(SV_HEALTH_INDEX, SV_HEALTH_LENGTH, rawData);
        eph.code = extractBits(L2_CODE_INDEX, L2_CODE_LENGTH, rawData);
        eph.flag = extractBits(90,1,rawData);
        eph.tgd = (byte) extractBits(TGD_INDEX, TGD_LENGTH, rawData) * POW_2_NEG_31;
        eph.toc = extractBits(TOC_INDEX, TOC_LENGTH, rawData) * POW_2_4;
        eph.f2 = (byte) extractBits(AF2_INDEX, AF2_LENGTH, rawData) * POW_2_NEG_55;
        eph.f1 = (short) extractBits(AF1_INDEX, AF1_LENGTH, rawData) * POW_2_NEG_43;
        eph.f0 = getTwoComplement(extractBits(AF0_INDEX, AF0_LENGTH, rawData), AF0_LENGTH) * POW_2_NEG_31;
        eph.mask |= SUBFRAME_1;
    }

    private void decodeSubframe2(PartialGpsEphemeris eph, byte[] rawData) {
        eph.iodeSf2 = extractBits(IODE1_INDEX, IODE_LENGTH, rawData);
        eph.crs = (short) extractBits(CRS_INDEX, CRS_LENGTH, rawData) * POW_2_NEG_5;
        eph.deln = (short) extractBits(DELTA_N_INDEX, DELTA_N_LENGTH, rawData) * POW_2_NEG_43 * Math.PI;
        eph.m0 = (int) buildUnsigned32BitsWordFrom8And24Words(M0_INDEX8, M0_INDEX24, rawData) * POW_2_NEG_31 * Math.PI;
        eph.cuc = (short) extractBits(CUC_INDEX, CUC_LENGTH, rawData) * POW_2_NEG_29;
        eph.e = buildUnsigned32BitsWordFrom8And24Words(E_INDEX8, E_INDEX24, rawData) * POW_2_NEG_33;
        eph.cus = (short) extractBits(CUS_INDEX, CUS_LENGTH, rawData) * POW_2_NEG_29;
        double sqrtA = buildUnsigned32BitsWordFrom8And24Words(A_INDEX8, A_INDEX24, rawData) * POW_2_NEG_19;
        eph.a = sqrtA * sqrtA;
        eph.toes = extractBits(TOE_INDEX, TOE_LENGTH, rawData) * POW_2_4;
        eph.fit = 4.0;
        eph.mask |= SUBFRAME_2;
    }

    private void decodeSubframe3(PartialGpsEphemeris eph, byte[] rawData) {
        eph.iodeSf3 = extractBits(IODE2_INDEX, IODE_LENGTH, rawData);
        eph.cic = (short) extractBits(CIC_INDEX, CIC_LENGTH, rawData) * POW_2_NEG_29;
        eph.omg0 = (int) buildUnsigned32BitsWordFrom8And24Words(O0_INDEX8, O0_INDEX24, rawData) * POW_2_NEG_31 * Math.PI;
        eph.omg = (int) buildUnsigned32BitsWordFrom8And24Words(O_INDEX8, O_INDEX24, rawData) * POW_2_NEG_31 * Math.PI;
        eph.omgd = getTwoComplement(extractBits(ODOT_INDEX, ODOT_LENGTH, rawData), ODOT_LENGTH) * POW_2_NEG_43 * Math.PI;
        eph.cis = (short) extractBits(CIS_INDEX, CIS_LENGTH, rawData) * POW_2_NEG_29;
        eph.i0 = (int) buildUnsigned32BitsWordFrom8And24Words(I0_INDEX8, I0_INDEX24, rawData) * POW_2_NEG_31 * Math.PI;
        eph.crc = (short) extractBits(CRC_INDEX, CRC_LENGTH, rawData) * POW_2_NEG_5;
        eph.idot = getTwoComplement(extractBits(IDOT_INDEX, IDOT_LENGTH, rawData), IDOT_LENGTH) * POW_2_NEG_43 * Math.PI;
        eph.mask |= SUBFRAME_3;
    }

    private int decodeSubframe4Iono(byte[] rawData,int prn) {
        int pageId = extractBits(PAGE_ID_INDEX, PAGE_ID_LENGTH, rawData);
        if (pageId != IONOSPHERIC_PARAMETERS_PAGE_18_SV_ID) {
            return -1;
        }
        int modelHash = 1;
        for (int index : new int[]{A0_INDEX, A1_INDEX, A2_INDEX, A3_INDEX,
                B0_INDEX, B1_INDEX, B2_INDEX, B3_INDEX,
                DELTA_T_LS_INDEX, WNF_LS_INDEX, DN_LS_INDEX, DELTA_TF_LS_INDEX}) {
            modelHash = 31 * modelHash + extractBits(index, A_B_LENGTH, rawData);
        }
        int currentLeapSecond = (byte) extractBits(DELTA_T_LS_INDEX, A_B_LENGTH, rawData);
        int futureWeek = extractBits(WNF_LS_INDEX, A_B_LENGTH, rawData);
        int futureDay = extractBits(DN_LS_INDEX, A_B_LENGTH, rawData);
        int futureLeapSecond = (byte) extractBits(DELTA_TF_LS_INDEX, A_B_LENGTH, rawData);
        double alpha0 = (byte) extractBits(A0_INDEX, A_B_LENGTH, rawData) * POW_2_NEG_30;
        double alpha1 = (byte) extractBits(A1_INDEX, A_B_LENGTH, rawData) * POW_2_NEG_27;
        double alpha2 = (byte) extractBits(A2_INDEX, A_B_LENGTH, rawData) * POW_2_NEG_24;
        double alpha3 = (byte) extractBits(A3_INDEX, A_B_LENGTH, rawData) * POW_2_NEG_24;
        double beta0 = (byte) extractBits(B0_INDEX, A_B_LENGTH, rawData) * POW_2_11;
        double beta1 = (byte) extractBits(B1_INDEX, A_B_LENGTH, rawData) * POW_2_14;
        double beta2 = (byte) extractBits(B2_INDEX, A_B_LENGTH, rawData) * POW_2_16;
        double beta3 = (byte) extractBits(B3_INDEX, A_B_LENGTH, rawData) * POW_2_16;
        double tow=(extractBits(30,17,rawData)*6.0+604794.0)%604800.0;
        return publishIono(prn, modelHash, currentLeapSecond, futureWeek, futureDay, futureLeapSecond,
                tow, new double[]{alpha0,alpha1,alpha2,alpha3,beta0,beta1,beta2,beta3});
    }

    private int publishIono(int prn, int modelHash, int leap, int futureWeek, int futureDay,
                            int futureLeap, double tow, double[] coefficients) {
        GnssTimeContext.updateFromGpsPage18(leap, futureWeek, futureDay, futureLeap);
        if (lastIonoModelHash != null && lastIonoModelHash == modelHash) duplicateIono++;
        int week=GnssTimeContext.navigationWeekForTow(tow);
        int ok = week < 0 ? 0 : nativeLib.feedLnavIonosphere(1, prn, 0, week, tow, coefficients);
        if (ok != 0) lastIonoModelHash = modelHash;
        Log.i(TAG, "Decoded GPS L1 C/A iono page18 nativeOk=" + ok);
        return ok;
    }

    private int feedNative(PartialGpsEphemeris eph) {
        return nativeLib.feedGpsL1CaEphemeris(
                eph.prn, eph.week, eph.iodeSf2, eph.iodc, eph.sva, eph.svh, eph.code, eph.flag,
                eph.toes, eph.toc, eph.a, eph.e, eph.i0, eph.omg0, eph.omg, eph.m0,
                eph.deln, eph.omgd, eph.idot, eph.crc, eph.crs, eph.cuc, eph.cus, eph.cic,
                eph.cis, eph.f0, eph.f1, eph.f2, eph.tgd, eph.fit,eph.ttr);
    }

    private boolean isGpsL1Ca(@Nullable GnssNavigationMessage message) {
        return message != null
                && message.getType() == GnssNavigationMessage.TYPE_GPS_L1CA
                && message.getSvid() >= 1
                && message.getSvid() <= GPS_MAX_PRN;
    }

    private int pendingIssueCount(int prn) {
        int count = 0;
        for (PartialGpsEphemeris eph : partialByPrnAndIssue[prn]) {
            if (eph != null) count++;
        }
        return count;
    }

    private void prunePendingIssues(int prn) {
        if (pendingIssueCount(prn) < MAX_PENDING_ISSUES_PER_PRN) return;
        int oldestIssue = -1;
        long oldestSequence = Long.MAX_VALUE;
        for (int issue = 0; issue < partialByPrnAndIssue[prn].length; issue++) {
            PartialGpsEphemeris eph = partialByPrnAndIssue[prn][issue];
            if (eph != null && eph.lastSeenSequence < oldestSequence) {
                oldestSequence = eph.lastSeenSequence;
                oldestIssue = issue;
            }
        }
        if (oldestIssue >= 0) {
            partialByPrnAndIssue[prn][oldestIssue] = null;
            pendingEvictions++;
        }
    }

    @Nullable
    static NormalizedLnav normalizeL1Ca(@Nullable byte[] rawData) {
        return normalizeL1Ca(rawData,false);
    }

    private static boolean isParityFirstStructure(byte[] data){
        return data!=null && data.length==40 && ((readIntBigEndian(data,0)>>>16)&255)==GPS_PREAMBLE;
    }

    private static NormalizedLnav normalizeL1Ca(@Nullable byte[] rawData,boolean parityFirstOnly) {
        if (rawData == null || rawData.length != L1_CA_MESSAGE_LENGTH_BYTES) return null;
        byte[] standard = Arrays.copyOf(rawData, rawData.length);
        if (!parityFirstOnly && isStructurallyValidLnav(standard)) {
            return new NormalizedLnav(standard, extractBits(HOW_SUBFRAME_INDEX,
                    HOW_SUBFRAME_LENGTH, standard), LnavLayout.STANDARD);
        }

        byte[] rotated = new byte[L1_CA_MESSAGE_LENGTH_BYTES];
        for (int wordIndex = 0; wordIndex < WORD_COUNT; wordIndex++) {
            int offset = wordIndex * 4;
            int rawWord = readIntBigEndian(rawData, offset) & 0x3FFFFFFF;
            int parity = (rawWord >>> 24) & 0x3F;
            int data = rawWord & 0xFFFFFF;
            writeIntBigEndian(rotated, offset, (data << 6) | parity);
        }
        if (!isStructurallyValidLnav(rotated) || !hasConsistentLnavParity(rotated)) return null;
        return new NormalizedLnav(rotated, extractBits(HOW_SUBFRAME_INDEX,
                HOW_SUBFRAME_LENGTH, rotated), LnavLayout.MTK_PARITY_FIRST);
    }

    /** IS-GPS-200 table 20-XIV. Only the independently verified parity-first
     * layout exposes these check bits reliably; standard API layouts still
     * require the HAL passed/rebuilt status and issue consistency checks. */
    static boolean hasConsistentLnavParity(byte[] data) {
        final int[] masks={0xBB1F3480,0x5D8F9A40,0xAEC7CD00,
                0x5763E680,0x6BB1F340,0x8B7A89C0};
        if(data==null || data.length!=40)return false;
        for(int representation=0;representation<2;representation++)for(int initial=0;initial<4;initial++){
            int carry=initial;boolean good=true;
            for(int j=0;j<10;j++){
                int word=readIntBigEndian(data,j*4)&0x3fffffff;
                int full=(carry<<30)|word;
                if(representation==1 && (full&0x40000000)!=0)full^=0x3fffffc0;
                int parity=0;for(int mask:masks)parity=(parity<<1)|(Integer.bitCount(full&mask)&1);
                if(parity!=(word&63)){good=false;break;}
                carry=word&3;
            }
            if(good)return true;
        }
        return false;
    }

    private static boolean isStructurallyValidLnav(byte[] data) {
        if (data.length != L1_CA_MESSAGE_LENGTH_BYTES) return false;
        for (int wordIndex = 0; wordIndex < WORD_COUNT; wordIndex++) {
            if ((data[wordIndex * 4] & 0xC0) != 0) return false;
        }
        if (extractBits(PREAMBLE_INDEX, PREAMBLE_LENGTH, data) != GPS_PREAMBLE) return false;
        int subframe = extractBits(HOW_SUBFRAME_INDEX, HOW_SUBFRAME_LENGTH, data);
        return subframe >= 1 && subframe <= 5;
    }

    private static int readIntBigEndian(byte[] data, int offset) {
        return ((data[offset] & 0xFF) << 24)
                | ((data[offset + 1] & 0xFF) << 16)
                | ((data[offset + 2] & 0xFF) << 8)
                | (data[offset + 3] & 0xFF);
    }

    private static void writeIntBigEndian(byte[] data, int offset, int value) {
        data[offset] = (byte) (value >>> 24);
        data[offset + 1] = (byte) (value >>> 16);
        data[offset + 2] = (byte) (value >>> 8);
        data[offset + 3] = (byte) value;
    }

    @NonNull
    private String buildSummary() {
        int complete = 0;
        int partial = 0;
        int pendingGroups = 0;
        for (int prn = 1; prn <= GPS_MAX_PRN; prn++) {
            boolean hasPartial = false;
            if (hasPublishedEphemeris[prn]) complete++;
            for (PartialGpsEphemeris eph : partialByPrnAndIssue[prn]) {
                if (eph == null) continue;
                pendingGroups++;
                if (eph.mask != 0 && !eph.isComplete()) hasPartial = true;
            }
            if (!hasPublishedEphemeris[prn] && hasPartial) partial++;
        }
        return String.format(Locale.US,
                "android_nav=gps_l1ca,total=%d,gps_l1ca=%d,ignored_non_gps=%d,rejected=%d,"
                        + "status_unknown=%d,status_passed=%d,status_rebuilt=%d,"
                        + "layout_standard=%d,layout_mtk_parity_first=%d,layout_reject=%d,"
                        + "preamble_reject=%d,metadata_mismatch=%d,"
                        + "sf1=%d,sf2=%d,sf3=%d,sf4=%d,sf5=%d,"
                        + "issue_transitions=%d,pending_groups=%d,pending_evictions=%d,"
                        + "duplicate_subframes=%d,duplicate_eph=%d,sanity_reject=%d,"
                        + "complete=%d,partial=%d,decoded=%d,native_ok=%d,native_fail=%d,"
                        + "iono=%d,iono_duplicate=%d,iono_native_ok=%d,iono_native_fail=%d",
                totalMessages, gpsL1CaMessages, ignoredNonGpsMessages, rejectedMessages,
                statusUnknown, statusPassed, statusRebuilt,
                layoutStandard, layoutMtkParityFirst, layoutReject,
                preambleReject, metadataMismatch,
                subframeCounts[1], subframeCounts[2], subframeCounts[3],
                subframeCounts[4], subframeCounts[5],
                issueTransitions, pendingGroups, pendingEvictions,
                duplicateSubframes, duplicateEphemerides, sanityRejects,
                complete, partial, decodedEphemeris, nativeFeedOk, nativeFeedFail,
                decodedIono, duplicateIono, nativeIonoOk, nativeIonoFail);
    }

    static int extractBits(int index, int length, byte[] rawData) {
        int result = 0;
        for (int i = 0; i < length; ++i) {
            int workingIndex = index + i;
            int wordIndex = workingIndex / WORD_SIZE_BITS;
            workingIndex += (wordIndex + 1) * WORD_PADDING_BITS;
            int byteIndex = workingIndex / BYTE_AS_BITS;
            int byteOffset = workingIndex % BYTE_AS_BITS;
            int shiftOffset = BYTE_AS_BITS - 1 - byteOffset;
            int bit = (rawData[byteIndex] >> shiftOffset) & 1;
            result |= bit << (length - 1 - i);
        }
        return result;
    }

    private static long buildUnsigned32BitsWordFrom8And24Words(int index8, int index24, byte[] rawData) {
        long result = (long) extractBits(index8, 8, rawData) << 24;
        result |= extractBits(index24, 24, rawData);
        return result;
    }

    private static int getTwoComplement(int value, int bits) {
        int msbMask = 1 << (bits - 1);
        if ((value & msbMask) == 0) return value;
        int valueBitMask = (1 << bits) - 1;
        int extendedSignMask = (int) INTEGER_RANGE - valueBitMask;
        return value | extendedSignMask;
    }

    private static int getGpsWeekWithRollover(int gpsWeek) {
        return GnssTimeContext.resolveTruncatedWeek(gpsWeek, 10);
    }

    enum LnavLayout {
        STANDARD("standard"),
        MTK_PARITY_FIRST("mtk_parity_first");

        final String logName;

        LnavLayout(String logName) {
            this.logName = logName;
        }
    }

    static final class NormalizedLnav {
        final byte[] data;
        final int subframe;
        final LnavLayout layout;

        NormalizedLnav(byte[] data, int subframe, LnavLayout layout) {
            this.data = data;
            this.subframe = subframe;
            this.layout = layout;
        }
    }

    interface FrameDecoder {
        DecodedFrame decode(byte[] bytes, boolean parityFirstOnly);
    }

    interface LnavSession {
        int feed(int svid, int status, int subframe, byte[] data);
        String summary();
        boolean hasEphemeris();
        void close();
    }

    static final class DecodedFrame {
        static final int SUBFRAME = 0, ISSUE = 1, SOW = 2, WEEK_10 = 3, URA = 4,
                HEALTH = 5, CODE = 6, FLAG = 7, FRAME_HASH = 8, PAGE_18 = 9, PAGE_HASH = 10,
                LEAP = 11, FUTURE_WEEK = 12, FUTURE_DAY = 13, FUTURE_LEAP = 14,
                PARITY_FIRST_STRUCTURE = 15;
        LnavLayout layout;
        // Order is shared with ionospp_gps_lnav_jni.cpp. The first 23 values
        // follow feedGpsL1CaEphemeris, followed by the page 18 coefficients.
        final int[] metadata = new int[16];
        final double[] values = new double[31];
    }

    private static class PartialGpsEphemeris {
        final int prn;
        final int[] subframeHashes = new int[6];
        int mask,knownMask;
        int week;
        int iodeSf2 = -1;
        int iodeSf3 = -1;
        int iodc = -1;
        long lastSeenSequence;
        double lastSow;
        int sva;
        int svh;
        int code;
        int flag;
        double toes;
        double toc;
        double a;
        double e;
        double i0;
        double omg0;
        double omg;
        double m0;
        double deln;
        double omgd;
        double idot;
        double crc;
        double crs;
        double cuc;
        double cus;
        double cic;
        double cis;
        double f0;
        double f1;
        double f2;
        double tgd;
        double ttr;
        double fit = 4.0;

        PartialGpsEphemeris(int prn) {
            this.prn = prn;
        }

        boolean isComplete() {
            return (mask & REQUIRED_EPH_MASK) == REQUIRED_EPH_MASK
                    && iodeSf2 >= 0
                    && iodeSf3 >= 0
                    && iodc >= 0
                    && (iodc & 0xff) == iodeSf2
                    && iodeSf2 == iodeSf3
                    && week > 0
                    && a > 0.0;
        }

        boolean isSane() {
            return isComplete()
                    && toes >= 0.0 && toes < 604800.0
                    && toc >= 0.0 && toc < 604800.0
                    && a >= 2.4E7 && a <= 2.9E7
                    && e >= 0.0 && e < 0.1;
        }

        String publicationKey() {
            return week+":"+iodc+":"+iodeSf2+":"+toes+":"+svh+":"+sva+":"+code+":"+flag
                    +":"+tgd+":"+toc+":"+f0+":"+f1+":"+f2;
        }

        boolean sameClock(PartialGpsEphemeris b){
            return week==b.week && toc==b.toc && f0==b.f0 && f1==b.f1 && f2==b.f2 && tgd==b.tgd;
        }

        boolean sameOrbitSubframe(PartialGpsEphemeris b,int sub){
            if(sub==2)return toes==b.toes && a==b.a && e==b.e && crs==b.crs
                    && deln==b.deln && m0==b.m0 && cuc==b.cuc && cus==b.cus;
            return cic==b.cic && omg0==b.omg0 && omg==b.omg && omgd==b.omgd
                    && cis==b.cis && i0==b.i0 && crc==b.crc && idot==b.idot;
        }
    }
}
