package com.ionores.spp;

import androidx.annotation.Nullable;

/**
 * Process-wide GNSS time parameters decoded from broadcast navigation data.
 *
 * <p>Android devices are allowed to omit {@code GnssClock.LeapSecond}.  GPS
 * LNAV page 18 provides the same current value, so keep that independently of
 * the Android clock and let raw-observation conversion use it as a fallback.</p>
 */
final class GnssTimeContext {
    private static final int MIN_LEAP_SECOND = 0;
    private static final int MAX_LEAP_SECOND = 100;

    private static volatile Integer gpsUtcLeapSecond;
    private static volatile int futureLeapSecond;
    private static volatile int futureWeek;
    private static volatile int futureDay;
    private static volatile double referenceGpsTow=Double.NaN;
    private static volatile Integer referenceGpsWeek;
    private static volatile String weekSource="unknown";
    // GPST seconds at UTC leap transitions, 1981-07-01 through 2017-01-01.
    // Same historical table as native ionospp_gnss_common.c; live API/Nav values take precedence.
    private static final long[] LEAP_GPS_SECONDS={46828801L,78364802L,109900803L,
            173059204L,252028805L,315187206L,346723207L,393984008L,425520009L,
            457056010L,504489611L,551750412L,599184013L,820108814L,914803215L,
            1025136016L,1119744017L,1167264018L};

    private GnssTimeContext() {}

    /** Set this from recorded measurement time before historical Nav replay. */
    static void setReferenceGpsWeek(int week) {
        if (week >= 0 && week < 65536){referenceGpsWeek = week;referenceGpsTow=Double.NaN;weekSource="recorded_or_explicit";}
    }

    static void updateFromClock(android.location.GnssClock clock) {
        if (clock == null || !clock.hasFullBiasNanos()) return;
        try {
            long gpsNanos = Math.subtractExact(clock.getTimeNanos(), clock.getFullBiasNanos());
            setReferenceGpsWeek((int)Math.floorDiv(gpsNanos, 604800000000000L));
            referenceGpsTow=Math.floorMod(gpsNanos,604800000000000L)*1e-9;
            weekSource="measurement_clock";
        } catch (ArithmeticException ignored) { }
    }

    static int resolveTruncatedWeek(int value, int bits) {
        if(bits<=0||bits>16||value<0||value>=(1<<bits))return -1;
        int cycle = 1 << bits;
        Integer anchor = referenceGpsWeek;
        if(anchor==null)return -1; // Historical input must supply its own date/clock anchor.
        int week = anchor;
        return value + cycle * (int)Math.floor((week - value + cycle / 2.0) / cycle);
    }
    static int navigationWeekForTow(double tow) {
        Integer week=referenceGpsWeek;if(week==null||!Double.isFinite(tow)||tow<0||tow>=604800)return -1;
        double ref=referenceGpsTow;
        return week+(Double.isFinite(ref)?(tow-ref>302400?-1:tow-ref< -302400?1:0):0);
    }
    static int referenceWeek() {
        Integer week = referenceGpsWeek;
        return week == null ? -1 : week;
    }
    static double referenceTow() { return referenceGpsTow; }
    static void ensureLiveWeekAnchor() {
        if(referenceGpsWeek==null){
            setReferenceGpsWeek((int)((System.currentTimeMillis()-315964800000L)/604800000L));
            weekSource="live_device_date";
        }
    }

    static boolean isValidLeapSecond(int value) {
        return value >= MIN_LEAP_SECOND && value <= MAX_LEAP_SECOND;
    }
    static int historicalLeapSecond(long gpsNanos) {
        long seconds=Math.floorDiv(gpsNanos,1000000000L);
        for(int i=LEAP_GPS_SECONDS.length-1;i>=0;i--)if(seconds>=LEAP_GPS_SECONDS[i])return i+1;
        return 0;
    }

    static void updateFromGpsPage18(int currentLeapSecond,
                                    int futureWeek8,
                                    int futureDay,
                                    int futureLeapSecond) {
        if (!isValidLeapSecond(currentLeapSecond)) return;
        gpsUtcLeapSecond = currentLeapSecond;
        GnssTimeContext.futureWeek = futureWeek8 & 0xFF;
        GnssTimeContext.futureDay = futureDay & 0xFF;
        GnssTimeContext.futureLeapSecond =
                isValidLeapSecond(futureLeapSecond) ? futureLeapSecond : currentLeapSecond;
    }

    @Nullable
    static Integer getGpsUtcLeapSecond() {
        return gpsUtcLeapSecond;
    }

    static String getSummary() {
        Integer current = gpsUtcLeapSecond;
        return "gnss_time=week_anchor=" + (referenceGpsWeek != null ? referenceGpsWeek : "unknown")+",week_source="+weekSource
                + ",leap=" + (current != null ? current : "unknown")
                + ",future_leap=" + futureLeapSecond
                + ",future_week8=" + futureWeek
                + ",future_day=" + futureDay;
    }

    static void resetForTest() {
        referenceGpsTow=Double.NaN;
        gpsUtcLeapSecond = null;
        futureLeapSecond = 0;
        futureWeek = 0;
        futureDay = 0;
        referenceGpsWeek = null;
        weekSource="unknown";
    }
}
