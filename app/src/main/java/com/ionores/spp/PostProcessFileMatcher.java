package com.ionores.spp;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;

import java.util.ArrayList;
import java.util.Calendar;
import java.util.Collections;
import java.util.EnumMap;
import java.util.GregorianCalendar;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TimeZone;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/** Pure filename matcher for a same-day post-processing data set. */
final class PostProcessFileMatcher {

    enum Type { NAV, CNAV, SBAS, TEC, DCB, TRUTH }

    static final class DateKey {
        final int year;
        final int dayOfYear;

        DateKey(int year, int dayOfYear) {
            this.year = year;
            this.dayOfYear = dayOfYear;
        }

        int month() {
            Calendar c = new GregorianCalendar(TimeZone.getTimeZone("UTC"), Locale.US);
            c.clear();
            c.set(Calendar.YEAR, year);
            c.set(Calendar.DAY_OF_YEAR, dayOfYear);
            return c.get(Calendar.MONTH) + 1;
        }

        int gpsWeek() {
            Calendar gpsEpoch = new GregorianCalendar(TimeZone.getTimeZone("UTC"), Locale.US);
            gpsEpoch.clear();
            gpsEpoch.set(1980, Calendar.JANUARY, 6, 0, 0, 0);
            Calendar date = new GregorianCalendar(TimeZone.getTimeZone("UTC"), Locale.US);
            date.clear();
            date.set(Calendar.YEAR, year);
            date.set(Calendar.DAY_OF_YEAR, dayOfYear);
            return (int) ((date.getTimeInMillis() - gpsEpoch.getTimeInMillis()) / 604800000L);
        }
    }

    static final class Selection {
        @Nullable final String fileName;
        @NonNull final List<String> tiedCandidates;

        Selection(@Nullable String fileName, @NonNull List<String> tiedCandidates) {
            this.fileName = fileName;
            this.tiedCandidates = tiedCandidates;
        }

        boolean isAmbiguous() {
            return tiedCandidates.size() > 1;
        }
    }

    private static final Pattern SHORT_RINEX = Pattern.compile(
            "(?i)^.{4}(\\d{3})[0-9a-z]\\.(\\d{2})([a-z])(?:\\.(?:gz|z))?$");
    private static final Pattern LONG_DATE = Pattern.compile("(?i)_(20\\d{2})(\\d{3})\\d{4}_");
    /* Legacy CODE monthly DCB families. ALL/RINEX are product-name suffixes,
       not additional bias types. */
    private static final Pattern DCB_MONTH = Pattern.compile(
            "(?i)^(P1P2|P1C1|P2C2)(\\d{2})(\\d{2}).*\\.DCB$");
    private static final Pattern SINEX_WEEK = Pattern.compile("(?i)^[a-z]{3}(\\d{4})\\.snx$");

    private PostProcessFileMatcher() {}

    static final int DCB_SKIP = 0, DCB_MATCH_SINGLE = 1, DCB_IMPORT_SET = 2;

    static int dcbImportActionForApp(int mode, int candidates) {
        if (BuildConfig.CPP_CORE) return dcbImportActionNative(mode, candidates);
        if (mode != IonoSppNative.EXTERNAL_DCB_AUTO) return DCB_SKIP;
        return candidates > 0 ? DCB_IMPORT_SET : DCB_MATCH_SINGLE;
    }

    private static native int dcbImportActionNative(int mode, int candidates);

    static boolean isObservationFileForApp(@Nullable String name) {
        return BuildConfig.CPP_CORE ? IonoSppNative.isPostObservationName(name) : isObservationFile(name);
    }

    static Map<Type, Selection> matchForApp(String observation, List<String> names) {
        if (!BuildConfig.CPP_CORE) return match(observation, names);
        String[] ordered = displayOrder(names);
        Map<Type, Selection> output = new EnumMap<>(Type.class);
        for (Type type : Type.values()) {
            int[] selected = IonoSppNative.matchPostFileNames(type.ordinal(), observation, ordered);
            List<String> tied = new ArrayList<>(selected[0]);
            for (int i = 1; i <= selected[0]; i++) tied.add(ordered[selected[i]]);
            output.put(type, new Selection(tied.size() == 1 ? tied.get(0) : null, tied));
        }
        return output;
    }

    static List<String> candidateNamesForApp(Type type, String observation, List<String> names) {
        if (!BuildConfig.CPP_CORE) return candidateNames(type, observation, names);
        String[] ordered = displayOrder(names);
        int[] selected = IonoSppNative.matchPostFileNames(type.ordinal(), observation, ordered);
        List<String> output = new ArrayList<>(selected.length - 1);
        for (int i = 1; i < selected.length; i++) output.add(ordered[selected[i]]);
        return output;
    }

    private static String[] displayOrder(List<String> names) {
        ArrayList<String> order = new ArrayList<>(names);
        order.removeIf(java.util.Objects::isNull);
        order.sort(String.CASE_INSENSITIVE_ORDER);
        return order.toArray(new String[0]);
    }

    static boolean isObservationFile(@Nullable String fileName) {
        if (fileName == null) return false;
        String lower = fileName.toLowerCase(Locale.ROOT);
        Matcher shortName = SHORT_RINEX.matcher(lower);
        if (shortName.matches()) {
            String type = shortName.group(3);
            return "o".equals(type) || "d".equals(type);
        }
        boolean observationSuffix = lower.endsWith(".rnx")
                || lower.endsWith(".rnx.gz")
                || lower.endsWith(".crx")
                || lower.endsWith(".crx.gz");
        return observationSuffix && lower.contains("_mo.");
    }

    @Nullable
    static DateKey observationDate(@Nullable String fileName) {
        if (!isObservationFile(fileName)) return null;
        return dateFromName(fileName);
    }

    @NonNull
    static Map<Type, Selection> match(@NonNull String observationName,
                                      @NonNull List<String> fileNames) {
        DateKey obsDate = observationDate(observationName);
        Map<Type, Selection> out = new EnumMap<>(Type.class);
        for (Type type : Type.values()) {
            out.put(type, select(type, obsDate, fileNames));
        }
        return out;
    }

    /**
     * Returns every plausible same-period candidate, ordered by match quality and then name.
     * The UI uses this list to let the user review and override an automatic match.
     */
    @NonNull
    static List<String> candidateNames(@NonNull Type type,
                                       @NonNull String observationName,
                                       @NonNull List<String> fileNames) {
        DateKey obsDate = observationDate(observationName);
        List<ScoredName> candidates = new ArrayList<>();
        for (String name : fileNames) {
            int value = score(type, obsDate, name);
            if (value > 0) candidates.add(new ScoredName(name, value));
        }
        Collections.sort(candidates, (left, right) -> {
            int scoreOrder = Integer.compare(right.score, left.score);
            return scoreOrder != 0
                    ? scoreOrder
                    : String.CASE_INSENSITIVE_ORDER.compare(left.name, right.name);
        });
        List<String> names = new ArrayList<>(candidates.size());
        for (ScoredName candidate : candidates) names.add(candidate.name);
        return names;
    }

    @NonNull
    private static Selection select(@NonNull Type type, @Nullable DateKey obsDate,
                                    @NonNull List<String> fileNames) {
        int bestScore = 0;
        List<String> best = new ArrayList<>();
        for (String name : fileNames) {
            int score = score(type, obsDate, name);
            if (score <= 0) continue;
            if (score > bestScore) {
                bestScore = score;
                best.clear();
                best.add(name);
            } else if (score == bestScore) {
                best.add(name);
            }
        }
        Collections.sort(best, String.CASE_INSENSITIVE_ORDER);
        return new Selection(best.size() == 1 ? best.get(0) : null, best);
    }

    private static int score(@NonNull Type type, @Nullable DateKey obsDate,
                             @Nullable String fileName) {
        if (fileName == null) return 0;
        String lower = fileName.toLowerCase(Locale.ROOT);
        DateKey date = dateFromName(fileName);
        boolean sameDay = obsDate != null && date != null
                && obsDate.year == date.year && obsDate.dayOfYear == date.dayOfYear;
        Matcher shortName = SHORT_RINEX.matcher(lower);
        String shortType = shortName.matches() ? shortName.group(3) : "";

        switch (type) {
            case NAV:
                if (!sameDay) return 0;
                if ("p".equals(shortType) || lower.contains("_mn.rnx")) return 150;
                if ("n".equals(shortType) || lower.startsWith("brdm") || lower.startsWith("brdc")) return 140;
                if ("g".equals(shortType) || "l".equals(shortType) || "j".equals(shortType)
                        || lower.matches(".*_[grcej]n\\.rnx$")) return 120;
                return 0;
            case CNAV:
                if (!lower.contains("cnav")) return 0;
                return sameDayAfterRemovingSuffix(fileName, "_cnav", obsDate) ? 150 : 0;
            case SBAS:
                if (lower.contains("cnav")) return 0;
                if (!("b".equals(shortType) || lower.endsWith(".sbs") || lower.endsWith(".ems")
                        || lower.endsWith(".sbs.gz") || lower.endsWith(".ems.gz"))) return 0;
                return sameDay ? 150 : 0;
            case TEC:
                if (!("i".equals(shortType) || lower.endsWith(".ionex")
                        || lower.endsWith(".ionex.gz") || lower.endsWith(".inx"))) return 0;
                return sameDay ? 150 : 0;
            case DCB:
                if (obsDate == null) return 0;
                Matcher dcb = DCB_MONTH.matcher(fileName);
                if (!dcb.matches()) return 0;
                int yy = Integer.parseInt(dcb.group(2));
                int month = Integer.parseInt(dcb.group(3));
                return (2000 + yy == obsDate.year && month == obsDate.month()) ? 150 : 0;
            case TRUTH:
                if (lower.endsWith("stacoor_ecef.txt")) return 80;
                if (!lower.endsWith(".snx") || obsDate == null) return 0;
                if (sameDay) return 150;
                Matcher week = SINEX_WEEK.matcher(lower);
                if (week.matches() && Integer.parseInt(week.group(1)) == obsDate.gpsWeek()) return 140;
                return 0;
            default:
                return 0;
        }
    }

    private static final class ScoredName {
        @NonNull final String name;
        final int score;

        ScoredName(@NonNull String name, int score) {
            this.name = name;
            this.score = score;
        }
    }

    private static boolean sameDayAfterRemovingSuffix(@NonNull String fileName,
                                                       @NonNull String suffix,
                                                       @Nullable DateKey expected) {
        if (expected == null) return false;
        int index = fileName.toLowerCase(Locale.ROOT).indexOf(suffix);
        String base = index >= 0 ? fileName.substring(0, index) : fileName;
        DateKey actual = dateFromName(base);
        return actual != null && actual.year == expected.year
                && actual.dayOfYear == expected.dayOfYear;
    }

    @Nullable
    private static DateKey dateFromName(@Nullable String fileName) {
        if (fileName == null) return null;
        Matcher shortName = SHORT_RINEX.matcher(fileName);
        if (shortName.matches()) {
            int doy = Integer.parseInt(shortName.group(1));
            int yy = Integer.parseInt(shortName.group(2));
            return validDate(2000 + yy, doy);
        }
        Matcher longName = LONG_DATE.matcher(fileName);
        if (longName.find()) {
            return validDate(Integer.parseInt(longName.group(1)),
                    Integer.parseInt(longName.group(2)));
        }
        return null;
    }

    @Nullable
    private static DateKey validDate(int year, int dayOfYear) {
        Calendar c = new GregorianCalendar(TimeZone.getTimeZone("UTC"), Locale.US);
        c.clear();
        c.setLenient(false);
        c.set(Calendar.YEAR, year);
        c.set(Calendar.DAY_OF_YEAR, dayOfYear);
        try {
            c.getTimeInMillis();
            return new DateKey(year, dayOfYear);
        } catch (IllegalArgumentException e) {
            return null;
        }
    }
}
