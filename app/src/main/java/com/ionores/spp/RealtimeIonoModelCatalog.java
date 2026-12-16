package com.ionores.spp;

import androidx.annotation.NonNull;

import java.util.ArrayList;
import java.util.Locale;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;

/** Stable ionospheric-strategy catalogue shared by UI, scheduling and records. */
public final class RealtimeIonoModelCatalog {
    private static final int[] IDS = {
            IonoSppNative.IONO_OFF,
            IonoSppNative.IONO_KLOBUCHAR,
            IonoSppNative.IONO_IF12,
            IonoSppNative.IONO_IFLC_AUTO,
            IonoSppNative.IONO_TEC,
            IonoSppNative.IONO_BDS_B1I,
            IonoSppNative.IONO_BDGIM,
            IonoSppNative.IONO_NEQUICK,
            IonoSppNative.IONO_NTCMG,
            IonoSppNative.IONO_SBAS,
            IonoSppNative.IONO_RT_GIM
    };

    /* TEC/IONEX is a post-processing model. Realtime research uses RT-GIM. */
    private static final int[] REALTIME_RESEARCH_IDS = {
            IonoSppNative.IONO_OFF,
            IonoSppNative.IONO_KLOBUCHAR,
            IonoSppNative.IONO_IF12,
            IonoSppNative.IONO_IFLC_AUTO,
            IonoSppNative.IONO_BDS_B1I,
            IonoSppNative.IONO_BDGIM,
            IonoSppNative.IONO_NEQUICK,
            IonoSppNative.IONO_NTCMG,
            IonoSppNative.IONO_SBAS,
            IonoSppNative.IONO_RT_GIM
    };

    /** Native batch-result order. Keep this independent from display labels. */
    private static final int[] POST_PROCESSING_IDS = {
            IonoSppNative.IONO_OFF,
            IonoSppNative.IONO_KLOBUCHAR,
            IonoSppNative.IONO_IF12,
            IonoSppNative.IONO_IFLC_AUTO,
            IonoSppNative.IONO_TEC,
            IonoSppNative.IONO_BDS_B1I,
            IonoSppNative.IONO_BDGIM,
            IonoSppNative.IONO_NEQUICK,
            IonoSppNative.IONO_NTCMG,
            IonoSppNative.IONO_SBAS
    };

    private RealtimeIonoModelCatalog() {}

    @NonNull
    public static int[] allIds() {
        return IDS.clone();
    }

    @NonNull
    public static String[] allDisplayNames() {
        String[] names = new String[IDS.length];
        for (int i = 0; i < IDS.length; i++) names[i] = displayName(IDS[i]);
        return names;
    }

    @NonNull
    public static int[] realtimeResearchIds() {
        return REALTIME_RESEARCH_IDS.clone();
    }

    @NonNull
    public static String[] realtimeResearchDisplayNames() {
        String[] names = new String[REALTIME_RESEARCH_IDS.length];
        for (int i = 0; i < REALTIME_RESEARCH_IDS.length; i++) {
            names[i] = displayName(REALTIME_RESEARCH_IDS[i]);
        }
        return names;
    }

    @NonNull
    public static String displayName(int id) {
        switch (id) {
            case IonoSppNative.IONO_OFF:
                return "No ionospheric correction (OFF)";
            case IonoSppNative.IONO_KLOBUCHAR:
                return "GPS Klobuchar model (GPSK)";
            case IonoSppNative.IONO_IF12:
                return "Fixed-pair dual-frequency ionosphere-free combination (IF12)";
            case IonoSppNative.IONO_IFLC_AUTO:
                return "Automatic dual-frequency ionosphere-free combination (IFLC-Auto)";
            case IonoSppNative.IONO_TEC:
                return "Global ionosphere map correction (GIM; IONEX input)";
            case IonoSppNative.IONO_BDS_B1I:
                return "BDS Klobuchar model (BDSK)";
            case IonoSppNative.IONO_BDGIM:
                return "BeiDou Global Ionospheric Delay Model (BDGIM)";
            case IonoSppNative.IONO_NEQUICK:
                return "Galileo NeQuick-G model";
            case IonoSppNative.IONO_NTCMG:
                return "NTCM-G driven by Galileo effective ionization level";
            case IonoSppNative.IONO_SBAS:
                return "SBAS grid ionospheric correction (SBAS)";
            case IonoSppNative.IONO_RT_GIM:
                return "Real-time global ionosphere map correction (RT-GIM)";
            default:
                return "Unknown ionospheric processing strategy (" + id + ")";
        }
    }

    /** Concise, publication-oriented label used in charts and exported records. */
    @NonNull
    public static String shortName(int id) {
        switch (id) {
            case IonoSppNative.IONO_OFF: return "OFF";
            case IonoSppNative.IONO_KLOBUCHAR: return "GPSK";
            case IonoSppNative.IONO_IF12: return "IF12";
            case IonoSppNative.IONO_IFLC_AUTO: return "IFLC-Auto";
            case IonoSppNative.IONO_TEC: return "GIM";
            case IonoSppNative.IONO_BDS_B1I: return "BDSK";
            case IonoSppNative.IONO_BDGIM: return "BDGIM";
            case IonoSppNative.IONO_NEQUICK: return "NeQuick-G";
            case IonoSppNative.IONO_NTCMG: return "NTCM-G";
            case IonoSppNative.IONO_SBAS: return "SBAS";
            case IonoSppNative.IONO_RT_GIM: return "RT-GIM";
            default: return "UNKNOWN-" + id;
        }
    }

    /** Names for the 10 SPP series. */
    @NonNull
    public static String[] postProcessingResultNames() {
        String[] names = new String[POST_PROCESSING_IDS.length];
        for (int i = 0; i < POST_PROCESSING_IDS.length; i++) {
            names[i] = shortName(POST_PROCESSING_IDS[i]);
        }
        return names;
    }

    /** Converts historic/native spellings to the standard public label. */
    @NonNull
    public static String canonicalizeResultName(String value) {
        if (value == null) return "";
        String name = value.trim();
        if (name.isEmpty()) return "";
        String key = name.toUpperCase(Locale.ROOT).replace('_', '-');
        final String canonical;
        switch (key) {
            case "OFF": canonical = "OFF"; break;
            case "KLOBUCHAR":
            case "GPS KLOBUCHAR":
            case "GPSK": canonical = "GPSK"; break;
            case "IF12": canonical = "IF12"; break;
            case "IFLC-AUTO": canonical = "IFLC-Auto"; break;
            case "TEC":
            case "GIM":
            case "GIM (IONEX)": canonical = "GIM"; break;
            case "BDS-B1I":
            case "BDS-B1I BROADCAST":
            case "BDS KLOBUCHAR":
            case "BDSK": canonical = "BDSK"; break;
            case "BDGIM": canonical = "BDGIM"; break;
            case "NEQUICK":
            case "NEQUICK-G": canonical = "NeQuick-G"; break;
            case "NTCMG":
            case "NTCM-G": canonical = "NTCM-G"; break;
            case "SBAS": canonical = "SBAS"; break;
            case "RT-GIM": canonical = "RT-GIM"; break;
            default: canonical = name;
        }
        return canonical;
    }

    public static boolean isKnown(int id) {
        for (int candidate : IDS) if (candidate == id) return true;
        return false;
    }

    public static boolean isRealtimeResearchModel(int id) {
        for (int candidate : REALTIME_RESEARCH_IDS) if (candidate == id) return true;
        return false;
    }

    public static boolean contains(int[] values, int id) {
        if (values == null) return false;
        for (int value : values) if (value == id) return true;
        return false;
    }

    @NonNull
    static int[] selectForApp(int primary, int[] requested, boolean multi) {
        return BuildConfig.CPP_CORE ? CppRealtimeAdmission.selectModels(primary, requested, multi)
                : normalizeSelection(primary, requested, multi);
    }

    /** Returns unique known IDs in catalogue order, always including the primary model. */
    @NonNull
    public static int[] normalizeSelection(int primaryModel, int[] requested,
                                           boolean multiModelEnabled) {
        Set<Integer> selected = new LinkedHashSet<>();
        selected.add(isKnown(primaryModel) ? primaryModel : IonoSppNative.IONO_OFF);
        if (multiModelEnabled && requested != null) {
            for (int id : requested) {
                if (isRealtimeResearchModel(id)) selected.add(id);
            }
        }
        List<Integer> ordered = new ArrayList<>();
        for (int id : IDS) if (selected.contains(id)) ordered.add(id);
        int[] out = new int[ordered.size()];
        for (int i = 0; i < out.length; i++) out[i] = ordered.get(i);
        return out;
    }
}
