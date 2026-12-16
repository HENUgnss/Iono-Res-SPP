package com.ionores.spp;

import androidx.annotation.NonNull;

import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.TimeZone;

/** Creates unambiguous, stable directory names for realtime research sessions. */
final class RealtimeSessionNaming {
    private RealtimeSessionNaming() {}

    @NonNull
    static String build(long timestampMs, int primaryModel, int[] requestedModels,
                        boolean multiModelEnabled) {
        SimpleDateFormat format = new SimpleDateFormat(
                "yyyyMMdd'T'HHmmss.SSS'Z'", Locale.US);
        format.setTimeZone(TimeZone.getTimeZone("UTC"));
        int[] selected = RealtimeIonoModelCatalog.selectForApp(
                primaryModel, requestedModels, multiModelEnabled);
        String primary = modelToken(primaryModel);
        if (multiModelEnabled && selected.length > 1) {
            return "session_" + format.format(new Date(timestampMs))
                    + "_multimodel_" + selected.length + "_primary-" + primary;
        }
        return "session_" + format.format(new Date(timestampMs))
                + "_single_" + primary;
    }

    @NonNull
    private static String modelToken(int modelId) {
        switch (modelId) {
            case IonoSppNative.IONO_OFF: return "off";
            case IonoSppNative.IONO_KLOBUCHAR: return "gpsk";
            case IonoSppNative.IONO_IF12: return "if12";
            case IonoSppNative.IONO_TEC: return "gim";
            case IonoSppNative.IONO_BDGIM: return "bdgim";
            case IonoSppNative.IONO_NEQUICK: return "nequick-g";
            case IonoSppNative.IONO_NTCMG: return "ntcm-g";
            case IonoSppNative.IONO_SBAS: return "sbas";
            case IonoSppNative.IONO_IFLC_AUTO: return "iflc-auto";
            case IonoSppNative.IONO_RT_GIM: return "rt-gim";
            case IonoSppNative.IONO_BDS_B1I: return "bdsk";
            default: return "unknown-" + modelId;
        }
    }
}
