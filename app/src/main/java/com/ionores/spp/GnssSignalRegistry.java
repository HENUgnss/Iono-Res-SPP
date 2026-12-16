package com.ionores.spp;

/** Standard RINEX signal identity, independent of handset model and navigation availability.
 * Slots are the native RINEX band slots; the observation code is never inferred from
 * frequency alone. Unknown attributes are deliberately not converted to a different code.
 */
final class GnssSignalRegistry {
    private GnssSignalRegistry() {}
    private static final double TOLERANCE_HZ = 10_000.0;
    private static final String[] CODES = {"", "1C", "1P", "1W", "1Y", "1M", "1N",
        "1S", "1L", "1E", "1A", "1B", "1X", "1Z", "2C", "2D", "2S", "2L",
        "2X", "2P", "2W", "2Y", "2M", "2N", "5I", "5Q", "5X", "7I", "7Q",
        "7X", "6A", "6B", "6C", "6X", "6Z", "6S", "6L", "8I", "8Q", "8X",
        "2I", "2Q", "6I", "6Q", "3I", "3Q", "3X", "1I", "1Q", "5A", "5B",
        "5C", "9A", "9B", "9C", "9X", "1D", "5D", "5P", "7D", "7P", "7Z",
        "8D", "8P", "4A", "4B", "4X", "6E", "6D", "6P", "5Z"};

    static String observationCode(int code) {
        return code > 0 && code < CODES.length ? CODES[code] : "";
    }
    static int normalizeQzssLnavSvid(int svid) {
        switch(svid){case 203:return 196;case 204:return 197;case 205:return 200;case 206:return 201;default:return svid;}
    }
    private static int code(String band, String attribute) {
        for (int i = 1; i < CODES.length; i++)
            if (CODES[i].equals(band + attribute)) return i;
        return 0;
    }
    private static boolean near(double hz, double mhz) {
        return Math.abs(hz - mhz * 1e6) <= TOLERANCE_HZ;
    }
    private static int[] entry(int slot, String band, String allowed, String attribute) {
        if (attribute.length() != 1 || !allowed.contains(attribute)) return null;
        int c = code(band, attribute);
        return c == 0 ? null : new int[]{slot, c};
    }
    private static boolean fdma(double hz, double base, double step) {
        int channel = (int)Math.rint((hz - base) / step);
        return channel >= -7 && channel <= 6 && Math.abs(hz - base - channel * step) <= TOLERANCE_HZ;
    }
    static int[] map(int system, double hz, String rawAttribute) {
        if (!Double.isFinite(hz) || hz <= 0) return null;
        String a = rawAttribute == null ? "" : rawAttribute.trim().toUpperCase(java.util.Locale.US);
        switch (system) {
        case 1: // GPS
        case 4: // QZSS
            if (near(hz, 1575.42)) return entry(0,"1",system == 1 ? "CSLXPWY" : "CESLX",a);
            if (near(hz, 1227.60)) return entry(1,"2",system == 1 ? "SLXCPWY" : "SLX",a);
            if (near(hz, 1176.45)) return entry(2,"5","IQX",a);
            return null;
        case 6: // Galileo open service
            if (near(hz, 1575.42)) return entry(0,"1","BCX",a);
            if (near(hz, 1176.45)) return entry(2,"5","IQX",a);
            if (near(hz, 1207.14)) return entry(4,"7","IQX",a);
            return null;
        case 5: // BeiDou; B2I and B2b share a carrier, not an identity.
            if (near(hz, 1561.098)) return entry(1,"2","IQX",a);
            if (near(hz, 1575.42)) return entry(0,"1","DPX",a);
            if (near(hz, 1176.45)) return entry(2,"5","DPX",a);
            if (near(hz, 1268.52)) return entry(3,"6","IQX",a);
            if (near(hz, 1207.14)) return entry(4,"7","IQX",a);
            return null;
        case 3: // GLONASS FDMA, checked on the channel grid, not a broad interval.
            if (fdma(hz,1602e6,0.5625e6)) return entry(0,"1","CP",a);
            if (fdma(hz,1246e6,0.4375e6)) return entry(1,"2","CP",a);
            return null;
        default: return null;
        }
    }

    /** RINEX identity for extensions whose SPP models are not admitted yet. */
    static int recordingExtension(int system,double hz,String attribute) {
        if(!Double.isFinite(hz)||attribute==null)return 0;
        String a=attribute.trim().toUpperCase(java.util.Locale.US);int[] e=null;
        if(system==6) {
            if(near(hz,1278.75))e=entry(3,"6","BCX",a);
            else if(near(hz,1191.795))e=entry(3,"8","IQX",a);
        }else if(system==5) {
            if(near(hz,1207.14))e=entry(4,"7","DPZ",a);
            else if(near(hz,1191.795))e=entry(3,"8","DPX",a);
        }else if(system==3) {
            if(near(hz,1600.995))e=entry(0,"4","ABX",a);
            else if(near(hz,1248.06))e=entry(1,"6","ABX",a);
            else if(near(hz,1202.025))e=entry(2,"3","IQX",a);
        }
        return e==null?0:e[1];
    }
}
