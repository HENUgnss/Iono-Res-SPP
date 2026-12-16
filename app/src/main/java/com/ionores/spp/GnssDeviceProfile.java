package com.ionores.spp;

/** Compatibility evidence is limited to these handset/HAL samples. */
final class GnssDeviceProfile {
    private GnssDeviceProfile() {}
    static boolean mtkBdsD1Mislabel(String maker,String model) {
        String m=maker==null?"":maker.trim(),d=model==null?"":model.trim();
        return (m.equalsIgnoreCase("Xiaomi")||m.equalsIgnoreCase("Redmi")) &&
                (d.equalsIgnoreCase("23078RKD5C")||d.equalsIgnoreCase("Redmi K60 Ultra"));
    }
}
