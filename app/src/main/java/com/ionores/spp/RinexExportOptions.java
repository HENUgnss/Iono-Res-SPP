package com.ionores.spp;

import android.content.Context;
import android.content.SharedPreferences;

/** User choices, snapshotted when a recording/session starts. */
final class RinexExportOptions {
    private static final String PREFS="rinex_export";
    private static final String OBS="observation_enabled";
    private static final String NAV="navigation_enabled";
    final boolean observation;
    final boolean navigation;

    private RinexExportOptions(boolean observation,boolean navigation) {
        this.observation=observation;this.navigation=navigation;
    }
    static RinexExportOptions load(Context context) {
        SharedPreferences p=context.getApplicationContext().getSharedPreferences(PREFS,Context.MODE_PRIVATE);
        return new RinexExportOptions(p.getBoolean(OBS,false),p.getBoolean(NAV,false));
    }
    static void save(Context context,boolean observation,boolean navigation) {
        context.getApplicationContext().getSharedPreferences(PREFS,Context.MODE_PRIVATE).edit()
                .putBoolean(OBS,observation).putBoolean(NAV,navigation).apply();
    }
}
