package com.ionores.spp;

import android.content.Context;
import android.content.SharedPreferences;

/** Shared IF12 fixed-pair and IFLC-Auto uncertainty options. */
public final class If12Options {
    private static final int[][] IDS={{1,2},{3},{4,5},{7,6,8,11},{9,10}};
    private static final String[][] LABELS={{"GPS L1/L2","GPS L1/L5"},{"GLONASS G1/G2"},
        {"Galileo E1/E5a","Galileo E1/E5b"},
        {"BDS B1I/B2I","BDS B1I/B3I","BDS B1C/B2a","BDS B1I/B2a"},
        {"QZSS L1/L2","QZSS L1/L5"}};
    private final int[] pairs;
    public final boolean legacyCompatibility, covarianceBound;
    public If12Options(int[] pairs, boolean legacy, boolean bound) {
        this(pairs, legacy, bound, false);
    }

    private If12Options(int[] pairs, boolean legacy, boolean bound, boolean nativePolicy) {
        if (pairs == null || pairs.length != 5) throw new IllegalArgumentException("Five fixed pairs required");
        this.pairs = pairs.clone();
        legacyCompatibility = legacy;
        covarianceBound = bound;
        int invalid = nativePolicy ? IonoSppNative.invalidIf12Pair(this.pairs) : invalidLegacyPair(this.pairs);
        if (invalid >= 0) throw new IllegalArgumentException("Invalid constellation/pair at " + invalid);
    }

    private static int invalidLegacyPair(int[] pairs) {
        for (int i = 0; i < IDS.length; i++) {
            boolean valid = false;
            for (int id : IDS[i]) if (pairs[i] == id) valid = true;
            if (!valid) return i;
        }
        return -1;
    }

    public int[] pairs(){return pairs.clone();}
    public static If12Options defaults(){return new If12Options(new int[]{1,3,4,7,9},false,false);}
    public static If12Options historical(){return new If12Options(new int[]{1,3,4,7,9},true,false);}
    public String description(){
        StringBuilder s=new StringBuilder();for(int i=0;i<5;i++)for(int k=0;k<IDS[i].length;k++)
            if(pairs[i]==IDS[i][k])s.append(s.length()>0?"; ":"").append(LABELS[i][k]);
        return s+"; policy="+(legacyCompatibility?"EXPLICIT_LEGACY":"UNIFIED_FULL_PSTD")+
            "; covariance="+(covarianceBound?"UNKNOWN_UPPER_BOUND":"UNKNOWN_DIAGONAL_ASSUMPTION")+"; auto_selector=BASELINE_ONLY";
    }
    public static If12Options load(Context c){
        SharedPreferences p=c.getSharedPreferences("if12_options_v1",Context.MODE_PRIVATE);
        // Retire both v17 trial/shadow values, preserving all fixed-pair settings.
        if(p.contains("auto_policy"))p.edit().remove("auto_policy").apply();
        boolean nativePolicy = BuildConfig.CPP_CORE;
        int[] defaults = nativePolicy ? IonoSppNative.defaultIf12Pairs() : defaults().pairs();
        int[] pairs = defaults.clone();
        for (int i = 0; i < pairs.length; i++) pairs[i] = p.getInt("pair" + i, pairs[i]);
        try {
            return new If12Options(pairs, p.getBoolean("legacy", false), p.getBoolean("bound", false), nativePolicy);
        } catch (IllegalArgumentException invalidPrefs) {
            return new If12Options(defaults, false, false, nativePolicy);
        }
    }
}
