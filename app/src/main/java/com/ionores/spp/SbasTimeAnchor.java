package com.ionores.spp;

/** Pure time arithmetic; receipt estimates are never labelled transmit epochs. */
final class SbasTimeAnchor {
    private SbasTimeAnchor() {}
    static double gpsSeconds(long time,long fullBias,double bias) {
        if(fullBias==Long.MIN_VALUE||!Double.isFinite(bias))return Double.NaN;
        try {return (Math.subtractExact(time,fullBias)*1e-9)-bias*1e-9;}
        catch(ArithmeticException bad){return Double.NaN;}
    }
    static double[] extrapolate(int week,double tow,long anchor,long ingress,long maxAge) {
        if(week<=0||!Double.isFinite(tow)||tow<0||tow>=604800||anchor<=0||
                ingress<anchor||ingress-anchor>maxAge)return null;
        double seconds=tow+(ingress-anchor)*1e-9;
        int carry=(int)Math.floor(seconds/604800);
        return new double[]{week+carry,seconds-carry*604800};
    }
}
