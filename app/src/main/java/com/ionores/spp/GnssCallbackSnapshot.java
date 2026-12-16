package com.ionores.spp;

import android.location.GnssMeasurementsEvent;
import android.location.GnssNavigationMessage;
import android.os.Parcel;
import android.os.Parcelable;
import android.os.SystemClock;
import java.security.MessageDigest;
import java.util.concurrent.atomic.AtomicLong;

/** Immutable ingress envelope. Every consumer receives its own Parcelable copy. */
public final class GnssCallbackSnapshot {
    private static final AtomicLong SEQUENCE = new AtomicLong();
    public final long utcMillis, elapsedNanos, sequence;
    private final byte[] parcel;
    private final boolean navigation;
    public final String payloadSha256;

    private GnssCallbackSnapshot(Parcelable value, boolean navigation) {
        utcMillis=System.currentTimeMillis();elapsedNanos=SystemClock.elapsedRealtimeNanos();
        sequence=SEQUENCE.incrementAndGet();this.navigation=navigation;
        Parcel p=Parcel.obtain();
        try { value.writeToParcel(p,0);parcel=p.marshall(); } finally {p.recycle();}
        payloadSha256=navigation?sha256(navigationMessage().getData()):sha256(parcel);
    }
    public static GnssCallbackSnapshot navigation(GnssNavigationMessage value){
        return new GnssCallbackSnapshot(value,true);
    }
    public static GnssCallbackSnapshot measurements(GnssMeasurementsEvent value){
        return new GnssCallbackSnapshot(value,false);
    }
    private <T> T copy(Parcelable.Creator<T> creator){
        Parcel p=Parcel.obtain();
        try {p.unmarshall(parcel,0,parcel.length);p.setDataPosition(0);return creator.createFromParcel(p);}
        finally {p.recycle();}
    }
    public GnssNavigationMessage navigationMessage(){
        if(!navigation)throw new IllegalStateException("measurement envelope");
        return copy(GnssNavigationMessage.CREATOR);
    }
    public GnssMeasurementsEvent measurementsEvent(){
        if(navigation)throw new IllegalStateException("navigation envelope");
        return copy(GnssMeasurementsEvent.CREATOR);
    }
    private static String sha256(byte[] bytes){
        if (BuildConfig.CPP_CORE) return ResearchText.sha256(bytes);
        try {byte[] digest=MessageDigest.getInstance("SHA-256").digest(bytes);
            StringBuilder s=new StringBuilder(64);for(byte b:digest)s.append(String.format(java.util.Locale.US,"%02x",b&255));return s.toString();
        }catch(java.security.NoSuchAlgorithmException impossible){throw new AssertionError(impossible);}
    }
}
