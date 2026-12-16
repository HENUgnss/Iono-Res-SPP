package com.ionores.spp;

/** Owns the native GPS or QZSS decoder for the lifetime of a capture service. */
final class CppLnavSession implements AndroidGpsNavMessageStore.LnavSession {
    private long handle;

    CppLnavSession(boolean qzss) {
        handle = create(qzss);
        if (handle == 0) throw new OutOfMemoryError("Could not allocate native LNAV decoder");
    }

    @Override public synchronized int feed(int svid, int status, int subframe, byte[] data) {
        if (handle == 0) return 0;
        return feedNative(handle, svid, status, subframe, data);
    }

    @Override public synchronized String summary() {
        return summaryNative(handle);
    }

    @Override public synchronized boolean hasEphemeris() {
        return hasEphemerisNative(handle);
    }

    @Override public synchronized void close() {
        destroy(handle);
        handle = 0;
    }

    private static native long create(boolean qzss);
    private static native void destroy(long handle);
    private static native int feedNative(long handle, int svid, int status, int subframe,
                                         byte[] data);
    private static native String summaryNative(long handle);
    private static native boolean hasEphemerisNative(long handle);
}
