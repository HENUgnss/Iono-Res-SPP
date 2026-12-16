package com.ionores.spp;

/** JNI for navigation clock state. Its owning Android callback serializes access. */
final class CppNavClock implements AutoCloseable {
    long handle;

    CppNavClock() {
        handle = create();
        if (handle == 0) throw new OutOfMemoryError("Could not allocate native navigation clock");
    }

    @Override
    public void close() {
        destroy(handle);
        handle = 0;
    }

    private static native long create();
    private static native void destroy(long handle);
    static native void resetGlonass(long handle);
    static native int[] updateGlonass(long handle, long time, long fullBias, double bias,
                                     int discontinuity, long elapsed, int[] svids, double[] frequencies);
    static native int updateSbas(long handle, boolean hasClock, long time, long fullBias,
                                 double bias, int discontinuity, long elapsed, double uncertaintyNanos);
    static native double[] feedSbas(long handle, int prn, int status, int type, byte[] data,
                                    long elapsed, long sequence);
}
