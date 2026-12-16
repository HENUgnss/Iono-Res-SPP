package com.ionores.spp;

/** JNI implementation selected by the Android C++ build. */
final class CppGpsLnav implements AndroidGpsNavMessageStore.FrameDecoder {
    @Override
    public AndroidGpsNavMessageStore.DecodedFrame decode(byte[] bytes, boolean parityFirstOnly) {
        AndroidGpsNavMessageStore.DecodedFrame frame = new AndroidGpsNavMessageStore.DecodedFrame();
        int layout = decodeFrame(bytes, parityFirstOnly, frame.metadata, frame.values);
        if (layout == 1) frame.layout = AndroidGpsNavMessageStore.LnavLayout.STANDARD;
        if (layout == 2) frame.layout = AndroidGpsNavMessageStore.LnavLayout.MTK_PARITY_FIRST;
        return frame;
    }

    private static native int decodeFrame(byte[] bytes, boolean parityFirstOnly,
                                          int[] metadata, double[] values);
}
