package com.ionores.spp;

import androidx.annotation.NonNull;

import java.io.ByteArrayOutputStream;
import java.util.LinkedHashSet;
import java.util.Set;

/** Small independent RTCM3 validator used by the NTRIP connection test. */
final class Rtcm3FrameScanner implements AutoCloseable {
    private final ByteArrayOutputStream pending = new ByteArrayOutputStream();
    private final Set<Integer> messageTypes = new LinkedHashSet<>();
    private long receivedBytes;
    private int validFrames;
    private long nativeScanner;

    static Rtcm3FrameScanner forApp() {
        Rtcm3FrameScanner scanner = new Rtcm3FrameScanner();
        if (BuildConfig.CPP_CORE) {
            scanner.nativeScanner = createNative();
            if (scanner.nativeScanner == 0) throw new OutOfMemoryError("RTCM frame scanner");
        }
        return scanner;
    }

    @Override public void close() {
        if (nativeScanner != 0) {
            closeNative(nativeScanner);
            nativeScanner = 0;
        }
    }

    private static native long createNative();
    private static native void closeNative(long handle);
    private static native void acceptNative(long handle, byte[] data, int offset, int length);
    private static native long bytesNative(long handle);
    private static native int framesNative(long handle);
    private static native String typesNative(long handle);

    void accept(byte[] data, int offset, int length) {
        if (nativeScanner != 0) {
            acceptNative(nativeScanner, data, offset, length);
            return;
        }
        if (length <= 0) return;
        receivedBytes += length;
        pending.write(data, offset, length);
        scan();
    }

    long receivedBytes() {
        return nativeScanner != 0 ? bytesNative(nativeScanner) : receivedBytes;
    }

    int validFrames() {
        return nativeScanner != 0 ? framesNative(nativeScanner) : validFrames;
    }

    @NonNull
    String messageTypesText() {
        return nativeScanner != 0 ? typesNative(nativeScanner)
                : messageTypes.isEmpty() ? "none" : messageTypes.toString();
    }

    private void scan() {
        byte[] bytes = pending.toByteArray();
        int index = 0;
        while (index + 6 <= bytes.length) {
            if ((bytes[index] & 0xff) != 0xd3) {
                index++;
                continue;
            }
            int payloadLength = ((bytes[index + 1] & 0x03) << 8) | (bytes[index + 2] & 0xff);
            int frameLength = payloadLength + 6;
            if (index + frameLength > bytes.length) break;
            int expected = ((bytes[index + frameLength - 3] & 0xff) << 16)
                    | ((bytes[index + frameLength - 2] & 0xff) << 8)
                    | (bytes[index + frameLength - 1] & 0xff);
            int actual = crc24q(bytes, index, frameLength - 3);
            if (actual == expected) {
                validFrames++;
                if (payloadLength >= 2) {
                    int type = ((bytes[index + 3] & 0xff) << 4)
                            | ((bytes[index + 4] & 0xf0) >> 4);
                    messageTypes.add(type);
                }
                index += frameLength;
            } else {
                index++;
            }
        }
        pending.reset();
        if (index < bytes.length) pending.write(bytes, index, bytes.length - index);
        if (pending.size() > 4096) pending.reset();
    }

    private static int crc24q(byte[] data, int offset, int length) {
        int crc = 0;
        for (int i = 0; i < length; i++) {
            crc ^= (data[offset + i] & 0xff) << 16;
            for (int bit = 0; bit < 8; bit++) {
                crc <<= 1;
                if ((crc & 0x1000000) != 0) crc ^= 0x1864cfb;
            }
        }
        return crc & 0xffffff;
    }
}
