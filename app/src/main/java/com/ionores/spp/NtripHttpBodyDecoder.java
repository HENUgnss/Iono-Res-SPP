package com.ionores.spp;

import androidx.annotation.NonNull;

import java.io.ByteArrayOutputStream;
import java.io.IOException;

/** Incrementally removes HTTP/1.1 chunk framing from an NTRIP response body. */
final class NtripHttpBodyDecoder implements AutoCloseable {
    interface Consumer {
        void accept(byte[] data, int offset, int length) throws Exception;
    }

    private static final int READ_SIZE = 0;
    private static final int READ_DATA = 1;
    private static final int EXPECT_DATA_CR = 2;
    private static final int EXPECT_DATA_LF = 3;
    private static final int READ_TRAILER = 4;
    private static final int FINISHED = 5;

    private final boolean chunked;
    private final ByteArrayOutputStream line = new ByteArrayOutputStream();
    private int state;
    private int remaining;
    private long nativeBody;

    NtripHttpBodyDecoder(boolean chunked) {
        this.chunked = chunked;
        this.state = chunked ? READ_SIZE : READ_DATA;
    }

    static NtripHttpBodyDecoder forApp(boolean chunked) {
        NtripHttpBodyDecoder decoder = new NtripHttpBodyDecoder(chunked);
        if (BuildConfig.CPP_CORE) {
            decoder.nativeBody = createNative(chunked);
            if (decoder.nativeBody == 0) throw new OutOfMemoryError("NTRIP body decoder");
        }
        return decoder;
    }

    @Override public void close() {
        if (nativeBody != 0) {
            closeNative(nativeBody);
            nativeBody = 0;
        }
    }

    private static native long createNative(boolean chunked);
    private static native void closeNative(long handle);
    private static native void acceptNative(long handle, byte[] data, int offset, int length,
                                             Consumer consumer) throws Exception;

    void accept(@NonNull byte[] data, int offset, int length,
                @NonNull Consumer consumer) throws Exception {
        if (nativeBody != 0) {
            acceptNative(nativeBody, data, offset, length, consumer);
            return;
        }
        if (!chunked) {
            if (length > 0) consumer.accept(data, offset, length);
            return;
        }
        int index = offset;
        int end = offset + length;
        while (index < end && state != FINISHED) {
            if (state == READ_SIZE || state == READ_TRAILER) {
                byte value = data[index++];
                line.write(value);
                if (line.size() > 8192) throw new IOException("HTTP chunk line exceeds 8 KiB");
                byte[] bytes = line.toByteArray();
                int size = bytes.length;
                if (size >= 2 && bytes[size - 2] == '\r' && bytes[size - 1] == '\n') {
                    if (state == READ_TRAILER) {
                        boolean blank = size == 2;
                        line.reset();
                        if (blank) state = FINISHED;
                    } else {
                        remaining = parseSize(bytes, size - 2);
                        line.reset();
                        state = remaining == 0 ? READ_TRAILER : READ_DATA;
                    }
                }
                continue;
            }
            if (state == READ_DATA) {
                int take = Math.min(remaining, end - index);
                if (take > 0) consumer.accept(data, index, take);
                index += take;
                remaining -= take;
                if (remaining == 0) state = EXPECT_DATA_CR;
                continue;
            }
            if (state == EXPECT_DATA_CR) {
                if (data[index++] != '\r') throw new IOException("Invalid HTTP chunk terminator");
                state = EXPECT_DATA_LF;
                continue;
            }
            if (state == EXPECT_DATA_LF) {
                if (data[index++] != '\n') throw new IOException("Invalid HTTP chunk terminator");
                state = READ_SIZE;
            }
        }
    }

    private static int parseSize(byte[] bytes, int length) throws IOException {
        long size = 0;
        boolean found = false;
        for (int i = 0; i < length && bytes[i] != ';'; i++) {
            int value;
            byte c = bytes[i];
            if (c >= '0' && c <= '9') value = c - '0';
            else if (c >= 'a' && c <= 'f') value = 10 + c - 'a';
            else if (c >= 'A' && c <= 'F') value = 10 + c - 'A';
            else throw new IOException("Invalid HTTP chunk size");
            found = true;
            size = (size << 4) | value;
            if (size > Integer.MAX_VALUE) throw new IOException("HTTP chunk is too large");
        }
        if (!found) throw new IOException("Missing HTTP chunk size");
        return (int) size;
    }
}
