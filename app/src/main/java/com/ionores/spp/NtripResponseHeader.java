package com.ionores.spp;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;

import java.io.EOFException;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.util.function.BooleanSupplier;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/** Parsed, case-insensitive NTRIP/HTTP response metadata. */
final class NtripResponseHeader {
    final int statusCode;
    @NonNull final String reasonPhrase;
    @NonNull private final Map<String, String> fields;
    @Nullable private final int[] nativeFields;

    private NtripResponseHeader(int statusCode,
                                @NonNull String reasonPhrase,
                                @NonNull Map<String, String> fields) {
        this.statusCode = statusCode;
        this.reasonPhrase = reasonPhrase;
        this.fields = Collections.unmodifiableMap(fields);
        this.nativeFields = null;
    }

    private NtripResponseHeader(int[] fields) {
        this.statusCode = fields[0];
        this.reasonPhrase = "";
        this.fields = Collections.emptyMap();
        this.nativeFields = fields;
    }

    static NtripResponseHeader parseForApp(byte[] data, int length) {
        return BuildConfig.CPP_CORE ? new NtripResponseHeader(parseNative(data, length))
                : parse(new String(data, 0, length, StandardCharsets.ISO_8859_1));
    }

    static final class ReadResult {
        final NtripResponseHeader header;
        final byte[] bodyPrefix;

        ReadResult(NtripResponseHeader header, byte[] bodyPrefix) {
            this.header = header;
            this.bodyPrefix = bodyPrefix;
        }
    }

    static ReadResult read(InputStream input, byte[] buffer, BooleanSupplier active,
                           String prematureEof) throws IOException {
        long handle = createHeader();
        if (handle == 0) throw new OutOfMemoryError("NTRIP response header");
        try {
            while (active.getAsBoolean()) {
                int count = input.read(buffer);
                if (count <= 0) throw new EOFException(prematureEof);
                byte[][] response = appendHeader(handle, buffer, count);
                if (response != null) {
                    return new ReadResult(parseForApp(response[0], response[0].length), response[1]);
                }
            }
            throw new EOFException("NTRIP TLS header not complete");
        } finally {
            destroyHeader(handle);
        }
    }

    private static native long createHeader();
    private static native void destroyHeader(long handle);
    private static native byte[][] appendHeader(long handle, byte[] data, int length) throws IOException;
    static native boolean needsProbeBytes(int validFrames, long bytes);
    static final int PROBE_AUTH_FAILURE = 1, PROBE_HTTP_FAILURE = 2,
            PROBE_NO_RTCM = 3, PROBE_VERIFIED = 4;

    static int probeDecisionForApp(int status, int frames) {
        if (BuildConfig.CPP_CORE) return probeDecisionNative(status, frames);
        if (status == 401) return PROBE_AUTH_FAILURE;
        if (status != 200) return PROBE_HTTP_FAILURE;
        return frames > 0 ? PROBE_VERIFIED : PROBE_NO_RTCM;
    }

    private static native int probeDecisionNative(int status, int frames);
    private static native int[] parseNative(byte[] data, int length);

    @NonNull
    static NtripResponseHeader parse(@NonNull String rawHeader) {
        String[] lines = rawHeader.split("\\r?\\n");
        if (lines.length == 0) return new NtripResponseHeader(-1, "", new LinkedHashMap<>());
        String statusLine = lines[0].trim();
        int status = NtripEndpoint.parseHttpStatus(statusLine);
        String reason = "";
        String[] statusParts = statusLine.split("\\s+", 3);
        if (statusParts.length >= 3) reason = statusParts[2];
        else if (statusLine.equalsIgnoreCase("ICY 200 OK")) reason = "OK";

        Map<String, String> fields = new LinkedHashMap<>();
        for (int i = 1; i < lines.length; i++) {
            int colon = lines[i].indexOf(':');
            if (colon <= 0) continue;
            String name = lines[i].substring(0, colon).trim().toLowerCase(Locale.ROOT);
            String value = lines[i].substring(colon + 1).trim();
            if (!name.isEmpty()) fields.merge(name, value, (a, b) -> a + ", " + b);
        }
        return new NtripResponseHeader(status, reason, fields);
    }

    @Nullable
    String value(@NonNull String name) {
        return fields.get(name.toLowerCase(Locale.ROOT));
    }

    boolean isChunked() {
        if (nativeFields != null) return nativeFields[1] != 0;
        String value = value("transfer-encoding");
        return value != null && value.toLowerCase(Locale.ROOT).contains("chunked");
    }

    @NonNull
    String safeAuthenticationDiagnostic() {
        if (nativeFields != null) {
            if (nativeFields[2] == 0) return "challenge=none";
            return "challenge=" + (nativeFields[2] == 1 ? "Basic" : "other")
                    + " charset=" + (nativeFields[3] != 0 ? "UTF-8" : "unspecified");
        }
        String challenge = value("www-authenticate");
        if (challenge == null || challenge.isEmpty()) return "challenge=none";
        String lower = challenge.toLowerCase(Locale.ROOT);
        String scheme = lower.startsWith("basic") ? "Basic" : "other";
        String charset = lower.contains("charset=\"utf-8\"") || lower.contains("charset=utf-8")
                ? "UTF-8" : "unspecified";
        return "challenge=" + scheme + " charset=" + charset;
    }
}
