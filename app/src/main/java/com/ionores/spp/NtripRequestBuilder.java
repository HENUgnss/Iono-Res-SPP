package com.ionores.spp;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;

import java.nio.charset.CharsetEncoder;
import java.nio.charset.StandardCharsets;

/** Builds the exact NTRIP v2 request bytes sent to the fixed CDDIS endpoint. */
final class NtripRequestBuilder {
    static final String USER_AGENT = "NTRIP IonoSpp/1.0 (Android)";

    private NtripRequestBuilder() {
    }

    static byte[] buildForApp(String host, String mountPoint, String version,
                              String username, String password, String gga) {
        if (!BuildConfig.CPP_CORE) return build(host, mountPoint, version, username, password, gga);
        IonoSppNative.ensureLoaded();
        return buildNative(host, mountPoint, version, username, password, gga);
    }

    private static native byte[] buildNative(String host, String mountPoint, String version,
                                             String username, String password, String gga);

    @NonNull
    static byte[] build(@NonNull String host,
                        @NonNull String mountPoint,
                        @NonNull String ntripVersion,
                        @NonNull String username,
                        @NonNull String password,
                        @Nullable String ntripGga) {
        String safeHost = requireHeaderValue("host", host);
        String safeVersion = requireHeaderValue("Ntrip-Version", ntripVersion);
        String safeUser = requireCredential("username", username, true);
        String safePassword = requireCredential("password", password, false);
        String path = normalizeMountPoint(mountPoint);

        CharsetEncoder latin1 = StandardCharsets.ISO_8859_1.newEncoder();
        String userPass = safeUser + ":" + safePassword;
        if (!latin1.canEncode(userPass)) {
            throw new IllegalArgumentException("NTRIP credentials are not ISO-8859-1 encodable");
        }
        String authorization = encodeBase64(userPass.getBytes(StandardCharsets.ISO_8859_1));

        StringBuilder request = new StringBuilder(384);
        request.append("GET /").append(path).append(" HTTP/1.1\r\n");
        request.append("Host: ").append(safeHost).append("\r\n");
        request.append("Ntrip-Version: ").append(safeVersion).append("\r\n");
        request.append("User-Agent: ").append(USER_AGENT).append("\r\n");
        request.append("Authorization: Basic ").append(authorization).append("\r\n");
        if (ntripGga != null && !ntripGga.trim().isEmpty()) {
            request.append("Ntrip-GGA: ").append(requireSingleLineGga(ntripGga)).append("\r\n");
        }
        /* In an NTRIP v2 request, "close" describes connection reuse
         * after this response; it does not truncate the streaming body. */
        request.append("Connection: close\r\n\r\n");
        return request.toString().getBytes(StandardCharsets.ISO_8859_1);
    }

    @NonNull
    private static String normalizeMountPoint(@NonNull String value) {
        String path = value.trim();
        while (path.startsWith("/")) path = path.substring(1);
        while (path.endsWith("/")) path = path.substring(0, path.length() - 1);
        if (path.isEmpty() || path.indexOf(' ') >= 0 || containsControl(path)) {
            throw new IllegalArgumentException("Invalid NTRIP mountpoint");
        }
        return path;
    }

    @NonNull
    private static String requireHeaderValue(@NonNull String name, @NonNull String value) {
        String result = value.trim();
        if (result.isEmpty() || containsControl(result)) {
            throw new IllegalArgumentException("Invalid " + name);
        }
        return result;
    }

    @NonNull
    private static String requireCredential(@NonNull String name,
                                            @NonNull String value,
                                            boolean rejectColon) {
        if (value.isEmpty() || containsControl(value) || (rejectColon && value.indexOf(':') >= 0)) {
            throw new IllegalArgumentException("Invalid NTRIP " + name);
        }
        return value;
    }

    @NonNull
    private static String requireSingleLineGga(@NonNull String value) {
        String result = value.trim();
        if (!result.startsWith("$") || containsControl(result)) {
            throw new IllegalArgumentException("Invalid Ntrip-GGA value");
        }
        return result;
    }

    private static boolean containsControl(@NonNull String value) {
        for (int i = 0; i < value.length(); i++) {
            char c = value.charAt(i);
            if (c < 0x20 || c == 0x7f) return true;
        }
        return false;
    }

    @NonNull
    private static String encodeBase64(byte[] bytes) {
        final char[] alphabet = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/"
                .toCharArray();
        StringBuilder output = new StringBuilder(((bytes.length + 2) / 3) * 4);
        for (int i = 0; i < bytes.length; i += 3) {
            int a = bytes[i] & 0xff;
            int b = i + 1 < bytes.length ? bytes[i + 1] & 0xff : 0;
            int c = i + 2 < bytes.length ? bytes[i + 2] & 0xff : 0;
            output.append(alphabet[a >>> 2]);
            output.append(alphabet[((a & 0x03) << 4) | (b >>> 4)]);
            output.append(i + 1 < bytes.length
                    ? alphabet[((b & 0x0f) << 2) | (c >>> 6)] : '=');
            output.append(i + 2 < bytes.length ? alphabet[c & 0x3f] : '=');
        }
        return output.toString();
    }
}
