package com.ionores.spp;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;

import java.io.File;
import java.util.ArrayList;
import java.util.List;

/** Encodes the three complementary legacy CODE DCB products across JNI. */
final class LegacyDcbFileSet {
    private static final String SEPARATOR = "|";

    private LegacyDcbFileSet() {}

    @NonNull
    static String join(@NonNull List<String> paths) {
        StringBuilder out = new StringBuilder();
        for (String path : paths) {
            if (path == null || path.trim().isEmpty()) continue;
            if (out.length() > 0) out.append(SEPARATOR);
            out.append(path.trim());
        }
        return out.toString();
    }

    @NonNull
    static List<String> split(@Nullable String pathSet) {
        List<String> paths = new ArrayList<>();
        if (pathSet == null || pathSet.trim().isEmpty()) return paths;
        for (String path : pathSet.split("\\|", -1)) {
            path = path.trim();
            if (!path.isEmpty()) paths.add(path);
        }
        return paths;
    }

    static boolean readableForApp(@Nullable String pathSet) {
        return BuildConfig.CPP_CORE ? pathSet != null && readableNative(
                pathSet.getBytes(java.nio.charset.StandardCharsets.UTF_8)) : allReadableFiles(pathSet);
    }

    private static native boolean readableNative(byte[] paths);

    static boolean allReadableFiles(@Nullable String pathSet) {
        List<String> paths = split(pathSet);
        if (paths.isEmpty()) return false;
        for (String path : paths) {
            File file = new File(path);
            if (!file.isFile() || !file.canRead() || file.length() <= 0L) return false;
        }
        return true;
    }

    @NonNull
    static String basenames(@Nullable String pathSet) {
        List<String> names = new ArrayList<>();
        for (String path : split(pathSet)) names.add(new File(path).getName());
        return joinWith(names, ", ");
    }

    @NonNull
    private static String joinWith(@NonNull List<String> values, @NonNull String separator) {
        StringBuilder out = new StringBuilder();
        for (String value : values) {
            if (out.length() > 0) out.append(separator);
            out.append(value);
        }
        return out.toString();
    }
}
