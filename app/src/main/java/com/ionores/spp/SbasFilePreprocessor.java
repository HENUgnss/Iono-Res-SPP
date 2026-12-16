package com.ionores.spp;

import androidx.annotation.NonNull;

import org.apache.commons.compress.compressors.z.ZCompressorInputStream;

import java.io.BufferedInputStream;
import java.io.BufferedOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.util.Locale;
import java.util.zip.GZIPInputStream;

/** Prepares compressed RINEX-B files for the native SBAS reader. */
final class SbasFilePreprocessor {
    private static final int MAGIC_UNIX_COMPRESS_0 = 0x1F;
    private static final int MAGIC_UNIX_COMPRESS_1 = 0x9D;
    private static final int MAGIC_GZIP_0 = 0x1F;
    private static final int MAGIC_GZIP_1 = 0x8B;

    private SbasFilePreprocessor() {
    }

    /**
     * Returns the source unchanged for plain .sbs/.ems/RINEX-B files. Compressed
     * Unix-compress (.Z/.z) and gzip files are expanded into app-private storage.
     * Detection uses magic bytes so renamed files are handled correctly.
     */
    @NonNull
    static File prepare(@NonNull File source, @NonNull File outputDirectory) throws IOException {
        final int format;
        if (BuildConfig.CPP_CORE) {
            format = IonoSppNative.detectCompression(source.getAbsolutePath());
            if (format < 0) throw new IOException("Unable to read the SBAS file");
        } else {
            int[] magic = readMagic(source);
            if (magic[0] == MAGIC_UNIX_COMPRESS_0 && magic[1] == MAGIC_UNIX_COMPRESS_1) {
                format = IonoSppNative.COMPRESSION_Z;
            } else if (magic[0] == MAGIC_GZIP_0 && magic[1] == MAGIC_GZIP_1) {
                format = IonoSppNative.COMPRESSION_GZIP;
            } else {
                format = IonoSppNative.COMPRESSION_PLAIN;
            }
        }
        final String preparedName;
        if (BuildConfig.CPP_CORE) {
            preparedName = preparedNameNative(source.getName(), format);
            if (preparedName == null) return source;
        } else {
            if (format == IonoSppNative.COMPRESSION_PLAIN) {
                String lowerName = source.getName().toLowerCase(Locale.US);
                if (lowerName.endsWith(".gz") || lowerName.endsWith(".z")) {
                    throw new IOException("The compressed SBAS file format does not match its extension");
                }
                return source;
            }
            preparedName = "prepared_" + stripCompressionSuffix(source.getName());
        }
        if (!outputDirectory.exists() && !outputDirectory.mkdirs()) {
            throw new IOException("Unable to create the SBAS preprocessing directory: " + outputDirectory.getAbsolutePath());
        }

        File output = new File(outputDirectory, preparedName);
        try {
            if (BuildConfig.CPP_CORE) {
                if (!IonoSppNative.expandCompressedFile(source.getAbsolutePath(),
                        output.getAbsolutePath(), format)) throw new IOException("Invalid compressed data");
            } else {
                try (InputStream raw = new BufferedInputStream(new FileInputStream(source));
                     InputStream decoded = format == IonoSppNative.COMPRESSION_Z
                             ? new ZCompressorInputStream(raw) : new GZIPInputStream(raw);
                     OutputStream out = new BufferedOutputStream(new FileOutputStream(output, false))) {
                    byte[] buffer = new byte[32 * 1024];
                    int count;
                    while ((count = decoded.read(buffer)) != -1) out.write(buffer, 0, count);
                }
            }
        } catch (IOException e) {
            if (output.exists() && !output.delete()) output.deleteOnExit();
            throw new IOException("Failed to decompress the SBAS file: " + e.getMessage(), e);
        }
        if (output.length() == 0L) {
            if (!output.delete()) output.deleteOnExit();
            throw new IOException("The decompressed SBAS file is empty");
        }
        return output;
    }

    private static native String preparedNameNative(String name, int compression) throws IOException;

    private static int[] readMagic(@NonNull File file) throws IOException {
        try (InputStream in = new BufferedInputStream(new FileInputStream(file))) {
            return new int[]{in.read(), in.read()};
        }
    }

    @NonNull
    private static String stripCompressionSuffix(@NonNull String name) {
        String lower = name.toLowerCase(Locale.US);
        if (lower.endsWith(".gz")) return name.substring(0, name.length() - 3);
        if (lower.endsWith(".z")) return name.substring(0, name.length() - 2);
        return name + ".rinexb";
    }
}
