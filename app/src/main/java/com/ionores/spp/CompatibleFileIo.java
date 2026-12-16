package com.ionores.spp;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;

/** File operations available on every supported Android version, including API 24. */
final class CompatibleFileIo {
    private static final int BUFFER_SIZE = 64 * 1024;

    private CompatibleFileIo() {}

    static String readUtf8(File file) throws IOException {
        try (InputStream input = new FileInputStream(file);
             ByteArrayOutputStream bytes = new ByteArrayOutputStream()) {
            transfer(input, bytes);
            return new String(bytes.toByteArray(), StandardCharsets.UTF_8);
        }
    }

    static void writeUtf8(File file, String text) throws IOException {
        try (OutputStream output = new FileOutputStream(file)) {
            output.write(text.getBytes(StandardCharsets.UTF_8));
        }
    }

    static void copyNew(File source, File target) throws IOException {
        try (InputStream input = new FileInputStream(source)) {
            copyNew(input, target);
        }
    }

    /** Leaves the caller's stream open and never replaces a frozen run's existing file. */
    static void copyNew(InputStream input, File target) throws IOException {
        if (!target.createNewFile()) {
            throw new IOException("Destination already exists: " + target);
        }
        try (OutputStream output = new FileOutputStream(target)) {
            transfer(input, output);
        } catch (IOException | RuntimeException | Error failure) {
            if (!target.delete()) {
                failure.addSuppressed(new IOException("Unable to remove incomplete copy: " + target));
            }
            throw failure;
        }
    }

    private static void transfer(InputStream input, OutputStream output) throws IOException {
        byte[] buffer = new byte[BUFFER_SIZE];
        int count;
        while ((count = input.read(buffer)) != -1) {
            output.write(buffer, 0, count);
        }
    }
}
