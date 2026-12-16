package com.ionores.spp;

import android.content.Context;
import android.content.SharedPreferences;
import android.security.keystore.KeyGenParameterSpec;
import android.security.keystore.KeyProperties;
import android.util.Base64;

import androidx.annotation.NonNull;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.security.KeyStore;
import java.util.UUID;

import javax.crypto.Cipher;
import javax.crypto.KeyGenerator;
import javax.crypto.SecretKey;
import javax.crypto.spec.GCMParameterSpec;

/** Stores the CDDIS password encrypted by an app-private Android Keystore key. */
final class NtripCredentialStore {
    private static final String PREFS = "ntrip_credentials";
    private static final String KEY_ENABLED = "enabled";
    private static final String KEY_USERNAME = "username";
    private static final String KEY_PASSWORD_CIPHERTEXT = "password_ciphertext";
    private static final String KEY_PASSWORD_IV = "password_iv";
    private static final String KEY_REVISION = "credential_revision";
    private static final String KEY_VERIFIED_REVISION = "verified_revision";
    private static final String KEY_VERIFIED_AT_UTC_MS = "verified_at_utc_ms";
    private static final String DEFAULT_KEY_ALIAS = "ionospp_cddis_ntrip_aes_v1";
    private static final String ANDROID_KEY_STORE = "AndroidKeyStore";

    static final class Credentials {
        final boolean enabled;
        @NonNull final String username;
        @NonNull final String password;
        @NonNull final String revision;
        @NonNull final String verifiedRevision;
        final long verifiedAtUtcMs;

        Credentials(boolean enabled, @NonNull String username, @NonNull String password,
                    @NonNull String revision, @NonNull String verifiedRevision,
                    long verifiedAtUtcMs) {
            this.enabled = enabled;
            this.username = username;
            this.password = password;
            this.revision = revision;
            this.verifiedRevision = verifiedRevision;
            this.verifiedAtUtcMs = verifiedAtUtcMs;
        }

        boolean isVerified() {
            return enabled && !username.isEmpty() && !password.isEmpty()
                    && !revision.isEmpty() && revision.equals(verifiedRevision);
        }
    }

    @NonNull private final SharedPreferences preferences;
    @NonNull private final String keyAlias;

    NtripCredentialStore(@NonNull Context context) {
        this(context, PREFS, DEFAULT_KEY_ALIAS);
    }

    NtripCredentialStore(@NonNull Context context, @NonNull String preferenceName,
                         @NonNull String keyAlias) {
        preferences = context.getApplicationContext().getSharedPreferences(
                preferenceName, Context.MODE_PRIVATE);
        this.keyAlias = keyAlias;
    }

    @NonNull
    Credentials load() {
        boolean enabled = preferences.getBoolean(KEY_ENABLED, false);
        String username = preferences.getString(KEY_USERNAME, "");
        String ciphertext = preferences.getString(KEY_PASSWORD_CIPHERTEXT, "");
        String iv = preferences.getString(KEY_PASSWORD_IV, "");
        String revision = preferences.getString(KEY_REVISION, "");
        String verifiedRevision = preferences.getString(KEY_VERIFIED_REVISION, "");
        long verifiedAtUtcMs = preferences.getLong(KEY_VERIFIED_AT_UTC_MS, 0L);
        if (username == null) username = "";
        if (revision == null) revision = "";
        if (verifiedRevision == null) verifiedRevision = "";
        if (ciphertext == null || iv == null || ciphertext.isEmpty() || iv.isEmpty()) {
            return new Credentials(enabled, username, "", revision, "", 0L);
        }
        try {
            SecretKey key = getExistingKey();
            if (key == null) throw new IllegalStateException("NTRIP credential key is missing");
            Cipher cipher = Cipher.getInstance("AES/GCM/NoPadding");
            byte[] ivBytes = Base64.decode(iv, Base64.NO_WRAP);
            cipher.init(Cipher.DECRYPT_MODE, key, new GCMParameterSpec(128, ivBytes));
            byte[] clear = cipher.doFinal(Base64.decode(ciphertext, Base64.NO_WRAP));
            return new Credentials(enabled, username, new String(clear, StandardCharsets.UTF_8),
                    revision, verifiedRevision, verifiedAtUtcMs);
        } catch (Exception ignored) {
            preferences.edit().remove(KEY_PASSWORD_CIPHERTEXT).remove(KEY_PASSWORD_IV)
                    .remove(KEY_VERIFIED_REVISION).remove(KEY_VERIFIED_AT_UTC_MS).commit();
            return new Credentials(enabled, username, "", revision, "", 0L);
        }
    }

    @NonNull
    Credentials save(boolean enabled, @NonNull String username,
                     @NonNull String password) throws Exception {
        String revision = UUID.randomUUID().toString();
        SharedPreferences.Editor editor = preferences.edit()
                .putBoolean(KEY_ENABLED, enabled)
                .putString(KEY_USERNAME, username)
                .putString(KEY_REVISION, revision)
                .remove(KEY_VERIFIED_REVISION)
                .remove(KEY_VERIFIED_AT_UTC_MS);
        if (password.isEmpty()) {
            if (!editor.remove(KEY_PASSWORD_CIPHERTEXT).remove(KEY_PASSWORD_IV).commit()) {
                throw new IOException("Failed to commit NTRIP credentials");
            }
            return load();
        }
        SecretKey key = getOrCreateKey();
        Cipher cipher = Cipher.getInstance("AES/GCM/NoPadding");
        cipher.init(Cipher.ENCRYPT_MODE, key);
        byte[] ciphertext = cipher.doFinal(password.getBytes(StandardCharsets.UTF_8));
        editor.putString(KEY_PASSWORD_CIPHERTEXT,
                        Base64.encodeToString(ciphertext, Base64.NO_WRAP))
                .putString(KEY_PASSWORD_IV,
                        Base64.encodeToString(cipher.getIV(), Base64.NO_WRAP));
        if (!editor.commit()) throw new IOException("Failed to commit NTRIP credentials");
        return load();
    }

    boolean markVerified(@NonNull String revision) {
        if (revision.isEmpty()) return false;
        String current = preferences.getString(KEY_REVISION, "");
        if (!revision.equals(current)) return false;
        return preferences.edit()
                .putString(KEY_VERIFIED_REVISION, revision)
                .putLong(KEY_VERIFIED_AT_UTC_MS, System.currentTimeMillis())
                .commit();
    }

    boolean invalidateVerification(@NonNull String revision) {
        if (revision.isEmpty()) return false;
        String current = preferences.getString(KEY_REVISION, "");
        String verified = preferences.getString(KEY_VERIFIED_REVISION, "");
        if (!revision.equals(current) || !revision.equals(verified)) return false;
        return preferences.edit()
                .remove(KEY_VERIFIED_REVISION)
                .remove(KEY_VERIFIED_AT_UTC_MS)
                .commit();
    }

    void clear() {
        preferences.edit().clear().putBoolean(KEY_ENABLED, false).commit();
        try {
            KeyStore keyStore = KeyStore.getInstance(ANDROID_KEY_STORE);
            keyStore.load(null);
            if (keyStore.containsAlias(keyAlias)) keyStore.deleteEntry(keyAlias);
        } catch (Exception ignored) {
        }
    }

    private SecretKey getExistingKey() throws Exception {
        KeyStore keyStore = KeyStore.getInstance(ANDROID_KEY_STORE);
        keyStore.load(null);
        KeyStore.Entry entry = keyStore.getEntry(keyAlias, null);
        return entry instanceof KeyStore.SecretKeyEntry
                ? ((KeyStore.SecretKeyEntry) entry).getSecretKey() : null;
    }

    private SecretKey getOrCreateKey() throws Exception {
        SecretKey existing = getExistingKey();
        if (existing != null) return existing;
        KeyGenerator generator = KeyGenerator.getInstance(
                KeyProperties.KEY_ALGORITHM_AES, ANDROID_KEY_STORE);
        generator.init(new KeyGenParameterSpec.Builder(
                keyAlias, KeyProperties.PURPOSE_ENCRYPT | KeyProperties.PURPOSE_DECRYPT)
                .setBlockModes(KeyProperties.BLOCK_MODE_GCM)
                .setEncryptionPaddings(KeyProperties.ENCRYPTION_PADDING_NONE)
                .setRandomizedEncryptionRequired(true)
                .build());
        return generator.generateKey();
    }
}
