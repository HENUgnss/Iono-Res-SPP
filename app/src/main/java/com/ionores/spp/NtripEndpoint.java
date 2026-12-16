package com.ionores.spp;

import androidx.annotation.NonNull;

import java.io.IOException;

/** Fixed, security-sensitive configuration for the CDDIS broadcast-ephemeris stream. */
final class NtripEndpoint {
    static final String HOST = "caster.cddis.eosdis.nasa.gov";
    static final int PORT = 443;
    static final String MOUNT_POINT = "BCEP00BKG0";
    static final String VERSION = "Ntrip/2.0";
    static final int CONNECT_TIMEOUT_MS = 10_000;
    /* Broadcast streams can legitimately be quiet during upstream handover. */
    static final int READ_TIMEOUT_MS = 180_000;
    static final int INITIAL_BACKOFF_MS = 1_000;
    static final int MAX_BACKOFF_MS = 300_000;
    static final int RATE_LIMIT_MIN_BACKOFF_MS = 30_000;
    static final int VALID_STREAM_RECONNECT_MIN_BACKOFF_MS = 30_000;
    static final int POST_STREAM_AUTH_MIN_BACKOFF_MS = 30_000;
    static final int POST_STREAM_AUTH_MAX_RETRIES = 3;
    static final int POST_STREAM_AUTH_COOLDOWN_MS = 300_000;
    static final long HEALTHY_STREAM_MIN_DURATION_MS = 120_000L;
    static final long HEALTHY_STREAM_MIN_BYTES = 256L * 1024L;

    enum FailurePolicy {
        RETRY_TRANSIENT,
        RETRY_RATE_LIMITED,
        RETRY_AUTHENTICATION,
        RETRY_SESSION_RECOVERY,
        STOP_AUTHENTICATION,
        STOP_AUTHORIZATION,
        STOP_CONFIGURATION
    }

    static final class HttpStatusException extends IOException {
        final int status;

        HttpStatusException(int status) {
            super(statusError(status));
            this.status = status;
        }
    }

    private NtripEndpoint() {
    }

    static boolean usesTls() {
        return PORT == 443;
    }

    static int parseHttpStatus(@NonNull String header) {
        int lineEnd = header.indexOf("\r\n");
        String statusLine = (lineEnd >= 0 ? header.substring(0, lineEnd) : header).trim();
        if (statusLine.equalsIgnoreCase("ICY 200 OK")) return 200;
        String[] fields = statusLine.split("\\s+", 3);
        if (fields.length < 2 || !fields[0].regionMatches(true, 0, "HTTP/", 0, 5)) return -1;
        try {
            return Integer.parseInt(fields[1]);
        } catch (NumberFormatException ignored) {
            return -1;
        }
    }

    @NonNull
    static String statusError(int status) {
        switch (status) {
            case 401:
                return "AUTHENTICATION_FAILED HTTP 401";
            case 403:
                return "STREAM_NOT_AUTHORIZED HTTP 403";
            case 404:
                return "MOUNTPOINT_NOT_FOUND HTTP 404";
            case 429:
                return "RATE_LIMITED HTTP 429";
            default:
                return status > 0 ? "HTTP_ERROR " + status : "INVALID_HTTP_RESPONSE";
        }
    }

    @NonNull
    static HttpStatusException httpFailure(int status) {
        return new HttpStatusException(status);
    }

    @NonNull
    static FailurePolicy failurePolicy(@NonNull Throwable error) {
        Throwable current = error;
        while (current != null) {
            if (current instanceof IllegalArgumentException) {
                return FailurePolicy.STOP_CONFIGURATION;
            }
            if (current instanceof HttpStatusException) {
                int status = ((HttpStatusException) current).status;
                if (status == 401) return FailurePolicy.STOP_AUTHENTICATION;
                if (status == 403) return FailurePolicy.STOP_AUTHORIZATION;
                if (status == 429) return FailurePolicy.RETRY_RATE_LIMITED;
                if (status == 408 || status >= 500) return FailurePolicy.RETRY_TRANSIENT;
                if (status >= 400 && status < 500) return FailurePolicy.STOP_CONFIGURATION;
                return FailurePolicy.RETRY_TRANSIENT;
            }
            current = current.getCause();
        }
        return FailurePolicy.RETRY_TRANSIENT;
    }

    /**
     * A 401 received after this exact credential revision already delivered
     * valid RTCM -- either in the current stream or in Save-and-Test -- is
     * treated as a caster/session handover failure for a bounded number of
     * attempts. After that bounded fast-retry window, keep the verified
     * credential and enter a slow session-recovery circuit instead of falsely
     * invalidating it. A true first-use 401 remains terminal.
     */
    @NonNull
    static FailurePolicy failurePolicy(@NonNull Throwable error,
                                       boolean hadValidRtcmStream,
                                       int postStreamAuthRetries) {
        FailurePolicy base = failurePolicy(error);
        if (base == FailurePolicy.STOP_AUTHENTICATION
                && hadValidRtcmStream) {
            return postStreamAuthRetries < POST_STREAM_AUTH_MAX_RETRIES
                    ? FailurePolicy.RETRY_AUTHENTICATION
                    : FailurePolicy.RETRY_SESSION_RECOVERY;
        }
        return base;
    }

    static FailurePolicy failurePolicyForApp(Throwable error, boolean verified, int retries) {
        if (!BuildConfig.CPP_CORE) return failurePolicy(error, verified, retries);
        int status = transportFailureCode(error);
        return FailurePolicy.values()[failurePolicyNative(status, status == CONFIGURATION_FAILURE,
                verified, retries)];
    }

    private static final int CONFIGURATION_FAILURE = Integer.MIN_VALUE;

    private static int transportFailureCode(Throwable error) {
        for (Throwable cause = error; cause != null; cause = cause.getCause()) {
            if (cause instanceof IllegalArgumentException) return CONFIGURATION_FAILURE;
            if (cause instanceof HttpStatusException) return ((HttpStatusException) cause).status;
        }
        return 0;
    }

    static int[] retryStateForApp(long duration, long bytes, boolean deliveredRtcm,
                                 int backoff, int retries) {
        if (BuildConfig.CPP_CORE) return retryStateNative(duration, bytes, deliveredRtcm, backoff, retries);
        return new int[]{deliveredRtcm || wasHealthyStream(duration, bytes) ? INITIAL_BACKOFF_MS : backoff,
                deliveredRtcm ? 0 : retries};
    }

    private static native int[] retryStateNative(long duration, long bytes, boolean deliveredRtcm,
                                                  int backoff, int retries);

    static int nextAuthRetryCountForApp(FailurePolicy policy, int retries) {
        if (BuildConfig.CPP_CORE) return nextAuthRetryCountNative(policy.ordinal(), retries);
        return policy == FailurePolicy.RETRY_AUTHENTICATION ? retries + 1 : retries;
    }

    private static native int nextAuthRetryCountNative(int policy, int retries);

    static int[] retryScheduleForApp(FailurePolicy policy, int backoff, boolean valid, long nonce) {
        if (BuildConfig.CPP_CORE) return retryScheduleNative(policy.ordinal(), backoff, valid, nonce);
        int base = retryBaseMs(policy, backoff, valid);
        return new int[]{jitteredBackoffMs(base, nonce), nextBackoffMs(base)};
    }

    private static native int failurePolicyNative(int http, boolean configuration, boolean verified, int retries);
    private static native int[] reconnectNative(int http, boolean configuration, long duration,
            long bytes, boolean delivered, int backoff, int retries, int evidence);

    static final class ReconnectDecision {
        final FailurePolicy policy;
        final int backoff, retries, evidence;
        final boolean terminal, invalidateVerification;

        ReconnectDecision(int[] state) {
            policy = FailurePolicy.values()[state[0]];
            backoff = state[1];
            retries = state[2];
            evidence = state[3];
            terminal = state[4] != 0;
            invalidateVerification = state[5] != 0;
        }
    }

    static ReconnectDecision onDisconnect(Throwable error, long duration, long bytes,
            boolean delivered, int backoff, int retries, int evidence) {
        if (BuildConfig.CPP_CORE) {
            int status = transportFailureCode(error);
            return new ReconnectDecision(reconnectNative(status, status == CONFIGURATION_FAILURE,
                    duration, bytes, delivered, backoff, retries, evidence));
        }
        int[] state = retryStateForApp(duration, bytes, delivered, backoff, retries);
        if (delivered) evidence = 2;
        FailurePolicy policy = failurePolicy(error, evidence != 0, state[1]);
        return new ReconnectDecision(new int[]{policy.ordinal(), state[0],
                nextAuthRetryCountForApp(policy, state[1]), evidence, isTerminal(policy) ? 1 : 0,
                policy == FailurePolicy.STOP_AUTHENTICATION || policy == FailurePolicy.STOP_AUTHORIZATION
                        ? 1 : 0});
    }

    private static native int[] retryScheduleNative(int policy, int backoff, boolean valid, long nonce);

    private static native boolean verifiedEvidenceNative(String revision, String verified, long verifiedAt);
    private static native String monitorStateNative(int policy);
    private static native boolean terminalNative(int policy);

    static boolean hasVerifiedStreamEvidenceForApp(String revision, String verified, long verifiedAt) {
        return BuildConfig.CPP_CORE ? verifiedEvidenceNative(revision, verified, verifiedAt)
                : hasVerifiedStreamEvidence(revision, verified, verifiedAt);
    }

    static String monitorStateForApp(FailurePolicy policy) {
        return BuildConfig.CPP_CORE ? monitorStateNative(policy.ordinal()) : monitorState(policy);
    }

    static boolean isTerminalForApp(FailurePolicy policy) {
        return BuildConfig.CPP_CORE ? terminalNative(policy.ordinal()) : isTerminal(policy);
    }

    static boolean hasVerifiedStreamEvidence(@NonNull String revision,
                                             @NonNull String verifiedRevision,
                                             long verifiedAtUtcMs) {
        return verifiedAtUtcMs > 0L && !revision.isEmpty()
                && revision.equals(verifiedRevision);
    }

    @NonNull
    static String monitorState(@NonNull FailurePolicy policy) {
        switch (policy) {
            case STOP_AUTHENTICATION:
                return "AUTH_REQUIRED";
            case STOP_AUTHORIZATION:
                return "NOT_AUTHORIZED";
            case STOP_CONFIGURATION:
                return "CONFIGURATION_ERROR";
            case RETRY_RATE_LIMITED:
                return "RATE_LIMITED";
            case RETRY_AUTHENTICATION:
                return "AUTH_RETRY";
            case RETRY_SESSION_RECOVERY:
                return "SESSION_RECOVERY";
            default:
                return "BACKOFF";
        }
    }

    static boolean isTerminal(@NonNull FailurePolicy policy) {
        return policy == FailurePolicy.STOP_AUTHENTICATION
                || policy == FailurePolicy.STOP_AUTHORIZATION
                || policy == FailurePolicy.STOP_CONFIGURATION;
    }

    static boolean wasHealthyStream(long durationMs, long bytes) {
        return durationMs >= HEALTHY_STREAM_MIN_DURATION_MS
                || bytes >= HEALTHY_STREAM_MIN_BYTES;
    }

    static int retryBaseMs(@NonNull FailurePolicy policy, int currentBackoffMs) {
        int safe = Math.max(INITIAL_BACKOFF_MS,
                Math.min(MAX_BACKOFF_MS, currentBackoffMs));
        if (policy == FailurePolicy.RETRY_RATE_LIMITED) {
            return Math.max(RATE_LIMIT_MIN_BACKOFF_MS, safe);
        }
        if (policy == FailurePolicy.RETRY_AUTHENTICATION) {
            return Math.max(POST_STREAM_AUTH_MIN_BACKOFF_MS, safe);
        }
        if (policy == FailurePolicy.RETRY_SESSION_RECOVERY) {
            return Math.max(POST_STREAM_AUTH_COOLDOWN_MS, safe);
        }
        return safe;
    }

    static int retryBaseMs(@NonNull FailurePolicy policy, int currentBackoffMs,
                           boolean attemptDeliveredValidRtcm) {
        int base = retryBaseMs(policy, currentBackoffMs);
        return attemptDeliveredValidRtcm
                ? Math.max(VALID_STREAM_RECONNECT_MIN_BACKOFF_MS, base) : base;
    }

    static int nextBackoffMs(int currentBackoffMs) {
        long next = Math.max(INITIAL_BACKOFF_MS, currentBackoffMs) * 2L;
        return (int) Math.min(MAX_BACKOFF_MS, next);
    }

    /** Adds deterministic +/-20 percent jitter from a caller-provided nonce. */
    static int jitteredBackoffMs(int baseMs, long nonce) {
        int safe = Math.max(INITIAL_BACKOFF_MS, Math.min(MAX_BACKOFF_MS, baseMs));
        int radius = Math.max(1, safe / 5);
        int offset = (int) Math.floorMod(nonce, 2L * radius + 1L) - radius;
        return safe + offset;
    }

    @NonNull
    static String safeError(@NonNull String stage, Throwable error) {
        String detail = error.getMessage();
        if (detail == null || detail.trim().isEmpty()) detail = error.getClass().getSimpleName();
        detail = detail.replace('\r', ' ').replace('\n', ' ').trim();
        if (detail.length() > 160) detail = detail.substring(0, 160);
        return stage + ": " + detail;
    }
}
