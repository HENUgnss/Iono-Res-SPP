package com.ionores.spp;

import android.content.Context;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;

import org.apache.commons.compress.compressors.z.ZCompressorInputStream;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.ArrayList;
import java.util.Calendar;
import java.util.Collections;
import java.util.Comparator;
import java.util.EnumMap;
import java.util.HashSet;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;
import java.util.TimeZone;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.ScheduledFuture;
import java.util.concurrent.Executors;
import java.util.concurrent.TimeUnit;

public final class RealtimeGimManager {
    private static final TimeZone UTC = TimeZone.getTimeZone("UTC");
    private static final long SOFT_STALE_MS = TimeUnit.MINUTES.toMillis(90);
    private static final long HARD_STALE_MS = TimeUnit.HOURS.toMillis(3);
    private static final long MAX_FUTURE_DOWNLOAD_SKEW_MS = TimeUnit.MINUTES.toMillis(10);
    private static final int MAX_CONSECUTIVE_INTERVALS = 2;
    private static final int EXPECTED_LAT_COUNT = 71;
    private static final int EXPECTED_LON_COUNT = 73;
    private static final double EXPECTED_IONEX_VERSION = 1.0;
    private static final double EXPECTED_LAT1 = 87.5;
    private static final double EXPECTED_LAT2 = -87.5;
    private static final double EXPECTED_DLAT = -2.5;
    private static final double EXPECTED_LON1 = -180.0;
    private static final double EXPECTED_LON2 = 180.0;
    private static final double EXPECTED_DLON = 5.0;
    private static final double EXPECTED_HEIGHT_KM = 450.0;
    private static final double GRID_EPSILON = 0.01;
    private static final int MAX_CACHE_VERSIONS = 3;
    // Availability bits returned by the C++ product policy.
    private static final int SOFT_STALE = 1;
    private static final int ACTIVE = 2;
    private static final int PENDING = 4;
    private static final int STORABLE = 8;
    private static final int DISCARD_OLDER = 0;
    private static final int ACTIVATE = 1;
    private static final int ACTIVATE_CLEAR_PENDING = 2;
    private static final int STORE_PENDING = 3;

    public enum Product {
        IRTG(
                "IRTG",
                "IGS Combined RT-GIM",
                "https://chapman.upc.es/irtg/last_results/",
                "RT-DAILY-IONEX-FILE.Z",
                "irtg",
                1200,
                true),
        UADG(
                "UADG",
                "UPC RT-GIM (ADIGIM-based)",
                "https://chapman.upc.es/tomion/real-time/quick/last_results.uadg/",
                "MOST-RECENT-RT-DAILY-IONEX-FILE.Z",
                "uadg",
                900,
                false);

        @NonNull public final String id;
        @NonNull public final String displayName;
        @NonNull final String baseUrl;
        @NonNull final String latestDailyName;
        @NonNull final String filePrefix;
        final int nominalIntervalSec;
        final boolean rmsMapsExpected;

        Product(@NonNull String id,
                @NonNull String displayName,
                @NonNull String baseUrl,
                @NonNull String latestDailyName,
                @NonNull String filePrefix,
                int nominalIntervalSec,
                boolean rmsMapsExpected) {
            this.id = id;
            this.displayName = displayName;
            this.baseUrl = baseUrl;
            this.latestDailyName = latestDailyName;
            this.filePrefix = filePrefix;
            this.nominalIntervalSec = nominalIntervalSec;
            this.rmsMapsExpected = rmsMapsExpected;
        }

        @NonNull
        public String optionLabel(boolean defaultProduct) {
            return id + " - " + displayName + (defaultProduct ? " (Default)" : "");
        }

        @NonNull
        public static Product fromId(@Nullable String id) {
            if (id != null) {
                for (Product product : values()) {
                    if (product.id.equalsIgnoreCase(id)) return product;
                }
            }
            return IRTG;
        }

        @NonNull
        String datedIonexName(long epochMs) {
            Calendar c = Calendar.getInstance(UTC);
            c.setTimeInMillis(epochMs);
            return String.format(Locale.US, "%s%03d0.%02di",
                    filePrefix, c.get(Calendar.DAY_OF_YEAR), c.get(Calendar.YEAR) % 100);
        }

        @NonNull
        String datedCompressedName(long epochMs) {
            return datedIonexName(epochMs) + ".Z";
        }
    }

    public interface Callback {
        void onComplete(@NonNull Result result);
    }

    public static final class Result {
        @NonNull public final Product product;
        public final boolean success;
        public final boolean updated;
        public final boolean usedCachedProduct;
        @Nullable public final String ionexPath;
        @NonNull public final String message;
        @NonNull public final Status status;

        Result(@NonNull Product product,
               boolean success,
               boolean updated,
               boolean usedCachedProduct,
               @Nullable String ionexPath,
               @NonNull String message,
               @NonNull Status status) {
            this.product = product;
            this.success = success;
            this.updated = updated;
            this.usedCachedProduct = usedCachedProduct;
            this.ionexPath = ionexPath;
            this.message = message;
            this.status = status;
        }
    }

    public static final class Status {
        @Nullable public String fileName;
        @Nullable public String path;
        @Nullable public String productId;
        @Nullable public String productDisplayName;
        @Nullable public String sourceUrl;
        @Nullable public String generator;
        @Nullable public String runBy;
        @Nullable public String firstEpochUtc;
        @Nullable public String lastEpochUtc;
        @Nullable public String validationWarning;
        public double ionexVersion;
        public int maps;
        public int intervalSec;
        public int tecMaps;
        public int rmsMaps;
        public int latCount;
        public int lonCount;
        public long firstEpochMs;
        public long lastEpochMs;
        public long maxMapGapMs;
        public long remoteLastModifiedMs;
        public long remoteLength;
        public boolean rmsFallback;
        public boolean pendingActivation;
        @Nullable public String contentSha256;

        @NonNull
        public String summary() {
            String selected = productId != null ? productId : Product.IRTG.id;
            if (path == null || path.isEmpty()) {
                return "RT-GIM Product: " + selected + " | not downloaded";
            }
            String warning = validationWarning != null && !validationWarning.isEmpty()
                    ? " | warning=" + validationWarning : "";
            return String.format(Locale.US,
                    "RT-GIM Product: %s | %s | file=%s | maps=%d | interval=%ds"
                            + " | first=%s | last=%s | RMS=%s%s",
                    selected,
                    pendingActivation ? "pending activation" : "ready",
                    fileName != null ? fileName : new File(path).getName(),
                    maps,
                    intervalSec,
                    firstEpochUtc != null ? firstEpochUtc : "?",
                    lastEpochUtc != null ? lastEpochUtc : "?",
                    rmsFallback ? "fallback" : "map",
                    warning);
        }
    }

    interface TimeSource {
        long nowMillis();
    }

    interface GimRemoteClient {
        @NonNull RemoteInfo fetchRemoteInfo(@NonNull String url) throws IOException;
        @NonNull DownloadInfo downloadToFile(@NonNull String url, @NonNull File target)
                throws IOException;
    }

    private static final class ProductState {
        @Nullable Status active;
        @Nullable Status pending;
    }

    private static final class PreparedCandidate {
        @NonNull final Status status;
        @Nullable final File temporaryIonex;

        PreparedCandidate(@NonNull Status status, @Nullable File temporaryIonex) {
            this.status = status;
            this.temporaryIonex = temporaryIonex;
        }
    }

    private static final class PendingRequest {
        final ArrayList<Callback> callbacks = new ArrayList<>();
    }

    private final File cacheDir;
    private final TimeSource timeSource;
    private final GimRemoteClient remoteClient;
    private final boolean cppCore;
    private final ScheduledExecutorService executor = Executors.newSingleThreadScheduledExecutor();
    private final Object lock = new Object();
    private final EnumMap<Product, ProductState> productStates = new EnumMap<>(Product.class);
    private final EnumMap<Product, PendingRequest> pendingRequests = new EnumMap<>(Product.class);
    private ScheduledFuture<?> autoRefreshFuture;

    public RealtimeGimManager(@NonNull Context context) {
        File dir = context.getExternalFilesDir("rt_gim");
        File selected = dir != null ? dir : new File(context.getFilesDir(), "rt_gim");
        this.cacheDir = selected;
        this.timeSource = System::currentTimeMillis;
        this.remoteClient = new HttpGimRemoteClient();
        this.cppCore = BuildConfig.CPP_CORE;
        initialize();
    }

    RealtimeGimManager(@NonNull File cacheDir,
                       @NonNull TimeSource timeSource,
                       @NonNull GimRemoteClient remoteClient) {
        this(cacheDir, timeSource, remoteClient, false);
    }

    RealtimeGimManager(@NonNull File cacheDir, @NonNull TimeSource timeSource,
                       @NonNull GimRemoteClient remoteClient, boolean cppCore) {
        this.cacheDir = cacheDir;
        this.timeSource = timeSource;
        this.remoteClient = remoteClient;
        this.cppCore = cppCore;
        initialize();
    }

    private void initialize() {
        //noinspection ResultOfMethodCallIgnored
        cacheDir.mkdirs();
        for (Product product : Product.values()) {
            productStates.put(product, new ProductState());
            loadLatestCached(product);
        }
    }

    public void shutdown() {
        stopAutoRefresh();
        executor.shutdownNow();
    }

    public void ensureReadyAsync(@NonNull Product product, @NonNull Callback callback) {
        requestProductAsync(product, false, callback);
    }

    public void startAutoRefresh(@NonNull Product product,
                                 long intervalMs,
                                 @NonNull Callback callback) {
        long safeInterval = cppCore ? IonoSppNative.rtGimRefreshInterval(intervalMs)
                : Math.max(TimeUnit.MINUTES.toMillis(1), intervalMs);
        synchronized (lock) {
            if (autoRefreshFuture != null) autoRefreshFuture.cancel(false);
            autoRefreshFuture = executor.scheduleWithFixedDelay(
                    () -> requestProductAsync(product, true, result -> {
                        if (cppCore ? IonoSppNative.rtGimNotifyRefresh(result.updated, result.success, result.usedCachedProduct)
                                : result.updated || !result.success || result.usedCachedProduct) {
                            callback.onComplete(result);
                        }
                    }),
                    0L,
                    safeInterval,
                    TimeUnit.MILLISECONDS);
        }
    }

    public void stopAutoRefresh() {
        synchronized (lock) {
            if (autoRefreshFuture != null) {
                autoRefreshFuture.cancel(false);
                autoRefreshFuture = null;
            }
        }
    }

    @Nullable
    public String getCurrentIonexPath(@NonNull Product product) {
        synchronized (lock) {
            long now = timeSource.nowMillis();
            ProductState state = stateFor(product);
            promotePendingIfCoveredLocked(state, now);
            return state.active != null && canBeActive(state.active, now)
                    ? state.active.path : null;
        }
    }

    @NonNull
    public Status getStatus(@NonNull Product product) {
        synchronized (lock) {
            ProductState state = stateFor(product);
            promotePendingIfCoveredLocked(state, timeSource.nowMillis());
            if (state.active != null) return state.active;
            if (state.pending != null) return state.pending;
            return emptyStatus(product);
        }
    }

    @NonNull
    public String getStatusSummary(@NonNull Product product) {
        synchronized (lock) {
            ProductState state = stateFor(product);
            promotePendingIfCoveredLocked(state, timeSource.nowMillis());
            if (state.active == null && state.pending == null) {
                return emptyStatus(product).summary();
            }
            if (state.active == null) return state.pending.summary();
            if (state.pending == null) return state.active.summary();
            return state.active.summary() + " | next=" + state.pending.fileName
                    + " from " + state.pending.firstEpochUtc;
        }
    }

    private void requestProductAsync(@NonNull Product product,
                                     boolean forceNetwork,
                                     @NonNull Callback callback) {
        synchronized (lock) {
            PendingRequest pending = pendingRequests.get(product);
            if (pending != null) {
                pending.callbacks.add(callback);
                return;
            }
            pending = new PendingRequest();
            pending.callbacks.add(callback);
            pendingRequests.put(product, pending);
        }
        executor.execute(() -> {
            Result result = prepareProduct(product, forceNetwork);
            ArrayList<Callback> callbacks;
            synchronized (lock) {
                PendingRequest completed = pendingRequests.remove(product);
                callbacks = completed != null ? completed.callbacks : new ArrayList<>();
            }
            for (Callback cb : callbacks) cb.onComplete(result);
        });
    }

    @NonNull
    private Result prepareProduct(@NonNull Product product, boolean forceNetwork) {
        long now = timeSource.nowMillis();
        Status active = getActiveStatus(product, now);
        boolean needsDownload = cppCore ? IonoSppNative.rtGimDownloadRequired(forceNetwork,
                active == null ? 0 : availability(active, now, true))
                : forceNetwork || active == null || isSoftStale(active, now);
        if (!needsDownload && active != null) {
            return new Result(product, true, false, true, active.path,
                    product.id + " cache ready: " + active.summary(), active);
        }

        IOException lastError = null;
        ArrayList<PreparedCandidate> candidates = new ArrayList<>();
        File productDir = productCacheDir(product);
        //noinspection ResultOfMethodCallIgnored
        productDir.mkdirs();
        String currentDayName = datedName(product, now) + ".Z";
        String previousDayName = datedName(product, now - TimeUnit.DAYS.toMillis(1)) + ".Z";
        List<String> remoteNames = cppCore ? java.util.Arrays.asList(IonoSppNative.rtGimDownloadNames(
                currentDayName, product.latestDailyName, previousDayName))
                : buildDownloadCandidatesForTest(product, now);
        for (int attempt = 0; attempt < remoteNames.size(); attempt++) {
            String remoteName = remoteNames.get(attempt);
            if (previousDayName.equals(remoteName) && !tryPreviousDay(product, candidates, now)) {
                continue;
            }
            File zTmp = new File(productDir,
                    product.filePrefix + "." + attempt + ".Z.download");
            File ionexTmp = new File(productDir,
                    product.filePrefix + "." + attempt + ".ionex.tmp");
            String url = product.baseUrl + remoteName;
            try {
                RemoteInfo remote = null;
                try {
                    remote = remoteClient.fetchRemoteInfo(url);
                } catch (IOException ignored) {
                    // Some product aliases do not support HEAD; GET remains authoritative.
                }
                Status unchanged = findKnownRemoteMatch(product, url, remote, now);
                if (forceNetwork && unchanged != null) {
                    candidates.add(new PreparedCandidate(unchanged, null));
                    // A stale/unchanged alias never terminates candidate evaluation.
                    if (currentDayName.equals(remoteName) && stopAtToday(product, unchanged, now)) {
                        break;
                    }
                    continue;
                }

                DownloadInfo downloaded = remoteClient.downloadToFile(url, zTmp);
                if (cppCore) {
                    if (!IonoSppNative.expandCompressedFile(zTmp.getAbsolutePath(),
                            ionexTmp.getAbsolutePath(), IonoSppNative.COMPRESSION_Z)) {
                        throw new IOException("failed to decompress Unix-compress IONEX");
                    }
                    try (java.io.RandomAccessFile output = new java.io.RandomAccessFile(ionexTmp, "rw")) {
                        output.getFD().sync();
                    }
                } else {
                    decompressZ(zTmp, ionexTmp);
                }
                Status status = validateProduct(ionexTmp, product);
                status.sourceUrl = url;
                status.remoteLastModifiedMs = downloaded.lastModifiedMs;
                status.remoteLength = downloaded.length;
                status.contentSha256 = productHash(ionexTmp);
                if (!canStoreCandidate(status, now)) {
                    throw new IOException("downloaded product is outside allowed realtime age: last="
                            + status.lastEpochUtc);
                }
                candidates.add(new PreparedCandidate(status, ionexTmp));
                ionexTmp = null;
                if (currentDayName.equals(remoteName) && stopAtToday(product, status, now)) {
                    break;
                }
            } catch (Exception e) {
                lastError = e instanceof IOException
                        ? (IOException) e : new IOException(e.getMessage(), e);
            } finally {
                //noinspection ResultOfMethodCallIgnored
                zTmp.delete();
                if (ionexTmp != null) {
                    //noinspection ResultOfMethodCallIgnored
                    ionexTmp.delete();
                }
            }
        }

        boolean requireActivatable = getActiveStatus(product, now) == null;
        PreparedCandidate preferred = selectPreferredCandidate(
                candidates, requireActivatable, now);
        for (PreparedCandidate candidate : candidates) {
            if (candidate != preferred && candidate.temporaryIonex != null) {
                //noinspection ResultOfMethodCallIgnored
                candidate.temporaryIonex.delete();
            }
        }
        if (preferred != null) {
            try {
                return applyCandidate(product, preferred, now);
            } catch (IOException e) {
                lastError = e;
            } finally {
                if (preferred.temporaryIonex != null) {
                    //noinspection ResultOfMethodCallIgnored
                    preferred.temporaryIonex.delete();
                }
            }
        }

        active = getActiveStatus(product, timeSource.nowMillis());
        String reason = lastError != null && lastError.getMessage() != null
                ? lastError.getMessage() : "unknown download error";
        if (active != null) {
            return new Result(product, true, false, true, active.path,
                    product.id + " refresh failed; using cached product: " + reason
                            + " | " + active.summary(), active);
        }
        Status visible = getStatus(product);
        return new Result(product, false, false, false, null,
                product.id + " preparation failed: " + reason, visible);
    }

    private boolean stopAtToday(Product product, Status candidate, long now) {
        if (cppCore) {
            int flags = availability(candidate, now, hasReadableFile(candidate));
            if (IonoSppNative.rtGimStopAtToday(flags, false)) return true;
            return (flags & SOFT_STALE) == 0 &&
                    IonoSppNative.rtGimStopAtToday(flags, getActiveStatus(product, now) != null);
        }
        return !isSoftStale(candidate, now) &&
                (canBeActive(candidate, now) || getActiveStatus(product, now) != null);
    }

    private boolean tryPreviousDay(Product product, List<PreparedCandidate> candidates, long now) {
        boolean fallbackActive = getActiveStatus(product, now) != null;
        if (!cppCore) return !fallbackActive && !hasActivatableCandidate(candidates, now);
        int[] flags = new int[fallbackActive ? 0 : candidates.size()];
        for (int i = 0; i < flags.length; i++) {
            Status candidate = candidates.get(i).status;
            flags[i] = availability(candidate, now, hasReadableFile(candidate));
        }
        return IonoSppNative.rtGimTryPreviousDay(fallbackActive, flags);
    }

    private String datedName(Product product, long epochMs) {
        return cppCore ? IonoSppNative.rtGimDatedName(product.filePrefix, epochMs)
                : product.datedIonexName(epochMs);
    }

    @NonNull
    static List<String> buildDownloadCandidatesForTest(@NonNull Product product, long now) {
        Set<String> names = new LinkedHashSet<>();
        names.add(product.datedCompressedName(now));
        names.add(product.latestDailyName);
        names.add(product.datedCompressedName(now - TimeUnit.DAYS.toMillis(1)));
        return new ArrayList<>(names);
    }

    private void loadLatestCached(@NonNull Product product) {
        ArrayList<File> files = new ArrayList<>();
        collectCachedFiles(productCacheDir(product), product, files);
        collectCachedFiles(cacheDir, product, files); // legacy root cache
        ArrayList<Status> valid = new ArrayList<>();
        for (File ionex : files) {
            try {
                Status status = validateProduct(ionex, product);
                status.path = ionex.getAbsolutePath();
                status.fileName = ionex.getName();
                status.contentSha256 = productHash(ionex);
                valid.add(status);
            } catch (IOException ignored) {
                // Ignore corrupt/incomplete cache entries.
            }
        }
        if (cppCore) {
            installCachedSelection(product, valid);
            return;
        }
        valid.sort((left, right) -> {
            int epoch = Long.compare(right.lastEpochMs, left.lastEpochMs);
            if (epoch != 0) return epoch;
            File leftFile = left.path != null ? new File(left.path) : null;
            File rightFile = right.path != null ? new File(right.path) : null;
            return Long.compare(rightFile != null ? rightFile.lastModified() : 0L,
                    leftFile != null ? leftFile.lastModified() : 0L);
        });
        long now = timeSource.nowMillis();
        synchronized (lock) {
            ProductState state = stateFor(product);
            for (Status status : valid) {
                if (state.active == null && canBeActive(status, now)) {
                    status.pendingActivation = false;
                    state.active = status;
                } else if (state.pending == null && canBePending(status, now)
                        && status.firstEpochMs > now
                        && (state.active == null
                        || status.lastEpochMs >= state.active.lastEpochMs)) {
                    status.pendingActivation = true;
                    state.pending = status;
                }
                if (state.active != null && state.pending != null) break;
            }
        }
    }

    private void installCachedSelection(Product product, List<Status> valid) {
        long[] metadata = new long[valid.size() * 4];
        for (int i = 0; i < valid.size(); i++) {
            Status candidate = valid.get(i);
            int offset = i * 4;
            metadata[offset] = candidate.firstEpochMs;
            metadata[offset + 1] = candidate.lastEpochMs;
            metadata[offset + 2] = candidate.path == null ? 0 : new File(candidate.path).lastModified();
            metadata[offset + 3] = hasReadableFile(candidate) ? 1 : 0;
        }
        int[] selected = IonoSppNative.selectRtGimCache(metadata, timeSource.nowMillis());
        synchronized (lock) {
            ProductState state = stateFor(product);
            if (selected[0] >= 0) state.active = valid.get(selected[0]);
            if (selected[1] >= 0) {
                state.pending = valid.get(selected[1]);
                state.pending.pendingActivation = true;
            }
        }
    }

    @NonNull
    private ProductState stateFor(@NonNull Product product) {
        ProductState state = productStates.get(product);
        if (state == null) {
            state = new ProductState();
            productStates.put(product, state);
        }
        return state;
    }

    @Nullable
    private Status getActiveStatus(@NonNull Product product, long now) {
        synchronized (lock) {
            ProductState state = stateFor(product);
            promotePendingIfCoveredLocked(state, now);
            return state.active != null && canBeActive(state.active, now)
                    ? state.active : null;
        }
    }

    private void promotePendingIfCoveredLocked(@NonNull ProductState state, long now) {
        Status pending = state.pending;
        if (pending == null) return;
        int action;
        if (cppCore) {
            int flags = availability(pending, now, hasReadableFile(pending));
            int revision = (flags & ACTIVE) == 0 || state.active == null ? 0 : compareRevision(pending, state.active);
            action = IonoSppNative.rtGimPendingAction(flags, state.active != null, revision);
        } else {
            if (!canBeActive(pending, now)) return;
            action = state.active == null || compareRevision(pending, state.active) > 0 ? 2 : 1;
        }
        if (action == 0) return;
        if (action == 2) {
            pending.pendingActivation = false;
            state.active = pending;
        }
        state.pending = null;
    }

    @Nullable
    private Status findKnownRemoteMatch(@NonNull Product product,
                                        @NonNull String url,
                                        @Nullable RemoteInfo remote,
                                        long now) {
        if (remote == null || (!cppCore && !remote.isComparable())) return null;
        synchronized (lock) {
            ProductState state = stateFor(product);
            promotePendingIfCoveredLocked(state, now);
            Status active = state.active;
            if (reusableRemote(active, url, remote, now, false)) {
                return active;
            }
            Status pending = state.pending;
            if (reusableRemote(pending, url, remote, now, true)) {
                return pending;
            }
            return null;
        }
    }

    private boolean reusableRemote(@Nullable Status status, @NonNull String url,
                                   @NonNull RemoteInfo remote, long now, boolean pendingOnly) {
        if (status == null) return false;
        if (cppCore) {
            return IonoSppNative.rtGimMatchesRemote(url, remote.lastModifiedMs, remote.length,
                    status.sourceUrl, status.remoteLastModifiedMs, status.remoteLength,
                    availability(status, now, hasReadableFile(status)), pendingOnly);
        }
        return url.equals(status.sourceUrl)
                && remote.lastModifiedMs == status.remoteLastModifiedMs
                && remote.length == status.remoteLength
                && ((!pendingOnly && canBeActive(status, now)) || canBePending(status, now));
    }

    @Nullable
    private PreparedCandidate selectPreferredCandidate(
            @NonNull List<PreparedCandidate> candidates,
            boolean preferActivatable,
            long now) {
        if (cppCore) {
            int size = candidates.size();
            long[] metadata = new long[size * 4];
            String[] hashes = new String[size];
            String[] paths = new String[size];
            for (int i = 0; i < size; i++) {
                PreparedCandidate candidate = candidates.get(i);
                Status status = candidate.status;
                int offset = i * 4;
                metadata[offset] = status.lastEpochMs;
                metadata[offset + 1] = status.remoteLastModifiedMs;
                metadata[offset + 2] = availability(status, now, hasReadableFile(status));
                metadata[offset + 3] = candidate.temporaryIonex == null ? 0 : 1;
                hashes[i] = status.contentSha256;
                paths[i] = status.path;
            }
            int selected = IonoSppNative.selectRtGimCandidate(metadata, hashes, paths, preferActivatable);
            return selected < 0 ? null : candidates.get(selected);
        }
        PreparedCandidate best = null;
        boolean hasActivatable = preferActivatable && hasActivatableCandidate(candidates, now);
        for (PreparedCandidate candidate : candidates) {
            if (hasActivatable && !canBeActive(candidate.status, now)) continue;
            if (best == null || compareCandidate(candidate, best) > 0) best = candidate;
        }
        return best;
    }

    private boolean hasActivatableCandidate(
            @NonNull List<PreparedCandidate> candidates, long now) {
        for (PreparedCandidate candidate : candidates) {
            if (canBeActive(candidate.status, now)) return true;
        }
        return false;
    }

    private static int compareCandidate(@NonNull PreparedCandidate left,
                                        @NonNull PreparedCandidate right) {
        int epoch = Long.compare(left.status.lastEpochMs, right.status.lastEpochMs);
        if (epoch != 0) return epoch;
        if (sameContent(left.status, right.status)) {
            if (left.temporaryIonex == null && right.temporaryIonex != null) return 1;
            if (left.temporaryIonex != null && right.temporaryIonex == null) return -1;
            return 0;
        }
        int revision = Long.compare(left.status.remoteLastModifiedMs,
                right.status.remoteLastModifiedMs);
        if (revision != 0) return revision;
        return left.temporaryIonex != null && right.temporaryIonex == null ? 1 : 0;
    }

    @NonNull
    private Result applyCandidate(@NonNull Product product,
                                  @NonNull PreparedCandidate preferred,
                                  long now) throws IOException {
        Status candidate = preferred.status;
        Status newestKnown;
        synchronized (lock) {
            ProductState state = stateFor(product);
            promotePendingIfCoveredLocked(state, now);
            newestKnown = newestKnown(state);
            int revision = newestKnown == null ? 1 : compareRevision(candidate, newestKnown);
            Status active = state.active;
            boolean usable = active != null && canBeActive(active, now);
            boolean downloaded = preferred.temporaryIonex != null;
            int action = cppCore ? IonoSppNative.rtGimBeforeInstall(revision, downloaded, usable)
                    : revision < 0 ? (usable ? 1 : 2) : revision == 0 ? (usable ? 3 : 4)
                    : !downloaded ? (usable ? 5 : 6) : 0;
            switch (action) {
                case 1:
                    return new Result(product, true, false, true, active.path,
                            product.id + " rejected older remote product; using " + active.summary(), active);
                case 2:
                    return new Result(product, false, false, false, null,
                            product.id + " rejected older remote product", newestKnown);
                case 3:
                    return new Result(product, true, false, true, active.path,
                            product.id + " unchanged: " + active.summary(), active);
                case 4:
                    return new Result(product, false, false, false, null,
                            product.id + " product is waiting for activation",
                            state.pending != null ? state.pending : newestKnown);
                case 5:
                    return new Result(product, true, false, true, active.path,
                            product.id + " cache ready: " + active.summary(), active);
                case 6:
                    candidate.pendingActivation = true;
                    return new Result(product, false, false, false, null,
                            product.id + " downloaded product is waiting for its first epoch: "
                                    + candidate.firstEpochUtc, candidate);
                default:
                    break;
            }
        }

        String canonical = datedName(product, candidate.firstEpochMs)
                + "_" + candidate.lastEpochMs + "_" + timeSource.nowMillis();
        File installed = uniqueInstallTarget(productCacheDir(product), canonical);
        if (!preferred.temporaryIonex.renameTo(installed)) {
            throw new IOException("failed to atomically install validated IONEX");
        }
        candidate.path = installed.getAbsolutePath();
        candidate.fileName = installed.getName();

        Status activeAfter;
        boolean activated;
        int action;
        synchronized (lock) {
            ProductState state = stateFor(product);
            newestKnown = newestKnown(state);
            int revision = newestKnown == null ? 1 : compareRevision(candidate, newestKnown);
            if (cppCore) {
                action = IonoSppNative.rtGimInstallAction(revision,
                        availability(candidate, now, hasReadableFile(candidate)), candidate.lastEpochMs,
                        state.pending != null, state.pending == null ? 0 : state.pending.lastEpochMs);
            } else if (revision < 0) {
                action = DISCARD_OLDER;
            } else if (!canBeActive(candidate, now)) {
                action = STORE_PENDING;
            } else {
                action = state.pending != null && state.pending.lastEpochMs <= candidate.lastEpochMs
                        ? ACTIVATE_CLEAR_PENDING : ACTIVATE;
            }
            if (action == DISCARD_OLDER) {
                //noinspection ResultOfMethodCallIgnored
                installed.delete();
                activeAfter = state.active;
                boolean usable = activeAfter != null && canBeActive(activeAfter, now);
                boolean useActive = cppCore ? IonoSppNative.rtGimInstallResult(action, usable) == 1 : usable;
                return useActive
                        ? new Result(product, true, false, true, activeAfter.path,
                        product.id + " ignored a late older download", activeAfter)
                        : new Result(product, false, false, false, null,
                        product.id + " ignored a late older download", newestKnown);
            }
            activated = action == ACTIVATE || action == ACTIVATE_CLEAR_PENDING;
            candidate.pendingActivation = !activated;
            if (activated) {
                state.active = candidate;
                if (action == ACTIVATE_CLEAR_PENDING) {
                    state.pending = null;
                }
            } else {
                state.pending = candidate;
            }
            activeAfter = state.active;
        }
        trimProductCache(product);

        boolean usable = !activated && activeAfter != null && canBeActive(activeAfter, now);
        int installResult = cppCore ? IonoSppNative.rtGimInstallResult(action, usable)
                : activated ? 3 : usable ? 4 : 5;
        if (installResult == 3) {
            return new Result(product, true, true, false, candidate.path,
                    product.id + " downloaded, validated and activated: "
                            + candidate.summary(), candidate);
        }
        if (installResult == 4) {
            return new Result(product, true, true, true, activeAfter.path,
                    product.id + " next product downloaded; continuing active cache until "
                            + candidate.firstEpochUtc, activeAfter);
        }
        return new Result(product, false, true, false, null,
                product.id + " product downloaded but waiting for first epoch "
                        + candidate.firstEpochUtc, candidate);
    }

    @Nullable
    private Status newestKnown(@NonNull ProductState state) {
        if (cppCore) {
            int revision = state.active != null && state.pending != null
                    ? compareRevision(state.pending, state.active) : 0;
            int newest = IonoSppNative.rtGimNewestKnown(state.active != null, state.pending != null,
                    revision);
            return newest == 1 ? state.active : newest == 2 ? state.pending : null;
        }
        if (state.active == null) return state.pending;
        if (state.pending == null) return state.active;
        return compareRevision(state.pending, state.active) > 0 ? state.pending : state.active;
    }

    private int compareRevision(Status candidate, Status known) {
        if (candidate == known) return 0;
        if (cppCore) return IonoSppNative.compareRtGimRevision(candidate.lastEpochMs,
                candidate.contentSha256, candidate.path, known.lastEpochMs, known.contentSha256, known.path);
        int epoch = Long.compare(candidate.lastEpochMs, known.lastEpochMs);
        return epoch == 0 && !sameContent(candidate, known) ? 1 : epoch;
    }

    private static boolean sameContent(@NonNull Status left, @NonNull Status right) {
        if (left == right) return true;
        if (left.contentSha256 != null && right.contentSha256 != null) {
            return left.contentSha256.equalsIgnoreCase(right.contentSha256);
        }
        return left.path != null && left.path.equals(right.path);
    }

    @NonNull
    private String productHash(@NonNull File file) throws IOException {
        return cppCore ? productHashNative(file.getAbsolutePath().getBytes(StandardCharsets.UTF_8))
                : sha256(file);
    }

    private static native String productHashNative(byte[] path) throws IOException;

    @NonNull
    private static String sha256(@NonNull File file) throws IOException {
        final MessageDigest digest;
        try {
            digest = MessageDigest.getInstance("SHA-256");
        } catch (NoSuchAlgorithmException e) {
            throw new IOException("SHA-256 is unavailable", e);
        }
        try (InputStream in = new FileInputStream(file)) {
            byte[] buffer = new byte[32 * 1024];
            int count;
            while ((count = in.read(buffer)) >= 0) {
                if (count > 0) digest.update(buffer, 0, count);
            }
        }
        byte[] bytes = digest.digest();
        StringBuilder out = new StringBuilder(bytes.length * 2);
        for (byte value : bytes) out.append(String.format(Locale.US, "%02x", value & 0xFF));
        return out.toString();
    }

    static boolean canBeActiveForTest(@NonNull Status status, long now) {
        return canBeActiveJava(status, now);
    }

    static boolean canStoreCandidateForTest(@NonNull Status status, long now) {
        return canStoreCandidateJava(status, now);
    }

    static boolean wouldRejectAsRegressionForTest(@Nullable Status known,
                                                  @NonNull Status candidate) {
        return known != null && candidate.lastEpochMs < known.lastEpochMs;
    }

    static long hardStaleMsForTest() {
        return HARD_STALE_MS;
    }

    void setProductStateForTest(@NonNull Product product,
                                @Nullable Status active,
                                @Nullable Status pending) {
        synchronized (lock) {
            ProductState state = stateFor(product);
            state.active = active;
            state.pending = pending;
        }
    }

    @NonNull
    private static File uniqueInstallTarget(@NonNull File directory,
                                            @NonNull String baseName) throws IOException {
        File target = new File(directory, baseName);
        int suffix = 0;
        while (target.exists()) {
            if (++suffix == Integer.MAX_VALUE) {
                throw new IOException("unable to allocate unique IONEX cache path");
            }
            target = new File(directory, baseName + "_" + suffix);
        }
        return target;
    }

    private void collectCachedFiles(@NonNull File directory,
                                           @NonNull Product product,
                                           @NonNull List<File> out) {
        File[] files = directory.listFiles((dir, name) ->
                cacheFilename(product, name));
        if (files == null) return;
        for (File file : files) if (file.isFile() && file.length() > 0L) out.add(file);
    }

    private boolean cacheFilename(Product product, String name) {
        return cppCore ? IonoSppNative.rtGimCacheFilename(product.filePrefix, name)
                : name.startsWith(product.filePrefix) && !name.endsWith(".Z")
                && !name.contains(".download") && !name.contains(".tmp");
    }

    @NonNull
    private File productCacheDir(@NonNull Product product) {
        return new File(cacheDir, product.filePrefix);
    }

    private void trimProductCache(@NonNull Product product) {
        File[] files = productCacheDir(product).listFiles((dir, name) ->
                cacheFilename(product, name));
        if (files == null || files.length <= MAX_CACHE_VERSIONS) return;
        Set<String> protectedPaths = new HashSet<>();
        synchronized (lock) {
            ProductState state = stateFor(product);
            if (state.active != null && state.active.path != null) {
                protectedPaths.add(new File(state.active.path).getAbsolutePath());
            }
            if (state.pending != null && state.pending.path != null) {
                protectedPaths.add(new File(state.pending.path).getAbsolutePath());
            }
        }
        if (cppCore) {
            long[] modified = new long[files.length];
            boolean[] protectedFiles = new boolean[files.length];
            for (int i = 0; i < files.length; i++) {
                modified[i] = files[i].lastModified();
                protectedFiles[i] = protectedPaths.contains(files[i].getAbsolutePath());
            }
            for (int index : IonoSppNative.rtGimCacheEvictions(modified, protectedFiles, MAX_CACHE_VERSIONS)) {
                //noinspection ResultOfMethodCallIgnored
                files[index].delete();
            }
            return;
        }
        ArrayList<File> sorted = new ArrayList<>();
        Collections.addAll(sorted, files);
        Collections.sort(sorted, Comparator.comparingLong(File::lastModified).reversed());
        int kept = 0;
        for (File file : sorted) {
            if (protectedPaths.contains(file.getAbsolutePath())) {
                kept++;
                continue;
            }
            if (kept < MAX_CACHE_VERSIONS) {
                kept++;
                continue;
            }
            //noinspection ResultOfMethodCallIgnored
            file.delete();
        }
    }

    private boolean isSoftStale(@NonNull Status status, long now) {
        if (cppCore) return (availability(status, now, false) & SOFT_STALE) != 0;
        return status.lastEpochMs <= 0L || now - status.lastEpochMs > SOFT_STALE_MS;
    }

    private static boolean hasReadableFile(@NonNull Status status) {
        if (status.path == null || status.firstEpochMs <= 0L || status.lastEpochMs <= 0L) {
            return false;
        }
        File file = new File(status.path);
        return file.isFile() && file.length() > 0L;
    }

    private int availability(Status status, long now, boolean readable) {
        return IonoSppNative.rtGimAvailability(status.firstEpochMs, status.lastEpochMs, now, readable);
    }

    private boolean canBeActive(@NonNull Status status, long now) {
        return cppCore ? (availability(status, now, hasReadableFile(status)) & ACTIVE) != 0
                : canBeActiveJava(status, now);
    }

    private static boolean canBeActiveJava(@NonNull Status status, long now) {
        return hasReadableFile(status)
                && status.firstEpochMs <= now
                && now - status.lastEpochMs <= HARD_STALE_MS;
    }

    private boolean canBePending(@NonNull Status status, long now) {
        if (cppCore) return (availability(status, now, hasReadableFile(status)) & PENDING) != 0;
        return hasReadableFile(status)
                && status.firstEpochMs <= now + MAX_FUTURE_DOWNLOAD_SKEW_MS
                && status.lastEpochMs <= now + MAX_FUTURE_DOWNLOAD_SKEW_MS
                && now - status.lastEpochMs <= HARD_STALE_MS;
    }

    private boolean canStoreCandidate(@NonNull Status status, long now) {
        return cppCore ? (availability(status, now, false) & STORABLE) != 0 : canStoreCandidateJava(status, now);
    }

    private static boolean canStoreCandidateJava(@NonNull Status status, long now) {
        return status.firstEpochMs > 0L
                && status.lastEpochMs > 0L
                && status.firstEpochMs <= now + MAX_FUTURE_DOWNLOAD_SKEW_MS
                && status.lastEpochMs <= now + MAX_FUTURE_DOWNLOAD_SKEW_MS
                && now - status.lastEpochMs <= HARD_STALE_MS;
    }

    @NonNull
    private static RemoteInfo fetchRemoteInfo(@NonNull String urlText) throws IOException {
        HttpURLConnection conn = (HttpURLConnection) new URL(urlText).openConnection();
        conn.setRequestMethod("HEAD");
        conn.setConnectTimeout(15000);
        conn.setReadTimeout(15000);
        conn.setRequestProperty("User-Agent", "IonoSpp/1.0");
        try {
            int code = conn.getResponseCode();
            if (code < 200 || code >= 300) {
                throw new IOException("HTTP " + code + " for " + urlText);
            }
            return new RemoteInfo(conn.getLastModified(), conn.getContentLengthLong());
        } finally {
            conn.disconnect();
        }
    }

    @NonNull
    private static DownloadInfo downloadToFile(@NonNull String urlText,
                                               @NonNull File outFile) throws IOException {
        HttpURLConnection conn = (HttpURLConnection) new URL(urlText).openConnection();
        conn.setConnectTimeout(15000);
        conn.setReadTimeout(30000);
        conn.setRequestProperty("User-Agent", "IonoSpp/1.0");
        try {
            int code = conn.getResponseCode();
            if (code < 200 || code >= 300) {
                throw new IOException("HTTP " + code + " for " + urlText);
            }
            long lastModified = conn.getLastModified();
            long expectedLength = conn.getContentLengthLong();
            long received = 0L;
            try (InputStream in = conn.getInputStream();
                 FileOutputStream out = new FileOutputStream(outFile)) {
                byte[] buf = new byte[32 * 1024];
                int n;
                while ((n = in.read(buf)) >= 0) {
                    if (n > 0) {
                        out.write(buf, 0, n);
                        received += n;
                    }
                }
                out.getFD().sync();
            }
            if (received <= 0L || expectedLength > 0L && received != expectedLength) {
                throw new IOException("incomplete download: expected=" + expectedLength
                        + " received=" + received);
            }
            return new DownloadInfo(lastModified, received);
        } finally {
            conn.disconnect();
        }
    }

    private static void decompressZ(@NonNull File zFile, @NonNull File outFile) throws IOException {
        try (InputStream raw = new FileInputStream(zFile);
             ZCompressorInputStream in = new ZCompressorInputStream(raw);
             FileOutputStream out = new FileOutputStream(outFile)) {
            byte[] buf = new byte[32 * 1024];
            int n;
            while ((n = in.read(buf)) >= 0) {
                if (n > 0) out.write(buf, 0, n);
            }
            out.getFD().sync();
        }
        if (!outFile.isFile() || outFile.length() <= 0L) {
            throw new IOException("empty decompressed IONEX");
        }
    }

    @NonNull
    static Status validateIonexForTest(@NonNull File ionex,
                                       @NonNull Product product) throws IOException {
        return parseAndValidateIonex(ionex, product);
    }

    private Status validateProduct(File ionex, Product product) throws IOException {
        return cppCore ? validateIonexCpp(ionex, product) : parseAndValidateIonex(ionex, product);
    }

    static Status validateIonexCpp(File ionex, Product product) throws IOException {
        Status status = emptyStatus(product);
        long[] metadata = new long[9];
        String[] labels = new String[2];
        status.path = ionex.getAbsolutePath();
        status.fileName = ionex.getName();
        status.ionexVersion = IonoSppNative.validateRtGim(status.path, product.nominalIntervalSec, metadata, labels);
        status.firstEpochMs = metadata[0];
        status.lastEpochMs = metadata[1];
        status.maxMapGapMs = metadata[2];
        status.maps = (int) metadata[3];
        status.intervalSec = (int) metadata[4];
        status.tecMaps = (int) metadata[5];
        status.rmsMaps = (int) metadata[6];
        status.latCount = (int) metadata[7];
        status.lonCount = (int) metadata[8];
        status.generator = labels[0];
        status.runBy = labels[1];
        status.firstEpochUtc = formatEpoch(status.firstEpochMs);
        status.lastEpochUtc = formatEpoch(status.lastEpochMs);
        status.rmsFallback = status.rmsMaps == 0;
        if (product.rmsMapsExpected && status.rmsFallback) status.validationWarning = "RMS maps missing";
        return status;
    }

    @NonNull
    private static Status parseAndValidateIonex(@NonNull File ionex,
                                                @NonNull Product product) throws IOException {
        Status status = emptyStatus(product);
        status.path = ionex.getAbsolutePath();
        status.fileName = ionex.getName();
        boolean ionexType = false;
        boolean headerEnded = false;
        boolean endOfFile = false;
        int headerMaps = 0;
        int mapType = 0; // 0 none, 1 TEC, 2 RMS
        int currentMapIndex = 0;
        int mapRows = 0;
        int mapPoints = 0;
        int remainingRowValues = 0;
        long currentMapEpoch = 0L;
        ArrayList<Long> tecEpochs = new ArrayList<>();
        ArrayList<Long> rmsEpochs = new ArrayList<>();
        double lat1 = Double.NaN, lat2 = Double.NaN, dlat = Double.NaN;
        double lon1 = Double.NaN, lon2 = Double.NaN, dlon = Double.NaN;
        double hgt1 = Double.NaN, hgt2 = Double.NaN, dhgt = Double.NaN;
        int dimension = 0;

        try (BufferedReader br = new BufferedReader(new InputStreamReader(
                new FileInputStream(ionex), StandardCharsets.US_ASCII), 64 * 1024)) {
            String line;
            while ((line = br.readLine()) != null) {
                if (endOfFile) {
                    if (!line.trim().isEmpty()) {
                        throw new IOException("content found after IONEX END OF FILE");
                    }
                    continue;
                }
                if (!headerEnded) {
                    String label = labelOf(line);
                    if ("IONEX VERSION / TYPE".equals(label)) {
                        status.ionexVersion = parseFixedDouble(line, 0, 8);
                        ionexType = line.length() > 20 && line.charAt(20) == 'I';
                    } else if ("PGM / RUN BY / DATE".equals(label)) {
                        status.generator = fixedString(line, 0, 20);
                        status.runBy = fixedString(line, 20, 40);
                    } else if ("EPOCH OF FIRST MAP".equals(label)) {
                        status.firstEpochMs = parseEpochMillis(line);
                        status.firstEpochUtc = formatEpoch(status.firstEpochMs);
                    } else if ("EPOCH OF LAST MAP".equals(label)) {
                        status.lastEpochMs = parseEpochMillis(line);
                        status.lastEpochUtc = formatEpoch(status.lastEpochMs);
                    } else if ("INTERVAL".equals(label)) {
                        status.intervalSec = parseLeadingInt(line);
                    } else if ("# OF MAPS IN FILE".equals(label)) {
                        headerMaps = parseLeadingInt(line);
                        status.maps = headerMaps;
                    } else if ("MAP DIMENSION".equals(label)) {
                        dimension = parseLeadingInt(line);
                    } else if ("HGT1 / HGT2 / DHGT".equals(label)) {
                        hgt1 = parseFixedDouble(line, 2, 6);
                        hgt2 = parseFixedDouble(line, 8, 6);
                        dhgt = parseFixedDouble(line, 14, 6);
                    } else if ("LAT1 / LAT2 / DLAT".equals(label)) {
                        lat1 = parseFixedDouble(line, 2, 6);
                        lat2 = parseFixedDouble(line, 8, 6);
                        dlat = parseFixedDouble(line, 14, 6);
                    } else if ("LON1 / LON2 / DLON".equals(label)) {
                        lon1 = parseFixedDouble(line, 2, 6);
                        lon2 = parseFixedDouble(line, 8, 6);
                        dlon = parseFixedDouble(line, 14, 6);
                    } else if ("END OF HEADER".equals(label)) {
                        headerEnded = true;
                        status.latCount = gridCount(lat1, lat2, dlat);
                        status.lonCount = gridCount(lon1, lon2, dlon);
                    }
                    continue;
                }

                if (remainingRowValues > 0) {
                    int parsed = parseIonexValueLine(line, remainingRowValues);
                    if (parsed <= 0) throw new IOException("invalid/truncated IONEX grid row");
                    remainingRowValues -= parsed;
                    mapPoints += parsed;
                    continue;
                }

                String label = labelOf(line);
                if ("START OF TEC MAP".equals(label) || "START OF RMS MAP".equals(label)) {
                    if (mapType != 0) throw new IOException("nested IONEX map");
                    mapType = "START OF TEC MAP".equals(label) ? 1 : 2;
                    currentMapIndex = parseLeadingInt(line);
                    int expectedIndex = mapType == 1 ? status.tecMaps + 1 : status.rmsMaps + 1;
                    if (currentMapIndex != expectedIndex) {
                        throw new IOException("unexpected IONEX map index: " + currentMapIndex
                                + ", expected=" + expectedIndex);
                    }
                    mapRows = 0;
                    mapPoints = 0;
                    currentMapEpoch = 0L;
                } else if ("EPOCH OF CURRENT MAP".equals(label) && mapType != 0) {
                    if (currentMapEpoch != 0L) throw new IOException("duplicate map epoch");
                    currentMapEpoch = parseEpochMillis(line);
                } else if ("LAT/LON1/LON2/DLON/H".equals(label) && mapType != 0) {
                    double rowLat = parseFixedDouble(line, 2, 6);
                    double rowLon1 = parseFixedDouble(line, 8, 6);
                    double rowLon2 = parseFixedDouble(line, 14, 6);
                    double rowDlon = parseFixedDouble(line, 20, 6);
                    double rowHeight = parseFixedDouble(line, 26, 6);
                    int rowValues = gridCount(rowLon1, rowLon2, rowDlon);
                    double expectedLat = lat1 + mapRows * dlat;
                    if (rowValues != status.lonCount
                            || !nearlyEqual(rowLat, expectedLat)
                            || !nearlyEqual(rowLon1, lon1)
                            || !nearlyEqual(rowLon2, lon2)
                            || !nearlyEqual(rowDlon, dlon)
                            || !nearlyEqual(rowHeight, hgt1)) {
                        throw new IOException("unexpected IONEX grid row at latitude " + rowLat);
                    }
                    mapRows++;
                    remainingRowValues = rowValues;
                } else if ("END OF TEC MAP".equals(label) || "END OF RMS MAP".equals(label)) {
                    int endingType = "END OF TEC MAP".equals(label) ? 1 : 2;
                    int endingIndex = parseLeadingInt(line);
                    if (mapType != endingType || remainingRowValues != 0) {
                        throw new IOException("mismatched/truncated IONEX map");
                    }
                    if (endingIndex != currentMapIndex) {
                        throw new IOException("IONEX START/END map index mismatch");
                    }
                    if (mapRows != status.latCount
                            || mapPoints != status.latCount * status.lonCount) {
                        throw new IOException("incomplete IONEX map: rows=" + mapRows
                                + " points=" + mapPoints);
                    }
                    if (mapType == 1) {
                        if (currentMapEpoch <= 0L) throw new IOException("TEC map missing epoch");
                        tecEpochs.add(currentMapEpoch);
                        status.tecMaps++;
                    } else {
                        if (currentMapEpoch <= 0L) throw new IOException("RMS map missing epoch");
                        rmsEpochs.add(currentMapEpoch);
                        status.rmsMaps++;
                    }
                    mapType = 0;
                    currentMapIndex = 0;
                    currentMapEpoch = 0L;
                } else if ("END OF FILE".equals(label)) {
                    if (mapType != 0) throw new IOException("END OF FILE inside IONEX map");
                    endOfFile = true;
                }
            }
        }

        if (!ionexType || !headerEnded || status.firstEpochMs <= 0L
                || status.lastEpochMs <= 0L || headerMaps <= 0 || status.intervalSec <= 0) {
            throw new IOException("invalid IONEX structure: type=" + ionexType
                    + ", headerEnd=" + headerEnded + ", fileEnd=" + endOfFile
                    + ", firstEpoch=" + status.firstEpochMs
                    + ", lastEpoch=" + status.lastEpochMs + ", maps=" + headerMaps
                    + ", interval=" + status.intervalSec);
        }
        if (!nearlyEqual(status.ionexVersion, EXPECTED_IONEX_VERSION)) {
            throw new IOException("unsupported IONEX version: " + status.ionexVersion);
        }
        if (dimension != 2 || status.latCount != EXPECTED_LAT_COUNT
                || status.lonCount != EXPECTED_LON_COUNT
                || !nearlyEqual(lat1, EXPECTED_LAT1)
                || !nearlyEqual(lat2, EXPECTED_LAT2)
                || !nearlyEqual(dlat, EXPECTED_DLAT)
                || !nearlyEqual(lon1, EXPECTED_LON1)
                || !nearlyEqual(lon2, EXPECTED_LON2)
                || !nearlyEqual(dlon, EXPECTED_DLON)
                || !nearlyEqual(hgt1, EXPECTED_HEIGHT_KM)
                || !nearlyEqual(hgt2, EXPECTED_HEIGHT_KM)
                || !nearlyEqual(dhgt, 0.0)) {
            throw new IOException("unsupported IONEX grid/layer");
        }
        if (status.intervalSec != product.nominalIntervalSec) {
            throw new IOException("unexpected IONEX interval: " + status.intervalSec
                    + "s, expected=" + product.nominalIntervalSec + "s");
        }
        if (mapType != 0 || remainingRowValues != 0
                || status.tecMaps != headerMaps || tecEpochs.size() != headerMaps) {
            throw new IOException("IONEX TEC map count/body mismatch");
        }
        if (status.rmsMaps != 0 && status.rmsMaps != status.tecMaps) {
            throw new IOException("partial RMS map set");
        }
        if (!rmsEpochs.isEmpty() && !rmsEpochs.equals(tecEpochs)) {
            throw new IOException("RMS map epochs do not match TEC map epochs");
        }
        if (tecEpochs.get(0) != status.firstEpochMs
                || tecEpochs.get(tecEpochs.size() - 1) != status.lastEpochMs) {
            throw new IOException("IONEX header/body epoch mismatch");
        }
        for (int i = 1; i < tecEpochs.size(); i++) {
            long gap = tecEpochs.get(i) - tecEpochs.get(i - 1);
            if (gap <= 0L) throw new IOException("IONEX epochs are not strictly increasing");
            status.maxMapGapMs = Math.max(status.maxMapGapMs, gap);
            long intervalMs = TimeUnit.SECONDS.toMillis(status.intervalSec);
            if (gap % intervalMs != 0L || gap > intervalMs * MAX_CONSECUTIVE_INTERVALS) {
                throw new IOException("IONEX contains an unreasonable map gap: "
                        + TimeUnit.MILLISECONDS.toSeconds(gap) + "s");
            }
        }
        status.rmsFallback = status.rmsMaps == 0;
        if (product.rmsMapsExpected && status.rmsFallback) {
            status.validationWarning = "RMS maps missing";
        }
        return status;
    }

    private static int parseIonexValueLine(@NonNull String line, int remaining) {
        int parsed = 0;
        for (int pos = 0; pos < line.length(); pos += 5) {
            int end = Math.min(line.length(), pos + 5);
            String token = line.substring(pos, end).trim();
            if (token.isEmpty()) continue;
            if (parsed >= remaining) return -1;
            try {
                Integer.parseInt(token);
                parsed++;
            } catch (NumberFormatException e) {
                return 0;
            }
        }
        return parsed;
    }

    private static boolean nearlyEqual(double actual, double expected) {
        return Double.isFinite(actual) && Math.abs(actual - expected) <= GRID_EPSILON;
    }

    private static int gridCount(double first, double last, double step) throws IOException {
        if (!Double.isFinite(first) || !Double.isFinite(last)
                || !Double.isFinite(step) || step == 0.0) {
            throw new IOException("invalid IONEX grid range");
        }
        int count = (int) Math.round(Math.abs((last - first) / step)) + 1;
        if (count <= 1) throw new IOException("invalid IONEX grid count");
        return count;
    }

    @NonNull
    private static String labelOf(@NonNull String line) {
        return line.length() > 60 ? line.substring(60).trim() : "";
    }

    @NonNull
    private static String fixedString(@NonNull String line, int start, int end) {
        if (line.length() <= start) return "";
        return line.substring(start, Math.min(end, line.length())).trim();
    }

    private static double parseFixedDouble(@NonNull String line,
                                           int start,
                                           int length) throws IOException {
        if (line.length() < start + length) throw new IOException("short IONEX numeric field");
        try {
            return Double.parseDouble(line.substring(start, start + length).trim());
        } catch (NumberFormatException e) {
            throw new IOException("invalid IONEX numeric field", e);
        }
    }

    private static int parseLeadingInt(@NonNull String line) throws IOException {
        String[] p = line.trim().split("\\s+");
        if (p.length == 0) throw new IOException("missing IONEX integer");
        try {
            return Integer.parseInt(p[0]);
        } catch (NumberFormatException e) {
            throw new IOException("invalid IONEX integer", e);
        }
    }

    private static long parseEpochMillis(@NonNull String line) throws IOException {
        String prefix = line.substring(0, Math.min(60, line.length())).trim();
        String[] p = prefix.split("\\s+");
        if (p.length < 6) throw new IOException("invalid IONEX epoch");
        try {
            Calendar c = Calendar.getInstance(UTC, Locale.US);
            c.clear();
            c.setLenient(false);
            c.set(Integer.parseInt(p[0]), Integer.parseInt(p[1]) - 1,
                    Integer.parseInt(p[2]), Integer.parseInt(p[3]),
                    Integer.parseInt(p[4]), Integer.parseInt(p[5]));
            return c.getTimeInMillis();
        } catch (RuntimeException e) {
            throw new IOException("invalid IONEX epoch", e);
        }
    }

    @NonNull
    private static String formatEpoch(long epochMs) {
        Calendar c = Calendar.getInstance(UTC, Locale.US);
        c.setTimeInMillis(epochMs);
        return String.format(Locale.US, "%04d-%02d-%02d %02d:%02d:%02d UTC",
                c.get(Calendar.YEAR), c.get(Calendar.MONTH) + 1,
                c.get(Calendar.DAY_OF_MONTH), c.get(Calendar.HOUR_OF_DAY),
                c.get(Calendar.MINUTE), c.get(Calendar.SECOND));
    }

    @NonNull
    private static Status emptyStatus(@NonNull Product product) {
        Status status = new Status();
        status.productId = product.id;
        status.productDisplayName = product.displayName;
        return status;
    }

    static class RemoteInfo {
        final long lastModifiedMs;
        final long length;

        RemoteInfo(long lastModifiedMs, long length) {
            this.lastModifiedMs = lastModifiedMs;
            this.length = length;
        }

        boolean isComparable() {
            return lastModifiedMs > 0L || length > 0L;
        }
    }

    static final class DownloadInfo extends RemoteInfo {
        DownloadInfo(long lastModifiedMs, long length) {
            super(lastModifiedMs, length);
        }
    }

    private static final class HttpGimRemoteClient implements GimRemoteClient {
        @NonNull
        @Override
        public RemoteInfo fetchRemoteInfo(@NonNull String url) throws IOException {
            return RealtimeGimManager.fetchRemoteInfo(url);
        }

        @NonNull
        @Override
        public DownloadInfo downloadToFile(@NonNull String url, @NonNull File target)
                throws IOException {
            return RealtimeGimManager.downloadToFile(url, target);
        }
    }
}
