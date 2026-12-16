package com.ionores.spp;

import android.app.Notification;
import android.app.NotificationChannel;
import android.app.NotificationManager;
import android.app.PendingIntent;
import android.app.Service;
import android.content.Context;
import android.content.Intent;
import android.content.pm.ServiceInfo;
import android.location.GnssMeasurementsEvent;
import android.location.GnssNavigationMessage;
import android.location.GnssStatus;
import android.os.Binder;
import android.os.Build;
import android.os.Handler;
import android.os.IBinder;
import android.os.Looper;
import android.os.PowerManager;
import android.os.SystemClock;
import android.util.Log;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;
import androidx.core.app.NotificationCompat;
import androidx.core.content.ContextCompat;

import java.util.Locale;
import java.util.concurrent.CopyOnWriteArrayList;
import java.util.concurrent.atomic.AtomicLong;

/**
 * Process-level owner of the Android GNSS capture and realtime SPP pipeline.
 * The location foreground service keeps raw/nav callbacks active when the UI is backgrounded.
 */
public class GnssCaptureService extends Service implements MeasurementListener {

    private static final String TAG = "GnssCaptureService";
    private static final int TYPE_NAVIC_L5_CA = 0x0701;
    private static final int TYPE_NAVIC_L5 = 0x0702;
    private static final String ACTION_KEEP_ALIVE = "com.ionores.spp.action.KEEP_GNSS_CAPTURE";
    private static final String CHANNEL_ID = "ionospp_gnss_capture";
    private static final int NOTIFICATION_ID = 2107;
    private static final long NOTIFICATION_UPDATE_MS = 5000L;
    private static final long WATCHDOG_INTERVAL_MS = 30000L;
    private static final long RT_GIM_AUTO_REFRESH_MS = 10 * 60 * 1000L;

    public interface Observer {
        default void onEngineStatus(@NonNull RealtimeSppEngine.State state,
                                    @NonNull String message,
                                    @Nullable RealtimeSppEngine.EpochStats stats) {}

        default void onEngineResult(@NonNull RealtimeSppEngine.ResultEvent event) {}

        default void onRawStatus(boolean available, @NonNull String message) {}

        default void onCaptureStateChanged(boolean realtimeActive,
                                           boolean loggingActive,
                                           boolean previewActive,
                                           boolean registered,
                                           @NonNull String summary) {}

        default void onRealtimeGimUpdate(@NonNull RealtimeGimManager.Result result) {}
    }

    public final class LocalBinder extends Binder {
        public GnssCaptureService getService() {
            return GnssCaptureService.this;
        }
    }

    private final IBinder binder = new LocalBinder();
    private final CopyOnWriteArrayList<Observer> observers = new CopyOnWriteArrayList<>();
    private final Handler mainHandler = new Handler(Looper.getMainLooper());
    private final AtomicLong rawEventCount = new AtomicLong();
    private final AtomicLong rawMeasurementCount = new AtomicLong();
    private final AtomicLong navMessageCount = new AtomicLong();
    private final AtomicLong rinexObsWritten = new AtomicLong();
    private final AtomicLong rinexObsRejected = new AtomicLong();
    private final AtomicLong firstRealtimeMeasurementGeneration = new AtomicLong(-1L);
    private final AtomicLong firstRealtimeNavGeneration = new AtomicLong(-1L);
    private final CaptureDemandController captureDemands = new CaptureDemandController();

    private IonoSppNative nativeLib;
    private GnssMeasurementProvider measurementProvider;
    private GnssRawMeasurementHelper rawHelper;
    private RawMeasurementFileLogger rawFileLogger;
    private AsyncMeasurementListener asyncFileLogger;
    private AndroidGpsNavMessageStore androidGpsNavStore;
    private AndroidQzssNavMessageStore androidQzssNavStore;
    private AndroidGalileoNavMessageStore androidGalileoNavStore;
    private AndroidBeiDouNavMessageStore androidBeiDouNavStore;
    private AndroidGlonassNavMessageStore androidGlonassNavStore;
    private AndroidSbasNavMessageStore androidSbasNavStore;
    private RealtimeSppEngine realtimeEngine;
    private RealtimeSppDebugLogger realtimeDebugLogger;
    private RealtimeSppResearchLogger realtimeResearchLogger;
    private RealtimeGimManager realtimeGimManager;
    private PowerManager.WakeLock wakeLock;

    private volatile boolean realtimeActive;
    private volatile boolean realtimeStopRequested;
    private volatile boolean loggingActive;
    private volatile boolean previewActive;
    private volatile boolean foreground;
    private volatile int navCallbackStatus;
    private volatile long lastRawElapsedMs;
    private volatile long lastNavElapsedMs;
    private volatile long lastNotificationElapsedMs;
    private volatile boolean noNavWarningWritten;
    private volatile String lastEngineMessage = "GNSS capture idle";
    private volatile RealtimeSppEngine.State lastEngineState = RealtimeSppEngine.State.IDLE;
    private volatile RealtimeSppEngine.EpochStats lastEngineStats;
    private volatile RealtimeSppEngine.ResultEvent lastResultEvent;
    private volatile String currentRealtimeConfigSummary = "realtime=not_started";
    private volatile long realtimeSessionGeneration;
    private volatile long rinexObsGeneration;
    private volatile boolean rinexObservationActive;
    private String rinexObservationPath;
    private volatile long gimCacheLoggedSession = -1L;
    @Nullable private volatile RealtimeGimManager.Product activeRealtimeGimProduct;
    private volatile boolean receiverProfileRecorded;
    private volatile int lastRecordedThermalStatus = Integer.MIN_VALUE;

    private final GnssRawMeasurementHelper.Listener rawEpochListener =
            new GnssRawMeasurementHelper.Listener() {
                @Override
                public void onRawEpoch(@NonNull GnssRawMeasurementHelper.RawEpoch epoch) {
                    if(loggingActive && rinexObservationActive && nativeLib!=null && asyncFileLogger!=null) {
                        final long generation=rinexObsGeneration;
                        asyncFileLogger.enqueue(() -> {if(generation!=rinexObsGeneration)return;
                            int ok=nativeLib.logAndroidRinexObsWithMetadata(epoch);
                            (ok!=0?rinexObsWritten:rinexObsRejected).incrementAndGet();});
                    }
                    if (realtimeActive && realtimeEngine != null) {
                        realtimeEngine.submitEpoch(epoch);
                        if(realtimeResearchLogger!=null)realtimeResearchLogger.logRawObservation(epoch);
                        if (!receiverProfileRecorded && rawHelper != null &&
                                rawHelper.getReceiverProfile().getEpochs() >= 30) {
                            receiverProfileRecorded = true;
                            if (realtimeResearchLogger != null) {
                                realtimeResearchLogger.logEvent("RECEIVER_PROFILE",
                                        rawHelper.getReceiverProfile().summary());
                            }
                        }
                    }
                }

                @Override
                public void onStatusChanged(boolean available, String message) {
                    String safe = message != null ? message : "";
                    for (Observer observer : observers) {
                        mainHandler.post(() -> observer.onRawStatus(available, safe));
                    }
                }
            };

    private final RealtimeSppEngine.Listener engineListener = new RealtimeSppEngine.Listener() {
        @Override
        public void onEngineStatus(@NonNull RealtimeSppEngine.State state,
                                   @NonNull String message,
                                   @Nullable RealtimeSppEngine.EpochStats stats) {
            RealtimeSppEngine.State previousState = lastEngineState;
            lastEngineState = state;
            lastEngineMessage = message;
            lastEngineStats = stats;
            if (realtimeDebugLogger != null) realtimeDebugLogger.logStatus(state, message, stats);
            if (realtimeResearchLogger != null && state != previousState) {
                realtimeResearchLogger.logEvent("ENGINE_STATE_" + state.name(), message);
            }
            for (Observer observer : observers) {
                mainHandler.post(() -> observer.onEngineStatus(state, message, stats));
            }
            updateNotification(false);
            if (state == RealtimeSppEngine.State.COMPLETED) {
                completeRealtimeStop("completed");
            }
        }

        @Override
        public void onEngineResult(@NonNull RealtimeSppEngine.ResultEvent event) {
            lastResultEvent = event;
            long sessionId = realtimeSessionGeneration;
            if (activeRealtimeGimProduct != null && gimCacheLoggedSession != sessionId) {
                gimCacheLoggedSession = sessionId;
                String cacheSummary = getNativeGimCacheSummarySafe();
                Log.i(TAG, "Realtime GIM active | " + currentRealtimeConfigSummary
                        + " | " + cacheSummary);
                if (rawFileLogger != null && rawFileLogger.isLogging()) {
                    rawFileLogger.writeSessionDetail("RealtimeGimActive", cacheSummary);
                }
            }
            if (realtimeDebugLogger != null) realtimeDebugLogger.logResult(event);
            if (realtimeResearchLogger != null) {
                realtimeResearchLogger.logResult(event);
                recordThermalStatusIfChanged();
            }
            if (rawFileLogger != null && asyncFileLogger != null && rawFileLogger.isLogging()) {
                asyncFileLogger.enqueue(() -> rawFileLogger.writeSppResult(event));
            }
            for (Observer observer : observers) {
                mainHandler.post(() -> observer.onEngineResult(event));
            }
            updateNotification(false);
        }
    };

    private final Runnable watchdog = new Runnable() {
        @Override
        public void run() {
            if (!isCaptureRequested()) return;
            long raw = rawEventCount.get();
            long nav = navMessageCount.get();
            if (!noNavWarningWritten && raw >= 30 && nav == 0) {
                noNavWarningWritten = true;
                String diagnostic = String.format(Locale.US,
                        "Diagnostic,NavWatchdog,raw_events=%d,nav_messages=0,nav_status=%d,registered=%s",
                        raw, navCallbackStatus,
                        measurementProvider != null && measurementProvider.isNavigationRegistered());
                if (rawFileLogger != null) rawFileLogger.writeComment(diagnostic);
                Log.w(TAG, diagnostic);
            }
            dispatchCaptureState();
            updateNotification(true);
            mainHandler.postDelayed(this, WATCHDOG_INTERVAL_MS);
        }
    };

    @Override
    public void onCreate() {
        super.onCreate();
        nativeLib = new IonoSppNative();
        rawHelper = new GnssRawMeasurementHelper(this);
        rawFileLogger = new RawMeasurementFileLogger(this);
        asyncFileLogger = new AsyncMeasurementListener("IonoSpp-FileLogger", rawFileLogger);
        androidGpsNavStore = new AndroidGpsNavMessageStore(nativeLib, null,
                BuildConfig.CPP_CORE ? new CppLnavSession(false) : null);
        androidQzssNavStore = new AndroidQzssNavMessageStore(nativeLib,
                BuildConfig.CPP_CORE ? new CppLnavSession(true) : null);
        androidGalileoNavStore = new AndroidGalileoNavMessageStore(nativeLib);
        androidBeiDouNavStore = new AndroidBeiDouNavMessageStore(nativeLib);
        androidGlonassNavStore = new AndroidGlonassNavMessageStore(nativeLib);
        androidSbasNavStore = new AndroidSbasNavMessageStore(nativeLib);
        androidGlonassNavStore.reset();
        realtimeEngine = new RealtimeSppEngine(nativeLib);
        realtimeDebugLogger = new RealtimeSppDebugLogger();
        realtimeResearchLogger = new RealtimeSppResearchLogger();
        realtimeGimManager = new RealtimeGimManager(this);
        measurementProvider = new GnssMeasurementProvider(this);
        // GLONASS time/FDMA context must reach native before the raw epoch is solved.
        measurementProvider.addListener(androidGlonassNavStore);
        measurementProvider.addListener(rawHelper);
        measurementProvider.addListener(asyncFileLogger);
        measurementProvider.addListener(androidGpsNavStore);
        measurementProvider.addListener(androidQzssNavStore);
        measurementProvider.addListener(androidGalileoNavStore);
        measurementProvider.addListener(androidBeiDouNavStore);
        measurementProvider.addListener(androidSbasNavStore);
        measurementProvider.addListener(this);
        rawHelper.setListener(rawEpochListener);

        PowerManager powerManager = (PowerManager) getSystemService(Context.POWER_SERVICE);
        if (powerManager != null) {
            wakeLock = powerManager.newWakeLock(PowerManager.PARTIAL_WAKE_LOCK,
                    "IonoSpp:GnssCapture");
            wakeLock.setReferenceCounted(false);
        }
        createNotificationChannel();
    }

    @Nullable
    @Override
    public IBinder onBind(Intent intent) {
        return binder;
    }

    @Override
    public int onStartCommand(Intent intent, int flags, int startId) {
        if (intent != null && ACTION_KEEP_ALIVE.equals(intent.getAction())) {
            if (isCaptureRequested()) ensureForeground();
            else stopSelf(startId);
        }
        return START_NOT_STICKY;
    }

    public static void requestForegroundStart(@NonNull Context context) {
        Intent intent = new Intent(context, GnssCaptureService.class)
                .setAction(ACTION_KEEP_ALIVE);
        ContextCompat.startForegroundService(context, intent);
    }

    public void addObserver(@NonNull Observer observer) {
        if (!observers.contains(observer)) observers.add(observer);
        mainHandler.post(() -> {
            observer.onCaptureStateChanged(realtimeActive, loggingActive,
                    previewActive,
                    measurementProvider != null && measurementProvider.isRegistered(),
                    getCaptureSummary());
            observer.onEngineStatus(lastEngineState, lastEngineMessage, lastEngineStats);
            if (lastResultEvent != null) observer.onEngineResult(lastResultEvent);
        });
    }

    public void removeObserver(@NonNull Observer observer) {
        observers.remove(observer);
    }

    public void addMeasurementListener(@NonNull MeasurementListener listener) {
        if (measurementProvider != null) measurementProvider.addListener(listener);
    }

    public void removeMeasurementListener(@NonNull MeasurementListener listener) {
        if (measurementProvider != null) measurementProvider.removeListener(listener);
    }

    @NonNull
    public RawMeasurementFileLogger getRawFileLogger() {
        return rawFileLogger;
    }

    @NonNull
    public AndroidGpsNavMessageStore getAndroidGpsNavStore() {
        return androidGpsNavStore;
    }

    @NonNull
    public AndroidQzssNavMessageStore getAndroidQzssNavStore() {
        return androidQzssNavStore;
    }

    @NonNull
    public AndroidGalileoNavMessageStore getAndroidGalileoNavStore() {
        return androidGalileoNavStore;
    }

    @NonNull
    public AndroidBeiDouNavMessageStore getAndroidBeiDouNavStore() {
        return androidBeiDouNavStore;
    }

    @NonNull
    public AndroidGlonassNavMessageStore getAndroidGlonassNavStore() {
        return androidGlonassNavStore;
    }

    @NonNull
    public RealtimeSppDebugLogger getRealtimeDebugLogger() {
        return realtimeDebugLogger;
    }

    @NonNull
    public RealtimeSppResearchLogger getRealtimeResearchLogger() {
        return realtimeResearchLogger;
    }

    @NonNull
    public RealtimeGimManager getRealtimeGimManager() {
        return realtimeGimManager;
    }

    public boolean isRealtimeActive() {
        return realtimeActive;
    }

    public boolean isLoggingActive() {
        return loggingActive && rawFileLogger != null && rawFileLogger.isLogging();
    }

    public boolean isPreviewActive() {
        return previewActive;
    }

    public boolean isCaptureRegistered() {
        return measurementProvider != null && measurementProvider.isRegistered();
    }

    public synchronized boolean startRealtime(@NonNull RealtimeSppEngine.Config config) {
        final long sessionId = ++realtimeSessionGeneration;
        final RealtimeGimManager.Product product = configUsesModel(
                config, IonoSppNative.IONO_RT_GIM)
                ? (config.rtGimProduct != null
                ? config.rtGimProduct : RealtimeGimManager.Product.IRTG)
                : null;
        activeRealtimeGimProduct = product;
        try {
            resetCountersIfNewSession();
            receiverProfileRecorded = false;
            lastRecordedThermalStatus = Integer.MIN_VALUE;
            if (rawHelper != null) rawHelper.resetReceiverProfile();
            realtimeActive = true;
            realtimeStopRequested = false;
            captureDemands.set(CaptureDemandController.Demand.REALTIME_SPP, true);
            if (measurementProvider != null) {
                measurementProvider.setFullTrackingRequested(
                        config.fullTrackingResearchEnabled);
            }
            decorateRealtimeConfig(config);
            currentRealtimeConfigSummary = buildRealtimeConfigSummary(config);
            Log.i(TAG, "Realtime config | " + currentRealtimeConfigSummary);
            if (rawFileLogger.isLogging()) {
                rawFileLogger.writeSessionDetail("RealtimeConfig", currentRealtimeConfigSummary);
            }
            config.productArchive=realtimeResearchLogger.productArchiver();
            realtimeEngine.start(config, engineListener);
            requestForegroundStart(this);
            if (!ensureCapture()) {
                rollbackRealtimeStart(sessionId);
                return false;
            }
            if (product != null) {
                realtimeGimManager.startAutoRefresh(product, RT_GIM_AUTO_REFRESH_MS, result -> {
                    if (!isCurrentRealtimeGimSession(sessionId, product, result.product)) return;
                    for (Observer observer : observers) {
                        mainHandler.post(() -> {
                            if (isCurrentRealtimeGimSession(sessionId, product, result.product)) {
                                observer.onRealtimeGimUpdate(result);
                            }
                        });
                    }
                });
            } else {
                realtimeGimManager.stopAutoRefresh();
            }
            dispatchCaptureState();
            return true;
        } catch (RuntimeException e) {
            Log.e(TAG, "Failed to start realtime capture transaction", e);
            rollbackRealtimeStart(sessionId);
            return false;
        }
    }

    public synchronized void stopRealtime() {
        if (!realtimeActive || realtimeStopRequested) return;
        realtimeStopRequested = true;
        captureDemands.set(CaptureDemandController.Demand.REALTIME_SPP, false);
        realtimeEngine.stop();
        realtimeGimManager.stopAutoRefresh();
        writeRuntimeSnapshot("RealtimeStopping");
        dispatchCaptureState();
        if (measurementProvider != null) measurementProvider.setFullTrackingRequested(false);
        if (isCaptureRequested()) ensureCapture();
        else maybeStopCapture();
    }

    private synchronized void completeRealtimeStop(@NonNull String completionState) {
        if (!realtimeActive) return;
        realtimeSessionGeneration++;
        activeRealtimeGimProduct = null;
        realtimeActive = false;
        realtimeStopRequested = false;
        if (realtimeDebugLogger != null) realtimeDebugLogger.close();
        if (realtimeResearchLogger != null) {
            recordFinalReceiverProfile();
            realtimeResearchLogger.close(completionState);
        }
        if (nativeLib != null) {
            nativeLib.setSppDebugDumpPath(null);
            nativeLib.stopRtcmRinexNavLogger();
        }
        writeRuntimeSnapshot("RealtimeStop");
        dispatchCaptureState();
        if (isCaptureRequested()) ensureCapture();
        else maybeStopCapture();
    }

    private void rollbackRealtimeStart(long sessionId) {
        if (sessionId != realtimeSessionGeneration) return;
        realtimeSessionGeneration++;
        activeRealtimeGimProduct = null;
        realtimeActive = false;
        realtimeStopRequested = false;
        captureDemands.set(CaptureDemandController.Demand.REALTIME_SPP, false);
        if (realtimeDebugLogger != null) realtimeDebugLogger.close();
        if (realtimeResearchLogger != null) {
            recordFinalReceiverProfile();
            realtimeResearchLogger.close("start_failed");
        }
        if (nativeLib != null) {
            nativeLib.setSppDebugDumpPath(null);
            nativeLib.stopRtcmRinexNavLogger();
        }
        if (realtimeEngine != null) realtimeEngine.abort();
        if (realtimeGimManager != null) realtimeGimManager.stopAutoRefresh();
        dispatchCaptureState();
        if (measurementProvider != null) measurementProvider.setFullTrackingRequested(false);
        if (isCaptureRequested()) ensureCapture();
        else maybeStopCapture();
    }

    private boolean isCurrentRealtimeGimSession(long sessionId,
                                                @NonNull RealtimeGimManager.Product expected,
                                                @NonNull RealtimeGimManager.Product actual) {
        return realtimeActive
                && sessionId == realtimeSessionGeneration
                && activeRealtimeGimProduct == expected
                && actual == expected;
    }

    public boolean startPreview() {
        if (previewActive) return true;
        resetCountersIfNewSession();
        previewActive = true;
        captureDemands.set(CaptureDemandController.Demand.LOG_PREVIEW, true);
        requestForegroundStart(this);
        if (!ensureCapture()) {
            previewActive = false;
            captureDemands.set(CaptureDemandController.Demand.LOG_PREVIEW, false);
            maybeStopCapture();
            return false;
        }
        dispatchCaptureState();
        return true;
    }

    public void stopPreview() {
        previewActive = false;
        captureDemands.set(CaptureDemandController.Demand.LOG_PREVIEW, false);
        dispatchCaptureState();
        maybeStopCapture();
    }

    public boolean startFileLog() {
        if (rawFileLogger.isLogging()) {
            loggingActive = true;
            captureDemands.set(CaptureDemandController.Demand.FILE_LOG, true);
            if (asyncFileLogger != null) asyncFileLogger.setEnabled(true);
            return true;
        }
        boolean wasRegistered = measurementProvider.isRegistered();
        resetCountersIfNewSession();
        if (!rawFileLogger.startNewLog()) return false;
        RinexExportOptions export=RinexExportOptions.load(this);
        rinexObservationActive=false;
        rinexObsGeneration++;
        rinexObsWritten.set(0);rinexObsRejected.set(0);
        rawFileLogger.writeSessionDetail("RinexExportOptions",
                "observation="+export.observation+",navigation="+export.navigation);
        if(nativeLib!=null) {
            nativeLib.stopAndroidRinexNavLogger();nativeLib.stopAndroidRinexObsLogger();
            if(export.navigation) {
                String navPath=rawFileLogger.getCurrentFilePath()+".nav.rnx";
                int navOk=nativeLib.startAndroidRinexNavLogger(navPath);
                rawFileLogger.writeSessionDetail("AndroidRinexNav",navOk!=0?navPath:"creation_failed");
            }
            if(export.observation) {
                String obsPath=rawFileLogger.getCurrentFilePath()+".obs.rnx";
                int obsOk=nativeLib.startAndroidRinexObsLogger(obsPath);
                rinexObservationActive=obsOk!=0;
                rinexObservationPath=obsOk!=0?obsPath:null;
                rawFileLogger.writeSessionDetail("AndroidRinexObs",obsOk!=0?obsPath:"creation_failed");
            }
        }else if(export.observation||export.navigation) {
            rawFileLogger.writeSessionDetail("RinexExportError","native_library_unavailable");
        }
        loggingActive = true;
        captureDemands.set(CaptureDemandController.Demand.FILE_LOG, true);
        if (asyncFileLogger != null) asyncFileLogger.setEnabled(true);
        requestForegroundStart(this);
        if (!ensureCapture()) {
            loggingActive = false;
            captureDemands.set(CaptureDemandController.Demand.FILE_LOG, false);
            if (asyncFileLogger != null) asyncFileLogger.setEnabled(false);
            rawFileLogger.stopLog();
            if(nativeLib!=null){nativeLib.stopAndroidRinexNavLogger();nativeLib.stopAndroidRinexObsLogger();}
            maybeStopCapture();
            return false;
        }
        if (wasRegistered) writeRegistrationSnapshot();
        writeRuntimeSnapshot("Start");
        dispatchCaptureState();
        return true;
    }

    @Nullable
    public String stopFileLog() {
        String path = rawFileLogger.getCurrentFilePath();
        writeRuntimeSnapshot("End");
        loggingActive = false;
        rinexObservationActive=false;
        captureDemands.set(CaptureDemandController.Demand.FILE_LOG, false);
        if (asyncFileLogger != null) {
            asyncFileLogger.setEnabled(false);
            asyncFileLogger.drain(5000L);
        }
        rawFileLogger.writeSessionDetail("AndroidRinexObsEpochs",
                "written="+rinexObsWritten.get()+",rejected="+rinexObsRejected.get());
        rawFileLogger.stopLog();
        if(nativeLib!=null){nativeLib.stopAndroidRinexNavLogger();nativeLib.stopAndroidRinexObsLogger();}
        if(rinexObservationPath!=null){
            try{ObservationMetadata.sealForApp(rinexObservationPath);}
            catch(java.io.IOException error){android.util.Log.w("GnssCaptureService","Optional metadata export failed",error);}
            rinexObservationPath=null;
        }
        dispatchCaptureState();
        maybeStopCapture();
        return path;
    }

    @NonNull
    public String getCaptureSummary() {
        long rawAge = ageSeconds(lastRawElapsedMs);
        long navAge = ageSeconds(lastNavElapsedMs);
        return String.format(Locale.US,
                "capture=foreground=%d,registered=%d,realtime=%d,logging=%d,preview=%d,raw_events=%d,raw_measurements=%d,nav_messages=%d,nav_status=%d,file_queue=%d,file_rejected=%d,raw_age_s=%d,nav_age_s=%d",
                foreground ? 1 : 0,
                measurementProvider != null && measurementProvider.isRegistered() ? 1 : 0,
                realtimeActive ? 1 : 0,
                loggingActive ? 1 : 0,
                previewActive ? 1 : 0,
                rawEventCount.get(), rawMeasurementCount.get(), navMessageCount.get(),
                navCallbackStatus,
                asyncFileLogger != null ? asyncFileLogger.getQueueDepth() : 0,
                asyncFileLogger != null ? asyncFileLogger.getRejectedTasks() : 0L,
                rawAge, navAge);
    }

    private void decorateRealtimeConfig(@NonNull RealtimeSppEngine.Config config) {
        final boolean rinexConfigured = config.navFilePath != null && !config.navFilePath.isEmpty();
        config.navStatusProvider = new RealtimeSppEngine.NavStatusProvider() {
            @NonNull
            @Override
            public String getSummary() {
                String rtcm = nativeLib.getRtcmBroadcastMonitorSummary();
                String navPool = nativeLib.getRtcmNavPoolSummary();
                String androidNav = androidGpsNavStore.getSummary();
                String qzssNav = androidQzssNavStore.getSummary();
                String galileoNav = androidGalileoNavStore.getSummary();
                String beiDouNav = androidBeiDouNavStore.getSummary();
                String glonassNav = androidGlonassNavStore.getSummary();
                String sbasNav = androidSbasNavStore.getSummary();
                String nativeAndroidPool = nativeLib.getAndroidNavPoolSummary();
                return "rinex_nav=configured=" + (rinexConfigured ? 1 : 0)
                        + "," + rtcm + "," + navPool + "," + androidNav + "," + qzssNav + "," + galileoNav
                        + "," + beiDouNav + "," + glonassNav + "," + sbasNav + "," + nativeAndroidPool;
            }

            @Override
            public boolean isReady(@NonNull String summary) {
                return BuildConfig.CPP_CORE ? CppRealtimeAdmission.navigationReady(summary)
                        : isRealtimeNavReady(summary);
            }
        };
        if (configUsesModel(config, IonoSppNative.IONO_RT_GIM)) {
            final RealtimeGimManager.Product product = config.rtGimProduct != null
                    ? config.rtGimProduct : RealtimeGimManager.Product.IRTG;
            config.tecPathProvider = new RealtimeSppEngine.TecPathProvider() {
                @Nullable
                @Override
                public String getTecPath() {
                    return realtimeGimManager.getCurrentIonexPath(product);
                }

                @NonNull
                @Override
                public String getSummary() {
                    return realtimeGimManager.getStatusSummary(product);
                }
            };
        }
    }

    private boolean ensureCapture() {
        ensureForeground();
        acquireWakeLock();
        boolean registered = measurementProvider.register();
        if (!registered) {
            Log.e(TAG, "GNSS raw/navigation registration failed");
            return false;
        }
        mainHandler.removeCallbacks(watchdog);
        mainHandler.postDelayed(watchdog, WATCHDOG_INTERVAL_MS);
        updateNotification(true);
        return true;
    }

    private void resetCountersIfNewSession() {
        if (isCaptureRequested()) return;
        rawEventCount.set(0L);
        rawMeasurementCount.set(0L);
        navMessageCount.set(0L);
        navCallbackStatus = 0;
        lastRawElapsedMs = 0L;
        lastNavElapsedMs = 0L;
        noNavWarningWritten = false;
    }

    private boolean isCaptureRequested() {
        return captureDemands.isCaptureRequested();
    }

    private void maybeStopCapture() {
        if (isCaptureRequested()) return;
        mainHandler.removeCallbacks(watchdog);
        if (measurementProvider != null) measurementProvider.unregister();
        releaseWakeLock();
        if (foreground) {
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.N) {
                stopForeground(STOP_FOREGROUND_REMOVE);
            } else {
                //noinspection deprecation
                stopForeground(true);
            }
            foreground = false;
        }
        stopSelf();
    }

    private void writeRegistrationSnapshot() {
        rawFileLogger.onListenerRegistration("GnssMeasurements",
                measurementProvider.isMeasurementsRegistered());
        rawFileLogger.onListenerRegistration("GnssNavigationMessage",
                measurementProvider.isNavigationRegistered());
        rawFileLogger.onListenerRegistration("GnssStatus",
                measurementProvider.isStatusRegistered());
        rawFileLogger.onListenerRegistration("Nmea",
                measurementProvider.isNmeaRegistered());
        rawFileLogger.onListenerRegistration("Location",
                measurementProvider.isLocationRegistered());
        rawFileLogger.onGnssNavigationHardwareCapability(
                GnssNavCapabilityHelper.build(this, null));
        if (navCallbackStatus != 0) {
            rawFileLogger.onGnssNavigationMessageStatusChanged(navCallbackStatus);
        }
    }

    private void writeRuntimeSnapshot(@NonNull String label) {
        if (rawFileLogger == null || !rawFileLogger.isLogging()) return;
        rawFileLogger.writeSessionDetail(label + ".Capture", getCaptureSummary());
        rawFileLogger.writeSessionDetail(label + ".AndroidNavDecode",
                safeSummary(androidGpsNavStore != null ? androidGpsNavStore.getSummary() : null)
                        + "," + safeSummary(androidQzssNavStore != null
                        ? androidQzssNavStore.getSummary() : null)
                        + "," + safeSummary(androidGalileoNavStore != null
                        ? androidGalileoNavStore.getSummary() : null)
                        + "," + safeSummary(androidBeiDouNavStore != null
                        ? androidBeiDouNavStore.getSummary() : null)
                        + "," + safeSummary(androidGlonassNavStore != null
                        ? androidGlonassNavStore.getSummary() : null)
                        + "," + safeSummary(androidSbasNavStore != null
                        ? androidSbasNavStore.getSummary() : null));
        rawFileLogger.writeSessionDetail(label + ".AndroidNavPool",
                safeSummary(nativeLib != null ? nativeLib.getAndroidNavPoolSummary() : null));
        rawFileLogger.writeSessionDetail(label + ".RtcmNavPool",
                safeSummary(nativeLib != null ? nativeLib.getRtcmNavPoolSummary() : null));
        rawFileLogger.writeSessionDetail(label + ".RtcmMonitor",
                safeSummary(nativeLib != null ? nativeLib.getRtcmBroadcastMonitorSummary() : null));
        rawFileLogger.writeSessionDetail(label + ".RealtimeConfig", currentRealtimeConfigSummary);
        rawFileLogger.writeSessionDetail(label + ".GimCache",
                safeSummary(getNativeGimCacheSummarySafe()));
        rawFileLogger.writeSessionDetail(label + ".SppState",
                "state=" + lastEngineState.name() + ",message=" + lastEngineMessage);
        RealtimeSppEngine.ResultEvent event = lastResultEvent;
        if (event != null) {
            SppResult result = event.result;
            rawFileLogger.writeSessionDetail(label + ".LastSpp",
                    String.format(Locale.US,
                            "state=%s,native_ok=%d,success=%d,nsat=%d,used_gps=%d,used_glo=%d,used_gal=%d,used_bds=%d,used_qzs=%d,noeph_gps=%d,noeph_glo=%d,noeph_gal=%d,noeph_bds=%d,noeph_qzs=%d,nav=%s,error=%s",
                            event.state != null ? event.state.name() : "",
                            event.nativeOk,
                            event.nativeOk != 0 && result != null && result.isSuccess() ? 1 : 0,
                            result != null ? result.nsat : 0,
                            result != null ? result.usedGps : 0,
                            result != null ? result.usedGlo : 0,
                            result != null ? result.usedGal : 0,
                            result != null ? result.usedBds : 0,
                            result != null ? result.usedQzs : 0,
                            result != null ? result.noEphGps : 0,
                            result != null ? result.noEphGlo : 0,
                            result != null ? result.noEphGal : 0,
                            result != null ? result.noEphBds : 0,
                            result != null ? result.noEphQzs : 0,
                            safeSummary(event.navSummary),
                            safeSummary(result != null ? result.errorMsg : event.message)));
        }
    }

    @NonNull
    private String buildRealtimeConfigSummary(@NonNull RealtimeSppEngine.Config config) {
        RealtimeGimManager.Product product = config.rtGimProduct != null
                ? config.rtGimProduct : RealtimeGimManager.Product.IRTG;
        RealtimeGimManager.Status gimStatus = configUsesModel(
                config, IonoSppNative.IONO_RT_GIM)
                && realtimeGimManager != null ? realtimeGimManager.getStatus(product) : null;
        String gimPath = configUsesModel(config, IonoSppNative.IONO_RT_GIM)
                ? (config.tecPath != null ? config.tecPath
                : (gimStatus != null ? gimStatus.path : null)) : null;
        String nativeGimCache = getNativeGimCacheSummarySafe();
        return String.format(Locale.US,
                "nav_file=%d,iono_model=%d,multi_model=%d,selected_models=%s,full_tracking=%d,rt_gim_product=%s,rt_gim_path=%s,rt_gim_last_epoch=%s,rt_gim_maps=%d,rt_gim_interval_sec=%d,rt_gim_rms=%s,gim_cache=%s,cnav=%d,tec=%d,external_bias_inputs=disabled,snr_mask=%.1f,el_mask=%.1f,warmup=%d,min_interval_ms=%d,strict=%d,latency_budget_ms=%d",
                hasText(config.navFilePath) ? 1 : 0,
                config.ionoModel,
                config.multiModelResearchEnabled ? 1 : 0,
                java.util.Arrays.toString(RealtimeIonoModelCatalog.selectForApp(
                        config.ionoModel, config.researchModelIds,
                        config.multiModelResearchEnabled)),
                config.fullTrackingResearchEnabled ? 1 : 0,
                product.id,
                safeSummary(gimPath),
                safeSummary(gimStatus != null ? gimStatus.lastEpochUtc : null),
                gimStatus != null ? gimStatus.maps : 0,
                gimStatus != null ? gimStatus.intervalSec : 0,
                gimStatus == null ? "unknown" : (gimStatus.rmsFallback ? "fallback" : "map"),
                safeSummary(nativeGimCache),
                hasText(config.cnavPath) ? 1 : 0,
                hasText(config.tecPath) ? 1 : 0,
                config.snrMaskDbHz,
                config.elMaskDeg,
                config.warmupEpochs,
                config.minIntervalMs,
                config.controlledComparisonEnabled ? 1 : 0,
                config.realtimeLatencyBudgetMs);
    }

    private void recordFinalReceiverProfile() {
        if (realtimeResearchLogger == null || rawHelper == null) return;
        realtimeResearchLogger.logEvent("RECEIVER_PROFILE_FINAL",
                rawHelper.getReceiverProfile().summary());
        recordThermalStatusIfChanged();
    }

    private void recordThermalStatusIfChanged() {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.Q ||
                realtimeResearchLogger == null) return;
        PowerManager powerManager = (PowerManager) getSystemService(Context.POWER_SERVICE);
        if (powerManager == null) return;
        int status = powerManager.getCurrentThermalStatus();
        if (status == lastRecordedThermalStatus) return;
        lastRecordedThermalStatus = status;
        realtimeResearchLogger.logEvent("THERMAL_STATUS",
                thermalStatusName(status) + "(" + status + ")");
    }

    @NonNull
    private static String thermalStatusName(int status) {
        switch (status) {
            case PowerManager.THERMAL_STATUS_NONE: return "NONE";
            case PowerManager.THERMAL_STATUS_LIGHT: return "LIGHT";
            case PowerManager.THERMAL_STATUS_MODERATE: return "MODERATE";
            case PowerManager.THERMAL_STATUS_SEVERE: return "SEVERE";
            case PowerManager.THERMAL_STATUS_CRITICAL: return "CRITICAL";
            case PowerManager.THERMAL_STATUS_EMERGENCY: return "EMERGENCY";
            case PowerManager.THERMAL_STATUS_SHUTDOWN: return "SHUTDOWN";
            default: return "UNKNOWN";
        }
    }

    private static boolean configUsesModel(@NonNull RealtimeSppEngine.Config config,
                                           int modelId) {
        int[] selected = RealtimeIonoModelCatalog.selectForApp(
                config.ionoModel, config.researchModelIds,
                config.multiModelResearchEnabled);
        return RealtimeIonoModelCatalog.contains(selected, modelId);
    }

    private static boolean hasText(@Nullable String value) {
        return value != null && !value.isEmpty();
    }

    @NonNull
    private String getNativeGimCacheSummarySafe() {
        if (nativeLib == null) return "unavailable";
        try {
            String summary = nativeLib.getGimCacheSummary();
            return summary != null ? summary : "unavailable";
        } catch (RuntimeException | LinkageError e) {
            Log.w(TAG, "Unable to read native GIM cache summary", e);
            return "unavailable:" + e.getClass().getSimpleName();
        }
    }

    @NonNull
    private static String safeSummary(@Nullable String value) {
        return value != null ? value.replace('\r', ' ').replace('\n', ' ') : "";
    }

    private void createNotificationChannel() {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.O) return;
        NotificationManager manager = getSystemService(NotificationManager.class);
        if (manager == null) return;
        NotificationChannel channel = new NotificationChannel(
                CHANNEL_ID, "GNSS realtime capture", NotificationManager.IMPORTANCE_LOW);
        channel.setDescription("Keeps raw GNSS observations and navigation messages active");
        manager.createNotificationChannel(channel);
    }

    private void ensureForeground() {
        Notification notification = buildNotification();
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) {
            startForeground(NOTIFICATION_ID, notification,
                    ServiceInfo.FOREGROUND_SERVICE_TYPE_LOCATION);
        } else {
            startForeground(NOTIFICATION_ID, notification);
        }
        foreground = true;
    }

    private Notification buildNotification() {
        Intent openIntent = new Intent(this, MainActivity.class)
                .addFlags(Intent.FLAG_ACTIVITY_SINGLE_TOP | Intent.FLAG_ACTIVITY_CLEAR_TOP);
        int flags = PendingIntent.FLAG_UPDATE_CURRENT;
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.M) flags |= PendingIntent.FLAG_IMMUTABLE;
        PendingIntent contentIntent = PendingIntent.getActivity(this, 0, openIntent, flags);

        String mode;
        if (realtimeActive && loggingActive) mode = "Realtime SPP and raw logging";
        else if (realtimeActive) mode = "Realtime SPP";
        else if (loggingActive) mode = "Raw GNSS logging";
        else if (previewActive) mode = "Raw GNSS preview";
        else mode = "Preparing GNSS capture";
        String detail;
        if (realtimeActive && loggingActive) {
            detail = "Receiving satellite data for positioning and saving a raw log.";
        } else if (realtimeActive) {
            detail = "Receiving satellite data for positioning.";
        } else if (loggingActive) {
            detail = "Receiving and saving satellite data.";
        } else {
            detail = "Receiving satellite data.";
        }
        return new NotificationCompat.Builder(this, CHANNEL_ID)
                .setSmallIcon(android.R.drawable.ic_menu_mylocation)
                .setContentTitle(getString(R.string.app_name) + ": " + mode)
                .setContentText(detail)
                .setStyle(new NotificationCompat.BigTextStyle().bigText(detail))
                .setContentIntent(contentIntent)
                .setOngoing(true)
                .setOnlyAlertOnce(true)
                .setCategory(NotificationCompat.CATEGORY_SERVICE)
                .build();
    }

    private void updateNotification(boolean force) {
        if (!foreground) return;
        long now = SystemClock.elapsedRealtime();
        if (!force && now - lastNotificationElapsedMs < NOTIFICATION_UPDATE_MS) return;
        lastNotificationElapsedMs = now;
        NotificationManager manager = (NotificationManager) getSystemService(NOTIFICATION_SERVICE);
        if (manager != null) manager.notify(NOTIFICATION_ID, buildNotification());
    }

    private void acquireWakeLock() {
        if (wakeLock != null && !wakeLock.isHeld()) wakeLock.acquire();
    }

    private void releaseWakeLock() {
        if (wakeLock != null && wakeLock.isHeld()) wakeLock.release();
    }

    private void dispatchCaptureState() {
        String summary = getCaptureSummary();
        boolean registered = measurementProvider != null && measurementProvider.isRegistered();
        for (Observer observer : observers) {
            mainHandler.post(() -> observer.onCaptureStateChanged(
                    realtimeActive, loggingActive, previewActive, registered, summary));
        }
    }

    private static long ageSeconds(long elapsedMs) {
        if (elapsedMs <= 0L) return -1L;
        return Math.max(0L, (SystemClock.elapsedRealtime() - elapsedMs) / 1000L);
    }

    private static boolean isRealtimeNavReady(@Nullable String summary) {
        int usableRtcm = parseSummaryInt(summary, "1019")
                + parseSummaryInt(summary, "1020")
                + parseSummaryInt(summary, "1041")
                + parseSummaryInt(summary, "1042")
                + parseSummaryInt(summary, "1044")
                + parseSummaryInt(summary, "1045")
                + parseSummaryInt(summary, "1046");
        return usableRtcm > 0
                || parseSummaryInt(summary, "native_ok") > 0
                || parseSummaryInt(summary, "android_gps") > 0
                || parseSummaryInt(summary, "android_gal_inav") > 0
                || parseSummaryInt(summary, "android_glo") > 0;
    }

    private static int parseSummaryInt(@Nullable String summary, @NonNull String key) {
        if (summary == null || summary.isEmpty()) return 0;
        String marker = key + "=";
        int p = summary.indexOf(marker);
        if (p < 0) return 0;
        p += marker.length();
        int end = p;
        while (end < summary.length()) {
            char c = summary.charAt(end);
            if ((c < '0' || c > '9') && c != '-') break;
            end++;
        }
        try {
            return Integer.parseInt(summary.substring(p, end));
        } catch (RuntimeException ignored) {
            return 0;
        }
    }

    @Override
    public void onGnssMeasurementsReceived(GnssMeasurementsEvent event) {
        final long callbackElapsedNanos = SystemClock.elapsedRealtimeNanos();
        rawEventCount.incrementAndGet();
        if (event != null && event.getMeasurements() != null) {
            int count = 0;
            for (Object ignored : event.getMeasurements()) count++;
            rawMeasurementCount.addAndGet(count);
        }
        lastRawElapsedMs = SystemClock.elapsedRealtime();
        long generation = realtimeSessionGeneration;
        if (realtimeActive && generation > 0L && realtimeResearchLogger != null
                && firstRealtimeMeasurementGeneration.getAndSet(generation) != generation) {
            realtimeResearchLogger.logEventAtElapsed("FIRST_GNSS_MEASUREMENT",
                    "callback received", callbackElapsedNanos);
        }
        updateNotification(false);
    }

    @Override
    public void onGnssMeasurementsStatusChanged(int status) {}

    @Override
    public void onGnssNavigationMessageReceived(GnssNavigationMessage message) {
        final long callbackElapsedNanos = SystemClock.elapsedRealtimeNanos();
        if (BuildConfig.CPP_CORE && message != null &&
                (message.getType() == TYPE_NAVIC_L5_CA || message.getType() == TYPE_NAVIC_L5)) {
            IonoSppNative.feedNavicL5(message.getSvid(), message.getStatus(),
                    message.getSubmessageId(), message.getData(), callbackElapsedNanos, System.currentTimeMillis());
        }
        navMessageCount.incrementAndGet();
        lastNavElapsedMs = SystemClock.elapsedRealtime();
        long generation = realtimeSessionGeneration;
        if (realtimeActive && generation > 0L && realtimeResearchLogger != null
                && firstRealtimeNavGeneration.getAndSet(generation) != generation) {
            realtimeResearchLogger.logEventAtElapsed("FIRST_NAV_MESSAGE",
                    "callback received", callbackElapsedNanos);
        }
        updateNotification(false);
    }

    @Override
    public void onGnssNavigationMessageStatusChanged(int status) {
        navCallbackStatus = status;
        dispatchCaptureState();
    }

    @Override
    public void onGnssStatusChanged(GnssStatus status) {}

    @Override
    public void onNmeaReceived(long timestampNanos, String nmea) {}

    @Override
    public void onListenerRegistration(String listenerName, boolean success) {
        dispatchCaptureState();
    }

    @Override
    public void onDestroy() {
        mainHandler.removeCallbacks(watchdog);
        writeRuntimeSnapshot("ServiceDestroy");
        realtimeActive = false;
        loggingActive = false;
        previewActive = false;
        captureDemands.clear();
        if (measurementProvider != null && asyncFileLogger != null) {
            measurementProvider.removeListener(asyncFileLogger);
        }
        if (asyncFileLogger != null) asyncFileLogger.shutdown();
        if (rawFileLogger != null && rawFileLogger.isLogging()) rawFileLogger.stopLog();
        if (nativeLib != null) {nativeLib.stopAndroidRinexNavLogger();nativeLib.stopAndroidRinexObsLogger();}
        if (realtimeEngine != null) realtimeEngine.shutdown();
        if (realtimeGimManager != null) realtimeGimManager.shutdown();
        if (realtimeDebugLogger != null) realtimeDebugLogger.shutdown();
        if (realtimeResearchLogger != null) realtimeResearchLogger.shutdown();
        if (androidGlonassNavStore != null) androidGlonassNavStore.reset();
        if (measurementProvider != null) measurementProvider.release();
        if (androidGpsNavStore != null) androidGpsNavStore.close();
        if (androidQzssNavStore != null) androidQzssNavStore.close();
        if (androidGlonassNavStore != null) androidGlonassNavStore.close();
        if (androidSbasNavStore != null) androidSbasNavStore.close();
        releaseWakeLock();
        super.onDestroy();
    }
}
