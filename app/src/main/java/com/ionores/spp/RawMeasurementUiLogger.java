package com.ionores.spp;

import android.location.GnssClock;
import android.location.GnssMeasurement;
import android.location.GnssMeasurementsEvent;
import android.location.GnssNavigationMessage;
import android.location.GnssStatus;
import android.os.Build;
import android.os.Handler;
import android.os.Looper;
import android.text.Editable;
import android.view.View;
import android.widget.ScrollView;
import android.widget.TextView;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;
import androidx.annotation.RequiresApi;

import java.text.DecimalFormat;
import java.util.ArrayDeque;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.RejectedExecutionException;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicLong;

/**
 * Bounded, throttled live preview of Android GNSS API fields.
 *
 * Formatting is performed off the GNSS callback and main threads. The preview is a best-effort
 * diagnostic view; the file logger remains the lossless recording path.
 */
@RequiresApi(Build.VERSION_CODES.N)
public class RawMeasurementUiLogger implements MeasurementListener {

    private static final int HIGH_WATER_CHARS = 42_000;
    private static final int LOW_WATER_CHARS = 24_000;
    private static final int MAX_PENDING_CHARS = 64_000;
    private static final long UI_FLUSH_INTERVAL_MS = 350L;

    private final Handler mainHandler = new Handler(Looper.getMainLooper());
    private final ExecutorService formatExecutor = Executors.newSingleThreadExecutor(r -> {
        Thread thread = new Thread(r, "IonoSpp-LogFormatter");
        thread.setDaemon(true);
        return thread;
    });
    private final Object pendingLock = new Object();
    private final ArrayDeque<String> pendingChunks = new ArrayDeque<>();
    private final AtomicBoolean flushScheduled = new AtomicBoolean();
    private final AtomicLong generation = new AtomicLong();

    private volatile boolean active;
    private volatile boolean showMeasurements = true;
    private volatile boolean showNavigation = true;
    private volatile boolean showStatus;
    private volatile boolean showNmea;
    private volatile boolean autoScroll;
    private int pendingChars;

    @Nullable private TextView logView;
    @Nullable private ScrollView scrollView;

    private final Runnable flushRunnable = new Runnable() {
        @Override
        public void run() {
            flushScheduled.set(false);
            if (!active) {
                clearPending();
                return;
            }
            String batch = drainPending();
            TextView view = logView;
            if (batch.isEmpty() || view == null) return;

            boolean followBottom = autoScroll && isAtBottom();
            view.append(batch);
            CharSequence text = view.getText();
            if (text.length() > HIGH_WATER_CHARS) {
                int deleteCount = text.length() - LOW_WATER_CHARS;
                if (text instanceof Editable) {
                    ((Editable) text).delete(0, deleteCount);
                } else {
                    view.setText(text.subSequence(deleteCount, text.length()));
                }
            }
            if (followBottom) {
                ScrollView scroll = scrollView;
                if (scroll != null) {
                    scroll.post(() -> scroll.fullScroll(View.FOCUS_DOWN));
                }
            }
            synchronized (pendingLock) {
                if (!pendingChunks.isEmpty()) scheduleFlush();
            }
        }
    };

    public void setLogView(@Nullable TextView view, @Nullable ScrollView scroll) {
        mainHandler.post(() -> {
            logView = view;
            scrollView = scroll;
        });
    }

    public void setActive(boolean enabled) {
        if (active == enabled) return;
        active = enabled;
        generation.incrementAndGet();
        if (!enabled) {
            mainHandler.removeCallbacks(flushRunnable);
            flushScheduled.set(false);
            clearPending();
        }
    }

    public void setShowMeasurements(boolean enabled) {
        showMeasurements = enabled;
    }

    public void setShowNavigation(boolean enabled) {
        showNavigation = enabled;
    }

    public void setShowStatus(boolean enabled) {
        showStatus = enabled;
    }

    public void setShowNmea(boolean enabled) {
        showNmea = enabled;
    }

    public void setAutoScroll(boolean enabled) {
        autoScroll = enabled;
    }

    @Override
    public void onGnssMeasurementsReceived(GnssMeasurementsEvent event) {
        if (!active || !showMeasurements || event == null) return;
        submitFormat(() -> {
            StringBuilder sb = new StringBuilder("[ GnssMeasurementsEvent:\n\n");
            sb.append(toStringClock(event.getClock())).append('\n');
            for (GnssMeasurement measurement : event.getMeasurements()) {
                sb.append(toStringMeasurement(measurement)).append('\n');
            }
            return sb.append("]\n").toString();
        });
    }

    @Override
    public void onGnssMeasurementsStatusChanged(int status) {
        if (!active || !showStatus) return;
        enqueue("MeasurementsStatus: " + statusToString(status) + "\n");
    }

    @Override
    public void onListenerRegistration(String listenerName, boolean success) {
        if (!active || !showStatus) return;
        enqueue("Registration " + listenerName + ": " + (success ? "OK" : "FAIL") + "\n");
    }

    @Override
    public void onGnssNavigationHardwareCapability(@NonNull GnssNavCapabilityHelper.Report report) {
        if (!active || !showNavigation) return;
        submitFormat(() -> String.format(Locale.US,
                "Navigation capability: %s\nAPI=%d, hardwareNav=%s, GPS=%s, permission=%s, callback=%s\n",
                report.summaryZh(),
                report.sdkInt,
                report.hardwareHasNavigationMessages != null
                        ? report.hardwareHasNavigationMessages : "unknown",
                report.gpsProviderEnabled,
                report.fineLocationGranted,
                report.navCallbackRegisterSuccess));
    }

    @Override
    public void onGnssNavigationMessageReceived(GnssNavigationMessage message) {
        if (!active || !showNavigation || message == null) return;
        submitFormat(() -> String.format(Locale.US,
                "[ GnssNavigationMessage: Svid=%d,Type=%d,Status=%d,MessageId=%d,SubmessageId=%d,DataLen=%d ]\n",
                message.getSvid(), message.getType(), message.getStatus(),
                message.getMessageId(), message.getSubmessageId(),
                message.getData() != null ? message.getData().length : 0));
    }

    @Override
    public void onGnssNavigationMessageStatusChanged(int status) {
        if (!active || !showNavigation) return;
        enqueue("NavigationStatus: " + navStatusToString(status) + "\n");
    }

    @Override
    public void onGnssStatusChanged(GnssStatus status) {
        if (!active || !showStatus || status == null) return;
        enqueue("GnssStatus: satellites=" + status.getSatelliteCount() + "\n");
    }

    @Override
    public void onNmeaReceived(long timestampNanos, String nmea) {
        if (!active || !showNmea || nmea == null) return;
        enqueue("NMEA: " + nmea.trim() + " @" + timestampNanos + "\n");
    }

    private interface Formatter {
        @NonNull String format();
    }

    private void submitFormat(@NonNull Formatter formatter) {
        final long token = generation.get();
        try {
            formatExecutor.execute(() -> {
                if (!active || generation.get() != token) return;
                String text;
                try {
                    text = formatter.format();
                } catch (Throwable ignored) {
                    return;
                }
                if (active && generation.get() == token) enqueue(text);
            });
        } catch (RejectedExecutionException ignored) {
            // Logger is shutting down.
        }
    }

    private void enqueue(@Nullable String text) {
        if (!active || text == null || text.isEmpty()) return;
        synchronized (pendingLock) {
            pendingChunks.addLast(text);
            pendingChars += text.length();
            while (pendingChars > MAX_PENDING_CHARS && !pendingChunks.isEmpty()) {
                pendingChars -= pendingChunks.removeFirst().length();
            }
        }
        scheduleFlush();
    }

    private void scheduleFlush() {
        if (flushScheduled.compareAndSet(false, true)) {
            mainHandler.postDelayed(flushRunnable, UI_FLUSH_INTERVAL_MS);
        }
    }

    @NonNull
    private String drainPending() {
        synchronized (pendingLock) {
            if (pendingChunks.isEmpty()) return "";
            StringBuilder batch = new StringBuilder(pendingChars);
            while (!pendingChunks.isEmpty()) batch.append(pendingChunks.removeFirst());
            pendingChars = 0;
            return batch.toString();
        }
    }

    private void clearPending() {
        synchronized (pendingLock) {
            pendingChunks.clear();
            pendingChars = 0;
        }
    }

    private boolean isAtBottom() {
        ScrollView scroll = scrollView;
        if (scroll == null || scroll.getChildCount() == 0) return true;
        View child = scroll.getChildAt(0);
        return child.getBottom() <= scroll.getHeight() + scroll.getScrollY() + 32;
    }

    public void clear() {
        generation.incrementAndGet();
        clearPending();
        mainHandler.post(() -> {
            TextView view = logView;
            if (view != null) view.setText("");
        });
    }

    public void shutdown() {
        setActive(false);
        formatExecutor.shutdownNow();
        mainHandler.post(() -> {
            logView = null;
            scrollView = null;
        });
    }

    private static String toStringClock(GnssClock clock) {
        String fmt = "   %-36s = %s\n";
        StringBuilder sb = new StringBuilder("GnssClock:\n");
        DecimalFormat df = new DecimalFormat("#0.000");
        if (clock.hasLeapSecond()) sb.append(String.format(fmt, "LeapSecond", clock.getLeapSecond()));
        sb.append(String.format(fmt, "TimeNanos", clock.getTimeNanos()));
        if (clock.hasTimeUncertaintyNanos()) {
            sb.append(String.format(fmt, "TimeUncertaintyNanos", clock.getTimeUncertaintyNanos()));
        }
        if (clock.hasFullBiasNanos()) sb.append(String.format(fmt, "FullBiasNanos", clock.getFullBiasNanos()));
        if (clock.hasBiasNanos()) sb.append(String.format(fmt, "BiasNanos", clock.getBiasNanos()));
        if (clock.hasBiasUncertaintyNanos()) {
            sb.append(String.format(fmt, "BiasUncertaintyNanos", df.format(clock.getBiasUncertaintyNanos())));
        }
        if (clock.hasDriftNanosPerSecond()) {
            sb.append(String.format(fmt, "DriftNanosPerSecond", df.format(clock.getDriftNanosPerSecond())));
        }
        if (clock.hasDriftUncertaintyNanosPerSecond()) {
            sb.append(String.format(fmt, "DriftUncertaintyNanosPerSecond",
                    df.format(clock.getDriftUncertaintyNanosPerSecond())));
        }
        sb.append(String.format(fmt, "HardwareClockDiscontinuityCount",
                clock.getHardwareClockDiscontinuityCount()));
        return sb.toString();
    }

    private static String toStringMeasurement(GnssMeasurement measurement) {
        String fmt = "   %-36s = %s\n";
        StringBuilder sb = new StringBuilder("GnssMeasurement:\n");
        DecimalFormat df = new DecimalFormat("#0.000");
        DecimalFormat dfSci = new DecimalFormat("#0.000E00");
        sb.append(String.format(fmt, "Svid", measurement.getSvid()));
        sb.append(String.format(fmt, "ConstellationType", measurement.getConstellationType()));
        sb.append(String.format(fmt, "TimeOffsetNanos", measurement.getTimeOffsetNanos()));
        sb.append(String.format(fmt, "State", measurement.getState()));
        sb.append(String.format(fmt, "ReceivedSvTimeNanos", measurement.getReceivedSvTimeNanos()));
        sb.append(String.format(fmt, "ReceivedSvTimeUncertaintyNanos",
                measurement.getReceivedSvTimeUncertaintyNanos()));
        sb.append(String.format(fmt, "Cn0DbHz", df.format(measurement.getCn0DbHz())));
        sb.append(String.format(fmt, "PseudorangeRateMetersPerSecond",
                df.format(measurement.getPseudorangeRateMetersPerSecond())));
        sb.append(String.format(fmt, "PseudorangeRateUncertaintyMetersPerSecond",
                df.format(measurement.getPseudorangeRateUncertaintyMetersPerSecond())));
        if (measurement.getAccumulatedDeltaRangeState() != GnssMeasurement.ADR_STATE_UNKNOWN) {
            sb.append(String.format(fmt, "AccumulatedDeltaRangeState",
                    measurement.getAccumulatedDeltaRangeState()));
            sb.append(String.format(fmt, "AccumulatedDeltaRangeMeters",
                    df.format(measurement.getAccumulatedDeltaRangeMeters())));
            sb.append(String.format(fmt, "AccumulatedDeltaRangeUncertaintyMeters",
                    dfSci.format(measurement.getAccumulatedDeltaRangeUncertaintyMeters())));
        }
        if (measurement.hasCarrierFrequencyHz()) {
            sb.append(String.format(fmt, "CarrierFrequencyHz", measurement.getCarrierFrequencyHz()));
        }
        if (measurement.hasCarrierCycles()) {
            sb.append(String.format(fmt, "CarrierCycles", measurement.getCarrierCycles()));
        }
        if (measurement.hasCarrierPhase()) {
            sb.append(String.format(fmt, "CarrierPhase", measurement.getCarrierPhase()));
        }
        if (measurement.hasCarrierPhaseUncertainty()) {
            sb.append(String.format(fmt, "CarrierPhaseUncertainty",
                    measurement.getCarrierPhaseUncertainty()));
        }
        sb.append(String.format(fmt, "MultipathIndicator", measurement.getMultipathIndicator()));
        if (measurement.hasSnrInDb()) {
            sb.append(String.format(fmt, "SnrInDb", measurement.getSnrInDb()));
        }
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.O
                && measurement.hasAutomaticGainControlLevelDb()) {
            sb.append(String.format(fmt, "AgcDb",
                    measurement.getAutomaticGainControlLevelDb()));
        }
        return sb.toString();
    }

    private static String statusToString(int status) {
        switch (status) {
            case GnssMeasurementsEvent.Callback.STATUS_READY:
                return "READY";
            case GnssMeasurementsEvent.Callback.STATUS_LOCATION_DISABLED:
                return "LOCATION_DISABLED";
            case GnssMeasurementsEvent.Callback.STATUS_NOT_SUPPORTED:
                return "NOT_SUPPORTED";
            case GnssMeasurementsEvent.Callback.STATUS_NOT_ALLOWED:
                return "NOT_ALLOWED";
            default:
                return String.valueOf(status);
        }
    }

    private static String navStatusToString(int status) {
        switch (status) {
            case GnssNavigationMessage.STATUS_UNKNOWN:
                return "UNKNOWN";
            case GnssNavigationMessage.STATUS_PARITY_PASSED:
                return "PARITY_PASSED";
            case GnssNavigationMessage.STATUS_PARITY_REBUILT:
                return "PARITY_REBUILT";
            default:
                return String.format(Locale.US, "STATUS_%d", status);
        }
    }
}
