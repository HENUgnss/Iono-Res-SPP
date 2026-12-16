package com.ionores.spp;

import android.location.GnssMeasurementsEvent;
import android.location.GnssNavigationMessage;
import android.location.GnssStatus;
import android.location.Location;
import android.util.Log;

import androidx.annotation.NonNull;

import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.ThreadPoolExecutor;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicLong;

/**
 * Serializes a measurement listener on a bounded worker queue.
 *
 * This is used for file I/O so slow storage cannot block the GNSS callback thread or SPP ingress.
 */
public final class AsyncMeasurementListener implements MeasurementListener {
    private static final String TAG = "AsyncMeasurement";
    private static final int QUEUE_CAPACITY = 128;

    private final MeasurementListener delegate;
    private final ThreadPoolExecutor executor;
    private final AtomicLong rejectedTasks = new AtomicLong();
    private volatile boolean enabled;

    public AsyncMeasurementListener(@NonNull String threadName,
                                    @NonNull MeasurementListener delegate) {
        this.delegate = delegate;
        executor = new ThreadPoolExecutor(
                1, 1, 0L, TimeUnit.MILLISECONDS,
                new ArrayBlockingQueue<>(QUEUE_CAPACITY),
                runnable -> {
                    Thread thread = new Thread(runnable, threadName);
                    thread.setDaemon(true);
                    return thread;
                },
                (runnable, ignored) -> {
                    long rejected = rejectedTasks.incrementAndGet();
                    if (rejected == 1L || rejected % 10L == 0L) {
                        Log.e(TAG, "File log queue full; rejected tasks=" + rejected);
                    }
                });
    }

    public void enqueue(@NonNull Runnable runnable) {
        if (enabled && !executor.isShutdown()) executor.execute(runnable);
    }

    public void setEnabled(boolean enabled) {
        this.enabled = enabled;
    }

    public boolean drain(long timeoutMs) {
        if (executor.isShutdown()) return true;
        long deadlineNanos = System.nanoTime()
                + TimeUnit.MILLISECONDS.toNanos(Math.max(1L, timeoutMs));
        while (System.nanoTime() < deadlineNanos) {
            if (executor.getQueue().isEmpty() && executor.getActiveCount() == 0) return true;
            try {
                Thread.sleep(10L);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                return false;
            }
        }
        Log.e(TAG, "Timed out draining file log queue, depth=" + getQueueDepth());
        return false;
    }

    public long getRejectedTasks() {
        return rejectedTasks.get();
    }

    public int getQueueDepth() {
        return executor.getQueue().size();
    }

    public void shutdown() {
        drain(3000L);
        executor.shutdownNow();
    }

    @Override
    public void onGnssMeasurementsSnapshot(GnssCallbackSnapshot snapshot) {
        enqueue(() -> delegate.onGnssMeasurementsSnapshot(snapshot));
    }
    @Override
    public void onGnssNavigationSnapshot(GnssCallbackSnapshot snapshot) {
        enqueue(() -> delegate.onGnssNavigationSnapshot(snapshot));
    }
    @Override
    public void onGnssMeasurementsReceived(GnssMeasurementsEvent event) {
        onGnssMeasurementsSnapshot(GnssCallbackSnapshot.measurements(event));
    }

    @Override
    public void onGnssMeasurementsStatusChanged(int status) {
        enqueue(() -> delegate.onGnssMeasurementsStatusChanged(status));
    }

    @Override
    public void onGnssNavigationMessageReceived(GnssNavigationMessage message) {
        onGnssNavigationSnapshot(GnssCallbackSnapshot.navigation(message));
    }

    @Override
    public void onGnssNavigationMessageStatusChanged(int status) {
        enqueue(() -> delegate.onGnssNavigationMessageStatusChanged(status));
    }

    @Override
    public void onGnssStatusChanged(GnssStatus status) {
        enqueue(() -> delegate.onGnssStatusChanged(status));
    }

    @Override
    public void onNmeaReceived(long timestampNanos, String nmea) {
        enqueue(() -> delegate.onNmeaReceived(timestampNanos, nmea));
    }

    @Override
    public void onLocationChanged(Location location) {
        Location snapshot = location != null ? new Location(location) : null;
        enqueue(() -> delegate.onLocationChanged(snapshot));
    }

    @Override
    public void onListenerRegistration(String listenerName, boolean success) {
        enqueue(() -> delegate.onListenerRegistration(listenerName, success));
    }

    @Override
    public void onGnssNavigationHardwareCapability(
            @NonNull GnssNavCapabilityHelper.Report report) {
        enqueue(() -> delegate.onGnssNavigationHardwareCapability(report));
    }
}
