package com.ionores.spp;

import androidx.annotation.NonNull;

import java.util.EnumSet;

/**
 * Thread-safe ownership model for the shared GNSS callback registration.
 *
 * A consumer may release only its own demand; capture stops only after every demand is gone.
 */
public final class CaptureDemandController {
    public enum Demand {
        REALTIME_SPP,
        FILE_LOG,
        LOG_PREVIEW
    }

    private final EnumSet<Demand> active = EnumSet.noneOf(Demand.class);

    public synchronized void set(@NonNull Demand demand, boolean required) {
        if (required) active.add(demand);
        else active.remove(demand);
    }

    public synchronized boolean contains(@NonNull Demand demand) {
        return active.contains(demand);
    }

    public synchronized boolean isCaptureRequested() {
        return !active.isEmpty();
    }

    public synchronized void clear() {
        active.clear();
    }

    @NonNull
    public synchronized EnumSet<Demand> snapshot() {
        return active.isEmpty()
                ? EnumSet.noneOf(Demand.class)
                : EnumSet.copyOf(active);
    }
}
