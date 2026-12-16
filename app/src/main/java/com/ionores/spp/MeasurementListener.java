package com.ionores.spp;

import android.location.GnssMeasurementsEvent;
import android.location.GnssNavigationMessage;
import android.location.GnssStatus;
import android.location.Location;

import androidx.annotation.NonNull;

/**
 * GNSS data listener used to distribute one data source to multiple consumers.
 * It includes raw measurements, navigation messages, NMEA,
 * and GnssStatus for complete collection and reproducible research.
 */
public interface MeasurementListener {

    default void onGnssMeasurementsSnapshot(GnssCallbackSnapshot snapshot) {
        onGnssMeasurementsReceived(snapshot.measurementsEvent());
    }
    default void onGnssNavigationSnapshot(GnssCallbackSnapshot snapshot) {
        onGnssNavigationMessageReceived(snapshot.navigationMessage());
    }
    void onGnssMeasurementsReceived(GnssMeasurementsEvent event);
    void onGnssMeasurementsStatusChanged(int status);

    /** Navigation messages, including ephemerides. */
    void onGnssNavigationMessageReceived(GnssNavigationMessage message);
    void onGnssNavigationMessageStatusChanged(int status);

    /** Visible-satellite status, including C/N0, elevation, and azimuth. */
    void onGnssStatusChanged(GnssStatus status);

    /** NMEA sentence with a timestamp such as SystemClock.elapsedRealtimeNanos(). */
    void onNmeaReceived(long timestampNanos, String nmea);

    default void onLocationChanged(Location location) {}

    void onListenerRegistration(String listenerName, boolean success);

    /**
     * Runtime conclusion about device navigation-message support and reporting,
     * based on API 31+ capabilities, permission/GPS state, and callback registration.
     */
    default void onGnssNavigationHardwareCapability(@NonNull GnssNavCapabilityHelper.Report report) {}
}
