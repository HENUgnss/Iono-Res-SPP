package com.ionores.spp;

import android.annotation.SuppressLint;
import android.content.Context;
import android.location.GnssMeasurementsEvent;
import android.location.GnssMeasurementRequest;
import android.location.GnssNavigationMessage;
import android.location.GnssStatus;
import android.location.Location;
import android.location.LocationManager;
import android.location.OnNmeaMessageListener;
import android.os.Build;
import android.os.Handler;
import android.os.HandlerThread;
import android.util.Log;

import androidx.annotation.NonNull;
import androidx.annotation.RequiresApi;

import java.lang.reflect.Method;
import java.util.List;
import java.util.concurrent.Executor;
import java.util.concurrent.CopyOnWriteArrayList;

/**
 * Single GNSS data source that registers measurements, navigation messages,
 * GnssStatus, and NMEA callbacks and distributes them to multiple listeners.
 * Registers separate callbacks for raw measurements and navigation messages.
 */
@RequiresApi(Build.VERSION_CODES.N)
public class GnssMeasurementProvider {

    public static final String TAG = "GnssMeasurementProvider";

    private final Context appContext;
    private final LocationManager locationManager;
    private final HandlerThread callbackThread;
    private final Handler handler;
    private final List<MeasurementListener> listeners = new CopyOnWriteArrayList<>();

    private GnssMeasurementsEvent.Callback measurementsCallback;
    private GnssNavigationMessage.Callback navigationCallback;
    private GnssStatus.Callback gnssStatusCallback;
    private OnNmeaMessageListener nmeaListener;
    private android.location.LocationListener locationListener;
    private volatile boolean registered;
    private volatile boolean measurementsRegistered;
    private volatile boolean navigationRegistered;
    private volatile boolean statusRegistered;
    private volatile boolean nmeaRegistered;
    private volatile boolean locationRegistered;
    private volatile boolean fullTrackingRequested;

    public GnssMeasurementProvider(@NonNull Context context) {
        Context app = context.getApplicationContext();
        this.appContext = app;
        this.locationManager = (LocationManager) app.getSystemService(Context.LOCATION_SERVICE);
        this.callbackThread = new HandlerThread("IonoSpp-GnssCallbacks");
        this.callbackThread.start();
        this.handler = new Handler(callbackThread.getLooper());
    }

    public void addListener(@NonNull MeasurementListener listener) {
        if (!listeners.contains(listener)) {
            listeners.add(listener);
        }
    }

    public void removeListener(@NonNull MeasurementListener listener) {
        listeners.remove(listener);
    }

    @SuppressLint("MissingPermission")
    public boolean register() {
        if (registered) {
            return true;
        }

        measurementsCallback = new GnssMeasurementsEvent.Callback() {
            @Override
            public void onGnssMeasurementsReceived(@NonNull GnssMeasurementsEvent event) {
                GnssCallbackSnapshot snapshot=GnssCallbackSnapshot.measurements(event);
                for (MeasurementListener l : listeners) {
                    try {
                        l.onGnssMeasurementsSnapshot(snapshot);
                    } catch (Throwable t) {
                        Log.e(TAG, "listener onGnssMeasurementsReceived", t);
                    }
                }
            }

            @Override
            public void onStatusChanged(int status) {
                for (MeasurementListener l : listeners) {
                    try {
                        l.onGnssMeasurementsStatusChanged(status);
                    } catch (Throwable t) {
                        Log.e(TAG, "listener onGnssMeasurementsStatusChanged", t);
                    }
                }
            }
        };

        navigationCallback = new GnssNavigationMessage.Callback() {
            @Override
            public void onGnssNavigationMessageReceived(GnssNavigationMessage message) {
                GnssCallbackSnapshot snapshot=GnssCallbackSnapshot.navigation(message);
                for (MeasurementListener l : listeners) {
                    try {
                        l.onGnssNavigationSnapshot(snapshot);
                    } catch (Throwable t) {
                        Log.e(TAG, "listener onGnssNavigationMessageReceived", t);
                    }
                }
            }

            @Override
            public void onStatusChanged(int status) {
                for (MeasurementListener l : listeners) {
                    try {
                        l.onGnssNavigationMessageStatusChanged(status);
                    } catch (Throwable t) {
                        Log.e(TAG, "listener onGnssNavigationMessageStatusChanged", t);
                    }
                }
            }
        };

        gnssStatusCallback = new GnssStatus.Callback() {
            @Override
            public void onSatelliteStatusChanged(GnssStatus status) {
                for (MeasurementListener l : listeners) {
                    try {
                        l.onGnssStatusChanged(status);
                    } catch (Throwable t) {
                        Log.e(TAG, "listener onGnssStatusChanged", t);
                    }
                }
            }
        };

        nmeaListener = (nmea, timestamp) -> {
            for (MeasurementListener l : listeners) {
                try {
                    l.onNmeaReceived(timestamp, nmea);
                } catch (Throwable t) {
                    Log.e(TAG, "listener onNmeaReceived", t);
                }
            }
        };

        locationListener = new android.location.LocationListener() {
            @Override
            public void onLocationChanged(@NonNull Location location) {
                for (MeasurementListener l : listeners) {
                    try {
                        l.onLocationChanged(location);
                    } catch (Throwable t) {
                        Log.e(TAG, "listener onLocationChanged", t);
                    }
                }
            }
        };

        try {
            boolean okMeasurements;
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S && fullTrackingRequested) {
                GnssMeasurementRequest request = new GnssMeasurementRequest.Builder()
                        .setFullTracking(true)
                        .build();
                Executor executor = command -> handler.post(command);
                okMeasurements = locationManager.registerGnssMeasurementsCallback(
                        request, executor, measurementsCallback);
            } else {
                okMeasurements = locationManager.registerGnssMeasurementsCallback(
                        measurementsCallback, handler);
            }

            boolean okNav = registerNavigationCallbackCompat(navigationCallback);
            boolean okStatus = registerGnssStatusCallbackCompat(gnssStatusCallback);
            boolean okNmea = locationManager.addNmeaListener(nmeaListener, handler);
            boolean okLocation = registerLocationUpdatesCompat(locationListener);

            GnssNavCapabilityHelper.setLastNavCallbackRegisterSuccess(okNav);

            measurementsRegistered = okMeasurements;
            navigationRegistered = okNav;
            statusRegistered = okStatus;
            nmeaRegistered = okNmea;
            locationRegistered = okLocation;
            registered = okMeasurements || okNav || okStatus || okNmea || okLocation;
            Log.i(TAG, "register result: measurements=" + okMeasurements
                    + ", nav=" + okNav
                    + ", status=" + okStatus
                    + ", nmea=" + okNmea
                    + ", location=" + okLocation);
            for (MeasurementListener l : listeners) {
                l.onListenerRegistration("GnssMeasurements", okMeasurements);
                l.onListenerRegistration("GnssNavigationMessage", okNav);
                l.onListenerRegistration("GnssStatus", okStatus);
                l.onListenerRegistration("Nmea", okNmea);
                l.onListenerRegistration("Location", okLocation);
            }
            GnssNavCapabilityHelper.Report capReport = GnssNavCapabilityHelper.build(appContext, locationManager);
            Log.i(TAG, "nav message capability: " + capReport.summaryZh());
            for (MeasurementListener l : listeners) {
                try {
                    l.onGnssNavigationHardwareCapability(capReport);
                } catch (Throwable t) {
                    Log.e(TAG, "listener onGnssNavigationHardwareCapability", t);
                }
            }
            return okMeasurements || okNav;
        } catch (SecurityException e) {
            Log.e(TAG, "register: permission", e);
            GnssNavCapabilityHelper.setLastNavCallbackRegisterSuccess(false);
            for (MeasurementListener l : listeners) {
                l.onListenerRegistration("GnssMeasurements", false);
                l.onListenerRegistration("GnssNavigationMessage", false);
                l.onListenerRegistration("GnssStatus", false);
                l.onListenerRegistration("Nmea", false);
                l.onListenerRegistration("Location", false);
            }
            return false;
        }
    }

    public void unregister() {
        if (!registered && measurementsCallback == null && navigationCallback == null
                && gnssStatusCallback == null && nmeaListener == null) {
            return;
        }
        if (measurementsCallback != null) {
            try {
                locationManager.unregisterGnssMeasurementsCallback(measurementsCallback);
            } catch (Throwable e) {
                Log.e(TAG, "unregister measurements", e);
            }
        }
        if (navigationCallback != null) {
            try {
                locationManager.unregisterGnssNavigationMessageCallback(navigationCallback);
            } catch (Throwable e) {
                Log.e(TAG, "unregister navigation", e);
            }
        }
        if (gnssStatusCallback != null) {
            try {
                locationManager.unregisterGnssStatusCallback(gnssStatusCallback);
            } catch (Throwable e) {
                Log.e(TAG, "unregister status", e);
            }
        }
        if (nmeaListener != null) {
            try {
                locationManager.removeNmeaListener(nmeaListener);
            } catch (Throwable e) {
                Log.e(TAG, "unregister NMEA", e);
            }
        }
        if (locationListener != null) {
            try {
                locationManager.removeUpdates(locationListener);
            } catch (Throwable e) {
                Log.e(TAG, "unregister location", e);
            }
        }
        GnssNavCapabilityHelper.setLastNavCallbackRegisterSuccess(false);
        registered = false;
        measurementsRegistered = false;
        navigationRegistered = false;
        statusRegistered = false;
        nmeaRegistered = false;
        locationRegistered = false;
        measurementsCallback = null;
        navigationCallback = null;
        gnssStatusCallback = null;
        nmeaListener = null;
        locationListener = null;
    }

    public boolean isRegistered() {
        return registered;
    }

    public boolean isMeasurementsRegistered() {
        return measurementsRegistered;
    }

    public boolean isNavigationRegistered() {
        return navigationRegistered;
    }

    public boolean isStatusRegistered() {
        return statusRegistered;
    }

    public boolean isNmeaRegistered() {
        return nmeaRegistered;
    }

    public boolean isLocationRegistered() {
        return locationRegistered;
    }

    /** Changes the request mode and re-registers on the next capture demand. */
    public synchronized void setFullTrackingRequested(boolean requested) {
        boolean supportedRequest = requested && Build.VERSION.SDK_INT >= Build.VERSION_CODES.S;
        if (fullTrackingRequested == supportedRequest) return;
        fullTrackingRequested = supportedRequest;
        if (registered) unregister();
    }

    public boolean isFullTrackingRequested() {
        return fullTrackingRequested;
    }

    public void release() {
        unregister();
        callbackThread.quitSafely();
    }

    @SuppressLint("MissingPermission")
    private boolean registerNavigationCallbackCompat(@NonNull GnssNavigationMessage.Callback callback) {
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
            try {
                Method m = LocationManager.class.getMethod(
                        "registerGnssNavigationMessageCallback",
                        Executor.class,
                        GnssNavigationMessage.Callback.class
                );
                Executor executor = command -> handler.post(command);
                return Boolean.TRUE.equals(m.invoke(locationManager, executor, callback));
            } catch (Throwable t) {
                Log.w(TAG, "register nav via Executor failed, fallback legacy", t);
            }
        }
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.N) {
            try {
                Method m = LocationManager.class.getMethod(
                        "registerGnssNavigationMessageCallback",
                        GnssNavigationMessage.Callback.class,
                        Handler.class
                );
                return Boolean.TRUE.equals(m.invoke(locationManager, callback, handler));
            } catch (Throwable t) {
                Log.w(TAG, "register nav via Handler failed, fallback legacy", t);
            }
        }
        return locationManager.registerGnssNavigationMessageCallback(callback);
    }

    @SuppressLint("MissingPermission")
    private boolean registerGnssStatusCallbackCompat(@NonNull GnssStatus.Callback callback) {
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
            try {
                Method m = LocationManager.class.getMethod(
                        "registerGnssStatusCallback",
                        Executor.class,
                        GnssStatus.Callback.class
                );
                Executor executor = command -> handler.post(command);
                return Boolean.TRUE.equals(m.invoke(locationManager, executor, callback));
            } catch (Throwable t) {
                Log.w(TAG, "register status via Executor failed, fallback legacy", t);
            }
        }
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.N) {
            try {
                Method m = LocationManager.class.getMethod(
                        "registerGnssStatusCallback",
                        GnssStatus.Callback.class,
                        Handler.class
                );
                return Boolean.TRUE.equals(m.invoke(locationManager, callback, handler));
            } catch (Throwable t) {
                Log.w(TAG, "register status via Handler failed, fallback legacy", t);
            }
        }
        return locationManager.registerGnssStatusCallback(callback);
    }

    @SuppressLint("MissingPermission")
    private boolean registerLocationUpdatesCompat(@NonNull android.location.LocationListener listener) {
        boolean ok = false;
        try {
            if (locationManager.isProviderEnabled(LocationManager.GPS_PROVIDER)) {
                locationManager.requestLocationUpdates(
                        LocationManager.GPS_PROVIDER, 1000L, 0.0f, listener, handler.getLooper());
                ok = true;
            }
        } catch (Throwable t) {
            Log.w(TAG, "register GPS location updates failed", t);
        }
        try {
            if (locationManager.isProviderEnabled(LocationManager.NETWORK_PROVIDER)) {
                locationManager.requestLocationUpdates(
                        LocationManager.NETWORK_PROVIDER, 60000L, 0.0f, listener, handler.getLooper());
                ok = true;
            }
        } catch (Throwable t) {
            Log.w(TAG, "register network location updates failed", t);
        }
        return ok;
    }
}
