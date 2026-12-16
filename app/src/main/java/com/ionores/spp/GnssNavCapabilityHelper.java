package com.ionores.spp;

import android.Manifest;
import android.content.Context;
import android.content.pm.PackageManager;
import android.location.GnssCapabilities;
import android.location.LocationManager;
import android.os.Build;
import android.util.Log;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;
import androidx.core.content.ContextCompat;

import java.io.BufferedWriter;
import java.io.IOException;

/**
 * Evaluates whether the device can receive raw GNSS navigation messages at runtime.
 * <p>
 * On API 31+, Android recommends {@link LocationManager#getGnssCapabilities()}
 * and {@link GnssCapabilities#hasNavigationMessages()}; the navigation-message
 * status callback is not sufficient. GPS, precise location permission, and a
 * foreground application are also required, while actual delivery still depends
 * on the chipset, HAL, and device implementation.
 */
public final class GnssNavCapabilityHelper {

    private static final String TAG = "GnssNavCapability";

        /** Whether the navigation callback was registered successfully by the most recent provider registration. */
    private static volatile boolean lastNavCallbackRegisterSuccess;

    private GnssNavCapabilityHelper() {}

    public static void setLastNavCallbackRegisterSuccess(boolean success) {
        lastNavCallbackRegisterSuccess = success;
    }

    public static final class Report {
        public final int sdkInt;
        /** Whether {@link LocationManager#getGnssCapabilities()} is available on API 31+. */
        public final boolean gnssCapabilitiesQueryAvailable;
        /**
         * System-reported navigation-message support, available only after a successful capabilities query.
         */
        @Nullable public final Boolean hardwareHasNavigationMessages;
        public final boolean gpsProviderEnabled;
        public final boolean fineLocationGranted;
        public final boolean navCallbackRegisterSuccess;
        @Nullable public final String capabilitiesQueryError;

        Report(int sdkInt, boolean gnssCapabilitiesQueryAvailable,
               @Nullable Boolean hardwareHasNavigationMessages,
               boolean gpsProviderEnabled, boolean fineLocationGranted,
               boolean navCallbackRegisterSuccess,
               @Nullable String capabilitiesQueryError) {
            this.sdkInt = sdkInt;
            this.gnssCapabilitiesQueryAvailable = gnssCapabilitiesQueryAvailable;
            this.hardwareHasNavigationMessages = hardwareHasNavigationMessages;
            this.gpsProviderEnabled = gpsProviderEnabled;
            this.fineLocationGranted = fineLocationGranted;
            this.navCallbackRegisterSuccess = navCallbackRegisterSuccess;
            this.capabilitiesQueryError = capabilitiesQueryError;
        }

        /**
         * Returns a concise user-facing capability summary.
         */
        @NonNull
        public String summaryZh() {
            if (!fineLocationGranted) {
                return "Precise location permission is required to evaluate navigation-message capability.";
            }
            if (!gpsProviderEnabled) {
                return "GPS is disabled. Enable location/GPS in system settings to receive navigation messages.";
            }
            if (!gnssCapabilitiesQueryAvailable) {
                return "Android versions below API 31 cannot query GnssCapabilities.hasNavigationMessages(). "
                        + "If the log never contains Nav records, this device is probably not reporting them.";
            }
            if (capabilitiesQueryError != null) {
                return "The GNSS capabilities query failed: " + capabilitiesQueryError
                        + ". Check whether Nav records appear in the log.";
            }
            if (hardwareHasNavigationMessages == null) {
                return "GnssCapabilities returned no hasNavigationMessages result. Check whether Nav records appear in the log.";
            }
            if (!hardwareHasNavigationMessages) {
                return "The system reports that this GNSS hardware does not support navigation messages "
                        + "(hasNavigationMessages=false). The application cannot override the chipset/HAL implementation.";
            }
            if (!navCallbackRegisterSuccess) {
                return "The hardware reports navigation-message support, but callback registration failed. Check permissions and system restrictions.";
            }
            return "The hardware reports navigation-message support and the callback is registered. "
                    + "Keep the app in the foreground. PARITY_PASSED does not guarantee that the ROM will deliver Nav frames.";
        }

        /**
         * Writes machine-readable capability information and explanatory comments to the log header.
         */
        public void writeLogHeaderLines(@NonNull BufferedWriter w) throws IOException {
            w.write("# Capability: On API 31+, hardware navigation-message support is determined by GnssCapabilities.hasNavigationMessages()\n");
            w.write("# Capability: GnssNavigationMessage.Callback.onStatusChanged is unreliable on API 31+; PARITY_PASSED alone is insufficient\n");
            w.write("# Capability: GPS_PROVIDER, precise location permission, and foreground execution are required; delivery depends on the chipset/HAL/device\n");
            w.write(String.format(java.util.Locale.US,
                    "Capability,SdkInt,%d\n", sdkInt));
            w.write(String.format(java.util.Locale.US,
                    "Capability,GnssCapabilitiesQueryAvailable,%s\n", gnssCapabilitiesQueryAvailable));
            if (hardwareHasNavigationMessages != null) {
                w.write(String.format(java.util.Locale.US,
                        "Capability,HardwareHasNavigationMessages,%s\n", hardwareHasNavigationMessages));
            } else {
                w.write("Capability,HardwareHasNavigationMessages,unknown\n");
            }
            w.write(String.format(java.util.Locale.US,
                    "Capability,GpsProviderEnabled,%s\n", gpsProviderEnabled));
            w.write(String.format(java.util.Locale.US,
                    "Capability,AccessFineLocationGranted,%s\n", fineLocationGranted));
            w.write(String.format(java.util.Locale.US,
                    "Capability,NavCallbackRegistered,%s\n", navCallbackRegisterSuccess));
            if (capabilitiesQueryError != null) {
                w.write("Capability,CapabilitiesQueryError," + escapeCsv(capabilitiesQueryError) + "\n");
            }
            w.write("Capability,SummaryZh," + escapeCsv(summaryZh()) + "\n");
            w.flush();
        }

        @NonNull
        private static String escapeCsv(@NonNull String s) {
            String x = s.replace("\r\n", " ").replace("\n", " ").replace("\r", " ");
            if (x.contains(",") || x.contains("\"")) {
                return "\"" + x.replace("\"", "\"\"") + "\"";
            }
            return x;
        }
    }

    /**
     * Builds a device navigation-message capability report from permission,
     * GPS state, system capability flags, and the latest callback-registration result.
     */
    @NonNull
    public static Report build(@NonNull Context context, @Nullable LocationManager locationManager) {
        Context app = context.getApplicationContext();
        LocationManager lm = locationManager != null
                ? locationManager
                : (LocationManager) app.getSystemService(Context.LOCATION_SERVICE);

        boolean fine = ContextCompat.checkSelfPermission(app, Manifest.permission.ACCESS_FINE_LOCATION)
                == PackageManager.PERMISSION_GRANTED;
        boolean gpsOn = lm != null && lm.isProviderEnabled(LocationManager.GPS_PROVIDER);

        boolean queryAvail = Build.VERSION.SDK_INT >= Build.VERSION_CODES.S;
        Boolean hardwareNav = null;
        String queryErr = null;

        if (lm != null && queryAvail) {
            try {
                GnssCapabilities caps = lm.getGnssCapabilities();
                hardwareNav = caps.hasNavigationMessages();
            } catch (Throwable t) {
                queryErr = t.getMessage() != null ? t.getMessage() : t.getClass().getSimpleName();
                Log.w(TAG, "getGnssCapabilities failed", t);
            }
        }

        return new Report(
                Build.VERSION.SDK_INT,
                queryAvail,
                hardwareNav,
                gpsOn,
                fine,
                lastNavCallbackRegisterSuccess,
                queryErr
        );
    }
}
