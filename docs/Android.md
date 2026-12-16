# Build and use IonoRes-Spp for Android

The app uses Android GNSS callbacks to collect measurements and navigation messages. A phone must expose raw GNSS measurements and the required navigation messages for the selected constellations. Signal and message availability varies by handset and session.

## Build

Use JDK 17 or a compatible Android Studio JBR. Install Android SDK Platform 34, Build Tools 36.0.0, NDK 28.2.13676358, CMake 3.22.1 and Android SDK Platform-Tools. Open the repository root in Android Studio or let Gradle locate the SDK via `ANDROID_HOME` or a local `local.properties` file. The included wrapper uses Gradle 9.4.1 and resolves the Android Gradle Plugin and dependencies on first use.

Run the wrapper from the repository root on Windows.

```powershell
.\gradlew.bat :app:assembleDebug
```

On Linux or WSL, use `sh ./gradlew :app:assembleDebug`. Gradle writes the debug package to `app/build/outputs/apk/debug/app-debug.apk`. Install it on an authorized device with `adb install -r app/build/outputs/apk/debug/app-debug.apk`.

The package ID is `com.ionores.spp`. Use `:app:assembleRelease` to build the unsigned release APK at `app/build/outputs/apk/release/app-release-unsigned.apk`. Sign it with your release key before distributing it.

The English signed APK is included under `apk/`; see [the certificate and hash record](RELEASE_NOTES.md). The release uses the current post-processing DCB policy. Host SDK settings and private signing credentials are not distributed.

## Collect and replay

1. On the phone, allow precise location and start realtime processing. Set the ionospheric strategy and enable raw log and RINEX recording as needed. When using NTRIP, enter the caster settings with your own account.
2. Stop collection before exporting. Keep the original OBS and its same-name `.if12meta` file together with the NAV and the products used for the selected strategies. The companion file includes hashes that bind it to the exact OBS bytes.
3. In the Android post-processing view, use the individual OBS and NAV pickers for phone recordings with nonstandard filenames. Import a reference file or enter station coordinates for error evaluation. For desktop processing, use `log-to-rinex` on the text log or `replay-rinex` on the exported RINEX files.

## Precise ROTI

In **Strategy comparison**, select GPS-only IF12 SPP with a 15° elevation mask. Use **Import precise ROTI configuration** to load a JSON file with schema `ionospp-roti-precise-v1` and the matching station, receiver and cycle-slip method. A precise run exports `roti_precise_configuration.native` together with the frozen SP3, CLK and ANTEX products.

For observations that need an external civil-code bias, set **External DCB** to **Selected file set only** and select the matching CODE file in the post-processing inputs. For HKKT DOY 074 in March 2001, select `P1C10103.DCB` for the C1/P2 combination. The manifest records the DCB files actually loaded, in order, with their SHA-256 hashes. Use **Disabled** when the observations can be corrected without external DCB. Automatic search is unavailable with a precise ROTI configuration. Precise ROTI weighting stops with a satellite-specific message if a range equation would use the missing-DCB fallback.

The [IonoRes-Spp Toolbox manual](../toolbox/README.md#precise-roti-batch) describes how to use that configuration with `--roti-config`. It also covers the reference coordinate formats and CSV and SVG outputs.

## English distribution

The application source translates metadata-verification failures to English. `androidResources.localeFilters` in `app/build.gradle` retains English/default resource locales, following the [Android Gradle resource-locale API](https://developer.android.com/reference/tools/gradle-api/9.2/com/android/build/api/dsl/ApplicationAndroidResources#localeFilters()). The included APK was rebuilt and signed with the original publisher certificate; use the current hash in `apk/SIGNING_INFO.json`. Operating-system permission dialogs follow the device's system language.
