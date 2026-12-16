package com.ionores.spp;

import android.content.Context;
import android.location.GnssClock;
import android.location.GnssMeasurement;
import android.location.GnssMeasurementsEvent;
import android.location.GnssNavigationMessage;
import android.location.GnssStatus;
import android.location.Location;
import android.os.Build;
import android.os.Environment;
import android.os.SystemClock;
import android.util.Log;
import android.widget.Toast;

import androidx.annotation.NonNull;
import androidx.annotation.RequiresApi;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.lang.reflect.Method;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.concurrent.atomic.AtomicLong;

/**
 * Writes complete raw GNSS observations for reproducible research and post-processing.
 * The log contains Raw, Nav, NMEA, and Status records.
 */
@RequiresApi(Build.VERSION_CODES.N)
public class RawMeasurementFileLogger implements MeasurementListener {

    private static final String TAG = "RawMeasurementFileLogger";
    private static final String FILE_PREFIX = "gnss_log";
    private static final String COMMENT = "# ";

    private final Context context;
    private final Object fileLock = new Object();
    private BufferedWriter fileWriter;
    private File currentFile;
    private final java.util.Set<String> seenSignals=new java.util.HashSet<>();
    /** Number of navigation messages written during this session for comparison with hasNavigationMessages. */
    private final AtomicLong sessionNavMessageCount = new AtomicLong(0);
    private final AtomicLong sessionRawEventCount = new AtomicLong(0);
    private final AtomicLong sessionRawMeasurementCount = new AtomicLong(0);
    private final AtomicLong sessionSppAttemptCount = new AtomicLong(0);
    private final AtomicLong sessionSppSuccessCount = new AtomicLong(0);
    private final AtomicLong sessionSppFailureCount = new AtomicLong(0);

    public RawMeasurementFileLogger(@NonNull Context context) {
        this.context = context.getApplicationContext();
    }

    /**
     * Starts a new recording session and writes the header to a timestamped file.
     */
    public boolean startNewLog() {
        synchronized (fileLock) {
            File baseDir;
            if (Environment.MEDIA_MOUNTED.equals(Environment.getExternalStorageState())) {
                baseDir = new File(context.getExternalFilesDir(null), FILE_PREFIX);
                if (!baseDir.exists() && !baseDir.mkdirs()) {
            logError("Unable to create directory: " + baseDir.getAbsolutePath());
                    return false;
                }
            } else {
            logError("External storage is not writable");
                return false;
            }

            SimpleDateFormat fmt = new SimpleDateFormat("yyyy_MM_dd_HH_mm_ss", Locale.US);
            String fileName = FILE_PREFIX + "_" + fmt.format(new Date()) + ".txt";
            File file = new File(baseDir, fileName);
            try {
                fileWriter = new BufferedWriter(new FileWriter(file));
                currentFile = file;
            } catch (IOException e) {
            logException("Unable to create file: " + file.getAbsolutePath(), e);
                return false;
            }

            try {
                fileWriter.write(COMMENT + "\n");
                fileWriter.write(COMMENT + "Header Description:\n");
                fileWriter.write(COMMENT + "\n");
                fileWriter.write(COMMENT + "LogFormatVersion: 2; blank optional values mean absent; ranges are uncorrected for Full ISB\n");
                String profile=GnssRawMeasurementHelper.biasDeviceProfile(context);
                fileWriter.write(COMMENT+"BiasDeviceProfile: "+profile+"\n");
                try {
                    IonoSppNative biasNative=new IonoSppNative();
                    fileWriter.write(COMMENT+"BiasProfileId: "+biasNative.receiverBiasProfileId(profile)+"\n");
                    fileWriter.write(COMMENT+"RealtimeBiasPolicy: broadcast or device Full ISB; external calibration disabled\n");
                } catch (LinkageError unavailable) {
                    fileWriter.write(COMMENT+"BiasProfileId: unknown; native bias metadata unavailable\n");
                }
                fileWriter.write(COMMENT + "NavMeta,Sequence,UnixTimeMillis,ElapsedRealtimeNanos,SdkInt\n");
                fileWriter.write(COMMENT + "SignalSupport,ConstellationType,Svid,CarrierFrequencyHz,RawCodeType,RinexCode,Level (candidate is not proof of usable Nav/bias)\n");
                fileWriter.write(COMMENT + "Version: IonoRes-Spp Platform: "
                        + Build.VERSION.RELEASE + " Manufacturer: " + Build.MANUFACTURER
                        + " Model: " + Build.MODEL + "\n");
                fileWriter.write(COMMENT + "\n");
                fileWriter.write(COMMENT + "Raw,utcTimeMillis,TimeNanos,LeapSecond,TimeUncertaintyNanos,FullBiasNanos,BiasNanos,BiasUncertaintyNanos,DriftNanosPerSecond,DriftUncertaintyNanosPerSecond,HardwareClockDiscontinuityCount,Svid,TimeOffsetNanos,State,ReceivedSvTimeNanos,ReceivedSvTimeUncertaintyNanos,Cn0DbHz,PseudorangeRateMetersPerSecond,PseudorangeRateUncertaintyMetersPerSecond,AccumulatedDeltaRangeState,AccumulatedDeltaRangeMeters,AccumulatedDeltaRangeUncertaintyMeters,CarrierFrequencyHz,CarrierCycles,CarrierPhase,CarrierPhaseUncertainty,MultipathIndicator,SnrInDb,ConstellationType,AgcDb,BasebandCn0DbHz,FullInterSignalBiasNanos,FullInterSignalBiasUncertaintyNanos,SatelliteInterSignalBiasNanos,SatelliteInterSignalBiasUncertaintyNanos,CodeType,ChipsetElapsedRealtimeNanos,IsFullTracking,SvPositionEcefXMeters,SvPositionEcefYMeters,SvPositionEcefZMeters,SvVelocityEcefXMetersPerSecond,SvVelocityEcefYMetersPerSecond,SvVelocityEcefZMetersPerSecond,SvClockBiasMeters,SvClockDriftMetersPerSecond,KlobucharAlpha0,KlobucharAlpha1,KlobucharAlpha2,KlobucharAlpha3,KlobucharBeta0,KlobucharBeta1,KlobucharBeta2,KlobucharBeta3,IsbReferenceConstellationType,IsbReferenceCarrierFrequencyHz,IsbReferenceCodeType\n");
                fileWriter.write(COMMENT + "\n");
                fileWriter.write(COMMENT + "Fix,Provider,LatitudeDegrees,LongitudeDegrees,AltitudeMeters,SpeedMps,AccuracyMeters,BearingDegrees,UnixTimeMillis,SpeedAccuracyMps,BearingAccuracyDegrees,elapsedRealtimeNanos,VerticalAccuracyMeters,MockLocation,NumberOfUsedSignals,VerticalSpeedAccuracyMps,SolutionType,ExtraKeyValuePairs\n");
                fileWriter.write(COMMENT + "\n");
                fileWriter.write(COMMENT + "Nav,Svid,Type,Status,MessageId,Sub-messageId,Data(Bytes)\n");
                fileWriter.write(COMMENT + "\n");
                fileWriter.write(COMMENT + "Status,UnixTimeMillis,SignalCount,SignalIndex,ConstellationType,Svid,CarrierFrequencyHz,Cn0DbHz,AzimuthDegrees,ElevationDegrees,UsedInFix,HasAlmanacData,HasEphemerisData,BasebandCn0DbHz\n");
                fileWriter.write(COMMENT + "\n");
                fileWriter.write(COMMENT + "NMEA,NmeaString,TimestampNanos\n");
                fileWriter.write(COMMENT + "\n");
                fileWriter.write(COMMENT + "NavWriteMeta,SessionNavSequence,WriteUtcMillis,WriteElapsedNanos,IngressSequence,PayloadSha256\n");
                fileWriter.write(COMMENT + "RawIngress,IngressSequence,IngressUtcMillis,IngressElapsedNanos,ParcelableSha256\n");
                fileWriter.write(COMMENT + "SppResult,utcTimeMillis,State,NativeOk,Success,Nsat,LatitudeDegrees,LongitudeDegrees,HeightMeters,ElapsedMillis,UsedGps,UsedGlo,UsedGal,UsedBds,UsedQzs,NoEphGps,NoEphGlo,NoEphGal,NoEphBds,NoEphQzs,IflcPlanValid,IflcRejectNoPair,IflcRejectNoEph,IflcRejectClockRef,IflcRejectMissingBias,IflcRejectSignalHealth,IflcRejectVariance,IflcGalFnav,IflcGalInav,IflcBdsModern,IflcBdsLegacy,IflcBdsB1cB2a,IflcBdsB1iB2a,IflcBdsB1iB3i,IflcBdsB1iB2i,IflcBdsLegacyFallback,IfSfClassification,IfSfSuspect,IfSeedRetry,IfSfDeltaM,IfSfHorizontalM,IfSfVerticalM,IfSfLimitM,Model,NavSummary,Error,Diagnostic\n");
                fileWriter.write(COMMENT + "SessionDetail,Name,Value\n");
                fileWriter.write(COMMENT + "\n");
                fileWriter.write(COMMENT + "NavStatus,Status\n");
                fileWriter.write(COMMENT + "Registration,Listener,Result\n");
                fileWriter.write(COMMENT + "Capability,... (see GnssNavCapabilityHelper)\n");
                fileWriter.write(COMMENT + "SessionSummary,NavMessagesReceived,count (written when recording stops)\n");
                fileWriter.write(COMMENT + "\n");
                sessionNavMessageCount.set(0);
                seenSignals.clear();
                sessionRawEventCount.set(0);
                sessionRawMeasurementCount.set(0);
                sessionSppAttemptCount.set(0);
                sessionSppSuccessCount.set(0);
                sessionSppFailureCount.set(0);
                GnssNavCapabilityHelper.Report cap = GnssNavCapabilityHelper.build(context, null);
                cap.writeLogHeaderLines(fileWriter);
                fileWriter.write(COMMENT + "\n");
                fileWriter.flush();
            } catch (IOException e) {
                logException("Failed to write log header", e);
                closeWriter();
                return false;
            }
            return true;
        }
    }

    /**
     * Stops recording and closes the file.
     */
    public void stopLog() {
        synchronized (fileLock) {
            if (fileWriter != null) {
                try {
                    long n = sessionNavMessageCount.get();
                    fileWriter.write(String.format(Locale.US, "SessionSummary,RawEvents,%d",
                            sessionRawEventCount.get()));
                    fileWriter.newLine();
                    fileWriter.write(String.format(Locale.US, "SessionSummary,RawMeasurements,%d",
                            sessionRawMeasurementCount.get()));
                    fileWriter.newLine();
                    fileWriter.write(String.format(Locale.US, "SessionSummary,NavMessagesReceived,%d", n));
                    fileWriter.newLine();
                    fileWriter.write(String.format(Locale.US, "SessionSummary,SppAttempts,%d",
                            sessionSppAttemptCount.get()));
                    fileWriter.newLine();
                    fileWriter.write(String.format(Locale.US, "SessionSummary,SppSuccess,%d",
                            sessionSppSuccessCount.get()));
                    fileWriter.newLine();
                    fileWriter.write(String.format(Locale.US, "SessionSummary,SppFailure,%d",
                            sessionSppFailureCount.get()));
                    fileWriter.newLine();
                    fileWriter.flush();
                } catch (IOException e) {
                    Log.e(TAG, "write session summary", e);
                }
            }
            closeWriter();
            currentFile = null;
        }
    }

    public boolean isLogging() {
        synchronized (fileLock) {
            return fileWriter != null;
        }
    }

    public String getCurrentFilePath() {
        synchronized (fileLock) {
            return currentFile != null ? currentFile.getAbsolutePath() : null;
        }
    }

    /** Adds a diagnostic comment without changing the observation record layout. */
    public void writeComment(@NonNull String text) {
        synchronized (fileLock) {
            if (fileWriter == null) return;
            try {
                fileWriter.write(COMMENT + text.replace('\r', ' ').replace('\n', ' '));
                fileWriter.newLine();
                fileWriter.flush();
            } catch (IOException e) {
                logException("write diagnostic comment", e);
            }
        }
    }

    public void writeSessionDetail(@NonNull String name, @NonNull String value) {
        synchronized (fileLock) {
            if (fileWriter == null) return;
            try {
                fileWriter.write(BuildConfig.CPP_CORE
                        ? "SessionDetail," + ResearchText.csvRow(new String[]{name, value}, new boolean[]{true, true})
                        : "SessionDetail," + csv(name) + "," + csv(value));
                fileWriter.newLine();
                fileWriter.flush();
            } catch (IOException e) {
                logException("write session detail", e);
            }
        }
    }

    public void writeSppResult(@NonNull RealtimeSppEngine.ResultEvent event) {
        if (event.state == RealtimeSppEngine.State.COMPLETED) {
            return;
        }
        synchronized (fileLock) {
            if (fileWriter == null) return;
            SppResult result = event.result;
            boolean success = BuildConfig.CPP_CORE
                    ? (ResearchText.resultFlags(event.nativeOk, result) & ResearchText.NUMERICAL_SUCCESS) != 0
                    : event.nativeOk != 0 && result != null && result.isSuccess();
            sessionSppAttemptCount.incrementAndGet();
            if (success) sessionSppSuccessCount.incrementAndGet();
            else sessionSppFailureCount.incrementAndGet();
            try {
                if (BuildConfig.CPP_CORE) {
                    fileWriter.write(ResearchText.rawSppResult(System.currentTimeMillis(),
                            event.state == null ? "" : event.state.name(), event.nativeOk,
                            success, result, event.elapsedMs, event.navSummary, event.message));
                } else {
                fileWriter.write(String.format(Locale.US,
                        "SppResult,%d,%s,%d,%d,%d,%.10f,%.10f,%.4f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%s,%s,%s,%s",
                        System.currentTimeMillis(),
                        event.state != null ? event.state.name() : "",
                        event.nativeOk,
                        success ? 1 : 0,
                        result != null ? result.nsat : 0,
                        result != null ? result.lat : 0.0,
                        result != null ? result.lon : 0.0,
                        result != null ? result.height : 0.0,
                        event.elapsedMs,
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
                        result != null ? result.iflcPlanValid : 0,
                        result != null ? result.iflcRejectNoPair : 0,
                        result != null ? result.iflcRejectNoEph : 0,
                        result != null ? result.iflcRejectClockRef : 0,
                        result != null ? result.iflcRejectMissingBias : 0,
                        result != null ? result.iflcRejectSignalHealth : 0,
                        result != null ? result.iflcRejectVariance : 0,
                        result != null ? result.iflcGalFnav : 0,
                        result != null ? result.iflcGalInav : 0,
                        result != null ? result.iflcBdsModern : 0,
                        result != null ? result.iflcBdsLegacy : 0,
                        result != null ? result.iflcBdsB1cB2a : 0,
                        result != null ? result.iflcBdsB1iB2a : 0,
                        result != null ? result.iflcBdsB1iB3i : 0,
                        result != null ? result.iflcBdsB1iB2i : 0,
                        result != null ? result.iflcBdsLegacyFallback : 0,
                        result != null ? result.ifSfClassification : 0,
                        result != null ? result.ifSfSuspect : 0,
                        result != null ? result.ifSeedRetry : 0,
                        result != null ? result.ifSfDeltaM : 0.0,
                        result != null ? result.ifSfHorizontalM : 0.0,
                        result != null ? result.ifSfVerticalM : 0.0,
                        result != null ? result.ifSfDiagnosticLimitM : 0.0,
                        csv(result != null ? result.modelName : ""),
                        csv(event.navSummary),
                        csv(result != null && result.errorMsg != null ? result.errorMsg : event.message),
                        csv(result != null ? result.diagMsg : "")));
                }
                fileWriter.newLine();
                fileWriter.flush();
            } catch (IOException e) {
                logException("write SPP result", e);
            }
        }
    }

    @Override
    public void onGnssMeasurementsReceived(GnssMeasurementsEvent event) {
        onGnssMeasurementsSnapshot(GnssCallbackSnapshot.measurements(event));
    }
    @Override
    public void onGnssMeasurementsSnapshot(GnssCallbackSnapshot snapshot) {
        GnssMeasurementsEvent event=snapshot.measurementsEvent();
        synchronized (fileLock) {
            if (fileWriter == null) return;
            sessionRawEventCount.incrementAndGet();
            sessionRawMeasurementCount.addAndGet(event.getMeasurements().size());
            try {
                fileWriter.write(BuildConfig.CPP_CORE ?
                        ResearchText.rawIngressLine(snapshot.sequence, snapshot.utcMillis,
                                snapshot.elapsedNanos, snapshot.payloadSha256) :
                        "RawIngress,"+snapshot.sequence+","+snapshot.utcMillis+","+snapshot.elapsedNanos+","+snapshot.payloadSha256);
                fileWriter.newLine();
            }
            catch(IOException e){logException("Failed to write raw ingress",e);}
            GnssClock clock = event.getClock();
            for (GnssMeasurement m : event.getMeasurements()) {
                try {
                    writeMeasurementToFile(clock, m, snapshot.utcMillis);
                    writeSignalSupport(m);
                } catch (IOException e) {
                    logException("Failed to write observation", e);
                }
            }
            try {
                fileWriter.flush();
            } catch (IOException e) {
                logException("flush raw epoch failed", e);
            }
        }
    }

    @Override
    public void onGnssMeasurementsStatusChanged(int status) {}

    private void writeSignalSupport(GnssMeasurement m) throws IOException {
        double hz=m.hasCarrierFrequencyHz()?m.getCarrierFrequencyHz():Double.NaN;
        String rawCode=codeType(m);
        if (BuildConfig.CPP_CORE) {
            String row = ResearchText.rawSignalSupportRow(m.getConstellationType(), m.getSvid(), hz,
                    rawCode, IonoSppNative.rawObservationDevice(Build.MANUFACTURER, Build.MODEL), seenSignals);
            if (row != null) {
                fileWriter.write(row);
                fileWriter.newLine();
            }
            return;
        }
        String key=m.getConstellationType()+":"+m.getSvid()+":"+Math.round(hz/10000.)+":"+rawCode;
        if(!seenSignals.add(key))return;
        int[] standard=GnssSignalRegistry.map(m.getConstellationType(),hz,rawCode);
        int[] adapted=GnssRawMeasurementHelper.mapForDevice(m.getConstellationType(),hz,rawCode,Build.MANUFACTURER,Build.MODEL);
        int extension=GnssSignalRegistry.recordingExtension(m.getConstellationType(),hz,rawCode);
        String code=GnssSignalRegistry.observationCode(standard!=null?standard[1]:adapted!=null?adapted[1]:extension);
        String level=standard!=null?"spp_candidate":adapted!=null?"device_compatibility_candidate":
                extension!=0?"record_only":"unknown_record_only";
        fileWriter.write("SignalSupport,"+m.getConstellationType()+","+m.getSvid()+","+
                (Double.isFinite(hz)?Double.toString(hz):"")+","+csv(rawCode)+","+
                code+","+level);
        fileWriter.newLine();
    }

    @Override
    public void onLocationChanged(Location location) {
        synchronized (fileLock) {
            if (fileWriter == null || location == null) return;
            try {
                if (BuildConfig.CPP_CORE) {
                    fileWriter.write(ResearchText.rawCallbackRow("Fix", new Object[]{
                            location.getProvider() == null ? "null" : location.getProvider(),
                            location.getLatitude(), location.getLongitude(),
                            location.hasAltitude() ? location.getAltitude() : null,
                            location.hasSpeed() ? location.getSpeed() : null,
                            location.hasAccuracy() ? location.getAccuracy() : null,
                            location.hasBearing() ? location.getBearing() : null, location.getTime(),
                            hasSpeedAccuracy(location) ? location.getSpeedAccuracyMetersPerSecond() : null,
                            hasBearingAccuracy(location) ? location.getBearingAccuracyDegrees() : null,
                            elapsedRealtimeNanos(location),
                            hasVerticalAccuracy(location) ? location.getVerticalAccuracyMeters() : null,
                            isMock(location) ? 1 : 0, null, null, null, null
                    }));
                } else fileWriter.write(String.format(Locale.US,
                        "Fix,%s,%.10f,%.10f,%s,%s,%s,%s,%d,%s,%s,%s,%s,%s,%s,%s,%s,%s",
                        location.getProvider(),
                        location.getLatitude(),
                        location.getLongitude(),
                        location.hasAltitude() ? String.valueOf(location.getAltitude()) : "",
                        location.hasSpeed() ? String.valueOf(location.getSpeed()) : "",
                        location.hasAccuracy() ? String.valueOf(location.getAccuracy()) : "",
                        location.hasBearing() ? String.valueOf(location.getBearing()) : "",
                        location.getTime(),
                        hasSpeedAccuracy(location) ? String.valueOf(location.getSpeedAccuracyMetersPerSecond()) : "",
                        hasBearingAccuracy(location) ? String.valueOf(location.getBearingAccuracyDegrees()) : "",
                        elapsedRealtimeNanos(location),
                        hasVerticalAccuracy(location) ? String.valueOf(location.getVerticalAccuracyMeters()) : "",
                        isMock(location) ? "1" : "0",
                        "",
                        "",
                        "",
                        ""));
                fileWriter.newLine();
                fileWriter.flush();
            } catch (IOException e) {
                logException("Failed to write Fix record", e);
            }
        }
    }

    @Override
    public void onGnssNavigationMessageReceived(GnssNavigationMessage message) {
        onGnssNavigationSnapshot(GnssCallbackSnapshot.navigation(message));
    }
    @Override
    public void onGnssNavigationSnapshot(GnssCallbackSnapshot snapshot) {
        GnssNavigationMessage message=snapshot.navigationMessage();
        synchronized (fileLock) {
            if (fileWriter == null) return;
            sessionNavMessageCount.incrementAndGet();
            try {
                if (BuildConfig.CPP_CORE) {
                    fileWriter.write(ResearchText.navigationLine(message.getSvid(), message.getType(),
                            message.getStatus(), message.getMessageId(), message.getSubmessageId(),
                            message.getData()));
                } else {
                    StringBuilder sb = new StringBuilder("Nav,");
                    sb.append(message.getSvid()).append(",");
                    sb.append(message.getType()).append(",");
                    sb.append(message.getStatus()).append(",");
                    sb.append(message.getMessageId()).append(",");
                    sb.append(message.getSubmessageId());
                    for (byte b : message.getData()) {
                    // Write the signed decimal value of each navigation byte.
                        sb.append(",").append(b);
                    }
                    fileWriter.write(sb.toString());
                }
                fileWriter.newLine();
                if (BuildConfig.CPP_CORE) {
                    fileWriter.write(ResearchText.navigationMetadata(sessionNavMessageCount.get(),
                            snapshot.utcMillis, snapshot.elapsedNanos, Build.VERSION.SDK_INT,
                            System.currentTimeMillis(), SystemClock.elapsedRealtimeNanos(),
                            snapshot.sequence, snapshot.payloadSha256));
                } else {
                    fileWriter.write("NavMeta," + sessionNavMessageCount.get() + "," + snapshot.utcMillis
                            + "," + snapshot.elapsedNanos + "," + Build.VERSION.SDK_INT);
                    fileWriter.newLine();
                    fileWriter.write("NavWriteMeta,"+sessionNavMessageCount.get()+","+System.currentTimeMillis()
                            +","+SystemClock.elapsedRealtimeNanos()+","+snapshot.sequence+","+snapshot.payloadSha256);
                }
                fileWriter.newLine();
                fileWriter.flush();
            } catch (IOException e) {
                logException("Failed to write navigation message", e);
            }
        }
    }

    @Override
    public void onGnssNavigationMessageStatusChanged(int status) {
        synchronized (fileLock) {
            if (fileWriter == null) return;
            try {
                fileWriter.write(BuildConfig.CPP_CORE
                        ? ResearchText.rawCallbackRow("NavStatus", new Object[]{status})
                        : String.format(Locale.US, "NavStatus,%d", status));
                fileWriter.newLine();
                fileWriter.flush();
            } catch (IOException e) {
                logException("Failed to write navigation-message status", e);
            }
        }
    }

    @Override
    public void onGnssStatusChanged(GnssStatus status) {
        synchronized (fileLock) {
            if (fileWriter == null) return;
            try {
                long utc = System.currentTimeMillis();
                int n = status.getSatelliteCount();
                for (int i = 0; i < n; i++) {
                    if (BuildConfig.CPP_CORE) {
                        fileWriter.write(ResearchText.rawCallbackRow("Status", new Object[]{
                                utc, n, i, status.getConstellationType(i), status.getSvid(i),
                                hasCarrierFrequencyHz(status, i) ? status.getCarrierFrequencyHz(i) : null,
                                status.getCn0DbHz(i), status.getAzimuthDegrees(i), status.getElevationDegrees(i),
                                status.usedInFix(i) ? 1 : 0, status.hasAlmanacData(i) ? 1 : 0,
                                status.hasEphemerisData(i) ? 1 : 0,
                                hasBasebandCn0DbHz(status, i) ? status.getBasebandCn0DbHz(i) : null
                        }));
                    } else fileWriter.write(String.format(Locale.US,
                            "Status,%d,%d,%d,%d,%d,%s,%.2f,%.2f,%.2f,%d,%d,%d,%s",
                            utc,
                            n,
                            i,
                            status.getConstellationType(i),
                            status.getSvid(i),
                            hasCarrierFrequencyHz(status, i) ? String.valueOf(status.getCarrierFrequencyHz(i)) : "",
                            status.getCn0DbHz(i),
                            status.getAzimuthDegrees(i),
                            status.getElevationDegrees(i),
                            status.usedInFix(i) ? 1 : 0,
                            status.hasAlmanacData(i) ? 1 : 0,
                            status.hasEphemerisData(i) ? 1 : 0,
                            hasBasebandCn0DbHz(status, i) ? String.valueOf(status.getBasebandCn0DbHz(i)) : ""));
                    fileWriter.newLine();
                }
                fileWriter.flush();
            } catch (IOException e) {
                logException("Failed to write GnssStatus", e);
            }
        }
    }

    @Override
    public void onNmeaReceived(long timestampNanos, String nmea) {
        synchronized (fileLock) {
            if (fileWriter == null) return;
            try {
                fileWriter.write(BuildConfig.CPP_CORE ? ResearchText.rawNmeaRow(nmea, timestampNanos)
                        : String.format(Locale.US, "NMEA,%s,%d", nmea != null ? nmea.trim() : "", timestampNanos));
                fileWriter.newLine();
                fileWriter.flush();
            } catch (IOException e) {
                logException("Failed to write NMEA", e);
            }
        }
    }

    @Override
    public void onListenerRegistration(String listenerName, boolean success) {
        synchronized (fileLock) {
            if (fileWriter == null) return;
            try {
                fileWriter.write(BuildConfig.CPP_CORE ? ResearchText.rawCallbackRow("Registration",
                        new Object[]{String.valueOf(listenerName), success ? "OK" : "FAIL"})
                        : String.format(Locale.US, "Registration,%s,%s", listenerName, success ? "OK" : "FAIL"));
                fileWriter.newLine();
                fileWriter.flush();
            } catch (IOException e) {
                logException("Failed to write registration status", e);
            }
        }
    }

    @Override
    public void onGnssNavigationHardwareCapability(@NonNull GnssNavCapabilityHelper.Report report) {
        synchronized (fileLock) {
            if (fileWriter == null) return;
            try {
                fileWriter.write(COMMENT + "--- Navigation-message capability snapshot (updated after registration or during the session) ---\n");
                report.writeLogHeaderLines(fileWriter);
                fileWriter.write(COMMENT + "\n");
                fileWriter.flush();
            } catch (IOException e) {
                logException("Failed to write navigation-message capability details", e);
            }
        }
    }

    private void writeMeasurementToFile(GnssClock clock, GnssMeasurement m, long ingressUtcMillis) throws IOException {
        if (BuildConfig.CPP_CORE) {
            writeNativeMeasurement(clock, m, ingressUtcMillis);
            return;
        }
        StringBuilder line = new StringBuilder();
        line.append("Raw,").append(ingressUtcMillis).append(",");
        line.append(clock.getTimeNanos()).append(",");
        line.append(clock.hasLeapSecond() ? clock.getLeapSecond() : "").append(",");
        line.append(clock.hasTimeUncertaintyNanos() ? clock.getTimeUncertaintyNanos() : "").append(",");
        line.append(clock.getFullBiasNanos()).append(",");
        line.append(clock.hasBiasNanos() ? clock.getBiasNanos() : "").append(",");
        line.append(clock.hasBiasUncertaintyNanos() ? clock.getBiasUncertaintyNanos() : "").append(",");
        line.append(clock.hasDriftNanosPerSecond() ? clock.getDriftNanosPerSecond() : "").append(",");
        line.append(clock.hasDriftUncertaintyNanosPerSecond() ? clock.getDriftUncertaintyNanosPerSecond() : "").append(",");
        line.append(clock.getHardwareClockDiscontinuityCount()).append(",");
        line.append(m.getSvid()).append(",");
        line.append(m.getTimeOffsetNanos()).append(",");
        line.append(m.getState()).append(",");
        line.append(m.getReceivedSvTimeNanos()).append(",");
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) {
            line.append(m.getReceivedSvTimeUncertaintyNanos()).append(",");
        } else {
            line.append("").append(",");
        }
        line.append(m.getCn0DbHz()).append(",");
        line.append(m.getPseudorangeRateMetersPerSecond()).append(",");
        line.append(m.getPseudorangeRateUncertaintyMetersPerSecond()).append(",");
        line.append(m.getAccumulatedDeltaRangeState()).append(",");
        line.append(m.getAccumulatedDeltaRangeMeters()).append(",");
        line.append(m.getAccumulatedDeltaRangeUncertaintyMeters()).append(",");
        line.append(m.hasCarrierFrequencyHz() ? m.getCarrierFrequencyHz() : "").append(",");
        line.append(m.hasCarrierCycles() ? m.getCarrierCycles() : "").append(",");
        line.append(m.hasCarrierPhase() ? m.getCarrierPhase() : "").append(",");
        line.append(m.hasCarrierPhaseUncertainty() ? m.getCarrierPhaseUncertainty() : "").append(",");
        line.append(m.getMultipathIndicator()).append(",");
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.O && m.hasSnrInDb()) {
            line.append(m.getSnrInDb()).append(",");
        } else {
            line.append("").append(",");
        }
        line.append(m.getConstellationType()).append(",");
        line.append(Build.VERSION.SDK_INT >= Build.VERSION_CODES.O && m.hasAutomaticGainControlLevelDb() ? m.getAutomaticGainControlLevelDb() : "").append(",");
        line.append(hasBasebandCn0DbHz(m) ? m.getBasebandCn0DbHz() : "").append(",");
        line.append(hasFullInterSignalBiasNanos(m) ? m.getFullInterSignalBiasNanos() : "").append(",");
        line.append(hasFullInterSignalBiasUncertaintyNanos(m) ? m.getFullInterSignalBiasUncertaintyNanos() : "").append(",");
        line.append(hasSatelliteInterSignalBiasNanos(m) ? m.getSatelliteInterSignalBiasNanos() : "").append(",");
        line.append(hasSatelliteInterSignalBiasUncertaintyNanos(m) ? m.getSatelliteInterSignalBiasUncertaintyNanos() : "").append(",");
        line.append(codeType(m)).append(",");
        line.append(elapsedRealtimeNanos(m)).append(",");
        line.append(isFullTracking(m)).append(",");
        line.append(",,,,,,,,,,,,,,,");
        line.append(",");
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R &&
                clock.hasReferenceConstellationTypeForIsb())
            line.append(clock.getReferenceConstellationTypeForIsb());
        line.append(",");
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R &&
                clock.hasReferenceCarrierFrequencyHzForIsb())
            line.append(clock.getReferenceCarrierFrequencyHzForIsb());
        line.append(",");
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R &&
                clock.hasReferenceCodeTypeForIsb())
            line.append(clock.getReferenceCodeTypeForIsb());
        fileWriter.write(line.toString());
        fileWriter.newLine();
    }

    private void writeNativeMeasurement(GnssClock clock, GnssMeasurement m, long utcMillis) throws IOException {
        Object[] fields = {
                utcMillis, clock.getTimeNanos(),
                clock.hasLeapSecond() ? clock.getLeapSecond() : null,
                clock.hasTimeUncertaintyNanos() ? clock.getTimeUncertaintyNanos() : null,
                clock.getFullBiasNanos(),
                clock.hasBiasNanos() ? clock.getBiasNanos() : null,
                clock.hasBiasUncertaintyNanos() ? clock.getBiasUncertaintyNanos() : null,
                clock.hasDriftNanosPerSecond() ? clock.getDriftNanosPerSecond() : null,
                clock.hasDriftUncertaintyNanosPerSecond() ? clock.getDriftUncertaintyNanosPerSecond() : null,
                clock.getHardwareClockDiscontinuityCount(), m.getSvid(), m.getTimeOffsetNanos(),
                m.getState(), m.getReceivedSvTimeNanos(),
                Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q ? m.getReceivedSvTimeUncertaintyNanos() : null,
                m.getCn0DbHz(), m.getPseudorangeRateMetersPerSecond(), m.getPseudorangeRateUncertaintyMetersPerSecond(),
                m.getAccumulatedDeltaRangeState(), m.getAccumulatedDeltaRangeMeters(),
                m.getAccumulatedDeltaRangeUncertaintyMeters(),
                m.hasCarrierFrequencyHz() ? m.getCarrierFrequencyHz() : null,
                m.hasCarrierCycles() ? m.getCarrierCycles() : null,
                m.hasCarrierPhase() ? m.getCarrierPhase() : null,
                m.hasCarrierPhaseUncertainty() ? m.getCarrierPhaseUncertainty() : null,
                m.getMultipathIndicator(),
                Build.VERSION.SDK_INT >= Build.VERSION_CODES.O && m.hasSnrInDb() ? m.getSnrInDb() : null,
                m.getConstellationType(),
                Build.VERSION.SDK_INT >= Build.VERSION_CODES.O && m.hasAutomaticGainControlLevelDb() ? m.getAutomaticGainControlLevelDb() : null,
                hasBasebandCn0DbHz(m) ? m.getBasebandCn0DbHz() : null,
                hasFullInterSignalBiasNanos(m) ? m.getFullInterSignalBiasNanos() : null,
                hasFullInterSignalBiasUncertaintyNanos(m) ? m.getFullInterSignalBiasUncertaintyNanos() : null,
                hasSatelliteInterSignalBiasNanos(m) ? m.getSatelliteInterSignalBiasNanos() : null,
                hasSatelliteInterSignalBiasUncertaintyNanos(m) ? m.getSatelliteInterSignalBiasUncertaintyNanos() : null,
                codeType(m), elapsedRealtimeNanos(m), isFullTracking(m)
        };
        Object[] reference = new Object[3];
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
            if (clock.hasReferenceConstellationTypeForIsb()) reference[0] = clock.getReferenceConstellationTypeForIsb();
            if (clock.hasReferenceCarrierFrequencyHzForIsb()) reference[1] = clock.getReferenceCarrierFrequencyHzForIsb();
            if (clock.hasReferenceCodeTypeForIsb()) reference[2] = clock.getReferenceCodeTypeForIsb();
        }
        fileWriter.write(ResearchText.rawMeasurementLine(fields, reference));
        fileWriter.newLine();
    }

    @androidx.annotation.ChecksSdkIntAtLeast(api = Build.VERSION_CODES.O)
    private static boolean hasCarrierFrequencyHz(GnssStatus status, int index) {
        return Build.VERSION.SDK_INT >= Build.VERSION_CODES.O && status.hasCarrierFrequencyHz(index);
    }

    @androidx.annotation.ChecksSdkIntAtLeast(api = Build.VERSION_CODES.R)
    private static boolean hasBasebandCn0DbHz(GnssStatus status, int index) {
        return Build.VERSION.SDK_INT >= Build.VERSION_CODES.R && status.hasBasebandCn0DbHz(index);
    }

    private static boolean hasBasebandCn0DbHz(GnssMeasurement m) {
        return Build.VERSION.SDK_INT >= Build.VERSION_CODES.R && m.hasBasebandCn0DbHz();
    }

    private static boolean hasFullInterSignalBiasNanos(GnssMeasurement m) {
        return Build.VERSION.SDK_INT >= Build.VERSION_CODES.R && m.hasFullInterSignalBiasNanos();
    }

    private static boolean hasFullInterSignalBiasUncertaintyNanos(GnssMeasurement m) {
        return Build.VERSION.SDK_INT >= Build.VERSION_CODES.R && m.hasFullInterSignalBiasUncertaintyNanos();
    }

    private static boolean hasSatelliteInterSignalBiasNanos(GnssMeasurement m) {
        return Build.VERSION.SDK_INT >= Build.VERSION_CODES.R && m.hasSatelliteInterSignalBiasNanos();
    }

    private static boolean hasSatelliteInterSignalBiasUncertaintyNanos(GnssMeasurement m) {
        return Build.VERSION.SDK_INT >= Build.VERSION_CODES.R && m.hasSatelliteInterSignalBiasUncertaintyNanos();
    }

    @NonNull
    private static String codeType(GnssMeasurement m) {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.Q) return "";
        String codeType = m.getCodeType();
        return codeType != null ? codeType : "";
    }

    @NonNull
    private static String csv(String value) {
        String safe = value != null ? value : "";
        return "\"" + safe.replace("\"", "\"\"")
                .replace('\r', ' ').replace('\n', ' ') + "\"";
    }

    @NonNull
    private static String elapsedRealtimeNanos(GnssMeasurement m) {
        Object v = callNoArg(m, "getElapsedRealtimeNanos");
        return v != null ? String.valueOf(v) : "";
    }

    @NonNull
    private static String isFullTracking(GnssMeasurement m) {
        Object v = callNoArg(m, "isFullTracking");
        return v != null ? String.valueOf(v) : "";
    }

    @NonNull
    private static String elapsedRealtimeNanos(Location location) {
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.JELLY_BEAN_MR1) {
            return String.valueOf(location.getElapsedRealtimeNanos());
        }
        return "";
    }

    private static boolean hasSpeedAccuracy(Location location) {
        return Build.VERSION.SDK_INT >= Build.VERSION_CODES.O && location.hasSpeedAccuracy();
    }

    private static boolean hasBearingAccuracy(Location location) {
        return Build.VERSION.SDK_INT >= Build.VERSION_CODES.O && location.hasBearingAccuracy();
    }

    private static boolean hasVerticalAccuracy(Location location) {
        return Build.VERSION.SDK_INT >= Build.VERSION_CODES.O && location.hasVerticalAccuracy();
    }

    private static boolean isMock(Location location) {
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) return location.isMock();
        return location.isFromMockProvider();
    }

    private static Object callNoArg(Object target, String methodName) {
        try {
            Method method = target.getClass().getMethod(methodName);
            return method.invoke(target);
        } catch (Throwable ignored) {
            return null;
        }
    }

    private void closeWriter() {
        if (fileWriter != null) {
            try {
                fileWriter.close();
            } catch (IOException e) {
                Log.e(TAG, "close file", e);
            }
            fileWriter = null;
        }
    }

    private void logError(String msg) {
        Log.e(TAG, msg);
        Toast.makeText(context, msg, Toast.LENGTH_SHORT).show();
    }

    private void logException(String msg, Exception e) {
        Log.e(TAG, msg, e);
        Toast.makeText(context, msg + ": " + e.getMessage(), Toast.LENGTH_SHORT).show();
    }
}
