package com.ionores.spp;

import android.Manifest;
import android.app.Activity;
import android.app.AlertDialog;
import android.content.ComponentName;
import android.content.ClipData;
import android.content.Context;
import android.content.Intent;
import android.content.ServiceConnection;
import android.content.SharedPreferences;
import android.content.UriPermission;
import android.content.pm.PackageManager;
import android.database.Cursor;
import android.location.LocationManager;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.os.IBinder;
import android.provider.DocumentsContract;
import android.provider.OpenableColumns;
import android.util.Log;
import android.view.View;
import android.widget.AdapterView;
import android.widget.ArrayAdapter;
import android.widget.Button;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.Spinner;
import android.widget.TextView;
import android.widget.Toast;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;
import androidx.appcompat.app.AppCompatActivity;
import androidx.core.app.ActivityCompat;
import androidx.core.content.ContextCompat;
import androidx.fragment.app.Fragment;
import androidx.viewpager2.adapter.FragmentStateAdapter;
import androidx.viewpager2.widget.ViewPager2;

import com.google.android.material.tabs.TabLayout;
import com.google.android.material.tabs.TabLayoutMediator;
import com.google.android.material.switchmaterial.SwitchMaterial;

import java.io.EOFException;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.net.SocketException;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.EnumMap;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.TimeZone;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.atomic.AtomicLong;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;

import javax.net.ssl.SSLSocket;
import javax.net.ssl.SSLSocketFactory;
import javax.net.ssl.SSLParameters;

public class MainActivity extends AppCompatActivity {

    private static final String TAG = "MainActivity";
    private static final int REQUEST_CODE_OBS_FILE = 1001;
    private static final int REQUEST_CODE_NAV_FILE = 1002;
    private static final int REQUEST_CODE_CNAV_FILE = 1003;
    private static final int REQUEST_CODE_SBAS_FILE = 1004;
    private static final int REQUEST_CODE_TEC_FILE = 1005;
    private static final int REQUEST_CODE_TRUTH_FILE = 1007;
    private static final int REQUEST_CODE_DCB_FILE = 1008;
    private static final int REQUEST_CODE_DATA_FOLDER = 1009;
    private static final int REQUEST_CODE_EXPORT_REALTIME_SESSION = 1010;
    private static final int REQUEST_PERMISSION = 100;
    private static final int REQUEST_LOCATION = 102;
    private static final int REQUEST_NOTIFICATIONS = 103;
    private static final long REAL_TIME_MIN_INTERVAL_MS = 1000;
    private static final long RT_GIM_AUTO_REFRESH_MS = 10 * 60 * 1000L;
    private static final double DEFAULT_SNR_MASK_DBHZ = 25.0;
    private static final double DEFAULT_EL_MASK_DEG = 15.0;
    private static final int DEFAULT_WARMUP_EPOCHS = 1;
    private static final int MAX_REALTIME_RESULT_TEXT_CHARS = 24_000;
    private static final String DEFAULT_NTRIP_VERSION = NtripEndpoint.VERSION;
    private static final String NTRIP_HOST = NtripEndpoint.HOST;
    private static final int NTRIP_PORT = NtripEndpoint.PORT;
    private static final String NTRIP_MOUNTPOINT = NtripEndpoint.MOUNT_POINT;
    private static final double[] SNR_MASK_OPTIONS = {20.0, 25.0, 30.0, 35.0, 40.0};
    private static final int[] WARMUP_EPOCH_OPTIONS = {1, 3, 5, 10};
    private static final int[] IONO_MODEL_VALUES = RealtimeIonoModelCatalog.allIds();

    private static final String PREFS_NAME = "saf_uris";
    private static final String KEY_URI_OBS = "uri_obs";
    private static final String KEY_URI_NAV = "uri_nav";
    private static final String KEY_URI_CNAV = "uri_cnav";
    private static final String KEY_URI_SBAS = "uri_sbas";
    private static final String KEY_URI_TEC = "uri_tec";
    private static final String KEY_URI_TRUTH = "uri_truth";
    private static final String KEY_URI_DCB = "uri_dcb";
    private static final String KEY_URI_DATA_FOLDER = "uri_data_folder";
    private static final String KEY_CACHED_PATH_SUFFIX = "_cached_path";
    private static final String KEY_CACHED_NAME_SUFFIX = "_cached_name";
    private static final String EXTERNAL_STORAGE_DOCUMENTS_AUTHORITY =
            "com.android.externalstorage.documents";
    private static final String DOWNLOADS_DOCUMENTS_AUTHORITY =
            "com.android.providers.downloads.documents";
    private static final String KEY_EL_MASK_DEG = "el_mask_deg";
    private static final String KEY_RT_GIM_PRODUCT = "rt_gim_product";
    private static final String KEY_IONO_MODEL = "iono_model";
    private static final String KEY_EXTERNAL_DCB_MODE = "external_dcb_mode";
    private static final String KEY_LAST_REALTIME_SESSION = "last_realtime_session";
    private static final String KEY_RECORD_REALTIME_RESULTS = "record_realtime_results";
    private static final String KEY_MULTI_MODEL_RESEARCH = "multi_model_research";
    private static final String KEY_RESEARCH_MODEL_IDS = "research_model_ids";
    private static final String KEY_CONTROLLED_COMPARISON = "controlled_comparison";
    private static final String KEY_FULL_GNSS_TRACKING = "full_gnss_tracking";

    private TextView tvObsFile, tvNavFile, tvCnavFile, tvSbasFile, tvTecFile, tvTruthFile, tvDcbFile;
    private Spinner spinnerIonoModel, spinnerExternalDcbMode;
    private Button btnSelectDataFolder, btnSelectObs, btnSelectNav, btnSelectCnav, btnSelectSbas, btnSelectTec, btnSelectTruth, btnSelectDcb, btnCalculate, btnShowChart;
    private Button btnOptionalFilesToggle;
    private Button btnStartRealTime, btnStopRealTime, btnAdvancedSettingsToggle, btnNtripSettings;
    private Button btnExportRealtimeSession;
    private Button btnSelectResearchModels;
    private Button btnStartFileLog, btnStopFileLog;
    private Button btnStartPreview, btnStopPreview, btnClearLog;
    private TextView tvResultPost, tvResultRealtime, tvRealTimeStatus, tvRawMeasurementLog, tvFileLogStatus, tvRtGimStatus;
    private TextView tvRealtimeRecordStatus;
    private TextView tvResearchModelsSummary;
    private TextView tvAutoMatchStatus;
    private TextView tvExternalDcbPolicy;
    private TextView tvCaptureStatus;
    private ScrollView scrollRawMeasurementLog;
    private SwitchMaterial switchLiveDisplay, switchShowRaw, switchShowNav;
    private SwitchMaterial switchShowStatus, switchShowNmea, switchAutoScroll;
    private SwitchMaterial switchExportRinexObs, switchExportRinexNav;
    private SwitchMaterial switchRecordRealtimeResults;
    private SwitchMaterial switchMultiModelResearch;
    private SwitchMaterial switchControlledComparison;
    private SwitchMaterial switchFullGnssTracking;
    private TabLayout tabLayoutMode;
    private ViewPager2 viewPagerMode;
    private View layoutAdvancedSettings;
    private View layoutOptionalFiles;
    private EditText etElMaskDeg;
    private Spinner spinnerRtGimProduct, spinnerSnrThreshold, spinnerWarmupEpochs;
    private RealtimeTrajectoryView realtimeTrajectoryView;
    private boolean ntripEnabled;
    private String ntripUsername = "";
    private String ntripPassword = "";
    private String ntripCredentialRevision = "";
    private String ntripVerifiedRevision = "";
    private long ntripVerifiedAtUtcMs;
    private NtripCredentialStore ntripCredentialStore;

    private RawMeasurementUiLogger rawUiLogger;
    private RawMeasurementFileLogger rawFileLogger;
    private RealtimeSppDebugLogger realtimeDebugLogger;
    private RealtimeSppResearchLogger realtimeResearchLogger;
    private RealtimeGimManager realtimeGimManager;
    private AndroidGpsNavMessageStore androidGpsNavStore;
    private GnssCaptureService captureService;
    private boolean captureServiceBound;
    private volatile long lastRealTimeSppMs;
    private volatile boolean realTimeRunning;
    private boolean realtimePageVisible;
    private boolean logPageVisible;
    private boolean updatingLogControls;
    private boolean logDisplayEnabled = true;
    private boolean logShowRaw = true;
    private boolean logShowNav = true;
    private boolean logShowStatus;
    private boolean logShowNmea;
    private boolean logAutoScroll;
    private boolean recordRealtimeResultsEnabled = true;
    private boolean multiModelResearchEnabled;
    private boolean controlledComparisonEnabled = true;
    private int[] selectedResearchModelIds = new int[0];
    private boolean fullGnssTrackingEnabled;
    private boolean updatingRtGimProductSelection;
    private boolean rtGimPrepareInProgress;
    private int rtGimStartGeneration;
    private volatile SppResult lastRealtimeResult;
    private volatile long lastRealtimeSolvedAtMillis;
    private String lastPostResultText = "Waiting for calculation...";
    private String lastAutoMatchStatus = "Select a data folder to automatically match related files.";
    private int consecutiveReadyEpochs = 0;

    private String obsFilePath = null;
    private String navFilePath = null;
    private String cnavFilePath = null;
    private String sbasFilePath = null;
    private String tecFilePath = null;
    private String truthFilePath = null;
    private String dcbFilePath = null;
    @Nullable private Uri selectedPostDataFolderUri;
    @Nullable private String selectedObservationName;
    private final List<DocumentEntry> postFolderEntries = new ArrayList<>();
    private final List<DocumentEntry> postObservationEntries = new ArrayList<>();
    private final Map<PostProcessFileMatcher.Type, Integer> postCandidateCounts =
            new EnumMap<>(PostProcessFileMatcher.Type.class);
    private final Map<PostProcessFileMatcher.Type, String> selectedPostFileNames =
            new EnumMap<>(PostProcessFileMatcher.Type.class);
    private final Set<PostProcessFileMatcher.Type> autoMatchedPostFiles =
            new HashSet<>();
    private int selectedIonoModel = IonoSppNative.IONO_OFF;
    private int selectedExternalDcbMode = IonoSppNative.EXTERNAL_DCB_DISABLED;
    private RealtimeGimManager.Product selectedRtGimProduct =
            RealtimeGimManager.Product.IRTG;

    private IonoSppNative nativeLib;
    private final ExecutorService sppExecutor = Executors.newSingleThreadExecutor();
    private final ExecutorService logControlExecutor = Executors.newSingleThreadExecutor();
    private final ExecutorService ntripExecutor = Executors.newSingleThreadExecutor();
    private final ExecutorService ntripProbeExecutor = Executors.newSingleThreadExecutor();
    private final Handler mainHandler = new Handler(Looper.getMainLooper());
    private volatile boolean ntripTlsStop;
    private final AtomicLong ntripConnectionGeneration = new AtomicLong();
    private SSLSocket ntripSslSocket;
    private FileOutputStream ntripRawDumpOs;
    private String ntripRawDumpPath;
    private String rtcmNavSnapshotPath;
    private String rtcmRinexNavPath;
    private String sppEpochDumpPath;
    private File currentRealtimeSessionDir;
    private File lastRealtimeSessionDir;

    private final GnssCaptureService.Observer captureObserver = new GnssCaptureService.Observer() {
        @Override
        public void onEngineStatus(@NonNull RealtimeSppEngine.State state,
                                   @NonNull String message,
                                   @Nullable RealtimeSppEngine.EpochStats stats) {
            if (realTimeRunning && realtimePageVisible && tvRealTimeStatus != null) {
                tvRealTimeStatus.setText(formatRealtimeStatus(state, stats));
            }
        }

        @Override
        public void onEngineResult(@NonNull RealtimeSppEngine.ResultEvent event) {
            if (!realTimeRunning) return;
            Log.d(TAG, "[RealtimeSPP] nativeOk=" + event.nativeOk
                    + " success=" + (event.result != null && event.result.isSuccess())
                    + " message=" + event.message);
            if (event.state == RealtimeSppEngine.State.COMPLETED) {
                if (tvRealTimeStatus != null) tvRealTimeStatus.setText(event.message);

                return;
            }

            if (event.nativeOk != 0 && event.result != null && event.result.isSuccess()) {
                lastRealtimeResult = event.result;
                lastRealtimeSolvedAtMillis = event.solvedAtMillis;
                if (realtimePageVisible) {
                    displayRealtimeResult(event.result, event.solvedAtMillis);
                }
                if (realtimeTrajectoryView != null) realtimeTrajectoryView.addSpp(event.result);

                if (realtimePageVisible && tvRealTimeStatus != null) {
                    String research = event.selectedModelCount > 1
                            ? " Research batch: " + event.successfulModelCount + "/"
                            + event.selectedModelCount + " models succeeded."
                            : "";
                    tvRealTimeStatus.setText((event.result.isIntegrityEligible()?"Position fixed using ":"Position available with limited reliability, using ") + event.result.nsat
                            + " satellites."
                            + research
                            + (event.result.degradationReasonSummary().isEmpty()?"":" "+event.result.degradationReasonSummary()));
                }
            } else if (realtimePageVisible && tvRealTimeStatus != null) {

                String err = event.result != null && event.result.errorMsg != null
                        ? event.result.errorMsg : event.message;
                tvRealTimeStatus.setText("Realtime: " + formatRealtimeFailure(err));
            }
        }

        @Override
        public void onRawStatus(boolean available, @NonNull String message) {
            if (realTimeRunning && realtimePageVisible && tvRealTimeStatus != null) {
                tvRealTimeStatus.setText(available
                        ? "Receiving GNSS observations..."
                        : "Waiting for usable GNSS observations...");
            }
        }

        @Override
        public void onCaptureStateChanged(boolean realtimeActive,
                                          boolean loggingActive,
                                          boolean previewActive,
                                          boolean registered,
                                          @NonNull String summary) {
            boolean wasRealtime = realTimeRunning;
            realTimeRunning = realtimeActive;
            updateCaptureControls(realtimeActive, loggingActive, previewActive,
                    registered, summary);
            if (wasRealtime && !realtimeActive) {
                finishRealtimeDebugDumps();
                currentRealtimeSessionDir = null;
                updateRealtimeRecordControls();
            }
        }

        @Override
        public void onRealtimeGimUpdate(@NonNull RealtimeGimManager.Result result) {
            if (realtimePageVisible) updateRtGimStatusView();
            if (!result.success && realTimeRunning && realtimePageVisible
                    && tvRealTimeStatus != null) {
                tvRealTimeStatus.setText(
                        "The ionospheric product could not be refreshed. Using the previous product.");
            }
        }
    };

    private final ServiceConnection captureServiceConnection = new ServiceConnection() {
        @Override
        public void onServiceConnected(ComponentName name, IBinder service) {
            GnssCaptureService.LocalBinder binder = (GnssCaptureService.LocalBinder) service;
            captureService = binder.getService();
            captureServiceBound = true;
            rawFileLogger = captureService.getRawFileLogger();
            androidGpsNavStore = captureService.getAndroidGpsNavStore();
            realtimeDebugLogger = captureService.getRealtimeDebugLogger();
            realtimeResearchLogger = captureService.getRealtimeResearchLogger();
            realtimeGimManager = captureService.getRealtimeGimManager();
            File serviceSession = realtimeResearchLogger.getSessionDirectory();
            if (serviceSession != null && serviceSession.isDirectory()) {
                lastRealtimeSessionDir = serviceSession;
                if (captureService.isRealtimeActive() && realtimeResearchLogger.isRecording()) {
                    currentRealtimeSessionDir = serviceSession;
                }
            }
            captureService.addObserver(captureObserver);
            if (rawUiLogger != null) {
                captureService.addMeasurementListener(rawUiLogger);
                rawUiLogger.setLogView(tvRawMeasurementLog, scrollRawMeasurementLog);
            }
            updateLogUiActivation();
            updateRtGimStatusView();
            updateRealtimeRecordControls();
        }

        @Override
        public void onServiceDisconnected(ComponentName name) {
            captureServiceBound = false;
            captureService = null;
            rawFileLogger = null;
            androidGpsNavStore = null;
            realtimeDebugLogger = null;
            realtimeResearchLogger = null;
            realtimeGimManager = null;
            updateLogUiActivation();
            if (realTimeRunning && tvRealTimeStatus != null) {
                tvRealTimeStatus.setText("GNSS capture service disconnected");
            }
        }
    };

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        setContentView(R.layout.activity_main);

        ntripCredentialStore = new NtripCredentialStore(this);
        NtripCredentialStore.Credentials ntripCredentials = ntripCredentialStore.load();
        applyNtripCredentials(ntripCredentials);

        nativeLib = new IonoSppNative();
        selectedIonoModel = loadIonoModelPref();
        selectedExternalDcbMode = loadExternalDcbModePref();
        selectedRtGimProduct = loadRealtimeGimProductPref();
        recordRealtimeResultsEnabled = getSharedPreferences(PREFS_NAME, MODE_PRIVATE)
                .getBoolean(KEY_RECORD_REALTIME_RESULTS, true);
        multiModelResearchEnabled = getSharedPreferences(PREFS_NAME, MODE_PRIVATE)
                .getBoolean(KEY_MULTI_MODEL_RESEARCH, false) &&
                recordRealtimeResultsEnabled;
        controlledComparisonEnabled = getSharedPreferences(PREFS_NAME, MODE_PRIVATE)
                .getBoolean(KEY_CONTROLLED_COMPARISON, true);
        selectedResearchModelIds = parseModelIds(getSharedPreferences(
                PREFS_NAME, MODE_PRIVATE).getString(KEY_RESEARCH_MODEL_IDS, ""));
        fullGnssTrackingEnabled = Build.VERSION.SDK_INT >= Build.VERSION_CODES.S &&
                getSharedPreferences(PREFS_NAME, MODE_PRIVATE)
                        .getBoolean(KEY_FULL_GNSS_TRACKING, false);

        String previousSession = getSharedPreferences(PREFS_NAME, MODE_PRIVATE)
                .getString(KEY_LAST_REALTIME_SESSION, "");
        if (previousSession != null && !previousSession.isEmpty()) {
            File directory = new File(previousSession);
            if (directory.isDirectory()) lastRealtimeSessionDir = directory;
        }
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.N) {
            rawUiLogger = new RawMeasurementUiLogger();
            bindCaptureService();
        }

        spinnerIonoModel = findViewById(R.id.spinnerIonoModel);
        setupSpinner();
        setupViewPager();
        restorePersistedPostProcessState();

        // Check and request the required permissions.
        checkAndRequestPermissions();
    }

    private void bindCaptureService() {
        if (captureServiceBound || Build.VERSION.SDK_INT < Build.VERSION_CODES.N) return;
        Intent intent = new Intent(this, GnssCaptureService.class);
        captureServiceBound = bindService(intent, captureServiceConnection, Context.BIND_AUTO_CREATE);
    }

    private void updateCaptureControls(boolean realtimeActive,
                                       boolean loggingActive,
                                       boolean previewActive,
                                       boolean registered,
                                       @NonNull String summary) {
        if (btnStartRealTime != null) {
            btnStartRealTime.setVisibility(realtimeActive ? View.GONE : View.VISIBLE);
        }
        if (btnStopRealTime != null) {
            btnStopRealTime.setVisibility(realtimeActive ? View.VISIBLE : View.GONE);
            if (!realtimeActive) btnStopRealTime.setEnabled(true);
        }
        if (spinnerIonoModel != null) {
            spinnerIonoModel.setEnabled(!realtimeActive && !rtGimPrepareInProgress);
        }
        if (switchRecordRealtimeResults != null) {
            switchRecordRealtimeResults.setEnabled(!realtimeActive && !rtGimPrepareInProgress);
        }
        if (switchMultiModelResearch != null) {
            switchMultiModelResearch.setEnabled(!realtimeActive &&
                    !rtGimPrepareInProgress && recordRealtimeResultsEnabled);
        }
        if (btnSelectResearchModels != null) {
            btnSelectResearchModels.setEnabled(!realtimeActive &&
                    !rtGimPrepareInProgress && recordRealtimeResultsEnabled &&
                    multiModelResearchEnabled);
        }
        if (switchFullGnssTracking != null) {
            switchFullGnssTracking.setEnabled(!realtimeActive &&
                    !rtGimPrepareInProgress && Build.VERSION.SDK_INT >= Build.VERSION_CODES.S);
        }

        updateRtGimProductControls(realtimeActive);
        if(switchExportRinexObs!=null)switchExportRinexObs.setEnabled(!loggingActive&&!realtimeActive&&!rtGimPrepareInProgress);
        if(switchExportRinexNav!=null)switchExportRinexNav.setEnabled(!loggingActive&&!realtimeActive&&!rtGimPrepareInProgress);
        if (btnStartFileLog != null) {
            btnStartFileLog.setVisibility(loggingActive ? View.GONE : View.VISIBLE);
        }
        if (btnStopFileLog != null) {
            btnStopFileLog.setVisibility(loggingActive ? View.VISIBLE : View.GONE);
        }
        if (tvFileLogStatus != null) {
            if (loggingActive) {
                String path = rawFileLogger != null ? rawFileLogger.getCurrentFilePath() : null;
                tvFileLogStatus.setVisibility(View.VISIBLE);
                tvFileLogStatus.setText(path != null ? "Recording: " + path : "Recording raw GNSS");
            } else {
                tvFileLogStatus.setVisibility(View.GONE);
                tvFileLogStatus.setText("");
            }
        }
        if (btnStartPreview != null) {
            btnStartPreview.setVisibility(previewActive ? View.GONE : View.VISIBLE);
            btnStartPreview.setEnabled(!realtimeActive);
            btnStartPreview.setText(realtimeActive
                    ? "Receiving for realtime SPP"
                    : "Start Receiving");
        }
        if (btnStopPreview != null) {
            btnStopPreview.setVisibility(previewActive ? View.VISIBLE : View.GONE);
        }
        if (tvCaptureStatus != null) {
            tvCaptureStatus.setText(formatCaptureStatus(realtimeActive, loggingActive,
                    previewActive, registered));
        }
        updateLogUiActivation();
        if (!realtimeActive && tvRealTimeStatus != null) {
            tvRealTimeStatus.setText(registered
                    ? "GNSS reception is active."
                    : "Realtime SPP stopped");
        }
        updateRealtimeRecordControls();
    }

    private void setupViewPager() {
        tabLayoutMode = findViewById(R.id.tabLayoutMode);
        viewPagerMode = findViewById(R.id.viewPagerMode);
        viewPagerMode.setAdapter(new MainPagerAdapter(this));
        viewPagerMode.setOffscreenPageLimit(1);
        new TabLayoutMediator(tabLayoutMode, viewPagerMode, (tab, position) -> {
            if (position == 0) tab.setText(R.string.tab_realtime);
            else if (position == 1) tab.setText(R.string.tab_post_process);
            else tab.setText(R.string.tab_gnss_log);
        }).attach();
    }

    public void bindPostProcessViews(@NonNull View root) {
        tvObsFile = root.findViewById(R.id.tvObsFile);
        tvNavFile = root.findViewById(R.id.tvNavFile);
        tvCnavFile = root.findViewById(R.id.tvCnavFile);
        tvSbasFile = root.findViewById(R.id.tvSbasFile);
        tvTecFile = root.findViewById(R.id.tvTecFile);
        tvTruthFile = root.findViewById(R.id.tvTruthFile);
        tvDcbFile = root.findViewById(R.id.tvDcbFile);
        tvExternalDcbPolicy = root.findViewById(R.id.tvExternalDcbPolicy);
        spinnerExternalDcbMode = root.findViewById(R.id.spinnerExternalDcbMode);
        tvAutoMatchStatus = root.findViewById(R.id.tvAutoMatchStatus);
        tvResultPost = root.findViewById(R.id.tvResultPost);
        // Post-processed reports can be large. FragmentManager would otherwise copy the
        // complete TextView contents into its saved-state Binder transaction. The report is
        // already owned by lastPostResultText and is restored explicitly below.
        excludeLargeTextFromSavedState(tvResultPost);
        btnSelectDataFolder = root.findViewById(R.id.btnSelectDataFolder);
        btnSelectObs = root.findViewById(R.id.btnSelectObs);
        btnSelectNav = root.findViewById(R.id.btnSelectNav);
        btnSelectCnav = root.findViewById(R.id.btnSelectCnav);
        btnSelectSbas = root.findViewById(R.id.btnSelectSbas);
        btnSelectTec = root.findViewById(R.id.btnSelectTec);
        btnSelectTruth = root.findViewById(R.id.btnSelectTruth);
        btnSelectDcb = root.findViewById(R.id.btnSelectDcb);
        btnOptionalFilesToggle = root.findViewById(R.id.btnOptionalFilesToggle);
        layoutOptionalFiles = root.findViewById(R.id.layoutOptionalFiles);
        btnCalculate = root.findViewById(R.id.btnCalculate);
        btnShowChart = root.findViewById(R.id.btnShowChart);
        btnSelectDataFolder.setOnClickListener(v -> selectDataFolder());
        btnSelectObs.setOnClickListener(v -> selectObservationFile());
        btnSelectNav.setOnClickListener(v -> selectRelatedPostFile(
                PostProcessFileMatcher.Type.NAV, REQUEST_CODE_NAV_FILE));
        btnSelectCnav.setOnClickListener(v -> selectRelatedPostFile(
                PostProcessFileMatcher.Type.CNAV, REQUEST_CODE_CNAV_FILE));
        btnSelectSbas.setOnClickListener(v -> selectRelatedPostFile(
                PostProcessFileMatcher.Type.SBAS, REQUEST_CODE_SBAS_FILE));
        btnSelectTec.setOnClickListener(v -> selectRelatedPostFile(
                PostProcessFileMatcher.Type.TEC, REQUEST_CODE_TEC_FILE));
        btnSelectTruth.setOnClickListener(v -> selectRelatedPostFile(
                PostProcessFileMatcher.Type.TRUTH, REQUEST_CODE_TRUTH_FILE));
        btnSelectDcb.setOnClickListener(v -> selectRelatedPostFile(
                PostProcessFileMatcher.Type.DCB, REQUEST_CODE_DCB_FILE));
        btnCalculate.setOnClickListener(v -> calculateSpp());
        btnShowChart.setOnClickListener(v -> showChart());
        btnOptionalFilesToggle.setOnClickListener(v -> {
            boolean show = layoutOptionalFiles.getVisibility() != View.VISIBLE;
            layoutOptionalFiles.setVisibility(show ? View.VISIBLE : View.GONE);
            btnOptionalFilesToggle.setText(show ? "Hide Optional Files" : "Optional Files");
        });
        setupExternalDcbModeSpinner();
        restorePostProcessViews();
        updatePostFileVisibility();
    }

    public void unbindPostProcessViews() {
        tvObsFile = null;
        tvNavFile = null;
        tvCnavFile = null;
        tvSbasFile = null;
        tvTecFile = null;
        tvTruthFile = null;
        tvDcbFile = null;
        tvExternalDcbPolicy = null;
        spinnerExternalDcbMode = null;
        tvAutoMatchStatus = null;
        tvResultPost = null;
        btnSelectDataFolder = null;
        btnSelectObs = null;
        btnSelectNav = null;
        btnSelectCnav = null;
        btnSelectSbas = null;
        btnSelectTec = null;
        btnSelectTruth = null;
        btnSelectDcb = null;
        btnOptionalFilesToggle = null;
        btnCalculate = null;
        btnShowChart = null;
        layoutOptionalFiles = null;
    }

    private void restorePostProcessViews() {
        if (tvObsFile != null) {
            String observationLabel = selectedObservationName;
            if (observationLabel == null && obsFilePath != null) {
                observationLabel = new File(obsFilePath).getName();
            }
            tvObsFile.setText("Observation file: "
                    + (observationLabel == null ? "Not selected" : observationLabel));
        }
        setPostFileLabel(tvNavFile, "Navigation file", navFilePath,
                PostProcessFileMatcher.Type.NAV, "Not selected");
        setPostFileLabel(tvCnavFile, "CNAV file", cnavFilePath,
                PostProcessFileMatcher.Type.CNAV, "Not selected");
        setPostFileLabel(tvSbasFile, "SBAS file", sbasFilePath,
                PostProcessFileMatcher.Type.SBAS, "Not selected");
        setPostFileLabel(tvTecFile, "IONEX/GIM file", tecFilePath,
                PostProcessFileMatcher.Type.TEC, "Not selected");
        setPostFileLabel(tvDcbFile, "DCB file set", dcbFilePath,
                PostProcessFileMatcher.Type.DCB, "Not selected (optional)");
        setPostFileLabel(tvTruthFile, "Truth file", truthFilePath,
                PostProcessFileMatcher.Type.TRUTH, "Not selected (optional)");
        updateExternalDcbControls();
        if (tvAutoMatchStatus != null) tvAutoMatchStatus.setText(lastAutoMatchStatus);
        if (tvResultPost != null) tvResultPost.setText(lastPostResultText);
    }

    private void setPostFileLabel(@Nullable TextView view, @NonNull String prefix,
                                  @Nullable String path,
                                  @NonNull PostProcessFileMatcher.Type type,
                                  @NonNull String emptyText) {
        if (view == null) return;
        int candidateCount = postCandidateCounts.containsKey(type)
                ? postCandidateCounts.get(type) : 0;
        if (path == null || path.isEmpty()) {
            String value = candidateCount > 1
                    ? candidateCount + " candidates found - select one"
                    : emptyText;
            view.setText(prefix + ": " + value);
            return;
        }
        String name = selectedPostFileNames.get(type);
        if (name == null || name.isEmpty()) {
            name = type == PostProcessFileMatcher.Type.DCB
                    ? LegacyDcbFileSet.basenames(path) : new File(path).getName();
        }
        String source = autoMatchedPostFiles.contains(type)
                ? "auto-matched" : "selected by user";
        String candidateInfo = candidateCount > 1
                ? "; " + candidateCount + " folder candidates" : "";
        view.setText(prefix + ": " + name + " (" + source + candidateInfo + ")");
    }

    private void setFileLabel(@Nullable TextView view, @NonNull String prefix,
                              @Nullable String path, @NonNull String emptyText) {
        if (view == null) return;
        view.setText(prefix + ": " + (path == null || path.isEmpty()
                ? emptyText : new File(path).getName()));
    }

    private void updatePostFileVisibility() {
        if (btnSelectCnav != null) btnSelectCnav.setVisibility(View.VISIBLE);
        if (tvCnavFile != null) tvCnavFile.setVisibility(View.VISIBLE);
        if (btnSelectSbas != null) btnSelectSbas.setVisibility(View.VISIBLE);
        if (tvSbasFile != null) tvSbasFile.setVisibility(View.VISIBLE);
        if (btnSelectTec != null) btnSelectTec.setVisibility(View.VISIBLE);
        if (tvTecFile != null) tvTecFile.setVisibility(View.VISIBLE);
    }

    public void bindRealtimeViews(@NonNull View root) {
        btnAdvancedSettingsToggle = root.findViewById(R.id.btnAdvancedSettingsToggle);
        layoutAdvancedSettings = root.findViewById(R.id.layoutAdvancedSettings);
        btnNtripSettings = root.findViewById(R.id.btnNtripSettings);
        btnStartRealTime = root.findViewById(R.id.btnStartRealTime);
        btnStopRealTime = root.findViewById(R.id.btnStopRealTime);
        btnExportRealtimeSession = root.findViewById(R.id.btnExportRealtimeSession);
        tvResultRealtime = root.findViewById(R.id.tvResultRealtime);
        excludeLargeTextFromSavedState(tvResultRealtime);
        tvRealTimeStatus = root.findViewById(R.id.tvRealTimeStatus);
        tvRealtimeRecordStatus = root.findViewById(R.id.tvRealtimeRecordStatus);
        tvRtGimStatus = root.findViewById(R.id.tvRtGimStatus);
        spinnerRtGimProduct = root.findViewById(R.id.spinnerRtGimProduct);
        spinnerSnrThreshold = root.findViewById(R.id.spinnerSnrThreshold);
        spinnerWarmupEpochs = root.findViewById(R.id.spinnerWarmupEpochs);
        switchRecordRealtimeResults = root.findViewById(R.id.switchRecordRealtimeResults);
        switchMultiModelResearch = root.findViewById(R.id.switchMultiModelResearch);
        switchControlledComparison = root.findViewById(R.id.switchControlledComparison);
        switchFullGnssTracking = root.findViewById(R.id.switchFullGnssTracking);
        realtimeTrajectoryView = root.findViewById(R.id.realtimeTrajectoryView);
        btnSelectResearchModels = root.findViewById(R.id.btnSelectResearchModels);
        tvResearchModelsSummary = root.findViewById(R.id.tvResearchModelsSummary);
        etElMaskDeg = root.findViewById(R.id.etElMaskDeg);
        restoreElMaskPref();
        if (etElMaskDeg != null) {
            etElMaskDeg.setOnFocusChangeListener((v, hasFocus) -> {
                if (!hasFocus) saveElMaskPref(getElMaskDeg());
            });
        }

        setupRealtimeAdvancedControls();
        setupRealtimeOptionSpinners();
        switchRecordRealtimeResults.setChecked(recordRealtimeResultsEnabled);
        switchRecordRealtimeResults.setOnCheckedChangeListener((button, checked) -> {
            recordRealtimeResultsEnabled = checked;
            if (!checked && multiModelResearchEnabled) {
                multiModelResearchEnabled = false;
                if (switchMultiModelResearch != null) {
                    switchMultiModelResearch.setChecked(false);
                }
            }
            getSharedPreferences(PREFS_NAME, MODE_PRIVATE).edit()
                    .putBoolean(KEY_RECORD_REALTIME_RESULTS, checked)
                    .putBoolean(KEY_MULTI_MODEL_RESEARCH,
                            multiModelResearchEnabled).apply();
            updateRealtimeRecordControls();
            updateResearchModelControls();
        });
        switchMultiModelResearch.setChecked(multiModelResearchEnabled);
        switchMultiModelResearch.setOnCheckedChangeListener((button, checked) -> {
            if (checked && !recordRealtimeResultsEnabled) {
                button.setChecked(false);
                Toast.makeText(this,
                        "Enable realtime result recording before multi-model research mode",
                        Toast.LENGTH_SHORT).show();
                return;
            }
            multiModelResearchEnabled = checked;
            getSharedPreferences(PREFS_NAME, MODE_PRIVATE).edit()
                    .putBoolean(KEY_MULTI_MODEL_RESEARCH, checked).apply();
            updateResearchModelControls();
            if (checked && btnSelectResearchModels != null) {
                btnSelectResearchModels.post(this::showResearchModelDialog);
            }
        });
        switchControlledComparison.setChecked(controlledComparisonEnabled);
        switchControlledComparison.setOnCheckedChangeListener((button, checked) -> {
            controlledComparisonEnabled = checked;
            getSharedPreferences(PREFS_NAME, MODE_PRIVATE).edit()
                    .putBoolean(KEY_CONTROLLED_COMPARISON, checked).apply();
            updateResearchModelControls();
        });
        btnSelectResearchModels.setOnClickListener(v -> showResearchModelDialog());
        switchFullGnssTracking.setEnabled(Build.VERSION.SDK_INT >= Build.VERSION_CODES.S);
        switchFullGnssTracking.setChecked(fullGnssTrackingEnabled);
        switchFullGnssTracking.setOnCheckedChangeListener((button, checked) -> {
            if (checked && Build.VERSION.SDK_INT < Build.VERSION_CODES.S) {
                button.setChecked(false);
                return;
            }
            fullGnssTrackingEnabled = checked;
            getSharedPreferences(PREFS_NAME, MODE_PRIVATE).edit()
                    .putBoolean(KEY_FULL_GNSS_TRACKING, checked).apply();
        });
        updateNtripSettingsButton();
        if (btnNtripSettings != null) {
            btnNtripSettings.setOnClickListener(v -> showNtripSettingsDialog());
        }
        updateRtGimStatusView();
        btnStartRealTime.setOnClickListener(v -> startRealTimeSpp());
        btnStopRealTime.setOnClickListener(v -> stopRealTimeSpp());
        btnExportRealtimeSession.setOnClickListener(v -> exportLastRealtimeSession());
        if (captureService != null) {
            updateCaptureControls(captureService.isRealtimeActive(),
                    captureService.isLoggingActive(),
                    captureService.isPreviewActive(),
                    captureService.isCaptureRegistered(),
                    captureService.getCaptureSummary());
        }
        if (lastRealtimeResult != null) {
            displayRealtimeResult(lastRealtimeResult, lastRealtimeSolvedAtMillis);
            if (realtimeTrajectoryView != null) realtimeTrajectoryView.addSpp(lastRealtimeResult);
        }

        updateRealtimeRecordControls();
        updateResearchModelControls();
    }

    public void unbindRealtimeViews() {
        btnAdvancedSettingsToggle = null;
        layoutAdvancedSettings = null;
        btnNtripSettings = null;
        btnStartRealTime = null;
        btnStopRealTime = null;
        btnExportRealtimeSession = null;
        tvResultRealtime = null;
        tvRealTimeStatus = null;
        tvRealtimeRecordStatus = null;
        tvRtGimStatus = null;
        spinnerRtGimProduct = null;
        spinnerSnrThreshold = null;
        spinnerWarmupEpochs = null;
        switchRecordRealtimeResults = null;
        switchMultiModelResearch = null;
        switchControlledComparison = null;
        switchFullGnssTracking = null;
        realtimeTrajectoryView = null;
        btnSelectResearchModels = null;
        tvResearchModelsSummary = null;
        etElMaskDeg = null;
    }

    public void setRealtimePageVisible(boolean visible) {
        realtimePageVisible = visible;
        if (visible && lastRealtimeResult != null) {
            displayRealtimeResult(lastRealtimeResult, lastRealtimeSolvedAtMillis);
        }
    }

    public void bindLogViews(@NonNull View root) {
        btnStartPreview = root.findViewById(R.id.btnStartPreview);
        btnStopPreview = root.findViewById(R.id.btnStopPreview);
        btnStartFileLog = root.findViewById(R.id.btnStartFileLog);
        btnStopFileLog = root.findViewById(R.id.btnStopFileLog);
        btnClearLog = root.findViewById(R.id.btnClearLog);
        tvCaptureStatus = root.findViewById(R.id.tvCaptureStatus);
        tvFileLogStatus = root.findViewById(R.id.tvFileLogStatus);
        tvRawMeasurementLog = root.findViewById(R.id.tvRawMeasurementLog);
        // The selectable live preview contains tens of thousands of characters and many
        // spans. Saving it through FragmentManager previously produced a 700 KiB fragment
        // state and crashed Activity.onStop() with TransactionTooLargeException. It is a
        // disposable preview; the lossless GNSS file logger remains unaffected.
        excludeLargeTextFromSavedState(tvRawMeasurementLog);
        scrollRawMeasurementLog = root.findViewById(R.id.scrollRawMeasurementLog);
        switchLiveDisplay = root.findViewById(R.id.switchLiveDisplay);
        switchShowRaw = root.findViewById(R.id.switchShowRaw);
        switchShowNav = root.findViewById(R.id.switchShowNav);
        switchShowStatus = root.findViewById(R.id.switchShowStatus);
        switchShowNmea = root.findViewById(R.id.switchShowNmea);
        switchAutoScroll = root.findViewById(R.id.switchAutoScroll);
        switchExportRinexObs=root.findViewById(R.id.switchExportRinexObs);
        switchExportRinexNav=root.findViewById(R.id.switchExportRinexNav);
        RinexExportOptions export=RinexExportOptions.load(this);
        switchExportRinexObs.setChecked(export.observation);
        switchExportRinexNav.setChecked(export.navigation);
        switchExportRinexObs.setOnCheckedChangeListener((button,checked)->
                RinexExportOptions.save(this,checked,switchExportRinexNav.isChecked()));
        switchExportRinexNav.setOnCheckedChangeListener((button,checked)->
                RinexExportOptions.save(this,switchExportRinexObs.isChecked(),checked));

        updatingLogControls = true;
        switchLiveDisplay.setChecked(logDisplayEnabled);
        switchShowRaw.setChecked(logShowRaw);
        switchShowNav.setChecked(logShowNav);
        switchShowStatus.setChecked(logShowStatus);
        switchShowNmea.setChecked(logShowNmea);
        switchAutoScroll.setChecked(logAutoScroll);
        updatingLogControls = false;

        btnStartPreview.setOnClickListener(v -> startPreviewCapture());
        btnStopPreview.setOnClickListener(v -> stopPreviewCapture());
        btnStartFileLog.setOnClickListener(v -> startFileLog());
        btnStopFileLog.setOnClickListener(v -> stopFileLog());
        btnClearLog.setOnClickListener(v -> {
            if (rawUiLogger != null) rawUiLogger.clear();
        });

        switchLiveDisplay.setOnCheckedChangeListener((button, checked) -> {
            if (!updatingLogControls) {
                logDisplayEnabled = checked;
                updateLogUiActivation();
            }
        });
        switchShowRaw.setOnCheckedChangeListener((button, checked) -> {
            logShowRaw = checked;
            if (rawUiLogger != null) rawUiLogger.setShowMeasurements(checked);
        });
        switchShowNav.setOnCheckedChangeListener((button, checked) -> {
            logShowNav = checked;
            if (rawUiLogger != null) rawUiLogger.setShowNavigation(checked);
        });
        switchShowStatus.setOnCheckedChangeListener((button, checked) -> {
            logShowStatus = checked;
            if (rawUiLogger != null) rawUiLogger.setShowStatus(checked);
        });
        switchShowNmea.setOnCheckedChangeListener((button, checked) -> {
            logShowNmea = checked;
            if (rawUiLogger != null) rawUiLogger.setShowNmea(checked);
        });
        switchAutoScroll.setOnCheckedChangeListener((button, checked) -> {
            logAutoScroll = checked;
            if (rawUiLogger != null) rawUiLogger.setAutoScroll(checked);
        });

        if (rawUiLogger != null) {
            rawUiLogger.setLogView(tvRawMeasurementLog, scrollRawMeasurementLog);
            rawUiLogger.setShowMeasurements(switchShowRaw.isChecked());
            rawUiLogger.setShowNavigation(switchShowNav.isChecked());
            rawUiLogger.setShowStatus(switchShowStatus.isChecked());
            rawUiLogger.setShowNmea(switchShowNmea.isChecked());
            rawUiLogger.setAutoScroll(switchAutoScroll.isChecked());
        }
        if (captureService != null) {
            updateCaptureControls(captureService.isRealtimeActive(),
                    captureService.isLoggingActive(),
                    captureService.isPreviewActive(),
                    captureService.isCaptureRegistered(),
                    captureService.getCaptureSummary());
        } else {
            updateLogUiActivation();
        }
    }

    public void setLogPageVisible(boolean visible) {
        logPageVisible = visible;
        updateLogUiActivation();
    }

    public void unbindLogViews() {
        logPageVisible = false;
        if (rawUiLogger != null) {
            rawUiLogger.setActive(false);
            rawUiLogger.setLogView(null, null);
        }
        btnStartPreview = null;
        btnStopPreview = null;
        btnStartFileLog = null;
        switchExportRinexObs=null;
        switchExportRinexNav=null;
        btnStopFileLog = null;
        btnClearLog = null;
        tvCaptureStatus = null;
        tvFileLogStatus = null;
        tvRawMeasurementLog = null;
        scrollRawMeasurementLog = null;
        switchLiveDisplay = null;
        switchShowRaw = null;
        switchShowNav = null;
        switchShowStatus = null;
        switchShowNmea = null;
        switchAutoScroll = null;
    }

    private void updateLogUiActivation() {
        boolean displayEnabled = logDisplayEnabled;
        boolean captureRegistered = captureService != null && captureService.isCaptureRegistered();
        if (rawUiLogger != null) {
            rawUiLogger.setActive(logPageVisible && displayEnabled && captureRegistered);
        }
    }

    private static void excludeLargeTextFromSavedState(@Nullable TextView view) {
        if (view == null) return;
        view.setFreezesText(false);
        view.setSaveEnabled(false);
        view.setSaveFromParentEnabled(false);
    }

    private void startPreviewCapture() {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.N) return;
        if (captureService == null) {
            bindCaptureService();
            Toast.makeText(this, "GNSS capture service is connecting; please try again",
                    Toast.LENGTH_SHORT).show();
            return;
        }
        if (ContextCompat.checkSelfPermission(this, Manifest.permission.ACCESS_FINE_LOCATION)
                != PackageManager.PERMISSION_GRANTED) {
            ActivityCompat.requestPermissions(this,
                    new String[]{Manifest.permission.ACCESS_COARSE_LOCATION,
                            Manifest.permission.ACCESS_FINE_LOCATION}, REQUEST_LOCATION);
            return;
        }
        boolean started;
        try {
            started = captureService.startPreview();
        } catch (RuntimeException e) {
            Log.e(TAG, "start standalone GNSS preview", e);
            started = false;
        }
        if (!started) {
            Toast.makeText(this, "Unable to start GNSS capture", Toast.LENGTH_LONG).show();
        }
    }

    private void stopPreviewCapture() {
        if (captureService == null) return;
        captureService.stopPreview();
        if (captureService.isRealtimeActive()) {
            Toast.makeText(this,
                    "Standalone capture stopped; Raw/Nav remain active for realtime SPP.",
                    Toast.LENGTH_SHORT).show();
        } else if (captureService.isLoggingActive()) {
            Toast.makeText(this,
                    "Standalone capture stopped; GNSS remains active for file logging.",
                    Toast.LENGTH_SHORT).show();
        }
    }

    private void setupRealtimeAdvancedControls() {
        if (layoutAdvancedSettings != null) {
            layoutAdvancedSettings.setVisibility(View.GONE);
        }
        if (btnAdvancedSettingsToggle != null) {
            btnAdvancedSettingsToggle.setText("Advanced Settings");
            btnAdvancedSettingsToggle.setOnClickListener(v -> {
                if (layoutAdvancedSettings == null) return;
                boolean show = layoutAdvancedSettings.getVisibility() != View.VISIBLE;
                layoutAdvancedSettings.setVisibility(show ? View.VISIBLE : View.GONE);
                btnAdvancedSettingsToggle.setText("Advanced Settings");
            });
        }
    }

    private void setupRealtimeOptionSpinners() {
        setupRealtimeGimProductSpinner();
        setSpinnerItems(spinnerSnrThreshold, new String[]{
                "20 dB-Hz", "25 dB-Hz (Recommended)", "30 dB-Hz", "35 dB-Hz", "40 dB-Hz"
        }, 1);
        setSpinnerItems(spinnerWarmupEpochs, new String[]{
                "1 epoch (Recommended)", "3 epochs", "5 epochs", "10 epochs"
        }, 0);
    }

    private void setupRealtimeGimProductSpinner() {
        if (spinnerRtGimProduct == null) return;
        RealtimeGimManager.Product[] products = RealtimeGimManager.Product.values();
        String[] labels = new String[products.length];
        int selectedIndex = 0;
        for (int i = 0; i < products.length; i++) {
            labels[i] = products[i].optionLabel(products[i] == RealtimeGimManager.Product.IRTG);
            if (products[i] == selectedRtGimProduct) selectedIndex = i;
        }
        updatingRtGimProductSelection = true;
        setSpinnerItems(spinnerRtGimProduct, labels, selectedIndex);
        updatingRtGimProductSelection = false;
        spinnerRtGimProduct.setOnItemSelectedListener(new AdapterView.OnItemSelectedListener() {
            @Override
            public void onItemSelected(AdapterView<?> parent, View view, int position, long id) {
                if (updatingRtGimProductSelection || position < 0 || position >= products.length) {
                    return;
                }
                selectedRtGimProduct = products[position];
                saveRealtimeGimProductPref(selectedRtGimProduct);
                updateRtGimStatusView();
            }

            @Override
            public void onNothingSelected(AdapterView<?> parent) {
                // Keep the previously selected product.
            }
        });
        updateRtGimProductControls(realTimeRunning);
    }

    @NonNull
    private RealtimeGimManager.Product loadRealtimeGimProductPref() {
        SharedPreferences prefs = getSharedPreferences(PREFS_NAME, MODE_PRIVATE);
        return RealtimeGimManager.Product.fromId(
                prefs.getString(KEY_RT_GIM_PRODUCT, RealtimeGimManager.Product.IRTG.id));
    }

    private void saveRealtimeGimProductPref(@NonNull RealtimeGimManager.Product product) {
        getSharedPreferences(PREFS_NAME, MODE_PRIVATE)
                .edit()
                .putString(KEY_RT_GIM_PRODUCT, product.id)
                .apply();
    }

    private int loadIonoModelPref() {
        int saved = getSharedPreferences(PREFS_NAME, MODE_PRIVATE)
                .getInt(KEY_IONO_MODEL, IonoSppNative.IONO_OFF);
        for (int value : IONO_MODEL_VALUES) {
            if (value == saved) return saved;
        }
        return IonoSppNative.IONO_OFF;
    }

    private void saveIonoModelPref(int ionoModel) {
        getSharedPreferences(PREFS_NAME, MODE_PRIVATE)
                .edit()
                .putInt(KEY_IONO_MODEL, ionoModel)
                .apply();
    }

    private int loadExternalDcbModePref() {
        int saved = getSharedPreferences(PREFS_NAME, MODE_PRIVATE)
                .getInt(KEY_EXTERNAL_DCB_MODE, IonoSppNative.EXTERNAL_DCB_DISABLED);
        if (saved == IonoSppNative.EXTERNAL_DCB_SELECTED_ONLY ||
                saved == IonoSppNative.EXTERNAL_DCB_AUTO) {
            return saved;
        }
        return IonoSppNative.EXTERNAL_DCB_DISABLED;
    }

    private void saveExternalDcbModePref(int mode) {
        getSharedPreferences(PREFS_NAME, MODE_PRIVATE)
                .edit()
                .putInt(KEY_EXTERNAL_DCB_MODE, mode)
                .apply();
    }

    private void setupExternalDcbModeSpinner() {
        if (spinnerExternalDcbMode == null) return;
        setSpinnerItems(spinnerExternalDcbMode, new String[]{
                "Disabled (paper main experiment)",
                "Selected file set only",
                "Automatic search"
        }, selectedExternalDcbMode);
        spinnerExternalDcbMode.setOnItemSelectedListener(
                new AdapterView.OnItemSelectedListener() {
                    @Override
                    public void onItemSelected(AdapterView<?> parent, View view,
                                               int position, long id) {
                        selectedExternalDcbMode = position;
                        saveExternalDcbModePref(position);
                        updateExternalDcbControls();
                    }

                    @Override
                    public void onNothingSelected(AdapterView<?> parent) {
                        // Keep the saved policy.
                    }
                });
    }

    private void updateExternalDcbControls() {
        boolean enabled = selectedExternalDcbMode != IonoSppNative.EXTERNAL_DCB_DISABLED;
        if (btnSelectDcb != null) btnSelectDcb.setEnabled(enabled);
        if (tvDcbFile != null) tvDcbFile.setAlpha(enabled ? 1.0f : 0.55f);
        if (tvExternalDcbPolicy == null) return;
        if (selectedExternalDcbMode == IonoSppNative.EXTERNAL_DCB_SELECTED_ONLY) {
            tvExternalDcbPolicy.setText(
                    "Only the selected legacy .dcb file set is loaded; one or more files are required. " +
                    "IONEX-header P1-P2 DCB remains common to every model.");
        } else if (selectedExternalDcbMode == IonoSppNative.EXTERNAL_DCB_AUTO) {
            tvExternalDcbPolicy.setText(
                    "Load every member of the selected legacy .dcb file set first, then search the observation/navigation " +
                    "directories when needed. IONEX-header P1-P2 DCB remains common to every model.");
        } else {
            tvExternalDcbPolicy.setText(
                    "External legacy .dcb loading is disabled; the selected file and directory search " +
                    "are ignored. IONEX-header P1-P2 DCB remains common to every model.");
        }
    }

    private boolean validateExternalDcbConfiguration() {
        if (selectedExternalDcbMode != IonoSppNative.EXTERNAL_DCB_SELECTED_ONLY) {
            return true;
        }
        if (dcbFilePath == null || dcbFilePath.isEmpty()) {
            Toast.makeText(this, "Selected-file-set DCB mode requires one or more .dcb files",
                    Toast.LENGTH_LONG).show();
            return false;
        }
        if (!LegacyDcbFileSet.readableForApp(dcbFilePath)) {
            Toast.makeText(this, "One or more selected DCB files are missing or unreadable",
                    Toast.LENGTH_LONG).show();
            return false;
        }
        return true;
    }

    private void updateRtGimProductControls(boolean realtimeActive) {
        if (spinnerRtGimProduct != null) {
            spinnerRtGimProduct.setEnabled(realtimeSelectionContains(IonoSppNative.IONO_RT_GIM)
                    && !realtimeActive && !rtGimPrepareInProgress);
        }
    }

    private void updateRtGimStatusView() {
        if (tvRtGimStatus == null) return;
        if (realtimeGimManager != null) {
            RealtimeGimManager.Status status = realtimeGimManager.getStatus(selectedRtGimProduct);
            String state = status.path == null || status.path.isEmpty()
                    ? "Not ready"
                    : (status.pendingActivation ? "Preparing" : "Ready");
            tvRtGimStatus.setText("RT-GIM product: " + selectedRtGimProduct.id + " | " + state);
        } else {
            tvRtGimStatus.setText("RT-GIM: unavailable on this Android version");
        }
    }

    private void showNtripSettingsDialog() {
        LinearLayout box = new LinearLayout(this);
        box.setOrientation(LinearLayout.VERTICAL);
        int pad = (int) (16 * getResources().getDisplayMetrics().density);
        box.setPadding(pad, pad / 2, pad, 0);
        android.widget.ScrollView scroll = new android.widget.ScrollView(this);
        scroll.addView(box);

        TextView endpoint = new TextView(this);
        endpoint.setText("Host: " + NTRIP_HOST + "\n"
                + "Port: " + NTRIP_PORT + "\n"
                + "Ntrip-Version: " + DEFAULT_NTRIP_VERSION + "\n"
                + "Mountpoint: " + NTRIP_MOUNTPOINT);
        endpoint.setPadding(0, 0, 0, pad / 2);
        box.addView(endpoint);

        TextView userLabel = new TextView(this);
        userLabel.setText("Username");
        box.addView(userLabel);
        EditText userInput = new EditText(this);
        userInput.setSingleLine(true);
        userInput.setHint("CDDIS username");
        userInput.setInputType(android.text.InputType.TYPE_CLASS_TEXT
                | android.text.InputType.TYPE_TEXT_VARIATION_EMAIL_ADDRESS);
        userInput.setText(ntripUsername);
        box.addView(userInput);

        TextView passLabel = new TextView(this);
        passLabel.setText("Password");
        box.addView(passLabel);
        EditText passInput = new EditText(this);
        passInput.setSingleLine(true);
        passInput.setHint("CDDIS password");
        passInput.setInputType(android.text.InputType.TYPE_CLASS_TEXT
                | android.text.InputType.TYPE_TEXT_VARIATION_PASSWORD);
        passInput.setText(ntripPassword);
        box.addView(passInput);

        TextView testStatus = new TextView(this);
        testStatus.setText(ntripCredentialStatusText());
        testStatus.setPadding(0, pad / 2, 0, pad / 4);
        box.addView(testStatus);

        Button testButton = new Button(this);
        testButton.setText("SAVE AND TEST CDDIS CONNECTION");
        testButton.setOnClickListener(v -> {
            String user = userInput.getText() != null
                    ? userInput.getText().toString().trim() : "";
            String password = passInput.getText() != null
                    ? passInput.getText().toString() : "";
            saveAndTestNtripConnectionAsync(user, password, testStatus, testButton);
        });
        box.addView(testButton);

        new AlertDialog.Builder(this)
                .setTitle("NTRIP Settings")
                .setView(scroll)
                .setPositiveButton("Save only", (dialog, which) -> {
                    String candidateUsername = userInput.getText() != null
                            ? userInput.getText().toString().trim() : "";
                    String candidatePassword = passInput.getText() != null
                            ? passInput.getText().toString() : "";
                    try {
                        NtripRequestBuilder.buildForApp(NTRIP_HOST, NTRIP_MOUNTPOINT,
                                DEFAULT_NTRIP_VERSION, candidateUsername, candidatePassword, null);
                        NtripCredentialStore.Credentials saved = ntripCredentialStore.save(
                                true, candidateUsername, candidatePassword);
                        applyNtripCredentials(saved);
                        if (realTimeRunning) {
                            stopAllNtripMonitoring();
                            nativeLib.setRtcmBroadcastMonitorState("CREDENTIALS_UNVERIFIED");
                            nativeLib.setRtcmBroadcastMonitorLastError(
                                    "NTRIP credentials changed; Save and Test before reconnecting");
                        }
                        if (!candidatePassword.equals(candidatePassword.trim())) {
                            Toast.makeText(this,
                                    "NTRIP password contains leading or trailing whitespace.",
                                    Toast.LENGTH_LONG).show();
                        }
                        Toast.makeText(this,
                                "NTRIP credentials saved but not verified.",
                                Toast.LENGTH_LONG).show();
                    } catch (Exception error) {
                        Toast.makeText(this, "NTRIP settings were not saved: "
                                + error.getMessage(), Toast.LENGTH_LONG).show();
                    }
                    updateNtripSettingsButton();
                })
                .setNeutralButton("Clear", (dialog, which) -> {
                    ntripCredentialStore.clear();
                    applyNtripCredentials(ntripCredentialStore.load());
                    if (realTimeRunning) {
                        stopAllNtripMonitoring();
                        nativeLib.setRtcmBroadcastMonitorState("DISABLED");
                        nativeLib.setRtcmBroadcastMonitorLastError("");
                    }
                    updateNtripSettingsButton();
                })
                .setNegativeButton("Cancel", null)
                .show();
    }

    private void applyNtripCredentials(@NonNull NtripCredentialStore.Credentials credentials) {
        ntripEnabled = credentials.enabled;
        ntripUsername = credentials.username;
        ntripPassword = credentials.password;
        ntripCredentialRevision = credentials.revision;
        ntripVerifiedRevision = credentials.verifiedRevision;
        ntripVerifiedAtUtcMs = credentials.verifiedAtUtcMs;
    }

    private boolean isNtripCredentialsVerified() {
        return ntripEnabled && !ntripCredentialRevision.isEmpty()
                && ntripCredentialRevision.equals(ntripVerifiedRevision)
                && !ntripUsername.trim().isEmpty() && !ntripPassword.isEmpty();
    }

    @NonNull
    private String ntripCredentialStatusText() {
        if (!ntripEnabled || ntripUsername.trim().isEmpty() || ntripPassword.isEmpty()) {
            return "Enter your Earthdata credentials, then tap Save and Test to verify access to the CDDIS RTCM stream.";
        }
        if (isNtripCredentialsVerified()) {
            return "Saved credentials are verified for the CDDIS RTCM stream.";
        }
        return "Credentials are saved but unverified. Use Save and Test before realtime SPP.";
    }

    private void updateNtripSettingsButton() {
        if (btnNtripSettings == null) return;
        String state = !ntripEnabled ? "DISABLED"
                : (isNtripCredentialsVerified() ? "VERIFIED"
                : (!ntripUsername.trim().isEmpty() && !ntripPassword.isEmpty()
                ? "SAVED UNVERIFIED" : "ACCOUNT REQUIRED"));
        btnNtripSettings.setText("NTRIP SETTINGS (" + state + ")");
    }

    private void saveAndTestNtripConnectionAsync(@NonNull String username,
                                                 @NonNull String password,
                                                 @NonNull TextView statusView,
                                                 @NonNull Button testButton) {
        testButton.setEnabled(false);
        statusView.setText("Saving, reloading, and testing TLS/authentication/RTCM...");
        if (realTimeRunning) {
            stopAllNtripMonitoring();
            nativeLib.setRtcmBroadcastMonitorState("VERIFYING_CREDENTIALS");
            nativeLib.setRtcmBroadcastMonitorLastError("");
        }
        ntripProbeExecutor.execute(() -> {
            NtripCredentialStore.Credentials loaded;
            NtripProbeResult result;
            try {
                NtripRequestBuilder.buildForApp(NTRIP_HOST, NTRIP_MOUNTPOINT,
                        DEFAULT_NTRIP_VERSION, username, password, null);
                NtripCredentialStore.Credentials saved = ntripCredentialStore.save(
                        true, username, password);
                loaded = ntripCredentialStore.load();
                if (!saved.revision.equals(loaded.revision)
                        || !username.equals(loaded.username)
                        || !password.equals(loaded.password)) {
                    throw new IOException("Saved NTRIP credentials did not round-trip exactly");
                }
                logNtripEvent("NTRIP_PROBE_START",
                        "credential_revision=" + loaded.revision + " endpoint="
                                + NTRIP_HOST + ":" + NTRIP_PORT + "/" + NTRIP_MOUNTPOINT
                                + " auth_scheme=Basic auth_charset=ISO-8859-1"
                                + " user_agent=" + NtripRequestBuilder.USER_AGENT
                                + " username_chars=" + loaded.username.length()
                                + " username_trimmed="
                                + loaded.username.equals(loaded.username.trim())
                                + " gga=false");
                result = probeNtripConnection(loaded.username, loaded.password);
                if (result.success) {
                    if (!ntripCredentialStore.markVerified(loaded.revision)) {
                        result = NtripProbeResult.failure(
                                "CDDIS stream was valid, but credentials changed during the test; test again.");
                    }
                }
                loaded = ntripCredentialStore.load();
            } catch (Exception error) {
                loaded = ntripCredentialStore.load();
                result = NtripProbeResult.failure("CDDIS test failed: " + safeNtripMessage(error));
            }
            final NtripCredentialStore.Credentials finalCredentials = loaded;
            final NtripProbeResult finalResult = result;
            mainHandler.post(() -> {
                if (isFinishing() || isDestroyed()) return;
                applyNtripCredentials(finalCredentials);
                statusView.setText(finalResult.message);
                testButton.setEnabled(true);
                updateNtripSettingsButton();
                logNtripEvent(finalResult.success ? "NTRIP_PROBE_VERIFIED" : "NTRIP_PROBE_FAILED",
                        "credential_revision=" + finalCredentials.revision
                                + " success=" + finalResult.success);
                if (finalResult.success && realTimeRunning) {
                    startRtcmBroadcastMonitorIfConfigured();
                    Toast.makeText(this,
                            "Verified credentials applied; realtime NTRIP restarted.",
                            Toast.LENGTH_LONG).show();
                }
            });
        });
    }

    private static final class NtripProbeResult {
        final boolean success;
        @NonNull final String message;

        private NtripProbeResult(boolean success, @NonNull String message) {
            this.success = success;
            this.message = message;
        }

        @NonNull
        static NtripProbeResult success(@NonNull String message) {
            return new NtripProbeResult(true, message);
        }

        @NonNull
        static NtripProbeResult failure(@NonNull String message) {
            return new NtripProbeResult(false, message);
        }
    }

    @NonNull
    private NtripProbeResult probeNtripConnection(@NonNull String username,
                                                  @NonNull String password) {
        SSLSocket socket = null;
        Socket transport = null;
        try {
            byte[] request = NtripRequestBuilder.buildForApp(
                    NTRIP_HOST, NTRIP_MOUNTPOINT, DEFAULT_NTRIP_VERSION,
                    username, password, null);
            SSLSocketFactory factory = (SSLSocketFactory) SSLSocketFactory.getDefault();
            transport = new Socket();
            transport.connect(new InetSocketAddress(NTRIP_HOST, NTRIP_PORT),
                    NtripEndpoint.CONNECT_TIMEOUT_MS);
            socket = (SSLSocket) factory.createSocket(transport, NTRIP_HOST, NTRIP_PORT, true);
            transport = null;
            socket.setSoTimeout(60_000);
            SSLParameters parameters = socket.getSSLParameters();
            parameters.setEndpointIdentificationAlgorithm("HTTPS");
            socket.setSSLParameters(parameters);
            socket.startHandshake();

            OutputStream output = socket.getOutputStream();
            output.write(request);
            output.flush();

            InputStream input = socket.getInputStream();
            byte[] buffer = new byte[4096];
            NtripResponseHeader.ReadResult ingress = NtripResponseHeader.read(
                    input, buffer, () -> true, "CDDIS closed before the response header");
            NtripResponseHeader response = ingress.header;
            int probe = NtripResponseHeader.probeDecisionForApp(response.statusCode, 0);
            if (probe == NtripResponseHeader.PROBE_AUTH_FAILURE || probe == NtripResponseHeader.PROBE_HTTP_FAILURE) {
                String diagnostic = probe == NtripResponseHeader.PROBE_AUTH_FAILURE
                        ? " " + response.safeAuthenticationDiagnostic() : "";
                return NtripProbeResult.failure(
                        "CDDIS test failed: HTTP " + response.statusCode + diagnostic);
            }

            try (Rtcm3FrameScanner scanner = Rtcm3FrameScanner.forApp();
                 NtripHttpBodyDecoder decoder = NtripHttpBodyDecoder.forApp(response.isChunked())) {
                NtripHttpBodyDecoder.Consumer consumer = scanner::accept;
                if (ingress.bodyPrefix.length > 0) {
                    decoder.accept(ingress.bodyPrefix, 0, ingress.bodyPrefix.length, consumer);
                }
                while (NtripResponseHeader.needsProbeBytes(scanner.validFrames(), scanner.receivedBytes())) {
                    int count = input.read(buffer);
                    if (count <= 0) break;
                    decoder.accept(buffer, 0, count, consumer);
                }
                if (NtripResponseHeader.probeDecisionForApp(response.statusCode, scanner.validFrames())
                        != NtripResponseHeader.PROBE_VERIFIED) {
                    return NtripProbeResult.failure(
                            "CDDIS HTTP 200, but no valid RTCM3 frame was received (bytes="
                                    + scanner.receivedBytes() + ").");
                }
                return NtripProbeResult.success(
                        "CDDIS VERIFIED: HTTP 200, RTCM bytes=" + scanner.receivedBytes()
                                + ", valid frames=" + scanner.validFrames()
                                + ", types=" + scanner.messageTypesText());
            }
        } catch (Exception error) {
            return NtripProbeResult.failure("CDDIS test failed: " + safeNtripMessage(error));
        } finally {
            if (socket != null) {
                try {
                    socket.close();
                } catch (Exception ignored) {
                }
            }
            if (transport != null) {
                try {
                    transport.close();
                } catch (Exception ignored) {
                }
            }
        }
    }

    @NonNull
    private static String safeNtripMessage(@NonNull Throwable error) {
        String message = error.getMessage();
        if (message == null || message.trim().isEmpty()) message = error.getClass().getSimpleName();
        message = message.replace('\r', ' ').replace('\n', ' ').trim();
        return message.length() > 160 ? message.substring(0, 160) : message;
    }

    private void setSpinnerItems(@Nullable Spinner spinner, @NonNull String[] items, int selectedIndex) {
        if (spinner == null) return;
        ArrayAdapter<String> adapter = new ArrayAdapter<>(this,
                R.layout.spinner_item, items);
        adapter.setDropDownViewResource(R.layout.spinner_dropdown_item);
        spinner.setAdapter(adapter);
        if (selectedIndex >= 0 && selectedIndex < items.length) {
            spinner.setSelection(selectedIndex);
        }
    }

    private void setupSpinner() {
        if (spinnerIonoModel == null) return;
        ArrayAdapter<String> adapter = new ArrayAdapter<>(this,
                R.layout.spinner_item,
                RealtimeIonoModelCatalog.allDisplayNames());
        adapter.setDropDownViewResource(R.layout.spinner_dropdown_item);
        spinnerIonoModel.setAdapter(adapter);

        int selectedPosition = 0;
        for (int i = 0; i < IONO_MODEL_VALUES.length; i++) {
            if (IONO_MODEL_VALUES[i] == selectedIonoModel) {
                selectedPosition = i;
                break;
            }
        }
        spinnerIonoModel.setSelection(selectedPosition);

        spinnerIonoModel.setOnItemSelectedListener(new AdapterView.OnItemSelectedListener() {
            @Override
            public void onItemSelected(AdapterView<?> parent, View view, int position, long id) {
                if (position < IONO_MODEL_VALUES.length) {
                    selectedIonoModel = IONO_MODEL_VALUES[position];
                    saveIonoModelPref(selectedIonoModel);
                    updateResearchModelControls();
                    updateRtGimProductControls(realTimeRunning);
                    updatePostFileVisibility();
                }
            }

            @Override
            public void onNothingSelected(AdapterView<?> parent) {
                selectedIonoModel = IonoSppNative.IONO_OFF;
                saveIonoModelPref(selectedIonoModel);
                updateResearchModelControls();
                updateRtGimProductControls(realTimeRunning);
                updatePostFileVisibility();
            }
        });
    }

    private void checkAndRequestPermissions() {
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.M) {
            List<String> permissionsNeeded = new ArrayList<>();

            if (ContextCompat.checkSelfPermission(this, Manifest.permission.ACCESS_COARSE_LOCATION)
                    != PackageManager.PERMISSION_GRANTED) {
                permissionsNeeded.add(Manifest.permission.ACCESS_COARSE_LOCATION);
            }
            if (ContextCompat.checkSelfPermission(this, Manifest.permission.ACCESS_FINE_LOCATION)
                    != PackageManager.PERMISSION_GRANTED) {
                permissionsNeeded.add(Manifest.permission.ACCESS_FINE_LOCATION);
            }

            if (!permissionsNeeded.isEmpty()) {
                ActivityCompat.requestPermissions(this,
                        permissionsNeeded.toArray(new String[0]),
                        REQUEST_PERMISSION);
                return;
            }
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU
                    && ContextCompat.checkSelfPermission(this, Manifest.permission.POST_NOTIFICATIONS)
                    != PackageManager.PERMISSION_GRANTED) {
                ActivityCompat.requestPermissions(this,
                        new String[]{Manifest.permission.POST_NOTIFICATIONS},
                        REQUEST_NOTIFICATIONS);
            }
        }
    }

    private void startRealTimeSpp() {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.N) {
            Toast.makeText(this, "Need Android 7.0 (API 24) or above", Toast.LENGTH_SHORT).show();
            return;
        }
        if (captureService == null) {
            bindCaptureService();
            Toast.makeText(this, "GNSS capture service is connecting; please try again", Toast.LENGTH_SHORT).show();
            return;
        }
        if ((navFilePath == null || navFilePath.isEmpty()) && !isNtripBroadcastConfigured()) {
            Toast.makeText(this, "No RINEX/NTRIP nav source selected; waiting for Android GPS L1 C/A ephemeris", Toast.LENGTH_LONG).show();
        }
        if (ContextCompat.checkSelfPermission(this, Manifest.permission.ACCESS_FINE_LOCATION)
                != PackageManager.PERMISSION_GRANTED) {
            ActivityCompat.requestPermissions(this,
                    new String[]{Manifest.permission.ACCESS_COARSE_LOCATION,
                            Manifest.permission.ACCESS_FINE_LOCATION}, REQUEST_LOCATION);
            Toast.makeText(this, "Location permission is required for raw GNSS measurements", Toast.LENGTH_SHORT).show();
            return;
        }
        if (realtimeSelectionContains(IonoSppNative.IONO_RT_GIM)) {
            prepareRealtimeGimAndStart();
            return;
        }
        startRealTimeSppResolved(selectedIonoModel, null, null);
    }

    private void prepareRealtimeGimAndStart() {
        if (realtimeGimManager == null || rtGimPrepareInProgress) {
            if (realtimeGimManager == null) {
                Toast.makeText(this, "RT-GIM manager is not available", Toast.LENGTH_SHORT).show();
            }
            return;
        }
        final RealtimeGimManager.Product product = selectedRtGimProduct;
        final int generation = ++rtGimStartGeneration;
        rtGimPrepareInProgress = true;
        if (btnStartRealTime != null) btnStartRealTime.setEnabled(false);
        if (spinnerIonoModel != null) spinnerIonoModel.setEnabled(false);
        updateRtGimProductControls(false);
        if (tvRtGimStatus != null) {
            tvRtGimStatus.setText("RT-GIM Product: " + product.id + " | preparing/downloading...");
        }
        if (tvRealTimeStatus != null) {
            tvRealTimeStatus.setText("Realtime SPP: preparing " + product.id + " RT-GIM product...");
        }
        realtimeGimManager.ensureReadyAsync(product, result -> runOnUiThread(() -> {
            if (generation != rtGimStartGeneration || isFinishing() || isDestroyed()) return;
            rtGimPrepareInProgress = false;
            if (btnStartRealTime != null) btnStartRealTime.setEnabled(true);
            if (spinnerIonoModel != null) spinnerIonoModel.setEnabled(!realTimeRunning);
            updateRtGimProductControls(realTimeRunning);
            updateRtGimStatusView();
            if (!result.success || result.ionexPath == null
                    || !new File(result.ionexPath).isFile()) {
                String userMessage = "Unable to prepare the ionospheric product. Check the network and try again.";
                if (tvRealTimeStatus != null) {
                    tvRealTimeStatus.setText(userMessage);
                }
                Toast.makeText(this, userMessage, Toast.LENGTH_LONG).show();
                return;
            }
            if (!realtimeSelectionContains(IonoSppNative.IONO_RT_GIM)
                    || selectedRtGimProduct != product) {
                if (tvRealTimeStatus != null) {
                    tvRealTimeStatus.setText("Realtime SPP: RT-GIM selection changed; start cancelled.");
                }
                return;
            }
            if (result.usedCachedProduct) {
                Toast.makeText(this, result.message, Toast.LENGTH_LONG).show();
            }
            startRealTimeSppResolved(selectedIonoModel, result.ionexPath, product);
        }));
    }

    private void startRealTimeSppResolved(int ionoModel,
                                          @Nullable String realtimeGimPath,
                                          @Nullable RealtimeGimManager.Product rtGimProduct) {
        saveElMaskPref(getElMaskDeg());
        realTimeRunning = true;
        if (spinnerIonoModel != null) spinnerIonoModel.setEnabled(false);
        if (switchRecordRealtimeResults != null) switchRecordRealtimeResults.setEnabled(false);
        if (switchMultiModelResearch != null) switchMultiModelResearch.setEnabled(false);
        if (switchControlledComparison != null) switchControlledComparison.setEnabled(false);
        if (btnSelectResearchModels != null) btnSelectResearchModels.setEnabled(false);
        if (switchFullGnssTracking != null) switchFullGnssTracking.setEnabled(false);
        updateRtGimProductControls(true);
        lastRealtimeResult = null;
        lastRealtimeSolvedAtMillis = 0L;
        if (realtimeTrajectoryView != null) realtimeTrajectoryView.clearTracks();
        if (tvResultRealtime != null) tvResultRealtime.setText("Waiting for a position solution...");
        consecutiveReadyEpochs = 0;
        lastRealTimeSppMs = 0;
        if (btnStartRealTime != null) btnStartRealTime.setVisibility(View.GONE);
        if (btnStopRealTime != null) btnStopRealTime.setVisibility(View.VISIBLE);
        if (rawUiLogger != null) rawUiLogger.clear();
        if (tvRealTimeStatus != null) {
            tvRealTimeStatus.setText("Realtime SPP: collecting raw GNSS measurements...");
        }

        RealtimeSppEngine.Config cfg = new RealtimeSppEngine.Config();
        cfg.navFilePath = (navFilePath != null && !navFilePath.isEmpty()) ? navFilePath : "";
        cfg.ionoModel = ionoModel;
        cfg.if12Options=If12Options.load(this);
        cfg.multiModelResearchEnabled = multiModelResearchEnabled;
        cfg.controlledComparisonEnabled = multiModelResearchEnabled
                && controlledComparisonEnabled;
        cfg.researchModelIds = RealtimeIonoModelCatalog.selectForApp(
                ionoModel, selectedResearchModelIds, multiModelResearchEnabled);
        cfg.fullTrackingResearchEnabled = fullGnssTrackingEnabled;
        // A CNAV chosen for postprocessing does not enable realtime assistance.
        // Research/API sessions can explicitly enable it in their own Config.
        cfg.cnavPath = null;
        cfg.tecPath = realtimeGimPath != null ? realtimeGimPath
                : (realtimeSelectionContains(IonoSppNative.IONO_TEC)
                ? tecFilePath : null);
        cfg.rtGimProduct = rtGimProduct != null
                ? rtGimProduct : RealtimeGimManager.Product.IRTG;
        cfg.snrMaskDbHz = getSnrMaskDbHz();
        cfg.elMaskDeg = getElMaskDeg();
        cfg.warmupEpochs = getWarmupEpochs();
        cfg.minIntervalMs = REAL_TIME_MIN_INTERVAL_MS;
        if (recordRealtimeResultsEnabled && !prepareRealtimeDebugDumps(cfg)) {
            realTimeRunning = false;
            if (spinnerIonoModel != null) spinnerIonoModel.setEnabled(true);
            if (switchRecordRealtimeResults != null) switchRecordRealtimeResults.setEnabled(true);
            updateResearchModelControls();
            updateRtGimProductControls(false);
            if (btnStartRealTime != null) btnStartRealTime.setVisibility(View.VISIBLE);
            if (btnStopRealTime != null) btnStopRealTime.setVisibility(View.GONE);
            if (tvRealTimeStatus != null) {
                tvRealTimeStatus.setText("Unable to start realtime SPP result logging. Realtime SPP was not started.");
            }
            Toast.makeText(this, "Unable to start realtime SPP result logging",
                    Toast.LENGTH_LONG).show();
            return;
        }
        if (!recordRealtimeResultsEnabled) {
            currentRealtimeSessionDir = null;
            updateRealtimeRecordControls();
        }
        boolean registered;
        try {
            registered = captureService.startRealtime(cfg);
        } catch (RuntimeException e) {
            Log.e(TAG, "start foreground GNSS capture", e);
            registered = false;
        }
        if (!registered) {
            realTimeRunning = false;
            if (spinnerIonoModel != null) spinnerIonoModel.setEnabled(true);
            if (switchRecordRealtimeResults != null) switchRecordRealtimeResults.setEnabled(true);
            updateResearchModelControls();
            updateRtGimProductControls(false);
            if (btnStartRealTime != null) btnStartRealTime.setVisibility(View.VISIBLE);
            if (btnStopRealTime != null) btnStopRealTime.setVisibility(View.GONE);
            Toast.makeText(this, "GNSS raw/navigation registration failed", Toast.LENGTH_LONG).show();
            if (tvRealTimeStatus != null) tvRealTimeStatus.setText("Registration failed");
            finishRealtimeDebugDumps();
            currentRealtimeSessionDir = null;
            updateRealtimeRecordControls();
            return;
        }
        if (realTimeRunning) {
            LocationManager lm = (LocationManager) getSystemService(Context.LOCATION_SERVICE);
            GnssNavCapabilityHelper.Report cap = GnssNavCapabilityHelper.build(this, lm);
            Toast.makeText(this, cap.summaryZh(), Toast.LENGTH_LONG).show();
            startRtcmBroadcastMonitorIfConfigured();
        }
    }
    private void stopRealTimeSpp() {
        rtGimStartGeneration++;
        rtGimPrepareInProgress = false;
        consecutiveReadyEpochs = 0;
        if (captureService != null) captureService.stopRealtime();
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.N) {
            stopAllNtripMonitoring();
        }
        if (btnStopRealTime != null) btnStopRealTime.setEnabled(false);
        if (tvRealTimeStatus != null) {
            tvRealTimeStatus.setText("Stopping input and draining accepted SPP epochs...");
        }
    }

    private boolean prepareRealtimeDebugDumps(@NonNull RealtimeSppEngine.Config cfg) {
        try {
            File base = getExternalFilesDir(null);
            if (base == null) base = getFilesDir();
            File sessionsDir = new File(base, "realtime_spp_sessions");
            if (!sessionsDir.exists() && !sessionsDir.mkdirs()) {
                Log.w(TAG, "Failed to create realtime session directory: "
                        + sessionsDir.getAbsolutePath());
                return false;
            }
            long ts = System.currentTimeMillis();
            String sessionId = RealtimeSessionNaming.build(ts, cfg.ionoModel,
                    cfg.researchModelIds, cfg.multiModelResearchEnabled);
            File sessionDir = new File(sessionsDir, sessionId);
            File diagnosticsDir = new File(sessionDir, "diagnostics");
            if (!diagnosticsDir.mkdirs()) {
                Log.w(TAG, "Failed to create diagnostics directory: "
                        + diagnosticsDir.getAbsolutePath());
                return false;
            }
            if (realtimeResearchLogger == null) {
                Log.w(TAG, "Realtime research logger is unavailable");
                return false;
            }
            realtimeResearchLogger.start(sessionDir, ts,
                    buildRealtimeResearchConfig(sessionId, cfg));
            if (realtimeDebugLogger != null) realtimeDebugLogger.start(diagnosticsDir, ts);
            File rawFile = new File(diagnosticsDir, "ntrip_rtcm3.bin");
            File navSnap = new File(diagnosticsDir, "rtcm_nav_snapshot.txt");
            File rinexNav = new File(diagnosticsDir, "rtcm_nav.rnx");
            File sppDump = new File(diagnosticsDir, "spp_epoch_log.txt");
            ntripRawDumpOs = new FileOutputStream(rawFile, false);
            ntripRawDumpPath = rawFile.getAbsolutePath();
            rtcmNavSnapshotPath = navSnap.getAbsolutePath();
            rtcmRinexNavPath = RinexExportOptions.load(this).navigation ? rinexNav.getAbsolutePath() : null;
            sppEpochDumpPath = sppDump.getAbsolutePath();
            nativeLib.setSppDebugDumpPath(sppEpochDumpPath);
            currentRealtimeSessionDir = sessionDir;
            lastRealtimeSessionDir = sessionDir;
            getSharedPreferences(PREFS_NAME, MODE_PRIVATE).edit()
                    .putString(KEY_LAST_REALTIME_SESSION, sessionDir.getAbsolutePath()).apply();
            updateRealtimeRecordControls();
            Log.i(TAG, "Debug file output enabled: raw=" + ntripRawDumpPath + ", spp=" + sppEpochDumpPath);
            return true;
        } catch (Exception e) {
            Log.e(TAG, "Failed to enable debug file output: " + e.getMessage(), e);
            if (realtimeResearchLogger != null) realtimeResearchLogger.close("setup_failed");
            return false;
        }
    }

    @NonNull
    private RealtimeSppResearchLogger.SessionConfig buildRealtimeResearchConfig(
            @NonNull String sessionId, @NonNull RealtimeSppEngine.Config cfg) {
        RealtimeSppResearchLogger.SessionConfig record =
                new RealtimeSppResearchLogger.SessionConfig();
        record.sessionId = sessionId;
        record.appVersion = BuildConfig.VERSION_NAME + " (" + BuildConfig.VERSION_CODE + ")";
        record.sourceFingerprint = BuildConfig.SOURCE_FINGERPRINT;
        record.buildUtc = BuildConfig.BUILD_UTC;
        record.realtimeChainVersion = BuildConfig.REALTIME_CHAIN_VERSION;
        record.nativeAbi = Build.SUPPORTED_ABIS != null && Build.SUPPORTED_ABIS.length > 0
                ? Build.SUPPORTED_ABIS[0] : "unknown";
        record.deviceManufacturer = Build.MANUFACTURER;
        record.deviceModel = Build.MODEL;
        record.androidVersion = Build.VERSION.RELEASE;
        record.androidSdk = Build.VERSION.SDK_INT;
        record.ionoModelId = cfg.ionoModel;
        record.if12Policy=cfg.if12Options.description();
        record.ionoModelName = RealtimeIonoModelCatalog.shortName(cfg.ionoModel);
        record.multiModelResearchEnabled = cfg.multiModelResearchEnabled;
        record.selectedModelIds = RealtimeIonoModelCatalog.selectForApp(
                cfg.ionoModel, cfg.researchModelIds,
                cfg.multiModelResearchEnabled);
        record.fullGnssTrackingEnabled = cfg.fullTrackingResearchEnabled;
        record.realtimeGimProduct = RealtimeIonoModelCatalog.contains(
                record.selectedModelIds, IonoSppNative.IONO_RT_GIM)
                && cfg.rtGimProduct != null ? cfg.rtGimProduct.id : "";
        record.navigationSource = describeRealtimeNavigationSource(cfg);
        record.navigationFile = fileName(cfg.navFilePath);
        record.cnavFile = fileName(cfg.cnavPath);
        record.ionexFile = fileName(cfg.tecPath);
        record.ntripEndpoint = isNtripBroadcastConfigured()
                ? NTRIP_HOST + ":" + NTRIP_PORT + "/" + NTRIP_MOUNTPOINT : "";
        record.ntripCredentialRevision = ntripCredentialRevision;
        record.ntripCredentialsVerified = isNtripCredentialsVerified();
        record.ntripVerifiedAtUtcMs = ntripVerifiedAtUtcMs;
        record.snrMaskDbHz = cfg.snrMaskDbHz;
        record.elevationMaskDeg = cfg.elMaskDeg;
        record.warmupEpochs = cfg.warmupEpochs;
        record.minimumIntervalMs = cfg.minIntervalMs;
        record.realtimeLatencyBudgetMs = cfg.realtimeLatencyBudgetMs;
        record.controlledComparisonEnabled = cfg.controlledComparisonEnabled;
        record.modelPreflightEnabled = cfg.modelPreflightEnabled;
        return record;
    }

    @NonNull
    private String describeRealtimeNavigationSource(@NonNull RealtimeSppEngine.Config cfg) {
        if (cfg.navFilePath != null && !cfg.navFilePath.isEmpty()) return "RINEX navigation file";
        if (isNtripBroadcastConfigured()) return "NTRIP RTCM + Android broadcast navigation";
        return "Android broadcast navigation";
    }

    @NonNull
    private static String fileName(@Nullable String path) {
        return path == null || path.isEmpty() ? "" : new File(path).getName();
    }

    private void finishRealtimeDebugDumps() {
        if (realtimeDebugLogger != null) realtimeDebugLogger.close();
        try {
            nativeLib.setSppDebugDumpPath(null);
            if (rtcmNavSnapshotPath != null && !rtcmNavSnapshotPath.isEmpty()) {
                int ok = nativeLib.dumpRtcmNavSnapshot(rtcmNavSnapshotPath);
                Log.i(TAG, "RTCM ephemeris snapshot exported: ok=" + ok + ", path=" + rtcmNavSnapshotPath);
            }
            nativeLib.stopRtcmRinexNavLogger();
        } catch (Exception e) {
            Log.w(TAG, "Failed to export RTCM ephemeris snapshot: " + e.getMessage());
        }
        if (ntripRawDumpOs != null) {
            try {
                ntripRawDumpOs.flush();
                ntripRawDumpOs.close();
            } catch (Exception ignored) {
            }
            ntripRawDumpOs = null;
        }
        if (ntripRawDumpPath != null) {
            Log.i(TAG, "NTRIP raw stream file: " + ntripRawDumpPath);
        }
        if (sppEpochDumpPath != null) {
            Log.i(TAG, "SPP epoch debug file: " + sppEpochDumpPath);
        }
        if (rtcmRinexNavPath != null) {
            Log.i(TAG, "RTCM-to-RINEX navigation file: " + rtcmRinexNavPath);
        }
        ntripRawDumpPath = null;
        rtcmNavSnapshotPath = null;
        rtcmRinexNavPath = null;
        sppEpochDumpPath = null;
    }

    private void updateRealtimeRecordControls() {
        boolean active = realTimeRunning && currentRealtimeSessionDir != null;
        boolean saved = lastRealtimeSessionDir != null && lastRealtimeSessionDir.isDirectory();
        if (tvRealtimeRecordStatus != null) {
            if (!recordRealtimeResultsEnabled) {
                tvRealtimeRecordStatus.setText(saved
                        ? "Realtime SPP result logging is off. Latest saved results: "
                        + lastRealtimeSessionDir.getName()
                        : "Realtime SPP result logging is off.");
            } else if (active) {
                tvRealtimeRecordStatus.setText("Realtime SPP result logging: Recording - "
                        + currentRealtimeSessionDir.getName());
            } else if (saved) {
                tvRealtimeRecordStatus.setText("Latest realtime SPP results: "
                        + lastRealtimeSessionDir.getName());
            } else {
                tvRealtimeRecordStatus.setText("Realtime SPP result logging: No saved results.");
            }
        }
        if (btnExportRealtimeSession != null) {
            btnExportRealtimeSession.setEnabled(saved && !realTimeRunning);
        }
    }

    private void updateResearchModelControls() {
        int[] selected = RealtimeIonoModelCatalog.selectForApp(
                selectedIonoModel, selectedResearchModelIds,
                multiModelResearchEnabled);
        boolean editable = !realTimeRunning && !rtGimPrepareInProgress &&
                recordRealtimeResultsEnabled;
        if (switchMultiModelResearch != null) {
            switchMultiModelResearch.setEnabled(editable);
            if (switchMultiModelResearch.isChecked() != multiModelResearchEnabled) {
                switchMultiModelResearch.setChecked(multiModelResearchEnabled);
            }
        }
        if (btnSelectResearchModels != null) {
            btnSelectResearchModels.setEnabled(editable && multiModelResearchEnabled);
        }
        if (switchControlledComparison != null) {
            switchControlledComparison.setEnabled(editable && multiModelResearchEnabled);
            if (switchControlledComparison.isChecked() != controlledComparisonEnabled) {
                switchControlledComparison.setChecked(controlledComparisonEnabled);
            }
        }
        if (switchFullGnssTracking != null) {
            switchFullGnssTracking.setEnabled(!realTimeRunning &&
                    !rtGimPrepareInProgress && Build.VERSION.SDK_INT >= Build.VERSION_CODES.S);
        }
        if (tvResearchModelsSummary != null) {
            if (!multiModelResearchEnabled) {
                tvResearchModelsSummary.setText("Multi-model research mode is off.");
            } else {
                StringBuilder names = new StringBuilder();
                for (int id : selected) {
                    if (names.length() > 0) names.append(", ");
                    names.append(RealtimeIonoModelCatalog.displayName(id));
                }
                tvResearchModelsSummary.setText("Selected models (" + selected.length + "): "
                        + names + " | Mode: "
                        + (controlledComparisonEnabled ? "STRICT" : "OPERATIONAL"));
            }
        }
    }

    private void showResearchModelDialog() {
        int[] ids = RealtimeIonoModelCatalog.realtimeResearchIds();
        String[] names = RealtimeIonoModelCatalog.realtimeResearchDisplayNames();
        int[] selected = RealtimeIonoModelCatalog.selectForApp(
                selectedIonoModel, selectedResearchModelIds, true);
        boolean[] checked = new boolean[ids.length];
        for (int i = 0; i < ids.length; i++) {
            checked[i] = RealtimeIonoModelCatalog.contains(selected, ids[i]);
        }
        new AlertDialog.Builder(this)
                .setTitle("Select research models")
                .setMultiChoiceItems(names, checked, (dialog, which, isChecked) -> {
                    if (ids[which] == selectedIonoModel && !isChecked) {
                        checked[which] = true;
                        ((AlertDialog) dialog).getListView().setItemChecked(which, true);
                    } else {
                        checked[which] = isChecked;
                    }
                })
                .setPositiveButton("Apply", (dialog, which) -> {
                    List<Integer> values = new ArrayList<>();
                    for (int i = 0; i < ids.length; i++) {
                        if (checked[i]) values.add(ids[i]);
                    }
                    int[] requested = new int[values.size()];
                    for (int i = 0; i < requested.length; i++) requested[i] = values.get(i);
                    selectedResearchModelIds = RealtimeIonoModelCatalog.selectForApp(
                            selectedIonoModel, requested, true);
                    getSharedPreferences(PREFS_NAME, MODE_PRIVATE).edit()
                            .putString(KEY_RESEARCH_MODEL_IDS,
                                    joinModelIds(selectedResearchModelIds)).apply();
                    updateResearchModelControls();
                    updateRtGimProductControls(realTimeRunning);
                })
                .setNegativeButton("Cancel", null)
                .show();
    }

    private boolean realtimeSelectionContains(int modelId) {
        int[] selected = RealtimeIonoModelCatalog.selectForApp(
                selectedIonoModel, selectedResearchModelIds,
                multiModelResearchEnabled);
        return RealtimeIonoModelCatalog.contains(selected, modelId);
    }

    @NonNull
    private static int[] parseModelIds(@Nullable String value) {
        if (value == null || value.trim().isEmpty()) return new int[0];
        List<Integer> ids = new ArrayList<>();
        for (String part : value.split(",")) {
            try {
                int id = Integer.parseInt(part.trim());
                if (RealtimeIonoModelCatalog.isRealtimeResearchModel(id) &&
                        !ids.contains(id)) ids.add(id);
            } catch (NumberFormatException ignored) {
            }
        }
        int[] out = new int[ids.size()];
        for (int i = 0; i < out.length; i++) out[i] = ids.get(i);
        return out;
    }

    @NonNull
    private static String joinModelIds(@Nullable int[] ids) {
        if (ids == null || ids.length == 0) return "";
        StringBuilder builder = new StringBuilder();
        for (int id : ids) {
            if (builder.length() > 0) builder.append(',');
            builder.append(id);
        }
        return builder.toString();
    }

    private void exportLastRealtimeSession() {
        if (realTimeRunning || lastRealtimeSessionDir == null
                || !lastRealtimeSessionDir.isDirectory()) {
            Toast.makeText(this, "Stop realtime SPP before exporting the results",
                    Toast.LENGTH_SHORT).show();
            return;
        }
        Intent intent = new Intent(Intent.ACTION_CREATE_DOCUMENT);
        intent.addCategory(Intent.CATEGORY_OPENABLE);
        intent.setType("application/zip");
        intent.putExtra(Intent.EXTRA_TITLE, lastRealtimeSessionDir.getName() + ".zip");
        try {
            startActivityForResult(intent, REQUEST_CODE_EXPORT_REALTIME_SESSION);
        } catch (Exception e) {
            Toast.makeText(this, "Unable to open the export location picker",
                    Toast.LENGTH_LONG).show();
        }
    }

    private void writeRealtimeSessionZip(@NonNull Uri destination) {
        File source = lastRealtimeSessionDir;
        if (source == null || !source.isDirectory()) return;
        if (btnExportRealtimeSession != null) btnExportRealtimeSession.setEnabled(false);
        logControlExecutor.execute(() -> {
            String error = null;
            try (OutputStream output = getContentResolver().openOutputStream(destination, "w")) {
                if (output == null) throw new java.io.IOException("The selected destination cannot be opened");
                try (ZipOutputStream zip = new ZipOutputStream(output)) {
                    addDirectoryToZip(zip, source, source.getName() + "/");
                }
            } catch (Exception e) {
                error = e.getMessage() != null ? e.getMessage() : e.getClass().getSimpleName();
                Log.e(TAG, "Unable to export realtime SPP results", e);
            }
            final String exportError = error;
            runOnUiThread(() -> {
                updateRealtimeRecordControls();
                Toast.makeText(this,
                        exportError == null
                                ? "Realtime SPP results exported successfully"
                                : "Realtime SPP results export failed: " + exportError,
                        Toast.LENGTH_LONG).show();
            });
        });
    }

    private static void addDirectoryToZip(@NonNull ZipOutputStream zip,
                                          @NonNull File directory,
                                          @NonNull String prefix) throws java.io.IOException {
        File[] children = directory.listFiles();
        if (children == null) return;
        Arrays.sort(children, (left, right) -> left.getName().compareToIgnoreCase(right.getName()));
        byte[] buffer = new byte[32 * 1024];
        for (File child : children) {
            String entryName = prefix + child.getName();
            if (child.isDirectory()) {
                addDirectoryToZip(zip, child, entryName + "/");
                continue;
            }
            ZipEntry entry = new ZipEntry(entryName);
            entry.setTime(child.lastModified());
            zip.putNextEntry(entry);
            try (InputStream input = new FileInputStream(child)) {
                int read;
                while ((read = input.read(buffer)) >= 0) {
                    if (read > 0) zip.write(buffer, 0, read);
                }
            }
            zip.closeEntry();
        }
    }

    private void startFileLog() {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.N) return;
        if (captureService == null || rawFileLogger == null) {
            bindCaptureService();
            Toast.makeText(this, "GNSS capture service is connecting; please try again", Toast.LENGTH_SHORT).show();
            return;
        }
        if (ContextCompat.checkSelfPermission(this, Manifest.permission.ACCESS_FINE_LOCATION)
                != PackageManager.PERMISSION_GRANTED) {
            ActivityCompat.requestPermissions(this,
                    new String[]{Manifest.permission.ACCESS_COARSE_LOCATION,
                            Manifest.permission.ACCESS_FINE_LOCATION}, REQUEST_LOCATION);
            Toast.makeText(this, "Location permission is required for GNSS raw logging", Toast.LENGTH_SHORT).show();
            return;
        }
        boolean started;
        try {
            started = captureService.startFileLog();
        } catch (RuntimeException e) {
            Log.e(TAG, "start foreground GNSS log", e);
            started = false;
        }
        if (started) {
            String path = rawFileLogger.getCurrentFilePath();
            if (btnStartFileLog != null) btnStartFileLog.setVisibility(View.GONE);
            if (btnStopFileLog != null) btnStopFileLog.setVisibility(View.VISIBLE);
            if (tvFileLogStatus != null) {
                tvFileLogStatus.setVisibility(View.VISIBLE);
            tvFileLogStatus.setText(path != null ? "Recording: " + path : "Recording");
            }
        Toast.makeText(this, "Started recording raw observations", Toast.LENGTH_SHORT).show();
        } else {
            Toast.makeText(this, "Unable to start foreground GNSS logging", Toast.LENGTH_LONG).show();
        }
    }

    private void stopFileLog() {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.N || captureService == null) return;
        if (btnStopFileLog != null) btnStopFileLog.setEnabled(false);
        GnssCaptureService service = captureService;
        logControlExecutor.execute(() -> {
            String path = service.stopFileLog();
            runOnUiThread(() -> {
                if (tvFileLogStatus != null) {
                    tvFileLogStatus.setVisibility(View.GONE);
                    tvFileLogStatus.setText("");
                }
                if (btnStartFileLog != null) btnStartFileLog.setVisibility(View.VISIBLE);
                if (btnStopFileLog != null) {
                    btnStopFileLog.setEnabled(true);
                    btnStopFileLog.setVisibility(View.GONE);
                }
                if (path != null) {
                Toast.makeText(this, "Recording stopped: " + path, Toast.LENGTH_SHORT).show();
                }
            });
        });
    }

    @Override
    protected void onDestroy() {
        rtGimStartGeneration++;
        rtGimPrepareInProgress = false;
        if (captureService != null) {
            captureService.removeObserver(captureObserver);
            if (rawUiLogger != null) captureService.removeMeasurementListener(rawUiLogger);
        }
        if (rawUiLogger != null) rawUiLogger.shutdown();
        if (captureServiceBound) {
            try {
                unbindService(captureServiceConnection);
            } catch (IllegalArgumentException ignored) {
            }
            captureServiceBound = false;
        }
        sppExecutor.shutdown();
        logControlExecutor.shutdown();
        stopAllNtripMonitoring();
        ntripExecutor.shutdown();
        ntripProbeExecutor.shutdown();
        super.onDestroy();
    }

    @Override
    protected void onActivityResult(int requestCode, int resultCode, @Nullable Intent data) {
        super.onActivityResult(requestCode, resultCode, data);

        if (resultCode == Activity.RESULT_OK && data != null) {
            if (requestCode == REQUEST_CODE_DCB_FILE && data.getClipData() != null) {
                importSelectedDcbUris(data);
                return;
            }
            Uri uri = data.getData();
            if (uri != null) {
                if (requestCode == REQUEST_CODE_EXPORT_REALTIME_SESSION) {
                    writeRealtimeSessionZip(uri);
                    return;
                }
                if (requestCode == REQUEST_CODE_DATA_FOLDER) {
                    if (isDownloadsVirtualRoot(uri)) {
                        rejectDownloadsVirtualRoot(uri);
                        return;
                    }
                    persistUriPermission(uri, data);
                    scanDataFolder(uri);
                    return;
                }
                try {
                    persistUriPermission(uri, data);
                    String fileName = getFileName(uri);
                    if (requestCode == REQUEST_CODE_OBS_FILE
                            && fileName != null
                            && PostProcessFileMatcher.isObservationFileForApp(fileName)
                            && !postFolderEntries.isEmpty()) {
                        saveUriPref(KEY_URI_OBS, uri);
                        importAutoMatchedFiles(new ArrayList<>(postFolderEntries),
                                new DocumentEntry(fileName, uri));
                        return;
                    }
                    String path = copyFileToAppStorage(uri, requestCode);

                    switch (requestCode) {
                        case REQUEST_CODE_OBS_FILE:
                            obsFilePath = path;
                            selectedObservationName = fileName != null
                                    ? fileName : new File(path).getName();
                            clearSelectedDataFolderState();
                            clearPersistedRelatedFileStates();
                            clearAllRelatedPostFiles();
                            saveImportedFileState(KEY_URI_OBS, uri, path,
                                    selectedObservationName);
                            lastAutoMatchStatus = "Observation selected manually. Select the related data files below.";
                            restorePostProcessViews();
                            break;
                        case REQUEST_CODE_NAV_FILE:
                            navFilePath = path;
                            saveImportedFileState(KEY_URI_NAV, uri, path, fileName);
                            markPostFileSelectedByUser(PostProcessFileMatcher.Type.NAV,
                                    fileName, navFilePath);
                            break;
                        case REQUEST_CODE_CNAV_FILE:
                            cnavFilePath = path;
                            saveImportedFileState(KEY_URI_CNAV, uri, path, fileName);
                            markPostFileSelectedByUser(PostProcessFileMatcher.Type.CNAV,
                                    fileName, cnavFilePath);
                            break;
                        case REQUEST_CODE_SBAS_FILE:
                            File selectedSbasFile = new File(path);
                            File preparedSbasFile = SbasFilePreprocessor.prepare(
                                    selectedSbasFile,
                                    new File(getFilesDir(), "input/sbas_preprocessed"));
                            sbasFilePath = preparedSbasFile.getAbsolutePath();
                            saveImportedFileState(KEY_URI_SBAS, uri, sbasFilePath, fileName);
                            String sbasLabel = fileName != null ? fileName : "Selected";
                            if (!preparedSbasFile.equals(selectedSbasFile)) {
                                sbasLabel += " (automatically decompressed)";
                            }
                            markPostFileSelectedByUser(PostProcessFileMatcher.Type.SBAS,
                                    sbasLabel, sbasFilePath);
                            break;
                        case REQUEST_CODE_TEC_FILE:
                            tecFilePath = path;
                            saveImportedFileState(KEY_URI_TEC, uri, path, fileName);
                            markPostFileSelectedByUser(PostProcessFileMatcher.Type.TEC,
                                    fileName, tecFilePath);
                            break;
                        case REQUEST_CODE_TRUTH_FILE:
                            truthFilePath = path;
                            saveImportedFileState(KEY_URI_TRUTH, uri, path, fileName);
                            markPostFileSelectedByUser(PostProcessFileMatcher.Type.TRUTH,
                                    fileName, truthFilePath);
                            break;
                        case REQUEST_CODE_DCB_FILE:
                            dcbFilePath = path;
                            saveImportedFileState(KEY_URI_DCB, uri, path, fileName);
                            markPostFileSelectedByUser(PostProcessFileMatcher.Type.DCB,
                                    fileName, dcbFilePath);
                            break;
                    }
                } catch (Exception e) {
                    Log.e(TAG, "Error handling file selection: " + e.getMessage());
                Toast.makeText(this, "File processing failed: " + e.getMessage(), Toast.LENGTH_SHORT).show();
                }
            }
        }
    }

    private void importSelectedDcbUris(@NonNull Intent data) {
        ClipData clipData = data.getClipData();
        if (clipData == null || clipData.getItemCount() == 0) return;
        List<Uri> uris = new ArrayList<>();
        for (int i = 0; i < clipData.getItemCount(); i++) {
            Uri uri = clipData.getItemAt(i).getUri();
            if (uri != null) {
                persistUriPermission(uri, data);
                uris.add(uri);
            }
        }
        sppExecutor.execute(() -> {
            try {
                List<String> paths = new ArrayList<>();
                List<String> names = new ArrayList<>();
                for (Uri uri : uris) {
                    paths.add(copyFileToAppStorage(uri, REQUEST_CODE_DCB_FILE));
                    String name = getFileName(uri);
                    names.add(name != null ? name : new File(paths.get(paths.size() - 1)).getName());
                }
                if (paths.isEmpty()) throw new IOException("No DCB files were selected");
                String pathSet = LegacyDcbFileSet.join(paths);
                String displaySet = android.text.TextUtils.join(", ", names);
                saveImportedFileState(KEY_URI_DCB, uris.get(0), pathSet, displaySet);
                runOnUiThread(() -> {
                    dcbFilePath = pathSet;
                    markPostFileSelectedByUser(PostProcessFileMatcher.Type.DCB,
                            displaySet, pathSet);
                });
            } catch (Exception e) {
                Log.e(TAG, "Unable to import selected DCB files", e);
                runOnUiThread(() -> Toast.makeText(this,
                        "DCB file-set import failed: " + e.getMessage(), Toast.LENGTH_LONG).show());
            }
        });
    }

    @Override
    public void onRequestPermissionsResult(int requestCode, @NonNull String[] permissions,
                                           @NonNull int[] grantResults) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults);
        if (requestCode == REQUEST_PERMISSION || requestCode == REQUEST_LOCATION) {
            boolean allGranted = grantResults.length > 0;
            for (int result : grantResults) {
                if (result != PackageManager.PERMISSION_GRANTED) {
                    allGranted = false;
                    break;
                }
            }
            if (!allGranted) {
                Toast.makeText(this,
                        "Location permission is required for realtime GNSS",
                        Toast.LENGTH_LONG).show();
            } else if (requestCode == REQUEST_PERMISSION) {
                checkAndRequestPermissions();
            }
        }
    }

    private void selectDataFolder() {
        Intent intent = new Intent(Intent.ACTION_OPEN_DOCUMENT_TREE);
        intent.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION
                | Intent.FLAG_GRANT_PERSISTABLE_URI_PERMISSION
                | Intent.FLAG_GRANT_PREFIX_URI_PERMISSION);
        setSafePickerInitialUri(intent);
        try {
            startActivityForResult(intent, REQUEST_CODE_DATA_FOLDER);
        } catch (Exception e) {
            Toast.makeText(this, "Unable to open the data folder picker",
                    Toast.LENGTH_LONG).show();
        }
    }

    private void selectObservationFile() {
        if (!postObservationEntries.isEmpty()) {
            showObservationSelectionDialog();
        } else {
            selectFile(REQUEST_CODE_OBS_FILE);
        }
    }

    private void scanDataFolder(@NonNull Uri treeUri) {
        lastAutoMatchStatus = "Scanning the selected data folder...";
        if (tvAutoMatchStatus != null) tvAutoMatchStatus.setText(lastAutoMatchStatus);
        sppExecutor.execute(() -> {
            try {
                List<DocumentEntry> entries = listFolderDocuments(treeUri);
                List<DocumentEntry> observations = new ArrayList<>();
                for (DocumentEntry entry : entries) {
                    if (PostProcessFileMatcher.isObservationFileForApp(entry.name)) {
                        observations.add(entry);
                    }
                }
                runOnUiThread(() -> {
                    /* Commit a folder only after its provider returned a usable
                     * listing.  A failed SAF provider must never become the
                     * folder restored on the next app launch. */
                    selectedPostDataFolderUri = treeUri;
                    saveUriPref(KEY_URI_DATA_FOLDER, treeUri);
                    chooseObservationAndAutoMatch(entries, observations);
                });
            } catch (Exception e) {
                Log.e(TAG, "Unable to scan post-processing data folder", e);
                runOnUiThread(() -> {
                    discardFailedDataFolder(treeUri);
                    lastAutoMatchStatus = folderScanFailureMessage(treeUri);
                    if (tvAutoMatchStatus != null) tvAutoMatchStatus.setText(lastAutoMatchStatus);
                    Toast.makeText(this, lastAutoMatchStatus, Toast.LENGTH_LONG).show();
                });
            }
        });
    }

    @NonNull
    private List<DocumentEntry> listFolderDocuments(@NonNull Uri treeUri) throws Exception {
        String parentDocumentId = DocumentsContract.getTreeDocumentId(treeUri);
        Uri childrenUri = DocumentsContract.buildChildDocumentsUriUsingTree(
                treeUri, parentDocumentId);
        String[] projection = {
                DocumentsContract.Document.COLUMN_DOCUMENT_ID,
                DocumentsContract.Document.COLUMN_DISPLAY_NAME,
                DocumentsContract.Document.COLUMN_MIME_TYPE
        };
        List<DocumentEntry> entries = new ArrayList<>();
        try (Cursor cursor = getContentResolver().query(childrenUri, projection,
                null, null, null)) {
            if (cursor == null) throw new Exception("The document provider returned no folder listing");
            int idColumn = cursor.getColumnIndexOrThrow(
                    DocumentsContract.Document.COLUMN_DOCUMENT_ID);
            int nameColumn = cursor.getColumnIndexOrThrow(
                    DocumentsContract.Document.COLUMN_DISPLAY_NAME);
            int mimeColumn = cursor.getColumnIndexOrThrow(
                    DocumentsContract.Document.COLUMN_MIME_TYPE);
            while (cursor.moveToNext()) {
                String mime = cursor.getString(mimeColumn);
                if (DocumentsContract.Document.MIME_TYPE_DIR.equals(mime)) continue;
                String documentId = cursor.getString(idColumn);
                String name = cursor.getString(nameColumn);
                if (documentId == null || name == null) continue;
                Uri documentUri = DocumentsContract.buildDocumentUriUsingTree(
                        treeUri, documentId);
                entries.add(new DocumentEntry(name, documentUri));
            }
        }
        return entries;
    }

    private void chooseObservationAndAutoMatch(@NonNull List<DocumentEntry> entries,
                                               @NonNull List<DocumentEntry> observations) {
        entries.sort((left, right) ->
                String.CASE_INSENSITIVE_ORDER.compare(left.name, right.name));
        observations.sort((left, right) ->
                String.CASE_INSENSITIVE_ORDER.compare(left.name, right.name));
        postFolderEntries.clear();
        postFolderEntries.addAll(entries);
        postObservationEntries.clear();
        postObservationEntries.addAll(observations);
        if (observations.isEmpty()) {
            lastAutoMatchStatus = "No supported RINEX observation file was found. "
                    + "Use Select Observation File to browse manually.";
            if (tvAutoMatchStatus != null) tvAutoMatchStatus.setText(lastAutoMatchStatus);
            return;
        }
        if (observations.size() == 1) {
            importAutoMatchedFiles(entries, observations.get(0));
            return;
        }
        lastAutoMatchStatus = observations.size() + " observation files found. Select the one to process.";
        if (tvAutoMatchStatus != null) tvAutoMatchStatus.setText(lastAutoMatchStatus);
        showObservationSelectionDialog();
    }

    private void showObservationSelectionDialog() {
        if (postObservationEntries.isEmpty()) {
            selectFile(REQUEST_CODE_OBS_FILE);
            return;
        }
        String[] choices = new String[postObservationEntries.size() + 1];
        for (int i = 0; i < postObservationEntries.size(); i++) {
            DocumentEntry entry = postObservationEntries.get(i);
            choices[i] = entry.name.equals(selectedObservationName)
                    ? entry.name + "  (selected)" : entry.name;
        }
        choices[choices.length - 1] = "Browse another location...";
        new AlertDialog.Builder(this)
                .setTitle("Select Observation File (" + postObservationEntries.size() + ")")
                .setItems(choices, (dialog, which) -> {
                    if (which == postObservationEntries.size()) {
                        selectFile(REQUEST_CODE_OBS_FILE);
                    } else {
                        importAutoMatchedFiles(postFolderEntries,
                                postObservationEntries.get(which));
                    }
                })
                .setNegativeButton("Cancel", null)
                .show();
    }

    private void selectRelatedPostFile(@NonNull PostProcessFileMatcher.Type type,
                                       int requestCode) {
        if (selectedObservationName == null || postFolderEntries.isEmpty()) {
            selectFile(requestCode);
            return;
        }
        List<String> folderNames = new ArrayList<>();
        for (DocumentEntry entry : postFolderEntries) folderNames.add(entry.name);
        List<String> candidates = PostProcessFileMatcher.candidateNamesForApp(
                type, selectedObservationName, folderNames);
        postCandidateCounts.put(type, candidates.size());
        if (candidates.isEmpty()) {
            selectFile(requestCode);
            return;
        }

        boolean hasSelection = getPostFilePath(type) != null;
        int actionCount = hasSelection ? 2 : 1;
        String[] choices = new String[candidates.size() + actionCount];
        String selectedName = selectedPostFileNames.get(type);
        for (int i = 0; i < candidates.size(); i++) {
            String name = candidates.get(i);
            choices[i] = name.equals(selectedName) ? name + "  (selected)" : name;
        }
        choices[candidates.size()] = "Browse another location...";
        if (hasSelection) choices[candidates.size() + 1] = "Clear current selection";

        new AlertDialog.Builder(this)
                .setTitle("Select " + postFileTypeLabel(type)
                        + " (" + candidates.size() + " folder candidate"
                        + (candidates.size() == 1 ? "" : "s") + ")")
                .setItems(choices, (dialog, which) -> {
                    if (which < candidates.size()) {
                        if (type == PostProcessFileMatcher.Type.DCB) {
                            importRelatedDcbFiles(candidates, false);
                        } else {
                            DocumentEntry entry = findFolderEntry(candidates.get(which));
                            if (entry != null) importRelatedPostFile(type, entry);
                        }
                    } else if (which == candidates.size()) {
                        selectFile(requestCode);
                    } else {
                        clearRelatedPostFile(type);
                    }
                })
                .setNegativeButton("Cancel", null)
                .show();
    }

    @Nullable
    private DocumentEntry findFolderEntry(@NonNull String name) {
        for (DocumentEntry entry : postFolderEntries) {
            if (entry.name.equals(name)) return entry;
        }
        return null;
    }

    private void importRelatedPostFile(@NonNull PostProcessFileMatcher.Type type,
                                       @NonNull DocumentEntry entry) {
        lastAutoMatchStatus = "Importing " + entry.name + "...";
        if (tvAutoMatchStatus != null) tvAutoMatchStatus.setText(lastAutoMatchStatus);
        sppExecutor.execute(() -> {
            try {
                String path = copyFileToAppStorage(entry.uri, requestCodeForType(type));
                String displayName = entry.name;
                if (type == PostProcessFileMatcher.Type.SBAS) {
                    File selected = new File(path);
                    File prepared = SbasFilePreprocessor.prepare(selected,
                            new File(getFilesDir(), "input/sbas_preprocessed"));
                    path = prepared.getAbsolutePath();
                    if (!prepared.equals(selected)) {
                        displayName += " (automatically decompressed)";
                    }
                }
                final String selectedPath = path;
                final String selectedDisplayName = displayName;
                saveImportedFileState(uriPreferenceKeyForType(type), entry.uri,
                        selectedPath, selectedDisplayName);
                runOnUiThread(() -> {
                    setPostFilePath(type, selectedPath);
                    markPostFileSelectedByUser(type, selectedDisplayName, selectedPath);
                });
            } catch (Exception e) {
                Log.e(TAG, "Unable to import selected post-processing file", e);
                runOnUiThread(() -> Toast.makeText(this,
                        "File processing failed: " + e.getMessage(), Toast.LENGTH_LONG).show());
            }
        });
    }

    private void importRelatedDcbFiles(@NonNull List<String> names, boolean autoMatched) {
        lastAutoMatchStatus = "Importing " + names.size() + " matching legacy DCB file(s)...";
        if (tvAutoMatchStatus != null) tvAutoMatchStatus.setText(lastAutoMatchStatus);
        sppExecutor.execute(() -> {
            try {
                List<String> paths = new ArrayList<>();
                List<String> displayNames = new ArrayList<>();
                Uri firstUri = null;
                for (String name : names) {
                    DocumentEntry entry = findFolderEntry(name);
                    if (entry == null) continue;
                    paths.add(copyFileToAppStorage(entry.uri, REQUEST_CODE_DCB_FILE));
                    displayNames.add(entry.name);
                    if (firstUri == null) firstUri = entry.uri;
                }
                if (paths.isEmpty() || firstUri == null) {
                    throw new IOException("No matching legacy DCB files could be imported");
                }
                final String pathSet = LegacyDcbFileSet.join(paths);
                final String displaySet = android.text.TextUtils.join(", ", displayNames);
                saveImportedFileState(KEY_URI_DCB, firstUri, pathSet, displaySet);
                runOnUiThread(() -> {
                    dcbFilePath = pathSet;
                    selectedPostFileNames.put(PostProcessFileMatcher.Type.DCB, displaySet);
                    if (autoMatched) {
                        autoMatchedPostFiles.add(PostProcessFileMatcher.Type.DCB);
                        lastAutoMatchStatus = "Matching DCB file set imported. Review the selections below.";
                        restorePostProcessViews();
                    } else {
                        markPostFileSelectedByUser(PostProcessFileMatcher.Type.DCB,
                                displaySet, pathSet);
                    }
                });
            } catch (Exception e) {
                Log.e(TAG, "Unable to import legacy DCB file set", e);
                runOnUiThread(() -> Toast.makeText(this,
                        "DCB file-set import failed: " + e.getMessage(), Toast.LENGTH_LONG).show());
            }
        });
    }

    private void markPostFileSelectedByUser(@NonNull PostProcessFileMatcher.Type type,
                                            @Nullable String displayName,
                                            @NonNull String path) {
        autoMatchedPostFiles.remove(type);
        selectedPostFileNames.put(type, displayName != null
                ? displayName : new File(path).getName());
        lastAutoMatchStatus = postFileTypeLabel(type)
                + " selected by user. Review the remaining matched files below.";
        restorePostProcessViews();
    }

    private void clearRelatedPostFile(@NonNull PostProcessFileMatcher.Type type) {
        setPostFilePath(type, null);
        clearImportedFileState(uriPreferenceKeyForType(type));
        autoMatchedPostFiles.remove(type);
        selectedPostFileNames.remove(type);
        lastAutoMatchStatus = postFileTypeLabel(type) + " cleared.";
        restorePostProcessViews();
    }

    private void clearAllRelatedPostFiles() {
        navFilePath = null;
        cnavFilePath = null;
        sbasFilePath = null;
        tecFilePath = null;
        dcbFilePath = null;
        truthFilePath = null;
        postCandidateCounts.clear();
        selectedPostFileNames.clear();
        autoMatchedPostFiles.clear();
    }

    @Nullable
    private String getPostFilePath(@NonNull PostProcessFileMatcher.Type type) {
        switch (type) {
            case NAV: return navFilePath;
            case CNAV: return cnavFilePath;
            case SBAS: return sbasFilePath;
            case TEC: return tecFilePath;
            case DCB: return dcbFilePath;
            case TRUTH: return truthFilePath;
            default: return null;
        }
    }

    private void setPostFilePath(@NonNull PostProcessFileMatcher.Type type,
                                 @Nullable String path) {
        switch (type) {
            case NAV: navFilePath = path; break;
            case CNAV: cnavFilePath = path; break;
            case SBAS: sbasFilePath = path; break;
            case TEC: tecFilePath = path; break;
            case DCB: dcbFilePath = path; break;
            case TRUTH: truthFilePath = path; break;
        }
    }

    @NonNull
    private String postFileTypeLabel(@NonNull PostProcessFileMatcher.Type type) {
        switch (type) {
            case NAV: return "RINEX navigation file";
            case CNAV: return "CNAV data file";
            case SBAS: return "SBAS data file";
            case TEC: return "IONEX/GIM data file";
            case DCB: return "DCB file";
            case TRUTH: return "truth file";
            default: return "file";
        }
    }

    @NonNull
    private String uriPreferenceKeyForType(@NonNull PostProcessFileMatcher.Type type) {
        switch (type) {
            case NAV: return KEY_URI_NAV;
            case CNAV: return KEY_URI_CNAV;
            case SBAS: return KEY_URI_SBAS;
            case TEC: return KEY_URI_TEC;
            case DCB: return KEY_URI_DCB;
            case TRUTH: return KEY_URI_TRUTH;
            default: return KEY_URI_OBS;
        }
    }

    private void importAutoMatchedFiles(@NonNull List<DocumentEntry> entries,
                                        @NonNull DocumentEntry observation) {
        lastAutoMatchStatus = "Matching files for " + observation.name + "...";
        if (tvAutoMatchStatus != null) tvAutoMatchStatus.setText(lastAutoMatchStatus);
        sppExecutor.execute(() -> {
            try {
                List<String> names = new ArrayList<>();
                Map<String, DocumentEntry> byName = new HashMap<>();
                for (DocumentEntry entry : entries) {
                    names.add(entry.name);
                    byName.put(entry.name, entry);
                }
                Map<PostProcessFileMatcher.Type, PostProcessFileMatcher.Selection> matches =
                        PostProcessFileMatcher.matchForApp(observation.name, names);
                Map<PostProcessFileMatcher.Type, String> imported = new HashMap<>();
                Map<PostProcessFileMatcher.Type, String> importedNames = new HashMap<>();
                Map<PostProcessFileMatcher.Type, Uri> importedUris = new EnumMap<>(
                        PostProcessFileMatcher.Type.class);
                Map<PostProcessFileMatcher.Type, Integer> candidateCounts = new EnumMap<>(
                        PostProcessFileMatcher.Type.class);
                String importedObservation = copyFileToAppStorage(observation.uri,
                        REQUEST_CODE_OBS_FILE);
                saveImportedFileState(KEY_URI_OBS, observation.uri,
                        importedObservation, observation.name);
                DocumentEntry metadataEntry=byName.get(observation.name+".if12meta");
                if(metadataEntry!=null){
                    File temporary=File.createTempFile("if12_metadata_",".if12meta",getCacheDir());
                    try{copyUriToFile(metadataEntry.uri,temporary);ObservationMetadata.attachForApp(temporary,importedObservation);}
                    finally{temporary.delete();}
                }
                List<String> matchedLabels = new ArrayList<>();
                List<String> ambiguousLabels = new ArrayList<>();
                for (PostProcessFileMatcher.Type type : PostProcessFileMatcher.Type.values()) {
                    List<String> typeCandidates = PostProcessFileMatcher.candidateNamesForApp(
                            type, observation.name, names);
                    int candidateCount = typeCandidates.size();
                    candidateCounts.put(type, candidateCount);
                    int dcbAction = type == PostProcessFileMatcher.Type.DCB
                            ? PostProcessFileMatcher.dcbImportActionForApp(selectedExternalDcbMode, candidateCount)
                            : PostProcessFileMatcher.DCB_MATCH_SINGLE;
                    if (dcbAction == PostProcessFileMatcher.DCB_SKIP) continue;
                    if (dcbAction == PostProcessFileMatcher.DCB_IMPORT_SET) {
                        List<String> dcbPaths = new ArrayList<>();
                        List<String> dcbNames = new ArrayList<>();
                        Uri firstUri = null;
                        for (String candidate : typeCandidates) {
                            DocumentEntry dcbEntry = byName.get(candidate);
                            if (dcbEntry == null) continue;
                            dcbPaths.add(copyFileToAppStorage(dcbEntry.uri,
                                    REQUEST_CODE_DCB_FILE));
                            dcbNames.add(dcbEntry.name);
                            if (firstUri == null) firstUri = dcbEntry.uri;
                        }
                        if (!dcbPaths.isEmpty() && firstUri != null) {
                            imported.put(type, LegacyDcbFileSet.join(dcbPaths));
                            importedNames.put(type,
                                    android.text.TextUtils.join(", ", dcbNames));
                            importedUris.put(type, firstUri);
                            matchedLabels.add("DCB set (" + dcbPaths.size() + ")");
                        }
                        continue;
                    }
                    PostProcessFileMatcher.Selection selection = matches.get(type);
                    if (selection == null) continue;
                    if (selection.isAmbiguous()) {
                        ambiguousLabels.add(type.name());
                        continue;
                    }
                    if (selection.fileName == null) continue;
                    DocumentEntry entry = byName.get(selection.fileName);
                    if (entry == null) continue;
                    String path = copyFileToAppStorage(entry.uri, requestCodeForType(type));
                    String displayName = entry.name;
                    if (type == PostProcessFileMatcher.Type.SBAS) {
                        File selected = new File(path);
                        File prepared = SbasFilePreprocessor.prepare(selected,
                                new File(getFilesDir(), "input/sbas_preprocessed"));
                        path = prepared.getAbsolutePath();
                        if (!prepared.equals(selected)) {
                            displayName += " (automatically decompressed)";
                        }
                    }
                    imported.put(type, path);
                    importedNames.put(type, displayName);
                    importedUris.put(type, entry.uri);
                    matchedLabels.add(type.name());
                }
                clearPersistedRelatedFileStates();
                for (Map.Entry<PostProcessFileMatcher.Type, String> importedEntry
                        : imported.entrySet()) {
                    PostProcessFileMatcher.Type type = importedEntry.getKey();
                    Uri importedUri = importedUris.get(type);
                    if (importedUri != null) {
                        saveImportedFileState(uriPreferenceKeyForType(type), importedUri,
                                importedEntry.getValue(), importedNames.get(type));
                    }
                }
                final String obsPath = importedObservation;
                runOnUiThread(() -> applyAutoMatchedFiles(observation.name, obsPath,
                        imported, importedNames, candidateCounts,
                        matchedLabels, ambiguousLabels));
            } catch (Exception e) {
                Log.e(TAG, "Unable to import auto-matched files", e);
                runOnUiThread(() -> {
                    lastAutoMatchStatus = "Automatic matching failed: " + e.getMessage();
                    if (tvAutoMatchStatus != null) tvAutoMatchStatus.setText(lastAutoMatchStatus);
                    Toast.makeText(this, lastAutoMatchStatus, Toast.LENGTH_LONG).show();
                });
            }
        });
    }

    private void applyAutoMatchedFiles(@NonNull String observationName,
                                       @NonNull String observationPath,
                                       @NonNull Map<PostProcessFileMatcher.Type, String> imported,
                                       @NonNull Map<PostProcessFileMatcher.Type, String> importedNames,
                                       @NonNull Map<PostProcessFileMatcher.Type, Integer> candidateCounts,
                                       @NonNull List<String> matchedLabels,
                                       @NonNull List<String> ambiguousLabels) {
        obsFilePath = observationPath;
        selectedObservationName = observationName;
        clearAllRelatedPostFiles();
        postCandidateCounts.putAll(candidateCounts);
        selectedPostFileNames.putAll(importedNames);
        autoMatchedPostFiles.addAll(imported.keySet());
        for (PostProcessFileMatcher.Type type : PostProcessFileMatcher.Type.values()) {
            setPostFilePath(type, imported.get(type));
        }
        lastAutoMatchStatus = matchedLabels.isEmpty()
                ? "Observation selected. No related files were matched; select them below."
                : "Files matched for " + observationName
                + ". Review each selection below before calculation.";
        if (!ambiguousLabels.isEmpty()) {
            lastAutoMatchStatus += " Selection is required where multiple candidates were found: "
                    + android.text.TextUtils.join(", ", ambiguousLabels) + ".";
        }
        restorePostProcessViews();
    }

    private int requestCodeForType(@NonNull PostProcessFileMatcher.Type type) {
        switch (type) {
            case NAV: return REQUEST_CODE_NAV_FILE;
            case CNAV: return REQUEST_CODE_CNAV_FILE;
            case SBAS: return REQUEST_CODE_SBAS_FILE;
            case TEC: return REQUEST_CODE_TEC_FILE;
            case DCB: return REQUEST_CODE_DCB_FILE;
            case TRUTH: return REQUEST_CODE_TRUTH_FILE;
            default: return REQUEST_CODE_OBS_FILE;
        }
    }

    private static final class DocumentEntry {
        @NonNull final String name;
        @NonNull final Uri uri;

        DocumentEntry(@NonNull String name, @NonNull Uri uri) {
            this.name = name;
            this.uri = uri;
        }
    }

    private void selectFile(int requestCode) {
        // Use ACTION_OPEN_DOCUMENT instead of the deprecated file-selection API.
        Intent intent = new Intent(Intent.ACTION_OPEN_DOCUMENT);
        intent.addCategory(Intent.CATEGORY_OPENABLE);
        intent.setType("*/*");
        if (requestCode == REQUEST_CODE_DCB_FILE) {
            intent.putExtra(Intent.EXTRA_ALLOW_MULTIPLE, true);
        }

            // Keep long-term access through SAF persistent URI permission.
        intent.addFlags(Intent.FLAG_GRANT_PERSISTABLE_URI_PERMISSION);
        intent.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION);
        setSafePickerInitialUri(intent);

        try {
            startActivityForResult(intent, requestCode);
        } catch (Exception e) {
            // Fall back to ACTION_GET_CONTENT if ACTION_OPEN_DOCUMENT fails.
            Intent fallbackIntent = new Intent(Intent.ACTION_GET_CONTENT);
            fallbackIntent.addCategory(Intent.CATEGORY_OPENABLE);
            fallbackIntent.setType("*/*");
            if (requestCode == REQUEST_CODE_DCB_FILE) {
                fallbackIntent.putExtra(Intent.EXTRA_ALLOW_MULTIPLE, true);
            }
            setSafePickerInitialUri(fallbackIntent);
            startActivityForResult(Intent.createChooser(fallbackIntent, "Select File"), requestCode);
        }
    }

    /**
     * MIUI 12 on Android 10 exposes two different views of the public Download
     * directory.  The DownloadsProvider root is backed by DownloadManager's
     * database and can fail while enumerating stale records.  The physical
     * directory under ExternalStorageProvider does not depend on that database,
     * so always start SAF at the primary storage root.  Users can then enter a
     * real folder such as Download/IonoRes-Spp without opening the broken virtual
     * "Downloads" shortcut.
     */
    private void setSafePickerInitialUri(@NonNull Intent intent) {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.O) return;
        Uri initialUri = null;
        Uri currentFolder = selectedPostDataFolderUri;
        if (currentFolder != null && !isDownloadsVirtualRoot(currentFolder)) {
            try {
                String documentId = DocumentsContract.getTreeDocumentId(currentFolder);
                initialUri = DocumentsContract.buildDocumentUriUsingTree(
                        currentFolder, documentId);
            } catch (Exception e) {
                Log.w(TAG, "Saved folder cannot be used as the picker start location", e);
            }
        }
        if (initialUri == null) {
            initialUri = DocumentsContract.buildRootUri(
                    EXTERNAL_STORAGE_DOCUMENTS_AUTHORITY, "primary");
        }
        intent.putExtra(DocumentsContract.EXTRA_INITIAL_URI, initialUri);
    }

    private boolean isDownloadsVirtualRoot(@Nullable Uri uri) {
        if (uri == null || !DOWNLOADS_DOCUMENTS_AUTHORITY.equals(uri.getAuthority())) {
            return false;
        }
        try {
            return DocumentsContract.isTreeUri(uri)
                    && "downloads".equalsIgnoreCase(
                    DocumentsContract.getTreeDocumentId(uri));
        } catch (Exception ignored) {
            return false;
        }
    }

    private void rejectDownloadsVirtualRoot(@NonNull Uri uri) {
        discardFailedDataFolder(uri);
        lastAutoMatchStatus = "The system Downloads shortcut is not usable on this device. "
                + "Open Internal storage, enter a real folder (for example Download/IonoRes-Spp), "
                + "and allow access there; or select files individually.";
        restorePostProcessViews();
        new AlertDialog.Builder(this)
                .setTitle("Downloads folder provider is unavailable")
                .setMessage(lastAutoMatchStatus)
                .setPositiveButton("Open internal storage", (dialog, which) -> selectDataFolder())
                .setNegativeButton("Select files individually", null)
                .show();
    }

    @NonNull
    private String folderScanFailureMessage(@NonNull Uri uri) {
        if (DOWNLOADS_DOCUMENTS_AUTHORITY.equals(uri.getAuthority())) {
            return "The system Downloads provider could not list this folder. "
                    + "Select a physical folder under Internal storage "
                    + "(for example Download/IonoRes-Spp), or select files individually.";
        }
        return "Unable to scan this folder. Select another folder or choose files manually.";
    }

    private void discardFailedDataFolder(@NonNull Uri failedUri) {
        SharedPreferences preferences = getSharedPreferences(PREFS_NAME, MODE_PRIVATE);
        String saved = preferences.getString(KEY_URI_DATA_FOLDER, null);
        if (failedUri.toString().equals(saved)) {
            preferences.edit().remove(KEY_URI_DATA_FOLDER).apply();
        }
        releasePersistedFolderPermission(failedUri);
        if (failedUri.equals(selectedPostDataFolderUri)) {
            selectedPostDataFolderUri = null;
            postFolderEntries.clear();
            postObservationEntries.clear();
        }
    }

    private void releasePersistedFolderPermission(@NonNull Uri uri) {
        for (UriPermission permission : getContentResolver().getPersistedUriPermissions()) {
            if (!uri.equals(permission.getUri())) continue;
            int flags = 0;
            if (permission.isReadPermission()) flags |= Intent.FLAG_GRANT_READ_URI_PERMISSION;
            if (permission.isWritePermission()) flags |= Intent.FLAG_GRANT_WRITE_URI_PERMISSION;
            if (flags == 0) return;
            try {
                getContentResolver().releasePersistableUriPermission(uri, flags);
            } catch (SecurityException e) {
                Log.w(TAG, "Unable to release failed data-folder permission", e);
            }
            return;
        }
    }

    private void clearSelectedDataFolderState() {
        selectedPostDataFolderUri = null;
        postFolderEntries.clear();
        postObservationEntries.clear();
        getSharedPreferences(PREFS_NAME, MODE_PRIVATE).edit()
                .remove(KEY_URI_DATA_FOLDER).apply();
    }

    @Nullable
    private String getFileName(Uri uri) {
        if (uri == null) return null;

        String displayName = null;
        try (Cursor cursor = getContentResolver().query(
                uri,
                new String[]{OpenableColumns.DISPLAY_NAME},
                null,
                null,
                null)) {
            if (cursor != null && cursor.moveToFirst()) {
                int nameIndex = cursor.getColumnIndex(OpenableColumns.DISPLAY_NAME);
                if (nameIndex >= 0) {
                    displayName = cursor.getString(nameIndex);
                }
            }
        } catch (Exception e) {
            Log.e(TAG, "Error getting file name", e);
        }

        return displayName;
    }

    private String copyFileToAppStorage(Uri uri, int requestCode) throws Exception {
        String fileName = getFileName(uri);
        if (fileName == null) {
            fileName = "temp_" + System.currentTimeMillis() + ".dat";
        }
        fileName = safeImportFileName(fileName);

        /* app-scoped directory: no storage permission needed */
        File destDir = new File(getFilesDir(), "input");
        if (!destDir.exists() && !destDir.mkdirs()) {
            throw new Exception("Unable to create directory: " + destDir.getAbsolutePath());
        }

        File destFile = new File(destDir, fileName);

        copyUriToFile(uri, destFile);

        return destFile.getAbsolutePath();
    }

    @NonNull
    private static String safeImportFileName(@NonNull String displayName) {
        String safe = displayName.replace('/', '_').replace('\\', '_')
                .replace('\u0000', '_').trim();
        if (safe.isEmpty() || ".".equals(safe) || "..".equals(safe)) {
            safe = "import_" + System.currentTimeMillis() + ".dat";
        }
        return safe.length() > 240 ? safe.substring(safe.length() - 240) : safe;
    }

    private void copyUriToFile(Uri srcUri, File destFile) throws Exception {
        File parent = destFile.getParentFile();
        if (parent == null || (!parent.isDirectory() && !parent.mkdirs())) {
            throw new Exception("Unable to create import directory");
        }
        File temporary = File.createTempFile(".ionospp-import-", ".tmp", parent);
        boolean committed = false;
        try {
            try (InputStream is = getContentResolver().openInputStream(srcUri);
                 FileOutputStream fos = new FileOutputStream(temporary)) {
                if (is == null) {
                    throw new Exception("The selected document cannot be opened");
                }
                byte[] buffer = new byte[64 * 1024];
                int bytesRead;
                while ((bytesRead = is.read(buffer)) != -1) {
                    fos.write(buffer, 0, bytesRead);
                }
                fos.flush();
                fos.getFD().sync();
            }
            /* android.system.Os.rename uses POSIX rename semantics: the complete
             * private copy replaces an older copy atomically on the same volume. */
            android.system.Os.rename(temporary.getAbsolutePath(), destFile.getAbsolutePath());
            committed = true;
        } finally {
            if (!committed && temporary.exists() && !temporary.delete()) {
                Log.w(TAG, "Unable to delete incomplete import " + temporary);
            }
        }
    }

    private void persistUriPermission(@NonNull Uri uri, @NonNull Intent data) {
        final boolean canRead = (data.getFlags() & Intent.FLAG_GRANT_READ_URI_PERMISSION) != 0;
        final boolean canWrite = (data.getFlags() & Intent.FLAG_GRANT_WRITE_URI_PERMISSION) != 0;
        try {
            // Pass only modes actually granted by the document provider. Other result
            // flags (persistable, prefix, activity flags) are not permission modes.
            if (canRead && canWrite) {
                getContentResolver().takePersistableUriPermission(uri,
                        Intent.FLAG_GRANT_READ_URI_PERMISSION | Intent.FLAG_GRANT_WRITE_URI_PERMISSION);
            } else if (canRead) {
                getContentResolver().takePersistableUriPermission(uri, Intent.FLAG_GRANT_READ_URI_PERMISSION);
            } else if (canWrite) {
                getContentResolver().takePersistableUriPermission(uri, Intent.FLAG_GRANT_WRITE_URI_PERMISSION);
            }
        } catch (SecurityException e) {
            Log.w(TAG, "takePersistableUriPermission failed: " + e.getMessage());
        }
    }

    private void saveUriPref(@NonNull String key, @NonNull Uri uri) {
        SharedPreferences sp = getSharedPreferences(PREFS_NAME, MODE_PRIVATE);
        sp.edit().putString(key, uri.toString()).apply();
    }

    private void saveImportedFileState(@NonNull String key, @NonNull Uri uri,
                                       @NonNull String path, @Nullable String displayName) {
        SharedPreferences.Editor editor = getSharedPreferences(PREFS_NAME, MODE_PRIVATE)
                .edit()
                .putString(key, uri.toString())
                .putString(key + KEY_CACHED_PATH_SUFFIX, path);
        if (displayName != null && !displayName.isEmpty()) {
            editor.putString(key + KEY_CACHED_NAME_SUFFIX, displayName);
        } else {
            editor.remove(key + KEY_CACHED_NAME_SUFFIX);
        }
        editor.apply();
    }

    private void clearImportedFileState(@NonNull String key) {
        getSharedPreferences(PREFS_NAME, MODE_PRIVATE).edit()
                .remove(key)
                .remove(key + KEY_CACHED_PATH_SUFFIX)
                .remove(key + KEY_CACHED_NAME_SUFFIX)
                .apply();
    }

    private void clearPersistedRelatedFileStates() {
        for (PostProcessFileMatcher.Type type : PostProcessFileMatcher.Type.values()) {
            clearImportedFileState(uriPreferenceKeyForType(type));
        }
    }

    private void restorePersistedPostProcessState() {
        SharedPreferences preferences = getSharedPreferences(PREFS_NAME, MODE_PRIVATE);
        boolean restoredAny = restoreCachedFileState(preferences, KEY_URI_OBS, null);
        for (PostProcessFileMatcher.Type type : PostProcessFileMatcher.Type.values()) {
            restoredAny |= restoreCachedFileState(
                    preferences, uriPreferenceKeyForType(type), type);
        }

        String folderValue = preferences.getString(KEY_URI_DATA_FOLDER, null);
        if (folderValue != null && !folderValue.isEmpty()) {
            try {
                Uri folderUri = Uri.parse(folderValue);
                if (isDownloadsVirtualRoot(folderUri)) {
                    preferences.edit().remove(KEY_URI_DATA_FOLDER).apply();
                    selectedPostDataFolderUri = null;
                    lastAutoMatchStatus = "The previously selected system Downloads shortcut "
                            + "is incompatible with this device. Select a physical folder "
                            + "under Internal storage, or select files individually.";
                } else if (hasPersistedReadPermission(folderUri)) {
                    selectedPostDataFolderUri = folderUri;
                    restorePersistedFolderListing(folderUri);
                } else {
                    preferences.edit().remove(KEY_URI_DATA_FOLDER).apply();
                    lastAutoMatchStatus = restoredAny
                            ? "Restored private file copies. Folder access expired; select the data folder again to refresh automatic matching."
                            : "Saved data-folder access expired. Select the data folder again.";
                }
            } catch (Exception e) {
                preferences.edit().remove(KEY_URI_DATA_FOLDER).apply();
                Log.w(TAG, "Discarding invalid saved data-folder URI", e);
            }
        } else if (restoredAny) {
            lastAutoMatchStatus = "Restored previously imported private file copies.";
        }
    }

    private boolean restoreCachedFileState(@NonNull SharedPreferences preferences,
                                           @NonNull String key,
                                           @Nullable PostProcessFileMatcher.Type type) {
        String cachedPath = preferences.getString(key + KEY_CACHED_PATH_SUFFIX, null);
        String displayName = preferences.getString(key + KEY_CACHED_NAME_SUFFIX, null);
        boolean cachedValid = type == PostProcessFileMatcher.Type.DCB
                ? LegacyDcbFileSet.readableForApp(cachedPath)
                : cachedPath != null && !cachedPath.isEmpty()
                    && new File(cachedPath).isFile() && new File(cachedPath).canRead()
                    && new File(cachedPath).length() > 0L;
        if (!cachedValid) {
            String uriValue = preferences.getString(key, null);
            if (uriValue != null && !uriValue.isEmpty()) {
                try {
                    Uri uri = Uri.parse(uriValue);
                    if (hasPersistedReadPermission(uri)) {
                        restorePersistedFileCopy(uri, key, type, displayName);
                        return false;
                    }
                } catch (Exception e) {
                    Log.w(TAG, "Unable to restore saved document URI for " + key, e);
                }
            }
            clearImportedFileState(key);
            return false;
        }
        if (displayName == null || displayName.isEmpty()) {
            displayName = type == PostProcessFileMatcher.Type.DCB
                    ? LegacyDcbFileSet.basenames(cachedPath)
                    : new File(cachedPath).getName();
        }
        if (type == null) {
            obsFilePath = new File(cachedPath).getAbsolutePath();
            selectedObservationName = displayName;
        } else {
            setPostFilePath(type, type == PostProcessFileMatcher.Type.DCB
                    ? cachedPath : new File(cachedPath).getAbsolutePath());
            selectedPostFileNames.put(type, displayName);
        }
        return true;
    }

    private void restorePersistedFileCopy(@NonNull Uri uri, @NonNull String key,
                                          @Nullable PostProcessFileMatcher.Type type,
                                          @Nullable String savedDisplayName) {
        sppExecutor.execute(() -> {
            try {
                String path = copyFileToAppStorage(uri,
                        type == null ? REQUEST_CODE_OBS_FILE : requestCodeForType(type));
                String displayName = savedDisplayName;
                if (displayName == null || displayName.isEmpty()) displayName = getFileName(uri);
                if (type == PostProcessFileMatcher.Type.SBAS) {
                    File selected = new File(path);
                    File prepared = SbasFilePreprocessor.prepare(selected,
                            new File(getFilesDir(), "input/sbas_preprocessed"));
                    path = prepared.getAbsolutePath();
                }
                final String restoredPath = path;
                final String restoredName = displayName != null
                        ? displayName : new File(restoredPath).getName();
                saveImportedFileState(key, uri, restoredPath, restoredName);
                runOnUiThread(() -> {
                    if (type == null) {
                        obsFilePath = restoredPath;
                        selectedObservationName = restoredName;
                    } else {
                        setPostFilePath(type, restoredPath);
                        selectedPostFileNames.put(type, restoredName);
                    }
                    lastAutoMatchStatus = "Restored the saved document permission and private file copy.";
                    restorePostProcessViews();
                });
            } catch (Exception e) {
                Log.w(TAG, "Saved document permission could not restore " + key, e);
                clearImportedFileState(key);
                runOnUiThread(() -> {
                    lastAutoMatchStatus = "A saved file is no longer accessible. Select it again.";
                    restorePostProcessViews();
                });
            }
        });
    }

    private boolean hasPersistedReadPermission(@NonNull Uri uri) {
        for (UriPermission permission : getContentResolver().getPersistedUriPermissions()) {
            if (!permission.isReadPermission()) continue;
            Uri granted = permission.getUri();
            if (uri.equals(granted)) return true;
            try {
                if (DocumentsContract.isTreeUri(granted)) {
                    String treeId = DocumentsContract.getTreeDocumentId(granted);
                    String documentId = DocumentsContract.getDocumentId(uri);
                    if (documentId.equals(treeId) || documentId.startsWith(treeId + "/")) {
                        return true;
                    }
                }
            } catch (Exception ignored) {
                /* A non-DocumentsProvider URI can only match exactly. */
            }
        }
        return false;
    }

    private void restorePersistedFolderListing(@NonNull Uri treeUri) {
        sppExecutor.execute(() -> {
            try {
                List<DocumentEntry> entries = listFolderDocuments(treeUri);
                List<DocumentEntry> observations = new ArrayList<>();
                for (DocumentEntry entry : entries) {
                    if (PostProcessFileMatcher.isObservationFileForApp(entry.name)) {
                        observations.add(entry);
                    }
                }
                runOnUiThread(() -> {
                    postFolderEntries.clear();
                    postFolderEntries.addAll(entries);
                    postObservationEntries.clear();
                    postObservationEntries.addAll(observations);
                    lastAutoMatchStatus = "Restored data-folder access: "
                            + observations.size() + " observation file"
                            + (observations.size() == 1 ? "" : "s") + " found.";
                    restorePostProcessViews();
                });
            } catch (Exception e) {
                Log.w(TAG, "Saved data-folder permission is no longer usable", e);
                getSharedPreferences(PREFS_NAME, MODE_PRIVATE).edit()
                        .remove(KEY_URI_DATA_FOLDER).apply();
                selectedPostDataFolderUri = null;
                runOnUiThread(() -> {
                    lastAutoMatchStatus = "Saved data-folder access is no longer valid. Select the folder again.";
                    restorePostProcessViews();
                });
            }
        });
    }

    private void calculateSpp() {
        if (obsFilePath == null || obsFilePath.isEmpty()) {
            Toast.makeText(this, "Please select an observation file", Toast.LENGTH_SHORT).show();
            return;
        }
        if (navFilePath == null || navFilePath.isEmpty()) {
            Toast.makeText(this, "Please select a navigation file (offline SPP requires ephemerides)", Toast.LENGTH_SHORT).show();
            return;
        }

        File obsFile = new File(obsFilePath);
        if (!obsFile.exists()) {
            Toast.makeText(this, "Observation file does not exist: " + obsFilePath, Toast.LENGTH_SHORT).show();
            return;
        }
        File navFile = new File(navFilePath);
        if (!navFile.exists()) {
            Toast.makeText(this, "Navigation file does not exist: " + navFilePath, Toast.LENGTH_SHORT).show();
            return;
        }
        if (!validateExternalDcbConfiguration()) return;

        boolean sbasSelected = sbasFilePath != null && !sbasFilePath.isEmpty();
        boolean sbasExists = sbasSelected && new File(sbasFilePath).exists();
        int action;
        if (BuildConfig.CPP_CORE) {
            action = IonoSppNative.postSingleInputAction(selectedIonoModel, sbasSelected, sbasExists,
                    false, false, true);
        } else {
            action = selectedIonoModel == IonoSppNative.IONO_SBAS ? !sbasSelected ? 1 : !sbasExists ? 2 : 0
                    : selectedIonoModel == IonoSppNative.IONO_RT_GIM ? 3 : 0;
        }
        if (action == 1 || action == 2) {
            Toast.makeText(this, action == 1
                    ? "The SBAS model requires an .sbs, .ems, or RINEX-B file (.Z/.gz supported)"
                    : "SBAS file does not exist: " + sbasFilePath, Toast.LENGTH_SHORT).show();
            return;
        }
        if (action == 3) {
            if (realtimeGimManager == null) {
                Toast.makeText(this, "RT-GIM manager is not available", Toast.LENGTH_SHORT).show();
                return;
            }
            final RealtimeGimManager.Product product = selectedRtGimProduct;
            setPostResultText("Preparing " + product.id + " RT-GIM...");
            if (btnCalculate != null) btnCalculate.setEnabled(false);
            realtimeGimManager.ensureReadyAsync(product, result -> runOnUiThread(() -> {
                if (!result.success || result.ionexPath == null) {
                    if (btnCalculate != null) btnCalculate.setEnabled(true);
                    setPostResultText("Calculation failed: " + result.message);
                    Toast.makeText(this, result.message, Toast.LENGTH_LONG).show();
                    return;
                }
                runPostSpp(result.ionexPath, IonoSppNative.IONO_RT_GIM);
            }));
            return;
        }
        runPostSpp(tecFilePath, selectedIonoModel);
    }

    private void runPostSpp(@Nullable String ionexPathForRun, int ionoModel) {
        boolean ionexSelected = ionexPathForRun != null && !ionexPathForRun.isEmpty();
        boolean ionexExists = ionexSelected && new File(ionexPathForRun).exists();
        int action = BuildConfig.CPP_CORE
                ? IonoSppNative.postSingleInputAction(ionoModel, false, false, ionexSelected, ionexExists, false)
                : ionoModel == IonoSppNative.IONO_TEC ? !ionexSelected ? 4 : !ionexExists ? 5 : 0 : 0;
        if (action == 4 || action == 5) {
            Toast.makeText(this, action == 4 ? "GIM correction requires an IONEX file"
                    : "IONEX file does not exist: " + ionexPathForRun, Toast.LENGTH_SHORT).show();
            if (btnCalculate != null) btnCalculate.setEnabled(true);
            return;
        }
        setPostResultText("Calculating...");
        if (btnCalculate != null) btnCalculate.setEnabled(false);

        final double elMaskDeg = getElMaskDeg();
        final String selectedIonexPath = ionexPathForRun;
        final int selectedModel = ionoModel;
        final int externalDcbMode = selectedExternalDcbMode;
        final String selectedDcbPath = dcbFilePath;
        saveElMaskPref(elMaskDeg);
        new Thread(() -> {
            SppResult result = new SppResult();
            int solved;
            try{solved = nativeLib.runSppConfigured(obsFilePath, navFilePath, selectedModel,
                    cnavFilePath, selectedIonexPath, sbasFilePath, selectedDcbPath,
                    externalDcbMode, elMaskDeg, result,If12Options.load(this));}
            catch(IllegalArgumentException error){solved=0;result.errorMsg=error.getMessage();}
            final int success=solved;

            runOnUiThread(() -> {
                if (btnCalculate != null) btnCalculate.setEnabled(true);
                if (success == 1 && result.isSuccess()) {
                    displayPostResult(result, externalDcbMode, selectedDcbPath);
                } else {
                    String errorMsg = result.errorMsg != null ? result.errorMsg : "Unknown error";
                    setPostResultText("Calculation failed: " + errorMsg);
                    Log.e(TAG, "SPP calculation failed: " + errorMsg);
                }
            });
        }).start();
    }

    private void displayPostResult(@NonNull SppResult result, int externalDcbMode,
                                   @Nullable String selectedDcbPath) {
        StringBuilder report = new StringBuilder(
                formatResult(result, "Observation epoch (GPST)", result.timeStr));
        report.append("\nExternal legacy DCB: ")
                .append(IonoSppNative.externalDcbModeName(externalDcbMode));
        if (externalDcbMode == IonoSppNative.EXTERNAL_DCB_DISABLED) {
            report.append(" (selected file and directory search ignored)");
        } else if (selectedDcbPath != null && !selectedDcbPath.isEmpty()) {
            report.append(" (").append(LegacyDcbFileSet.basenames(selectedDcbPath)).append(")");
        } else if (externalDcbMode == IonoSppNative.EXTERNAL_DCB_AUTO) {
            report.append(" (directory search)");
        }
        report.append("\nIONEX-header P1-P2 DCB: common session state when IONEX is loaded\n");
        setPostResultText(report.toString());
    }

    private void displayRealtimeResult(@NonNull SppResult result, long solvedAtMillis) {
        if (tvResultRealtime == null) return;
        tvResultRealtime.setText(formatResult(result, "Local solution time",
                formatLocalSolutionTime(solvedAtMillis)));
    }

    @NonNull
    private String formatResult(@NonNull SppResult result, @NonNull String timeLabel,
                                @Nullable String timeValue) {
        StringBuilder sb = new StringBuilder();
        sb.append("=== SPP Calculation Result ===\n\n");
        sb.append("Ionospheric strategy: ")
                .append(RealtimeIonoModelCatalog.canonicalizeResultName(result.modelName))
                .append("\n");
        sb.append(timeLabel).append(": ")
                .append(timeValue != null ? timeValue : "Unavailable").append("\n\n");
        sb.append("WGS 84-compatible ECEF coordinates:\n");
        sb.append("  X: ").append(String.format("%.4f", result.x)).append(" m\n");
        sb.append("  Y: ").append(String.format("%.4f", result.y)).append(" m\n");
        sb.append("  Z: ").append(String.format("%.4f", result.z)).append(" m\n\n");
        sb.append("WGS 84 geodetic coordinates:\n");
        sb.append("  Latitude: ").append(String.format("%.6f", result.lat)).append(" deg\n");
        sb.append("  Longitude: ").append(String.format("%.6f", result.lon)).append(" deg\n");
        sb.append("  Ellipsoidal height: ").append(String.format("%.4f", result.height)).append(" m\n\n");
        sb.append("Status: ").append(result.status).append("\n");
        sb.append("Satellites: ").append(result.nsat).append("\n\n");
        sb.append("DOP values:\n");
        sb.append("  GDOP: ").append(String.format("%.2f", result.gdop)).append("\n");
        sb.append("  PDOP: ").append(String.format("%.2f", result.pdop)).append("\n");
        sb.append("  HDOP: ").append(String.format("%.2f", result.hdop)).append("\n");
        sb.append("  VDOP: ").append(String.format("%.2f", result.vdop)).append("\n\n");
        sb.append("Clock bias: ").append(String.format("%.6f", result.clockBias)).append(" s\n");
        if (result.hasDopplerVelocity()) {
            sb.append("\nDoppler velocity:\n");
            sb.append("  VX: ").append(String.format("%.4f", result.vx)).append(" m/s\n");
            sb.append("  VY: ").append(String.format("%.4f", result.vy)).append(" m/s\n");
            sb.append("  VZ: ").append(String.format("%.4f", result.vz)).append(" m/s\n");
            sb.append("  Speed: ").append(String.format("%.4f", result.speed)).append(" m/s\n");
            sb.append("  Clock drift: ").append(String.format("%.6f", result.clockDriftMps))
                    .append(" m/s (").append(String.format("%.3e", result.clockDrift)).append(" s/s)\n");
            sb.append("  Residual RMS: ").append(String.format("%.4f", result.dopplerRms)).append(" m/s\n");
        } else {
            sb.append("\nDoppler velocity: ").append(result.dopplerStatusName())
                    .append(" (avail=").append(result.dopplerAvail)
                    .append(", used=").append(result.dopplerUsed).append(")\n");
        }

        return sb.toString();
    }

    private void setPostResultText(@NonNull String text) {
        lastPostResultText = text;
        if (tvResultPost != null) tvResultPost.setText(text);
    }

    @NonNull
    private String formatLocalSolutionTime(long solvedAtMillis) {
        long timestamp = solvedAtMillis > 0L ? solvedAtMillis : System.currentTimeMillis();
        java.text.SimpleDateFormat format = new java.text.SimpleDateFormat(
                "yyyy-MM-dd HH:mm:ss XXX", Locale.US);
        format.setTimeZone(java.util.TimeZone.getDefault());
        return format.format(new java.util.Date(timestamp));
    }

    private void showChart() {
        if (obsFilePath == null || obsFilePath.isEmpty()) {
            Toast.makeText(this, "Select an observation file first", Toast.LENGTH_SHORT).show();
            return;
        }
        if (navFilePath == null || navFilePath.isEmpty()) {
            Toast.makeText(this, "Select a navigation file first", Toast.LENGTH_SHORT).show();
            return;
        }

        if (!new File(obsFilePath).exists()) {
            Toast.makeText(this, "Observation file does not exist", Toast.LENGTH_SHORT).show();
            return;
        }
        if (!new File(navFilePath).exists()) {
            Toast.makeText(this, "Navigation file does not exist", Toast.LENGTH_SHORT).show();
            return;
        }
        if (!validateExternalDcbConfiguration()) return;

        Intent intent = new Intent(this, ChartActivity.class);
        intent.putExtra("obs_file", obsFilePath);
        intent.putExtra("nav_file", navFilePath);
        intent.putExtra("cnav_file", cnavFilePath);
        intent.putExtra("tec_file", tecFilePath);
        intent.putExtra("sbas_file", sbasFilePath);
        intent.putExtra("truth_file", truthFilePath);
        intent.putExtra("dcb_file", dcbFilePath);
        intent.putExtra("external_dcb_mode", selectedExternalDcbMode);
        double elMaskDeg = getElMaskDeg();
        saveElMaskPref(elMaskDeg);
        intent.putExtra("el_mask_deg", elMaskDeg);
        startActivity(intent);
    }

    private void restoreElMaskPref() {
        if (etElMaskDeg == null) return;
        SharedPreferences sp = getSharedPreferences(PREFS_NAME, MODE_PRIVATE);
        double value = sp.getFloat(KEY_EL_MASK_DEG, (float) DEFAULT_EL_MASK_DEG);
        etElMaskDeg.setText(formatElMaskDeg(value));
    }

    private void saveElMaskPref(double elMaskDeg) {
        SharedPreferences sp = getSharedPreferences(PREFS_NAME, MODE_PRIVATE);
        sp.edit().putFloat(KEY_EL_MASK_DEG, (float) sanitizeElMaskDeg(elMaskDeg)).apply();
    }

    private static double sanitizeElMaskDeg(double value) {
        if (Double.isNaN(value) || Double.isInfinite(value)) return DEFAULT_EL_MASK_DEG;
        if (value < 0.0) return 0.0;
        if (value > 90.0) return 90.0;
        return value;
    }

    private static String formatElMaskDeg(double value) {
        double v = sanitizeElMaskDeg(value);
        if (Math.rint(v) == v) return String.valueOf((int) v);
        return String.valueOf(v);
    }

    private double getElMaskDeg() {
        if (etElMaskDeg == null) return DEFAULT_EL_MASK_DEG;
        String txt = etElMaskDeg.getText() != null ? etElMaskDeg.getText().toString().trim() : "";
        if (txt.isEmpty()) return DEFAULT_EL_MASK_DEG;
        try {
            return sanitizeElMaskDeg(Double.parseDouble(txt));
        } catch (NumberFormatException e) {
            return DEFAULT_EL_MASK_DEG;
        }
    }

    private double getSnrMaskDbHz() {
        int idx = spinnerSnrThreshold != null ? spinnerSnrThreshold.getSelectedItemPosition() : -1;
        if (idx >= 0 && idx < SNR_MASK_OPTIONS.length) {
            return SNR_MASK_OPTIONS[idx];
        }
        return DEFAULT_SNR_MASK_DBHZ;
    }

    private int getWarmupEpochs() {
        int idx = spinnerWarmupEpochs != null ? spinnerWarmupEpochs.getSelectedItemPosition() : -1;
        if (idx >= 0 && idx < WARMUP_EPOCH_OPTIONS.length) {
            return WARMUP_EPOCH_OPTIONS[idx];
        }
        return DEFAULT_WARMUP_EPOCHS;
    }

    private int countUniqueSatellites(int[] constTypes, int[] svids, int count) {
        if (constTypes == null || svids == null || count <= 0) return 0;
        int n = Math.min(count, Math.min(constTypes.length, svids.length));
        Set<Long> satSet = new HashSet<>();
        for (int i = 0; i < n; i++) {
            long key = (((long) constTypes[i]) << 32) | (svids[i] & 0xffffffffL);
            satSet.add(key);
        }
        return satSet.size();
    }

    private static int parseSummaryInt(@Nullable String summary, @NonNull String key) {
        if (summary == null || summary.isEmpty()) return 0;
        int idx = summary.indexOf(key + "=");
        if (idx < 0) return 0;
        int s = idx + key.length() + 1;
        int e = s;
        while (e < summary.length() && Character.isDigit(summary.charAt(e))) e++;
        if (e <= s) return 0;
        try {
            return Integer.parseInt(summary.substring(s, e));
        } catch (NumberFormatException ex) {
            return 0;
        }
    }

    private static boolean isNtripNavReady(@Nullable String summary) {
        int bytes = parseSummaryInt(summary, "bytes");
        int ephGps = parseSummaryInt(summary, "1019");
        int ephGlo = parseSummaryInt(summary, "1020");
        int ephIrn = parseSummaryInt(summary, "1041");
        int ephBds = parseSummaryInt(summary, "1042");
        int ephQzs = parseSummaryInt(summary, "1044");
        int ephGalFn = parseSummaryInt(summary, "1045");
        int ephGalIn = parseSummaryInt(summary, "1046");
        int usable = ephGps + ephGlo + ephIrn + ephBds + ephQzs + ephGalFn + ephGalIn;
        return bytes > 0 && usable > 0;
    }

    private static boolean isRealtimeNavReady(@Nullable String summary) {
        if (isNtripNavReady(summary)) return true;
        return parseSummaryInt(summary, "native_ok") > 0
                || parseSummaryInt(summary, "android_gps") > 0;
    }

    private static String formatNtripNavProgress(@Nullable String summary) {
        int bytes = parseSummaryInt(summary, "bytes");
        int ephGps = parseSummaryInt(summary, "1019");
        int ephGlo = parseSummaryInt(summary, "1020");
        int ephIrn = parseSummaryInt(summary, "1041");
        int ephBds = parseSummaryInt(summary, "1042");
        int ephQzs = parseSummaryInt(summary, "1044");
        int ephGalFn = parseSummaryInt(summary, "1045");
        int ephGalIn = parseSummaryInt(summary, "1046");
        int usable = ephGps + ephGlo + ephIrn + ephBds + ephQzs + ephGalFn + ephGalIn;
        return "(bytes=" + bytes + ", usable_eph=" + usable
                + ", gps=" + ephGps + ", glo=" + ephGlo + ", irn=" + ephIrn
                + ", bds=" + ephBds + ", qzs=" + ephQzs + ", gal=" + (ephGalFn + ephGalIn) + ")";
    }

    @NonNull
    private String formatCaptureStatus(boolean realtimeActive, boolean loggingActive,
                                       boolean previewActive, boolean registered) {
        if (!registered) return "GNSS reception is stopped.";
        if (realtimeActive && loggingActive) {
            return "Receiving GNSS data for realtime SPP and saving a raw log.";
        }
        if (realtimeActive) return "Receiving GNSS data for realtime SPP.";
        if (loggingActive) return "Receiving and saving GNSS data.";
        if (previewActive) return "Receiving GNSS data.";
        return "GNSS reception is active.";
    }

    @NonNull
    private String formatRealtimeStatus(@NonNull RealtimeSppEngine.State state,
                                        @Nullable RealtimeSppEngine.EpochStats stats) {
        switch (state) {
            case IDLE: return "Realtime SPP stopped.";
            case WAITING_OBS: return "Waiting for usable satellite observations...";
            case WAITING_NAV: return "Waiting for navigation data...";
            case WARMING_UP: return "Preparing satellite observations...";
            case SOLVING: return "Calculating position...";
            case STOPPING: return "Stopping input and draining accepted epochs...";
            case COMPLETED: return "Realtime SPP session completed.";
            case OK:
                return stats != null
                        ? "Position solution available using " + stats.uniqueFilteredSats + " satellites."
                        : "Position solution available.";
            case DEGRADED: return "Processing the latest satellite observations...";
            case ERROR: return "Position is temporarily unavailable. Waiting for better satellite data...";
            default: return "Realtime SPP is active.";
        }
    }

    private String formatRealtimeFailure(@NonNull String err) {
        if(err.contains("GPS broadcast ionosphere parameters unavailable"))
            return "Waiting for valid GPS broadcast ionosphere parameters.";

        String e = err.toLowerCase();
        if (e.contains("insufficient valid satellites")) return "Fewer than four usable satellites are currently available.";
        if (e.contains("insufficient satellites")) return "Fewer than four usable satellites";
        if (e.contains("no ephemeris")) {
            if (e.contains("ntrip")) {
            return "No usable ephemeris: select a RINEX navigation file or verify that NTRIP is receiving RTCM broadcast ephemerides";
            }
            return "The navigation file contains no usable ephemeris";
        }
        if (e.contains("failed to read nav")) return "Failed to read the navigation file";
        if (e.contains("invalid raw obs")) return "The current satellite observations are not usable yet.";
        if (e.contains("lack of valid sats")) return "No usable satellite observations are available in the current epoch.";
        return "Position is temporarily unavailable. Waiting for better satellite data...";
    }

    /** Starts NTRIP as a supplemental broadcast-ephemeris source only when the fixed BCEP endpoint and CDDIS credentials are configured. */
    private boolean isNtripBroadcastConfigured() {
        return isNtripCredentialsVerified();
    }

    @NonNull
    private String getSelectedNtripHost() {
        return ntripEnabled ? NTRIP_HOST : "";
    }

    @NonNull
    private String getSelectedNtripMount() {
        return ntripEnabled ? NTRIP_MOUNTPOINT : "";
    }

    @NonNull
    private String getSelectedNtripVersion() {
        return ntripEnabled ? DEFAULT_NTRIP_VERSION : "";
    }

    private void startRtcmBroadcastMonitorIfConfigured() {
        NtripCredentialStore.Credentials credentials = ntripCredentialStore.load();
        applyNtripCredentials(credentials);
        String host = getSelectedNtripHost();
        String mount = getSelectedNtripMount();
        String user = credentials.username.trim();
        String pass = credentials.password;
        int port = parseNtripPort();
        if (!credentials.isVerified() || host.isEmpty() || mount.isEmpty() || port <= 0) {
            stopAllNtripMonitoring();
            nativeLib.resetRtcmBroadcastMonitorSession();
            if (ntripEnabled) {
                nativeLib.setRtcmBroadcastMonitorState("CREDENTIALS_UNVERIFIED");
                nativeLib.setRtcmBroadcastMonitorLastError(
                        "Save and Test the current NTRIP credentials before realtime use");
            } else {
                nativeLib.setRtcmBroadcastMonitorState("DISABLED");
                nativeLib.setRtcmBroadcastMonitorLastError("");
            }
            updateNtripSettingsButton();
            return;
        }
        final String ntripVer = parseNtripVersionForHeader();

        stopAllNtripMonitoring();
        if (RinexExportOptions.load(this).navigation && rtcmRinexNavPath != null && !rtcmRinexNavPath.isEmpty()) {
            int rnxOk = nativeLib.startRtcmRinexNavLogger(rtcmRinexNavPath);
            Log.i(TAG, "RTCM-to-RINEX navigation output started: ok=" + rnxOk + ", path=" + rtcmRinexNavPath);
        }

        /* Credentials for the fixed CDDIS endpoint must never be sent over the legacy plain-TCP path. */
        nativeLib.resetRtcmBroadcastMonitorSession();
        if (port != 443) {
            nativeLib.setRtcmBroadcastMonitorState("CONFIGURATION_ERROR");
            nativeLib.setRtcmBroadcastMonitorLastError("CDDIS_REQUIRES_TLS_PORT_443");
            Log.e(TAG, "Refusing insecure CDDIS NTRIP connection on port " + port);
            return;
        }
        final String h = host;
        final String m = mount;
        final String u = user;
        final String p = pass;
        final String nv = ntripVer;
        final String credentialRevision = credentials.revision;
        final String verifiedRevision = credentials.verifiedRevision;
        final long verifiedAtUtcMs = credentials.verifiedAtUtcMs;
        ntripTlsStop = false;
        final long connectionGeneration = ntripConnectionGeneration.incrementAndGet();
        ntripExecutor.execute(() -> runNtripTls(
                h, port, m, u, p, nv, credentialRevision, verifiedRevision,
                verifiedAtUtcMs, connectionGeneration));
        scheduleNtripSummaryLogs();
        Log.i(TAG, "NTRIP TLS monitoring started on port 443; summaries follow after 2 s and 5 s");
    }

    private void stopAllNtripMonitoring() {
        ntripTlsStop = true;
        ntripConnectionGeneration.incrementAndGet();
        synchronized (this) {
            if (ntripSslSocket != null) {
                try {
                    ntripSslSocket.close();
                } catch (Exception ignored) {
                }
                ntripSslSocket = null;
            }
        }
        nativeLib.stopRtcmBroadcastMonitor();
        nativeLib.stopRtcmRinexNavLogger();
    }

    private boolean isNtripConnectionActive(long generation) {
        return !ntripTlsStop && realTimeRunning
                && generation == ntripConnectionGeneration.get();
    }

    private void scheduleNtripSummaryLogs() {
        mainHandler.postDelayed(() -> logNtripSummaryDelayed("2s"), 2000);
        mainHandler.postDelayed(() -> logNtripSummaryDelayed("5s"), 5000);
    }

    private void logNtripSummaryDelayed(String label) {
        if (!realTimeRunning) return;
        Log.i(TAG, "[NTRIP summary " + label + "] " + nativeLib.getRtcmBroadcastMonitorSummary());
    }


    /**
     * Reads the NTRIP version string used for the {@code Ntrip-Version: ...} HTTP header.
     * Uses {@code Ntrip/2.0} when empty and strips newlines/non-printable characters to prevent header injection.
     */
    private String parseNtripVersionForHeader() {
        String raw = getSelectedNtripVersion();
        if (raw.isEmpty()) {
            return DEFAULT_NTRIP_VERSION;
        }
        StringBuilder sb = new StringBuilder(raw.length());
        for (int i = 0; i < raw.length(); i++) {
            char c = raw.charAt(i);
            if (c >= 32 && c < 127) {
                sb.append(c);
            }
        }
        String v = sb.toString().trim();
        return v.isEmpty() ? DEFAULT_NTRIP_VERSION : v;
    }

    /** Treats read failures caused by normal realtime shutdown or socket closure as expected disconnects. */
    private static boolean isBenignNtripDisconnect(Throwable t) {
        while (t != null) {
            if (t instanceof EOFException) {
                return true;
            }
            if (t instanceof SocketException) {
                return true;
            }
            String m = t.getMessage();
            if (m != null) {
                String l = m.toLowerCase();
                if (l.contains("socket closed") || l.contains("connection reset")
                        || l.contains("broken pipe") || l.contains("connection abort")) {
                    return true;
                }
            }
            t = t.getCause();
        }
        return false;
    }

    private void runNtripTls(String host, int port, String mount, String user, String pass,
                             String ntripVersion, String credentialRevision,
                             String verifiedRevision, long verifiedAtUtcMs,
                             long connectionGeneration) {
        String mountPath = mount != null ? mount.trim() : "";
        while (mountPath.startsWith("/")) mountPath = mountPath.substring(1);
        int backoffMs = NtripEndpoint.INITIAL_BACKOFF_MS;
        final boolean verifiedProbeStreamEvidence =
                NtripEndpoint.hasVerifiedStreamEvidenceForApp(
                        credentialRevision, verifiedRevision, verifiedAtUtcMs);
        int streamEvidence = verifiedProbeStreamEvidence ? 1 : 0;
        int postStreamAuthRetries = 0;
        while (isNtripConnectionActive(connectionGeneration)) {
            SSLSocket sock = null;
            Socket transport = null;
            String stage = "CONNECT";
            long streamStartedMs = 0L;
            long streamBytes = 0L;
            Rtcm3FrameScanner streamScanner = Rtcm3FrameScanner.forApp();
            NtripHttpBodyDecoder bodyDecoder = null;
            boolean attemptDeliveredValidRtcm = false;
            NtripEndpoint.FailurePolicy failurePolicy =
                    NtripEndpoint.FailurePolicy.RETRY_TRANSIENT;
            boolean terminalFailure = false;
            nativeLib.noteRtcmBroadcastMonitorConnectAttempt();
            nativeLib.setRtcmBroadcastMonitorState("CONNECTING");
            logNtripEvent("NTRIP_CONNECT_ATTEMPT", host + ":" + port + "/" + mountPath
                    + " credential_revision=" + credentialRevision
                    + " verified_stream_evidence=" + (streamEvidence != 0)
                    + " verified_at_utc_ms=" + verifiedAtUtcMs
                    + " generation=" + connectionGeneration);
            try {
                SSLSocketFactory factory = (SSLSocketFactory) SSLSocketFactory.getDefault();
                transport = new Socket();
                transport.connect(new InetSocketAddress(host, port), NtripEndpoint.CONNECT_TIMEOUT_MS);
                sock = (SSLSocket) factory.createSocket(transport, host, port, true);
                transport = null; // SSLSocket owns the connected transport.
                sock.setSoTimeout(NtripEndpoint.READ_TIMEOUT_MS);
                sock.setKeepAlive(true);
                SSLParameters tlsParameters = sock.getSSLParameters();
                tlsParameters.setEndpointIdentificationAlgorithm("HTTPS");
                sock.setSSLParameters(tlsParameters);
                synchronized (this) {
                    ntripSslSocket = sock;
                }
                stage = "TLS_HANDSHAKE";
                nativeLib.setRtcmBroadcastMonitorState(stage);
                sock.startHandshake();

                stage = "AUTHENTICATING";
                nativeLib.setRtcmBroadcastMonitorState(stage);
                byte[] requestBytes = NtripRequestBuilder.buildForApp(
                        host, mountPath,
                        ntripVersion != null ? ntripVersion : DEFAULT_NTRIP_VERSION,
                        user != null ? user : "", pass != null ? pass : "", null);
                logNtripEvent("NTRIP_REQUEST",
                        "auth_present=true auth_scheme=Basic auth_charset=ISO-8859-1"
                                + " user_agent=" + NtripRequestBuilder.USER_AGENT
                                + " username_chars=" + user.length()
                                + " username_trimmed=" + user.equals(user.trim())
                                + " gga=false"
                                + " credential_revision=" + credentialRevision);

                OutputStream os = sock.getOutputStream();
                os.write(requestBytes);
                os.flush();

                InputStream is = sock.getInputStream();
                byte[] chunk = new byte[2048];
                NtripResponseHeader.ReadResult ingress = NtripResponseHeader.read(
                        is, chunk, () -> isNtripConnectionActive(connectionGeneration),
                        "NTRIP TLS header stream closed");
                NtripResponseHeader response = ingress.header;
                int httpStatus = response.statusCode;
                logNtripEvent("NTRIP_HTTP_STATUS", httpStatus
                        + " credential_revision=" + credentialRevision);
                if (httpStatus == 401) {
                    logNtripEvent("NTRIP_AUTH_CHALLENGE", response.safeAuthenticationDiagnostic());
                }
                if (httpStatus != 200) throw NtripEndpoint.httpFailure(httpStatus);
                boolean chunked = response.isChunked();
                bodyDecoder = NtripHttpBodyDecoder.forApp(chunked);
                NtripHttpBodyDecoder.Consumer rtcmConsumer = (data, offset, length) -> {
                    streamScanner.accept(data, offset, length);
                    nativeLib.feedRtcmBroadcastMonitor(data, offset, length);
                    if (ntripRawDumpOs != null) ntripRawDumpOs.write(data, offset, length);
                };

                nativeLib.setRtcmBroadcastMonitorConnected(1);
                nativeLib.setRtcmBroadcastMonitorLastError("");
                stage = "STREAMING";
                streamStartedMs = android.os.SystemClock.elapsedRealtime();
                logNtripEvent("NTRIP_STREAM_OPEN", "HTTP 200 chunked=" + chunked
                        + " credential_revision=" + credentialRevision);
                if (ingress.bodyPrefix.length > 0) {
                    streamBytes += ingress.bodyPrefix.length;
                    bodyDecoder.accept(ingress.bodyPrefix, 0, ingress.bodyPrefix.length, rtcmConsumer);
                }

                while (isNtripConnectionActive(connectionGeneration)) {
                    int n = is.read(chunk);
                    if (n <= 0) throw new EOFException("NTRIP TLS stream closed");
                    streamBytes += n;
                    bodyDecoder.accept(chunk, 0, n, rtcmConsumer);
                }
            } catch (Exception e) {
                boolean userStopped = !isNtripConnectionActive(connectionGeneration);
                long streamDurationMs = streamStartedMs > 0L
                        ? Math.max(0L, android.os.SystemClock.elapsedRealtime() - streamStartedMs)
                        : 0L;
                attemptDeliveredValidRtcm = streamScanner.validFrames() > 0;
                NtripEndpoint.ReconnectDecision retryState = NtripEndpoint.onDisconnect(e, streamDurationMs,
                        streamBytes, attemptDeliveredValidRtcm, backoffMs, postStreamAuthRetries, streamEvidence);
                backoffMs = retryState.backoff;
                postStreamAuthRetries = retryState.retries;
                streamEvidence = retryState.evidence;
                failurePolicy = retryState.policy;
                if (failurePolicy == NtripEndpoint.FailurePolicy.RETRY_AUTHENTICATION) {
                    logNtripEvent("NTRIP_AUTH_RECOVERY_RETRY",
                            "attempt=" + postStreamAuthRetries + "/"
                                    + NtripEndpoint.POST_STREAM_AUTH_MAX_RETRIES
                                    + " evidence=" + (streamEvidence == 2
                                    ? "realtime_stream" : "verified_probe")
                                    + " verified_at_utc_ms=" + verifiedAtUtcMs
                                    + " credential_revision=" + credentialRevision);
                }
                else if (failurePolicy == NtripEndpoint.FailurePolicy.RETRY_SESSION_RECOVERY) {
                    logNtripEvent("NTRIP_SESSION_RECOVERY",
                            "verified RTCM stream followed by repeated HTTP 401;"
                                    + " preserving credential and entering caster cooldown"
                                    + " auth_retry=" + postStreamAuthRetries
                                    + " credential_revision=" + credentialRevision);
                }
                terminalFailure = retryState.terminal;
                String safeError = NtripEndpoint.safeError(stage, e);
                if (retryState.invalidateVerification) {
                    if (ntripCredentialStore.invalidateVerification(credentialRevision)) {
                        NtripCredentialStore.Credentials invalidated = ntripCredentialStore.load();
                        mainHandler.post(() -> {
                            if (isFinishing() || isDestroyed()) return;
                            applyNtripCredentials(invalidated);
                            updateNtripSettingsButton();
                        });
                    }
                }
                if (!userStopped) {
                    nativeLib.setRtcmBroadcastMonitorState(
                            NtripEndpoint.monitorStateForApp(failurePolicy));
                    nativeLib.setRtcmBroadcastMonitorLastError(safeError);
                    logNtripEvent(terminalFailure ? "NTRIP_TERMINAL_FAILURE" : "NTRIP_RETRYABLE_FAILURE",
                            NtripEndpoint.monitorStateForApp(failurePolicy) + " " + safeError
                                    + " duration_ms=" + streamDurationMs
                                    + " bytes=" + streamBytes
                                    + " valid_frames=" + streamScanner.validFrames()
                                    + " auth_retry=" + postStreamAuthRetries);
                }
                if (!(userStopped && isBenignNtripDisconnect(e))) {
                    if (isBenignNtripDisconnect(e)) Log.i(TAG, "NTRIP TLS connection closed: " + e.getMessage());
                    else Log.e(TAG, "NTRIP TLS error at " + stage + ": " + e.getMessage());
                }
            } finally {
                if (bodyDecoder != null) bodyDecoder.close();
                streamScanner.close();
                synchronized (this) {
                    if (ntripSslSocket == sock) ntripSslSocket = null;
                }
                if (sock != null) {
                    try {
                        sock.close();
                    } catch (Exception ignored) {
                    }
                }
                if (transport != null) {
                    try {
                        transport.close();
                    } catch (Exception ignored) {
                    }
                }
                nativeLib.setRtcmBroadcastMonitorConnected(0);
            }
            if (terminalFailure) {
                Log.w(TAG, "NTRIP retry loop stopped after terminal failure: "
                        + NtripEndpoint.monitorStateForApp(failurePolicy));
                break;
            }
            if (isNtripConnectionActive(connectionGeneration)) {
                nativeLib.noteRtcmBroadcastMonitorReconnect();
                int[] retry = NtripEndpoint.retryScheduleForApp(
                        failurePolicy, backoffMs, attemptDeliveredValidRtcm, System.nanoTime());
                int retryDelayMs = retry[0];
                nativeLib.setRtcmBroadcastMonitorState(
                        NtripEndpoint.monitorStateForApp(failurePolicy));
                logNtripEvent("NTRIP_RETRY_SCHEDULED",
                        "delay_ms=" + retryDelayMs + " policy=" + failurePolicy.name());
                try {
                    Thread.sleep(retryDelayMs);
                    backoffMs = retry[1];
                } catch (InterruptedException ignored) {
                    Thread.currentThread().interrupt();
                    break;
                }
            }
        }
            Log.i(TAG, "[NTRIP TLS thread stopped] " + nativeLib.getRtcmBroadcastMonitorSummary());
    }

    private void logNtripEvent(@NonNull String type, @NonNull String detail) {
        RealtimeSppResearchLogger logger = realtimeResearchLogger;
        if (logger != null) logger.logEvent(type, detail);
    }

    private int parseNtripPort() {
        return ntripEnabled ? NTRIP_PORT : 0;
    }

    private static class MainPagerAdapter extends FragmentStateAdapter {
        MainPagerAdapter(@NonNull AppCompatActivity activity) {
            super(activity);
        }

        @NonNull
        @Override
        public Fragment createFragment(int position) {
            if (position == 0) return new RealTimeFragment();
            if (position == 1) return new PostProcessFragment();
            return new LogFragment();
        }

        @Override
        public int getItemCount() {
            return 3;
        }
    }
}
