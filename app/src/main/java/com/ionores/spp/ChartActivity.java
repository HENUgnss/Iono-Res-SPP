package com.ionores.spp;

import android.app.AlertDialog;
import android.os.Bundle;
import android.text.TextUtils;
import android.util.Log;
import android.view.MenuItem;
import android.widget.Button;
import android.widget.CheckBox;
import android.widget.ProgressBar;
import android.widget.TextView;
import android.widget.Toast;

import androidx.appcompat.app.AppCompatActivity;
import androidx.appcompat.widget.Toolbar;

import com.github.mikephil.charting.charts.LineChart;
import com.github.mikephil.charting.components.Legend;
import com.github.mikephil.charting.components.XAxis;
import com.github.mikephil.charting.components.YAxis;
import com.github.mikephil.charting.data.Entry;
import com.github.mikephil.charting.data.LineData;
import com.github.mikephil.charting.data.LineDataSet;
import com.github.mikephil.charting.interfaces.datasets.ILineDataSet;
import com.github.mikephil.charting.formatter.ValueFormatter;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileWriter;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

public class ChartActivity extends AppCompatActivity {

    private static final String TAG = "ChartActivity";

    private LineChart chartLat, chartLon, chartHeight, chart3d, chartPdop, chartNsat;
    private TextView textEastStats, textNorthStats, textUpStats, text3dStats;
    private ProgressBar progressBar;
    private TextView progressText;
    private TextView textResultModeSummary;
    private TextView textExternalDcbPolicy;
    private android.widget.Spinner spinnerRotiMode;
    private android.widget.Spinner spinnerRotiWeight;
    private android.widget.Spinner spinnerRotiQc;
    private CheckBox checkRotiGpsOnly;
    private Button buttonImportRotiConfiguration;
    private TextView textRotiConfiguration;
    private File rotiConfigurationFile;
    private static final int[] ROTI_WEIGHT_IDS={4,5,6};
    private static final int[] ROTI_MODE_IDS={0,1,3};
    private static int rotiWeightPosition(int profile){for(int i=0;i<ROTI_WEIGHT_IDS.length;i++)if(ROTI_WEIGHT_IDS[i]==profile)return i;return 0;}
    private String rotiBackgroundSummary(File file,int qc,int profile)throws Exception {
        if(IonoSppNative.isRotiWeightingProfile(profile))return getString(R.string.roti_precise_configuration_summary,RotiPreciseConfiguration.load(file).getString("station"));
        throw new IllegalArgumentException("Unsupported ROTI weight model");
    }
    private Button buttonSelectModels, buttonCalculate, buttonCancelCalculation, buttonViewModels, buttonToggleRoti;
    private android.view.View progressContainer;
    private android.view.View rotiOptions;
    private int visibleModelMask;
    private SppResult[][] lastResultArrays;
    private final Set<Integer> selectedModelIndexes = new LinkedHashSet<>();
    private boolean customModelSelectionEnabled;
    private int calculatedModelMask;
    private volatile boolean isCalculating;
    private volatile boolean cancelRequested;

    private static final String[] MODEL_NAMES =
            RealtimeIonoModelCatalog.postProcessingResultNames();

    private static final int[] MODEL_COLORS = {
            0xFF000000, // OFF
            0xFF2196F3, // GPSK
            0xFF4CAF50, // IF12
            0xFF795548, // IFLC-Auto
            0xFFFF9800, // GIM
            0xFF00897B, // BDSK
            0xFF9C27B0, // BDGIM
            0xFFF44336, // NeQuick-G
            0xFF00BCD4, // NTCM-G
            0xFFFF5722, // SBAS
    };

    private static final int[] MODEL_COLORS_DARK = {
            0xFFE4EDFC, 0xFF64B5F6, 0xFF81C784, 0xFFBCAAA4, 0xFFFFB74D,
            0xFF4DB6AC, 0xFFCE93D8, 0xFFE57373, 0xFF4DD0E1, 0xFFFF8A65
    };

    // Static reference used for progress updates.
    private static ChartActivity progressInstance = null;

    /**
     * Updates calculation progress from JNI.
     */
    public static void updateProgress(int currentEpoch, int totalEpochs, int currentModel, int totalModels) {
        if (progressInstance != null) {
            progressInstance.runOnUiThread(() -> {
                try {
                    int totalTasks = totalEpochs * totalModels;
                    int completedTasks = currentEpoch <= 0 ? 0 :
                            (currentEpoch - 1) * totalModels + currentModel;
                    int progress = totalTasks > 0
                            ? Math.max(0, Math.min(100, (completedTasks * 100) / totalTasks))
                            : 0;

                    progressInstance.progressBar.setProgress(progress);
                String progressMsg = String.format("Epoch %d/%d, model %d/%d (%d%%)",
                            currentEpoch, totalEpochs, currentModel, totalModels, progress);
                    progressInstance.progressText.setText(progressMsg);
                } catch (Exception e) {
                // Ignore progress-update failures.
                }
            });
        }
    }

    private String obsFilePath;
    private String navFilePath;
    private String cnavFilePath;
    private String tecFilePath;
    private String sbasFilePath;
    private String truthFilePath;
    private String dcbFilePath;
    private int externalDcbMode = IonoSppNative.EXTERNAL_DCB_DISABLED;
    private double elMaskDeg = 15.0;

    private IonoSppNative nativeLib;

    private static final String STATION_COORD_FILE_NAME = "stacoor_ecef.txt";
    private static final String DEFAULT_SINEX_FILE_NAME = "igs2194.snx";

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        setContentView(R.layout.activity_chart);

        // Read the input file paths supplied by the caller.
        obsFilePath = getIntent().getStringExtra("obs_file");
        navFilePath = getIntent().getStringExtra("nav_file");
        cnavFilePath = getIntent().getStringExtra("cnav_file");
        tecFilePath = getIntent().getStringExtra("tec_file");
        sbasFilePath = getIntent().getStringExtra("sbas_file");
        truthFilePath = getIntent().getStringExtra("truth_file");
        dcbFilePath = getIntent().getStringExtra("dcb_file");
        externalDcbMode = sanitizeExternalDcbMode(
                getIntent().getIntExtra("external_dcb_mode",
                        IonoSppNative.EXTERNAL_DCB_DISABLED));
        elMaskDeg = getIntent().getDoubleExtra("el_mask_deg", 15.0);

        if (obsFilePath == null || obsFilePath.isEmpty()) {
            Toast.makeText(this, "Observation file path is missing", Toast.LENGTH_SHORT).show();
            finish();
            return;
        }
        if (navFilePath == null || navFilePath.isEmpty() || !new File(navFilePath).exists()) {
            Toast.makeText(this, "A valid navigation file is required for offline SPP", Toast.LENGTH_SHORT).show();
            finish();
            return;
        }

        nativeLib = new IonoSppNative();

        initViews();
        selectedModelIndexes.add(3); // IFLC-Auto is the focused default.
        customModelSelectionEnabled = true;
        setupResultModeControls();
        setupToolbar();
        if (textResultModeSummary != null) {
            textResultModeSummary.setText("Choose calculation models, then calculate.");
        }
        if (textExternalDcbPolicy != null) {
            textExternalDcbPolicy.setText(externalDcbPolicySummary());
        }
    }

    private void initViews() {
        chartLat = findViewById(R.id.chartLat);
        chartLon = findViewById(R.id.chartLon);
        chartHeight = findViewById(R.id.chartHeight);
        chart3d = findViewById(R.id.chart3d);
        chartPdop = findViewById(R.id.chartPdop);
        chartNsat = findViewById(R.id.chartNsat);
        textEastStats = findViewById(R.id.textEastStats);
        textNorthStats = findViewById(R.id.textNorthStats);
        textUpStats = findViewById(R.id.textUpStats);
        text3dStats = findViewById(R.id.text3dStats);
        progressBar = findViewById(R.id.progressBar);
        progressText = findViewById(R.id.progressText);
        textResultModeSummary = findViewById(R.id.textResultModeSummary);
        textExternalDcbPolicy = findViewById(R.id.textExternalDcbPolicy);
        spinnerRotiMode = findViewById(R.id.spinnerRotiMode);
        spinnerRotiMode.setAdapter(android.widget.ArrayAdapter.createFromResource(this,
                R.array.roti_mode_options, R.layout.spinner_item));
        spinnerRotiMode.setSelection(IonoSppNative.ROTI_OFF);
        spinnerRotiWeight = findViewById(R.id.spinnerRotiWeight);
        spinnerRotiWeight.setAdapter(android.widget.ArrayAdapter.createFromResource(this,
                R.array.roti_weight_options, R.layout.spinner_item));
        spinnerRotiWeight.setSelection(rotiWeightPosition(IonoSppNative.ROTI_WEIGHT_DEFAULT));
        spinnerRotiQc = findViewById(R.id.spinnerRotiQc);
        spinnerRotiQc.setAdapter(android.widget.ArrayAdapter.createFromResource(this,
                R.array.roti_qc_options, R.layout.spinner_item));
        spinnerRotiQc.setSelection(0);
        buttonImportRotiConfiguration=findViewById(R.id.buttonImportRotiConfiguration);
        textRotiConfiguration=findViewById(R.id.textRotiConfiguration);
        android.content.SharedPreferences rotiPreferences = getPreferences(MODE_PRIVATE);
        String savedBackground = rotiPreferences.getString("roti_precise_configuration",
                rotiPreferences.getString("weng_configuration", null));
        if(savedBackground!=null&&new File(savedBackground).isFile())rotiConfigurationFile=new File(savedBackground);
        androidx.activity.result.ActivityResultLauncher<String[]> backgroundPicker=registerForActivityResult(
            new androidx.activity.result.contract.ActivityResultContracts.OpenDocument(),uri->{
                if(uri==null)return;
                File imported=new File(getFilesDir(),"roti_precise_configuration_"+java.util.UUID.randomUUID()+".json");
                try(InputStream in=getContentResolver().openInputStream(uri);
                    java.io.OutputStream out=new java.io.FileOutputStream(imported)) {
                    if(in==null)throw new IOException(getString(R.string.roti_precise_configuration_unreadable));
                    byte[] buffer=new byte[8192];int n,total=0;
                    while((n=in.read(buffer))!=-1){total+=n;if(total>1048576)throw new IOException(getString(R.string.roti_precise_configuration_too_large));out.write(buffer,0,n);}
                    out.flush();
                    String summary=rotiBackgroundSummary(imported,2+spinnerRotiQc.getSelectedItemPosition(),ROTI_WEIGHT_IDS[spinnerRotiWeight.getSelectedItemPosition()]);
                    rotiConfigurationFile=imported;rotiPreferences.edit()
                            .putString("roti_precise_configuration", imported.getAbsolutePath())
                            .remove("weng_configuration").apply();
                    textRotiConfiguration.setText(summary);
                }catch(Exception e){imported.delete();Toast.makeText(this,getString(R.string.roti_precise_configuration_import_failed,e.getMessage()),Toast.LENGTH_LONG).show();}
            });
        buttonImportRotiConfiguration.setOnClickListener(v->backgroundPicker.launch(new String[]{"application/json","text/*","application/octet-stream"}));
        spinnerRotiWeight.setOnItemSelectedListener(new android.widget.AdapterView.OnItemSelectedListener(){
            public void onNothingSelected(android.widget.AdapterView<?> parent){}
            public void onItemSelected(android.widget.AdapterView<?> parent,android.view.View view,int position,long id){
                buttonImportRotiConfiguration.setText(R.string.import_roti_precise_configuration);
                int visibility=android.view.View.VISIBLE;
                buttonImportRotiConfiguration.setVisibility(visibility);textRotiConfiguration.setVisibility(visibility);
                if(rotiConfigurationFile!=null)try{textRotiConfiguration.setText(rotiBackgroundSummary(rotiConfigurationFile,2+spinnerRotiQc.getSelectedItemPosition(),ROTI_WEIGHT_IDS[position]));}
                catch(Exception e){textRotiConfiguration.setText(getString(R.string.roti_precise_configuration_reimport,e.getMessage()));}
            }
        });
        spinnerRotiQc.setOnItemSelectedListener(new android.widget.AdapterView.OnItemSelectedListener(){
            public void onNothingSelected(android.widget.AdapterView<?> parent){}
            public void onItemSelected(android.widget.AdapterView<?> parent,android.view.View view,int position,long id){
                if(rotiConfigurationFile!=null)try{textRotiConfiguration.setText(rotiBackgroundSummary(rotiConfigurationFile,2+position,ROTI_WEIGHT_IDS[spinnerRotiWeight.getSelectedItemPosition()]));}
                catch(Exception e){textRotiConfiguration.setText(getString(R.string.roti_precise_configuration_qc_mismatch,e.getMessage()));}
            }
        });
        checkRotiGpsOnly = findViewById(R.id.checkRotiGpsOnly);
        buttonSelectModels = findViewById(R.id.buttonSelectModels);
        buttonCalculate = findViewById(R.id.buttonCalculate);
        buttonCancelCalculation = findViewById(R.id.buttonCancelCalculation);
        buttonViewModels = findViewById(R.id.buttonViewModels);
        buttonToggleRoti = findViewById(R.id.buttonToggleRoti);
        rotiOptions = findViewById(R.id.rotiOptions);
        progressContainer = findViewById(R.id.progressContainer);

        if (chartLat == null || chartLon == null || chartHeight == null || chart3d == null ||
            chartPdop == null || chartNsat == null ||
            textEastStats == null || textNorthStats == null || textUpStats == null || text3dStats == null) {
            Toast.makeText(this, "Failed to initialize chart views", Toast.LENGTH_SHORT).show();
            finish();
            return;
        }

        setupChart(chartLat, "ENU East Error (m)", "m");
        setupChart(chartLon, "ENU North Error (m)", "m");
        setupChart(chartHeight, "ENU Up Error (m)", "m");
        setupChart(chart3d, "3D Error (m)", "m");
        setupChart(chartPdop, "PDOP", "");
        setupChart(chartNsat, "Valid Satellites", "count");
    }

    private void setupResultModeControls() {
        if (buttonSelectModels != null) {
            buttonSelectModels.setOnClickListener(v -> showModelSelectionDialog());
            updateModelSelectionButton();
        }
        if (buttonCalculate != null) {
            buttonCalculate.setOnClickListener(v -> calculateAndPlot());
        }
        if (buttonCancelCalculation != null) {
            buttonCancelCalculation.setOnClickListener(v -> {
                if (isCalculating) {
                    cancelRequested = true;
                    nativeLib.cancelSppBatch();
                    buttonCancelCalculation.setEnabled(false);
                    progressText.setText("Cancelling after current epoch...");
                }
            });
        }
        buttonViewModels.setOnClickListener(v -> showVisibleModelsDialog());
        buttonToggleRoti.setOnClickListener(v -> {
            boolean expanded = rotiOptions.getVisibility() != android.view.View.VISIBLE;
            rotiOptions.setVisibility(expanded ? android.view.View.VISIBLE : android.view.View.GONE);
            updateRotiToggle(expanded);
        });
        spinnerRotiMode.setOnItemSelectedListener(new android.widget.AdapterView.OnItemSelectedListener() {
            public void onNothingSelected(android.widget.AdapterView<?> parent) {}
            public void onItemSelected(android.widget.AdapterView<?> parent, android.view.View view, int position, long id) {
                updateRotiToggle(rotiOptions.getVisibility() == android.view.View.VISIBLE);
            }
        });
        updateRotiToggle(false);

    }

    private void setupToolbar() {
        Toolbar toolbar = findViewById(R.id.toolbar);
        setSupportActionBar(toolbar);
        if (getSupportActionBar() != null) {
            getSupportActionBar().setDisplayHomeAsUpEnabled(true);
            getSupportActionBar().setTitle(R.string.chart_title);
        }
        // AppCompat applies a fixed action-bar height; let the title grow with the
        // user's font size, including the shorter landscape action bar.
        android.view.ViewGroup.LayoutParams toolbarLayout = toolbar.getLayoutParams();
        toolbarLayout.height = android.view.ViewGroup.LayoutParams.WRAP_CONTENT;
        toolbar.setLayoutParams(toolbarLayout);
    }

    @Override
    public boolean onOptionsItemSelected(MenuItem item) {
        if (item.getItemId() == android.R.id.home) {
            finish();
            return true;
        }
        return super.onOptionsItemSelected(item);
    }

    @Override
    protected void onDestroy() {
        if (isCalculating && nativeLib != null) {
            nativeLib.cancelSppBatch();
        }
        if (progressInstance == this) progressInstance = null;
        super.onDestroy();
    }

    private void setupChart(LineChart chart, String description, String unit) {
        chart.getDescription().setText(description);
        chart.getDescription().setEnabled(true);
        chart.setTouchEnabled(true);
        chart.setDragEnabled(true);
        chart.setScaleEnabled(true);
        chart.setPinchZoom(true);
        chart.setDrawGridBackground(false);
        chart.setBackgroundColor(getColor(R.color.ionospp_surface));
        chart.setNoDataTextColor(getColor(R.color.ionospp_text_secondary));
        chart.getDescription().setTextColor(getColor(R.color.ionospp_text_secondary));
        chart.setExtraOffsets(4f, 12f, 8f, 8f);

        // Configure the X axis.
        XAxis xAxis = chart.getXAxis();
        xAxis.setPosition(XAxis.XAxisPosition.BOTTOM);
        xAxis.setDrawGridLines(true);
        xAxis.setGranularity(1f);
        xAxis.setLabelCount(10);
        xAxis.setTextColor(getColor(R.color.ionospp_text_secondary));
        xAxis.setGridColor(getColor(R.color.ionospp_plot_grid));
        xAxis.setAxisLineColor(getColor(R.color.ionospp_plot_axis));
        xAxis.setValueFormatter(new ValueFormatter() {
            @Override
            public String getFormattedValue(float value) {
                return String.valueOf((int)value);
            }
        });

        // Configure the Y axis.
        YAxis leftAxis = chart.getAxisLeft();
        leftAxis.setDrawGridLines(true);
        leftAxis.setTextColor(getColor(R.color.ionospp_text_secondary));
        leftAxis.setGridColor(getColor(R.color.ionospp_plot_grid));
        leftAxis.setAxisLineColor(getColor(R.color.ionospp_plot_axis));
        if ("PDOP".equals(description) || "Valid Satellites".equals(description)) {
            leftAxis.setAxisMinimum(0f);
        }

        YAxis rightAxis = chart.getAxisRight();
        rightAxis.setEnabled(false);

        // Configure the legend.
        Legend legend = chart.getLegend();
        legend.setForm(Legend.LegendForm.LINE);
        legend.setTextSize(12f);
        legend.setVerticalAlignment(Legend.LegendVerticalAlignment.BOTTOM);
        legend.setHorizontalAlignment(Legend.LegendHorizontalAlignment.LEFT);
        legend.setOrientation(Legend.LegendOrientation.HORIZONTAL);
        legend.setDrawInside(false);
        legend.setWordWrapEnabled(true);
        legend.setTextColor(getColor(R.color.ionospp_text_primary));

        chart.setData(new LineData());
    }

    private static int sanitizeExternalDcbMode(int mode) {
        if (mode == IonoSppNative.EXTERNAL_DCB_SELECTED_ONLY ||
                mode == IonoSppNative.EXTERNAL_DCB_AUTO) {
            return mode;
        }
        return IonoSppNative.EXTERNAL_DCB_DISABLED;
    }

    private String externalDcbPolicySummary() {
        return "External DCB: " + IonoSppNative.externalDcbModeName(externalDcbMode);
    }

    private String externalDcbFileForExport() {
        if (externalDcbMode == IonoSppNative.EXTERNAL_DCB_DISABLED) return "ignored";
        if (dcbFilePath == null || dcbFilePath.isEmpty()) {
            return externalDcbMode == IonoSppNative.EXTERNAL_DCB_AUTO ?
                    "auto-search" : "none";
        }
        return LegacyDcbFileSet.basenames(dcbFilePath);
    }

    private String createPostSppRunId() {
        java.text.SimpleDateFormat format = new java.text.SimpleDateFormat(
                "yyyyMMdd_HHmmss_SSS", Locale.US);
        format.setTimeZone(java.util.TimeZone.getTimeZone("UTC"));
        return "post_spp_" + format.format(new java.util.Date());
    }

    private void calculateAndPlot() {
        if (isCalculating) return;
        if (externalDcbMode == IonoSppNative.EXTERNAL_DCB_SELECTED_ONLY &&
                !LegacyDcbFileSet.readableForApp(dcbFilePath)) {
            Toast.makeText(this, "Selected-file-set DCB mode requires valid .dcb files",
                    Toast.LENGTH_LONG).show();
            return;
        }
        final int modelMask = selectedBaseModelMask();
        final int outputMask = IonoSppNative.BATCH_OUTPUT_SPP;
        final int rotiMode = ROTI_MODE_IDS[spinnerRotiMode.getSelectedItemPosition()];
        final int rotiWeight = ROTI_WEIGHT_IDS[spinnerRotiWeight.getSelectedItemPosition()];
        final File backgroundForRun=rotiConfigurationFile;
        final int rotiQc = IonoSppNative.ROTI_QC_ORI_MW_GF + spinnerRotiQc.getSelectedItemPosition();
        final int navSysMask = checkRotiGpsOnly.isChecked() ?
                IonoSppNative.NAVSYS_GPS : IonoSppNative.NAVSYS_FULL;
        boolean readPreciseRotiConfiguration;
        if (BuildConfig.CPP_CORE) {
            int issue = IonoSppNative.postBatchInputIssueNative(modelMask, outputMask, navSysMask,
                    rotiMode, rotiWeight, elMaskDeg, existingFile(tecFilePath),
                    existingFile(cnavFilePath), existingFile(sbasFilePath), backgroundForRun != null);
            readPreciseRotiConfiguration = issue == 9;
            String message = postBatchInputMessage(issue);
            if (message != null) {
                Toast.makeText(this, message, issue == 1 ? Toast.LENGTH_SHORT : Toast.LENGTH_LONG).show();
                return;
            }
        } else {
            if (modelMask == 0) {
                Toast.makeText(this, "Select at least one ionospheric strategy", Toast.LENGTH_SHORT).show();
                return;
            }
            String dependencyError = selectedModelDependencyError();
            if (dependencyError != null) {
                Toast.makeText(this, dependencyError, Toast.LENGTH_LONG).show();
                return;
            }
            if (rotiMode != IonoSppNative.ROTI_OFF &&
                    (modelMask != (1 << 2) || outputMask != IonoSppNative.BATCH_OUTPUT_SPP)) {
                Toast.makeText(this, R.string.roti_requires_if12_spp,
                        Toast.LENGTH_LONG).show();
                return;
            }
            if (rotiMode != IonoSppNative.ROTI_OFF &&
                    navSysMask != IonoSppNative.NAVSYS_GPS) {
                Toast.makeText(this, R.string.roti_requires_gps_only,
                        Toast.LENGTH_LONG).show();
                return;
            }
            if(rotiMode!=IonoSppNative.ROTI_OFF&&IonoSppNative.isRotiWeightingProfile(rotiWeight)&&
                    (rotiMode==IonoSppNative.ROTI_GATE_ONLY||Math.abs(elMaskDeg-15)>1e-9)) {
                Toast.makeText(this,R.string.roti_requires_elevation_and_mode,Toast.LENGTH_LONG).show();return;
            }
            readPreciseRotiConfiguration = rotiMode == IonoSppNative.ROTI_AUGMENT && IonoSppNative.isRotiWeightingProfile(rotiWeight);
        }
        if (readPreciseRotiConfiguration) {
            try{if(backgroundForRun==null)throw new IOException(getString(R.string.roti_precise_configuration_required));RotiPreciseConfiguration.load(backgroundForRun);}
            catch(Exception e){Toast.makeText(this,e.getMessage(),Toast.LENGTH_LONG).show();return;}
        }

        buttonImportRotiConfiguration.setEnabled(false);
        spinnerRotiMode.setEnabled(false);
        spinnerRotiWeight.setEnabled(false);
        spinnerRotiQc.setEnabled(false);
        checkRotiGpsOnly.setEnabled(false);
        isCalculating = true;
        cancelRequested = false;
        if (buttonCalculate != null) buttonCalculate.setEnabled(false);
        if (buttonCancelCalculation != null) buttonCancelCalculation.setEnabled(true);
        if (buttonSelectModels != null) buttonSelectModels.setEnabled(false);
        buttonViewModels.setEnabled(false);

        // Set the static reference used by JNI progress updates.
        progressInstance = this;

        if (progressContainer != null) {
            progressContainer.setVisibility(android.view.View.VISIBLE);
        }
        progressBar.setProgress(0);
        progressText.setText("Initializing...");

        new Thread(() -> {
            try {
                // Run the batch calculation.
                // JNI creates and populates this array.
                SppResult[][] resultArrays = new SppResult[MODEL_NAMES.length][];

                String rotiRunId = rotiMode == IonoSppNative.ROTI_OFF ? null : createPostSppRunId();
                File rotiRunDirectory = null;
                if (rotiMode != IonoSppNative.ROTI_OFF) {
                    File external = getExternalFilesDir(null);
                    if (external == null) throw new IOException("Result directory unavailable");
                    rotiRunDirectory = new File(new File(new File(external,"result"),"post_spp_runs"),rotiRunId);
                }
                int success = rotiMode == IonoSppNative.ROTI_OFF ?
                        nativeLib.runSppBatchConfigured(obsFilePath, navFilePath, cnavFilePath,
                                                    tecFilePath, sbasFilePath, dcbFilePath,
                                                     externalDcbMode, elMaskDeg,
                                                     modelMask, navSysMask, outputMask,
                                                     resultArrays,If12Options.load(this)) :
                        RotiBatchRunner.run(this, nativeLib, obsFilePath, navFilePath,
                                cnavFilePath, tecFilePath, sbasFilePath, dcbFilePath,
                                externalDcbMode, elMaskDeg, modelMask, navSysMask,
                                outputMask, rotiMode,
                                rotiQc, rotiWeight, backgroundForRun, rotiRunDirectory, resultArrays);

                PostProcessSppAnalysis.Result analysisForRun = null;
                PostProcessSppExperimentExporter.ExportResult exportForRun = null;
                String experimentExportError = null;
                if (success == 1) {
                    try {
                        String[] resolvedNames = resolvedModelNames(resultArrays);
                        StationTruth truth = loadReferenceTruth();
                        PostProcessSppAnalysis.Reference reference = truth == null ? null :
                                new PostProcessSppAnalysis.Reference(
                                        truth.x, truth.y, truth.z, truth.latDeg, truth.lonDeg,
                                        truth.absoluteReference, truth.referenceSource);
                        analysisForRun = PostProcessSppAnalysis.analyzeForApp(
                                resultArrays, resolvedNames, modelMask, reference);
                        File externalDir = getExternalFilesDir(null);
                        if (externalDir == null) {
                            throw new IOException("External app result directory is unavailable");
                        }
                        String runId = rotiRunId == null ? createPostSppRunId() : rotiRunId;
                        File runDirectory = rotiRunDirectory != null ? rotiRunDirectory : new File(
                                new File(new File(externalDir, "result"), "post_spp_runs"),
                                runId);
                        String exportedDcb = externalDcbMode ==
                                IonoSppNative.EXTERNAL_DCB_DISABLED ?
                                "ignored" : dcbFilePath;
                        PostProcessSppExperimentExporter.Config config =
                                new PostProcessSppExperimentExporter.Config(
                                        runId, obsFilePath, navFilePath, cnavFilePath,
                                        tecFilePath, sbasFilePath, exportedDcb, truthFilePath,
                                        IonoSppNative.externalDcbModeName(externalDcbMode),
                                        elMaskDeg, navSysMask,
                                        BuildConfig.SOURCE_FINGERPRINT,
                                        BuildConfig.BUILD_UTC);
                        exportForRun = PostProcessSppExperimentExporter.export(
                                runDirectory, resultArrays, resolvedNames,
                                analysisForRun, config);
                    } catch (Exception exportError) {
                        experimentExportError = exportError.getMessage() == null ?
                                exportError.getClass().getSimpleName() : exportError.getMessage();
                        Log.e(TAG, "Post-processed experiment export failed", exportError);
                    }
                }

                if (success == 1) exportBatchPosFiles(resultArrays, resolvedModelNames(resultArrays));
                final PostProcessSppExperimentExporter.ExportResult completedExport = exportForRun;
                final String completedExportError = experimentExportError;

                runOnUiThread(() -> {
                    try {
                        if (progressContainer != null) {
                            progressContainer.setVisibility(android.view.View.GONE);
                        }
                        progressInstance = null;
                        isCalculating = false;
                        spinnerRotiMode.setEnabled(true);
                        buttonImportRotiConfiguration.setEnabled(true);
                        spinnerRotiWeight.setEnabled(true);
                        spinnerRotiQc.setEnabled(true);
                        checkRotiGpsOnly.setEnabled(true);
                        if (buttonCalculate != null) buttonCalculate.setEnabled(true);
                        if (buttonCancelCalculation != null) buttonCancelCalculation.setEnabled(false);
                        if (buttonSelectModels != null) buttonSelectModels.setEnabled(true);
                        buttonViewModels.setEnabled(lastResultArrays != null);

                        if (success == 1 && resultArrays != null && resultArrays.length > 0) {
                        // Check whether any valid data was produced.
                        int validModels = 0;
                        for (int i = 0; i < resultArrays.length; i++) {
                            SppResult[] results = resultArrays[i];
                            if (PostSppChartData.successCount(results) > 0) {
                                validModels++;
                            }
                        }

                        if (success == 1) {
                            try {
                                Log.i(TAG, "Batch completed: outputMask=" + outputMask +
                                        ", modelMask=" + modelMask +
                                        ", populatedSeries=" + validModels);
                                lastResultArrays = resultArrays;
                                calculatedModelMask = modelMask;
                                visibleModelMask = modelMask;
                                buttonViewModels.setEnabled(true);
                                updateViewModelsButton();
                                plotResults(resultArrays);
                                if (completedExport != null) {
                                    Toast.makeText(this,
                                            "Full-epoch SPP tables exported: " +
                                                    completedExport.directory.getAbsolutePath(),
                                            Toast.LENGTH_LONG).show();
                                } else if (completedExportError != null) {
                                    Toast.makeText(this,
                                            "Full-epoch export failed: " + completedExportError,
                                            Toast.LENGTH_LONG).show();
                                }
                            } catch (Exception e) {
                            Toast.makeText(this, "Chart rendering failed: " + e.getMessage(), Toast.LENGTH_LONG).show();
                            }
                        } else {
                        Toast.makeText(this, "No valid calculation results", Toast.LENGTH_SHORT).show();
                        }
                    } else {
                    Toast.makeText(this,
                            cancelRequested ? "Calculation cancelled" : "Calculation failed",
                            Toast.LENGTH_SHORT).show();
                    }
                    } catch (Exception e) {
                    Toast.makeText(this, "UI update failed: " + e.getMessage(), Toast.LENGTH_LONG).show();
                    }
                });
            } catch (Exception e) {
                runOnUiThread(() -> {
                    if (progressContainer != null) {
                        progressContainer.setVisibility(android.view.View.GONE);
                    }
                    progressInstance = null;
                    isCalculating = false;
                    spinnerRotiMode.setEnabled(true);
                    buttonImportRotiConfiguration.setEnabled(true);
                        spinnerRotiWeight.setEnabled(true);
                        spinnerRotiQc.setEnabled(true);
                    checkRotiGpsOnly.setEnabled(true);
                    if (buttonCalculate != null) buttonCalculate.setEnabled(true);
                    if (buttonCancelCalculation != null) buttonCancelCalculation.setEnabled(false);
                    if (buttonSelectModels != null) buttonSelectModels.setEnabled(true);
                        buttonViewModels.setEnabled(lastResultArrays != null);
                Toast.makeText(this, "Calculation error: " + e.getMessage(), Toast.LENGTH_LONG).show();
                });
            }
        }).start();
    }

    private void plotResults(SppResult[][] resultArrays) {
        String[] modelNames = resolvedModelNames(resultArrays);
        boolean dark = (getResources().getConfiguration().uiMode
                & android.content.res.Configuration.UI_MODE_NIGHT_MASK)
                == android.content.res.Configuration.UI_MODE_NIGHT_YES;
        int[] colors = (dark ? MODEL_COLORS_DARK : MODEL_COLORS).clone();
        // The uncorrected baseline must remain visible on both light and dark surfaces.
        colors[0] = getColor(R.color.ionospp_text_primary);

        // Find the first valid model to determine the epoch count.
        int numEpochs = 0;
        for (SppResult[] results : resultArrays) {
            if (results != null && results.length > 0) {
                numEpochs = results.length;
                break;
            }
        }

        if (numEpochs == 0) {
            Toast.makeText(this, "No valid data", Toast.LENGTH_SHORT).show();
            return;
        }

        StationTruth stationTruth = loadReferenceTruth();
        if (stationTruth == null) {
            stationTruth = buildRobustDailyReference(resultArrays, modelNames);
        }

        List<ILineDataSet> eastDataSets = new ArrayList<>();
        List<ILineDataSet> northDataSets = new ArrayList<>();
        List<ILineDataSet> upDataSets = new ArrayList<>();
        List<ILineDataSet> err3dDataSets = new ArrayList<>();
        List<ILineDataSet> pdopDataSets = new ArrayList<>();
        List<ILineDataSet> nsatDataSets = new ArrayList<>();
        StringBuilder eastStatsText = new StringBuilder(
                "East RMS/STD (m)" + "\n");
        StringBuilder northStatsText = new StringBuilder(
                "North RMS/STD (m)" + "\n");
        StringBuilder upStatsText = new StringBuilder(
                "Up RMS/STD (m)" + "\n");
        StringBuilder err3dStatsText = new StringBuilder(
                "3D RMS/STD (m)" + "\n");

        for (int modelIdx = 0; modelIdx < resultArrays.length && modelIdx < modelNames.length && modelIdx < colors.length; modelIdx++) {
            if (!shouldDisplayModel(modelIdx, modelNames)) continue;
            SppResult[] results = resultArrays[modelIdx];
            if (results == null || results.length == 0) continue;

            PostProcessSppAnalysis.Reference reference = stationTruth == null ? null :
                    new PostProcessSppAnalysis.Reference(stationTruth.x, stationTruth.y, stationTruth.z,
                            stationTruth.latDeg, stationTruth.lonDeg, stationTruth.absoluteReference,
                            stationTruth.referenceSource);
            PostSppChartData.Series series = PostSppChartData.buildForApp(results, reference);
            List<Entry> eastEntries = chartEntries(series.east);
            List<Entry> northEntries = chartEntries(series.north);
            List<Entry> upEntries = chartEntries(series.up);
            List<Entry> err3dEntries = chartEntries(series.error3d);
            List<Entry> pdopEntries = chartEntries(series.pdop);
            List<Entry> nsatEntries = chartEntries(series.satellites);

            if (!eastEntries.isEmpty()) {
                Stats eastStats = computeStats(eastEntries);
                Stats northStats = computeStats(northEntries);
                Stats upStats = computeStats(upEntries);
                Stats err3dStats = computeStats(err3dEntries);
                eastStatsText.append(formatStatsLine(modelNames[modelIdx], eastStats)).append('\n');
                northStatsText.append(formatStatsLine(modelNames[modelIdx], northStats)).append('\n');
                upStatsText.append(formatStatsLine(modelNames[modelIdx], upStats)).append('\n');
                err3dStatsText.append(formatStatsLine(modelNames[modelIdx], err3dStats)).append('\n');

                eastDataSets.add(buildDataSet(eastEntries, modelNames[modelIdx], colors[modelIdx]));
                northDataSets.add(buildDataSet(northEntries, modelNames[modelIdx], colors[modelIdx]));
                upDataSets.add(buildDataSet(upEntries, modelNames[modelIdx], colors[modelIdx]));
                err3dDataSets.add(buildDataSet(err3dEntries, modelNames[modelIdx], colors[modelIdx]));
            }
            if (!pdopEntries.isEmpty()) pdopDataSets.add(buildDataSet(pdopEntries, modelNames[modelIdx], colors[modelIdx]));
            if (!nsatEntries.isEmpty()) nsatDataSets.add(buildDataSet(nsatEntries, modelNames[modelIdx], colors[modelIdx]));
        }
        textResultModeSummary.setText(buildSppSummary(resultArrays, modelNames) +
                (stationTruth == null ? " • No position reference; PDOP and satellite counts remain available." :
                        (stationTruth.absoluteReference ? " • Position errors" : " • Repeatability") +
                                " • " + stationTruth.referenceSource));
        String noReference = stationTruth == null ? "Position reference unavailable" : "No successful epochs for selected models";
        chartLat.setNoDataText(noReference); chartLon.setNoDataText(noReference);
        chartHeight.setNoDataText(noReference); chart3d.setNoDataText(noReference);

        try {
            setCombinedData(chartLat, eastDataSets);
            setCombinedData(chartLon, northDataSets);
            setCombinedData(chartHeight, upDataSets);
            setCombinedData(chart3d, err3dDataSets);
            setCombinedData(chartPdop, pdopDataSets);
            setCombinedData(chartNsat, nsatDataSets);

            textEastStats.setText(eastStatsText.toString().trim());
            textNorthStats.setText(northStatsText.toString().trim());
            textUpStats.setText(upStatsText.toString().trim());
            text3dStats.setText(err3dStatsText.toString().trim());
            if (eastDataSets.isEmpty()) {
                Toast.makeText(this,
                        "No renderable position series matched the selected output and models",
                        Toast.LENGTH_LONG).show();
            }

        } catch (Exception e) {
            Toast.makeText(this, "Failed to set chart data: " + e.getMessage(), Toast.LENGTH_LONG).show();
        }
    }

    private String[] resolvedModelNames(SppResult[][] resultArrays) {
        String[] names = MODEL_NAMES.clone();
        if (resultArrays == null) return names;
        for (int modelIdx = 0;
             modelIdx < resultArrays.length && modelIdx < names.length;
             modelIdx++) {
            SppResult[] series = resultArrays[modelIdx];
            names[modelIdx] = ChartResultModelResolver.resolve(names[modelIdx], series);
        }
        return names;
    }

    private void showModelSelectionDialog() {
        List<Integer> availableIndexes = new ArrayList<>();
        List<String> availableLabels = new ArrayList<>();
        for (int i = 0; i < 10; i++) {
            availableIndexes.add(i);
            availableLabels.add(MODEL_NAMES[i]);
        }

        boolean[] checked = new boolean[availableIndexes.size()];
        Set<Integer> pendingSelection = new LinkedHashSet<>();
        for (int i = 0; i < availableIndexes.size(); i++) {
            int modelIdx = availableIndexes.get(i);
            boolean isChecked = !customModelSelectionEnabled || selectedModelIndexes.contains(modelIdx);
            checked[i] = isChecked;
            if (isChecked) {
                pendingSelection.add(modelIdx);
            }
        }

        new AlertDialog.Builder(this)
                .setTitle("Calculation models")
                .setMultiChoiceItems(availableLabels.toArray(new String[0]), checked,
                        (dialog, which, isChecked) -> {
                            int modelIdx = availableIndexes.get(which);
                            if (isChecked) {
                                pendingSelection.add(modelIdx);
                            } else {
                                pendingSelection.remove(modelIdx);
                            }
                        })
                .setPositiveButton("OK", (dialog, which) -> {
                    selectedModelIndexes.clear();
                    selectedModelIndexes.addAll(pendingSelection);
                    customModelSelectionEnabled = true;
                    updateModelSelectionButton();
                    Toast.makeText(this, "Calculation models updated. Press Calculate to run them.", Toast.LENGTH_SHORT).show();
                })
                .setNeutralButton("Select all", (dialog, which) -> {
                    selectedModelIndexes.clear();
                    for (int i = 0; i < 10; i++) selectedModelIndexes.add(i);
                    customModelSelectionEnabled = true;
                    updateModelSelectionButton();
                })
                .setNegativeButton("Cancel", null)
                .show();
    }

    private void updateModelSelectionButton() {
        if (buttonSelectModels == null) return;
        if (customModelSelectionEnabled) {
            buttonSelectModels.setText(String.format(Locale.US,
                    "Calculation models (%d)", selectedModelIndexes.size()));
        } else {
            buttonSelectModels.setText("Calculation models");
        }
    }

    private int selectedBaseModelMask() {
        if (!customModelSelectionEnabled) return (1 << 10) - 1;
        int mask = 0;
        for (Integer modelIdx : selectedModelIndexes) {
            if (modelIdx != null && modelIdx >= 0 && modelIdx < 10) {
                mask |= 1 << modelIdx;
            }
        }
        return mask;
    }

    private String postBatchInputMessage(int issue) {
        switch (issue) {
            case 1: return "Select at least one ionospheric strategy";
            case 2: return "GIM correction requires a selected IONEX file.";
            case 3: return "BDGIM requires a selected CNAV parameter file.";
            case 4: return "SBAS requires a selected SBAS message file.";
            case 5: return getString(R.string.roti_requires_if12_spp);
            case 6: return getString(R.string.roti_requires_gps_only);
            case 7: return getString(R.string.roti_requires_elevation_and_mode);
            case 8: return getString(R.string.roti_precise_configuration_required);
            default: return null;
        }
    }

    private String selectedModelDependencyError() {
        int mask = selectedBaseModelMask();
        if ((mask & (1 << 4)) != 0 && !existingFile(tecFilePath)) {
            return "GIM correction requires a selected IONEX file.";
        }
        if ((mask & (1 << 6)) != 0 && !existingFile(cnavFilePath)) {
            return "BDGIM requires a selected CNAV parameter file.";
        }
        if ((mask & (1 << 9)) != 0 && !existingFile(sbasFilePath)) {
            return "SBAS requires a selected SBAS message file.";
        }
        return null;
    }

    private boolean existingFile(String path) {
        return path != null && !path.trim().isEmpty() && new File(path).isFile();
    }

    private boolean shouldDisplayModel(int modelIdx, String[] modelNames) {
        if (modelNames == null || modelIdx < 0 || modelIdx >= modelNames.length) return false;
        return PostSppChartData.isVisible(modelIdx, visibleModelMask);
    }

    private String buildSppSummary(SppResult[][] results, String[] names) {
        int selected = 0, available = 0;
        List<String> failed = new ArrayList<>();
        for (int i = 0; i < names.length && i < results.length; i++) {
            if (!PostSppChartData.isVisible(i, visibleModelMask)) continue;
            selected++;
            if (PostSppChartData.successCount(results[i]) > 0) available++;
            else failed.add(names[i]);
        }
        return String.format(Locale.US, "%d/%d visible models • Successful epochs per model", available, selected) +
                (failed.isEmpty() ? "" : " • Unavailable: " + TextUtils.join(", ", failed));
    }

    private List<Entry> chartEntries(List<PostSppChartData.Point> points) {
        List<Entry> entries = new ArrayList<>(points.size());
        for (PostSppChartData.Point point : points) entries.add(new Entry(point.epoch, (float) point.value));
        return entries;
    }

    private void updateRotiToggle(boolean expanded) {
        String mode = new String[]{"Off", "Monitor", "Weighting"}[spinnerRotiMode.getSelectedItemPosition()];
        buttonToggleRoti.setText((expanded ? "▾ " : "▸ ") + "ROTI options • " + mode);
    }

    private void updateViewModelsButton() {
        buttonViewModels.setText("Visible models (" + Integer.bitCount(visibleModelMask) + ")");
    }

    private void showVisibleModelsDialog() {
        if (lastResultArrays == null) return;
        List<Integer> indexes = new ArrayList<>();
        List<String> labels = new ArrayList<>();
        for (int i = 0; i < MODEL_NAMES.length; i++) {
            if ((calculatedModelMask & (1 << i)) == 0) continue;
            indexes.add(i);
            int count = PostSppChartData.successCount(lastResultArrays[i]);
            labels.add(MODEL_NAMES[i] + " • " + count + "/" + (lastResultArrays[i] == null ? 0 : lastResultArrays[i].length) + " epochs");
        }
        boolean[] checked = new boolean[indexes.size()];
        final int[] pending = {visibleModelMask};
        for (int i = 0; i < checked.length; i++) checked[i] = PostSppChartData.isVisible(indexes.get(i), pending[0]);
        new AlertDialog.Builder(this).setTitle("Models shown in charts")
                .setMultiChoiceItems(labels.toArray(new String[0]), checked, (dialog, which, on) -> {
                    int bit = 1 << indexes.get(which);
                    pending[0] = on ? pending[0] | bit : pending[0] & ~bit;
                })
                .setPositiveButton("Apply", (dialog, which) -> {
                    if (pending[0] == 0) { Toast.makeText(this, "Select at least one model", Toast.LENGTH_SHORT).show(); return; }
                    visibleModelMask = pending[0]; updateViewModelsButton(); plotResults(lastResultArrays);
                })
                .setNeutralButton("Show all", (dialog, which) -> {
                    visibleModelMask = calculatedModelMask; updateViewModelsButton(); plotResults(lastResultArrays);
                }).setNegativeButton("Cancel", null).show();
    }

    private void setCombinedData(LineChart chart, List<ILineDataSet> dataSets) {
        if (chart == null) return;
        if (dataSets == null || dataSets.isEmpty()) {
            chart.clear();
            chart.invalidate();
            return;
        }
        LineData lineData = new LineData();
        for (ILineDataSet dataSet : dataSets) {
            if (dataSet != null) {
                lineData.addDataSet(dataSet);
            }
        }
        if (lineData.getDataSetCount() > 0) {
            chart.setData(lineData);
            chart.invalidate();
        }
    }

    private LineDataSet buildDataSet(List<Entry> entries, String label, int color) {
        LineDataSet dataSet = new LineDataSet(entries, label);
        dataSet.setColor(color);
        dataSet.setLineWidth(2f);
        dataSet.setDrawCircles(false);
        dataSet.setDrawValues(false);
        return dataSet;
    }

    private String formatStatsLine(String modelName, Stats stats) {
        return String.format(Locale.US,
                "%s: Mean=%.3f, STD=%.3f, RMS=%.3f, P95=%.3f, Max=%.3f, n=%d",
                modelName, stats.mean, stats.std, stats.rms,
                stats.p95Abs, stats.maxAbs, stats.count);
    }

    private Stats computeStats(List<Entry> entries) {
        int n = entries == null ? 0 : entries.size();
        if (BuildConfig.CPP_CORE) {
            float[] values = new float[n];
            for (int i = 0; i < n; i++) values[i] = entries.get(i).getY();
            double[] stats = IonoSppNative.postChartStats(values);
            return new Stats(stats[0], stats[1], stats[2], stats[3], stats[4], n);
        }
        if (n == 0) {
            return new Stats(0.0, 0.0, 0.0, 0.0, 0.0, 0);
        }
        double sum = 0.0;
        double sumSq = 0.0;
        List<Double> absoluteValues = new ArrayList<>(n);
        double maxAbs = 0.0;
        for (Entry entry : entries) {
            double v = entry.getY();
            sum += v;
            sumSq += v * v;
            double absolute = Math.abs(v);
            absoluteValues.add(absolute);
            maxAbs = Math.max(maxAbs, absolute);
        }
        double mean = sum / n;
        double rms = Math.sqrt(sumSq / n);
        double var = 0.0;
        if (n > 1) {
            for (Entry entry : entries) {
                double d = entry.getY() - mean;
                var += d * d;
            }
            var /= (n - 1);
        }
        Collections.sort(absoluteValues);
        return new Stats(mean, rms, Math.sqrt(var),
                ErrorPercentiles.linear(absoluteValues, 0.95), maxAbs, n);
    }

    private StationTruth buildRobustDailyReference(
            SppResult[][] resultArrays, String[] modelNames) {
        if (BuildConfig.CPP_CORE) {
            double[] reference = IonoSppNative.postDailyReference(resultArrays);
            if (reference == null) return null;
            int model = (int) reference[0];
            String name = modelNames != null && model < modelNames.length
                    ? modelNames[model] : "selected solution";
            return new StationTruth("ROBUST_DAILY", reference[1], reference[2], reference[3],
                    reference[4], reference[5], reference[6], false, "robust daily median of " + name);
        }
        if (resultArrays == null) return null;
        for (int modelIdx = 0; modelIdx < resultArrays.length; modelIdx++) {
            SppResult[] series = resultArrays[modelIdx];
            if (series == null) continue;
            List<Double> xs = new ArrayList<>();
            List<Double> ys = new ArrayList<>();
            List<Double> zs = new ArrayList<>();
            for (SppResult result : series) {
                if (!isUsableSolution(result)) continue;
                xs.add(result.x);
                ys.add(result.y);
                zs.add(result.z);
            }
            if (xs.size() < 4) continue;
            Collections.sort(xs);
            Collections.sort(ys);
            Collections.sort(zs);
            double x = median(xs);
            double y = median(ys);
            double z = median(zs);
            double[] llh = ecefToGeodetic(x, y, z);
            String sourceName = modelNames != null && modelIdx < modelNames.length ?
                    modelNames[modelIdx] : "selected solution";
            return new StationTruth("ROBUST_DAILY", x, y, z,
                    llh[0], llh[1], llh[2],
                    false, "robust daily median of " + sourceName);
        }
        return null;
    }

    private double median(List<Double> sortedValues) {
        int n = sortedValues.size();
        if ((n & 1) != 0) return sortedValues.get(n / 2);
        return 0.5 * (sortedValues.get(n / 2 - 1) + sortedValues.get(n / 2));
    }

    private StationTruth loadReferenceTruth() {
        Set<String> stationCandidates = getStationNameCandidates();
        if (BuildConfig.CPP_CORE) return selectReferenceNative(stationCandidates);
        StationTruth explicitTruth = loadExplicitTruthFile(stationCandidates);
        if (explicitTruth != null) {
            return explicitTruth;
        }
        StationTruth sinexTruth = loadStationTruthFromSinex(stationCandidates);
        if (sinexTruth != null) {
            return sinexTruth;
        }
        return loadStationTruth();
    }

    private native StationTruth selectReferenceNative(Set<String> stationCandidates);

    private StationTruth tryReferenceSource(int source, Set<String> stationCandidates) {
        switch (source) {
            case 0: return loadExplicitTruthFile(stationCandidates);
            case 1: return loadStationTruthFromSinex(stationCandidates);
            case 2: return readExternalStationTruth(stationCandidates);
            case 3: return readInternalStationTruth(stationCandidates);
            case 4: return readAssetStationTruth(stationCandidates);
            default: throw new IllegalArgumentException("Unknown reference source");
        }
    }

    private StationTruth loadExplicitTruthFile(Set<String> stationCandidates) {
        if (truthFilePath == null || truthFilePath.trim().isEmpty()) {
            return null;
        }
        File truthFile = new File(truthFilePath);
        if (!truthFile.exists() || !truthFile.isFile()) {
            return null;
        }

        if (BuildConfig.CPP_CORE) return readExplicitReferenceNative(truthFile, truthFile.getName(), stationCandidates);
        String name = truthFile.getName().toLowerCase(Locale.ROOT);
        if (name.endsWith(".snx")) {
            return parseStationTruthFromSinexFile(truthFile, stationCandidates);
        }

        // For non-.snx files, try the stacoor text format so users can supply stacoor_ecef.txt directly.
        StationTruth truth = parseStationTruthFromFile(truthFile, stationCandidates);
        if (truth != null) {
            return truth;
        }

        // Fall back to SINEX parsing when a file has a non-.snx extension but contains SINEX data.
        return parseStationTruthFromSinexFile(truthFile, stationCandidates);
    }

    private native StationTruth readExplicitReferenceNative(File file, String name, Set<String> stationCandidates);

    private StationTruth loadStationTruthFromSinex(Set<String> stationCandidates) {
        if (BuildConfig.CPP_CORE) {
            File observationDir = obsFilePath == null || obsFilePath.isEmpty() ? null
                    : new File(obsFilePath).getParentFile();
            File external = getExternalFilesDir(null);
            return selectSinexNative(observationDir, external == null ? null : new File(external, "data"),
                    new File(getFilesDir(), "input"), stationCandidates);
        }
        for (File sinexFile : collectSinexCandidates()) {
            StationTruth truth = parseStationTruthFromSinexFile(sinexFile, stationCandidates);
            if (truth != null) {
                return truth;
            }
        }
        return null;
    }

    private native StationTruth selectSinexNative(File observationDir, File externalDir, File inputDir,
                                                  Set<String> stationCandidates);

    private List<File> collectSinexCandidates() {
        List<File> candidates = new ArrayList<>();
        Set<String> seen = new LinkedHashSet<>();
        if (obsFilePath != null && !obsFilePath.isEmpty()) {
            File obsFile = new File(obsFilePath);
            File parent = obsFile.getParentFile();
            if (parent != null && parent.isDirectory()) {
                addSinexCandidatesFromDirectory(parent, candidates, seen);
            }
        }

        File externalDir = getExternalFilesDir(null);
        if (externalDir != null) {
            File dataDir = new File(externalDir, "data");
            addSinexCandidatesFromDirectory(dataDir, candidates, seen);
        }

        File inputDir = new File(getFilesDir(), "input");
        addSinexCandidatesFromDirectory(inputDir, candidates, seen);

        return candidates;
    }

    private void addSinexCandidatesFromDirectory(File dir, List<File> out, Set<String> seen) {
        if (dir == null || !dir.exists() || !dir.isDirectory()) return;
        File defaultSinex = new File(dir, DEFAULT_SINEX_FILE_NAME);
        if (defaultSinex.exists() && defaultSinex.isFile()) {
            String key = defaultSinex.getAbsolutePath();
            if (seen.add(key)) out.add(defaultSinex);
        }
        File[] files = dir.listFiles();
        if (files == null) return;
        for (File f : files) {
            if (f == null || !f.isFile()) continue;
            String name = f.getName().toLowerCase(Locale.ROOT);
            if (name.endsWith(".snx")) {
                String key = f.getAbsolutePath();
                if (seen.add(key)) out.add(f);
            }
        }
    }

    private StationTruth parseStationTruthFromSinexFile(File sinexFile, Set<String> stationCandidates) {
        if (sinexFile == null || !sinexFile.exists() || !sinexFile.isFile()) return null;
        if (BuildConfig.CPP_CORE) {
            String[] name = new String[1];
            double[] position = IonoSppNative.postSinexReference(
                    sinexFile.getAbsolutePath().getBytes(java.nio.charset.StandardCharsets.UTF_8),
                    stationCandidates.toArray(new String[0]), name);
            if (position == null) return null;
            double[] llh = ecefToGeodetic(position[0], position[1], position[2]);
            return new StationTruth(name[0], position[0], position[1], position[2], llh[0], llh[1], llh[2]);
        }
        Map<String, SinexStationCoord> stationCoordMap = new HashMap<>();
        try (BufferedReader reader = new BufferedReader(new InputStreamReader(new FileInputStream(sinexFile)))) {
            String line;
            boolean inEstimateBlock = false;
            while ((line = reader.readLine()) != null) {
                if (line.startsWith("+SOLUTION/ESTIMATE")) {
                    inEstimateBlock = true;
                    continue;
                }
                if (line.startsWith("-SOLUTION/ESTIMATE")) {
                    inEstimateBlock = false;
                    continue;
                }
                if (!inEstimateBlock) continue;
                if (line.isEmpty() || line.charAt(0) == '*') continue;

                String[] parts = line.trim().split("\\s+");
                if (parts.length < 4) continue;
                String param = parts[1].toUpperCase(Locale.ROOT);
                if (!"STAX".equals(param) && !"STAY".equals(param) && !"STAZ".equals(param)) continue;
                String stationName = normalizeStationName(parts[2]);
                if (stationName.isEmpty()) continue;
                double value = extractSinexCoordinate(parts);
                if (!Double.isFinite(value) || Math.abs(value) < 1000.0) continue;

                SinexStationCoord coord = stationCoordMap.get(stationName);
                if (coord == null) {
                    coord = new SinexStationCoord(stationName);
                    stationCoordMap.put(stationName, coord);
                }
                if ("STAX".equals(param)) coord.x = value;
                if ("STAY".equals(param)) coord.y = value;
                if ("STAZ".equals(param)) coord.z = value;
            }
        } catch (IOException e) {
            return null;
        }

        for (String candidate : stationCandidates) {
            SinexStationCoord coord = stationCoordMap.get(candidate);
            if (coord != null && coord.complete()) {
                double[] llh = ecefToGeodetic(coord.x, coord.y, coord.z);
                return new StationTruth(coord.station, coord.x, coord.y, coord.z, llh[0], llh[1], llh[2]);
            }
        }

        SinexStationCoord onlyComplete = null;
        int completeCount = 0;
        for (SinexStationCoord coord : stationCoordMap.values()) {
            if (coord.complete()) {
                onlyComplete = coord;
                completeCount++;
            }
        }
        if (completeCount == 1 && onlyComplete != null) {
            double[] llh = ecefToGeodetic(onlyComplete.x, onlyComplete.y, onlyComplete.z);
            return new StationTruth(onlyComplete.station, onlyComplete.x, onlyComplete.y, onlyComplete.z,
                    llh[0], llh[1], llh[2]);
        }
        return null;
    }

    private double extractSinexCoordinate(String[] parts) {
        for (int i = parts.length - 1; i >= 0; i--) {
            try {
                double v = Double.parseDouble(parts[i]);
                if (Double.isFinite(v) && Math.abs(v) > 1000.0) {
                    return v;
                }
            } catch (NumberFormatException ignore) {
            }
        }
        return Double.NaN;
    }

    private File exportBatchPosFiles(SppResult[][] resultArrays, String[] modelNames) {
        File externalDir = getExternalFilesDir(null);
        if (externalDir == null) return null;
        File resultDir = new File(externalDir, "result");
        if (!resultDir.exists() && !resultDir.mkdirs()) {
            return null;
        }

        for (int modelIdx = 0; modelIdx < resultArrays.length && modelIdx < modelNames.length; modelIdx++) {
            SppResult[] results = resultArrays[modelIdx];
            if (results == null || results.length == 0) continue;
            String model = modelNames[modelIdx].toLowerCase(Locale.ROOT).replace(' ', '_');
            String prefix = "epoch_spp_";
            File posFile = new File(resultDir, prefix + model + ".pos");
            writeModelPosFile(posFile, modelNames[modelIdx], results);
            if (model.startsWith("iflc-auto")) {
                writeIflcDiagLogFile(new File(resultDir, prefix + model + "_diag.log"),
                        modelNames[modelIdx], results);
                writeIflcDiagCsvFile(new File(resultDir, prefix + model + "_state.csv"),
                        modelNames[modelIdx], results);
            }
        }
        return resultDir;
    }

    private void writeModelPosFile(File posFile, String modelName, SppResult[] results) {
        try (BufferedWriter writer = new BufferedWriter(new FileWriter(posFile))) {
            writer.write(String.format(Locale.US, "%% model: %s%n", modelName));
            writer.write(String.format(Locale.US, "%% external_dcb_mode: %s%n",
                    IonoSppNative.externalDcbModeName(externalDcbMode)));
            writer.write(String.format(Locale.US, "%% external_dcb_file: %s%n",
                    externalDcbFileForExport()));
            writer.write(String.format(Locale.US, "%% ionex_file: %s%n",
                    tecFilePath == null || tecFilePath.isEmpty() ?
                            "none" : new File(tecFilePath).getName()));
            writer.write("% ionex_header_dcb_policy: common-session when IONEX is loaded\n");
            writer.write("% record_scope: successful_solutions_only\n");
            writer.write("%  time                      latitude(deg) longitude(deg)  height(m)      Q  ns   pdop\n");
            for (SppResult result : results) {
                if (BuildConfig.CPP_CORE) {
                    String record = ResearchText.postPositionRecord(result);
                    if (record != null) {
                        writer.write(record);
                        writer.newLine();
                    }
                    continue;
                }
                if (!isUsableSolution(result)) continue;
                if (!Double.isFinite(result.lat) || !Double.isFinite(result.lon) || !Double.isFinite(result.height)) continue;
                String time = (result.timeStr == null) ? "" : result.timeStr.trim();
                if (time.isEmpty()) continue;
                int q = result.status > 0 ? result.status : 1;
                writer.write(String.format(Locale.US,
                        "%-24s %14.9f %14.9f %11.4f %6d %3d %7.3f%n",
                        time, result.lat, result.lon, result.height, q, result.nsat, result.pdop));
            }
        } catch (IOException ignore) {
            // Export failures must not prevent chart rendering.
        }
    }

    private void writeIflcDiagLogFile(File logFile, String modelName, SppResult[] results) {
        try (BufferedWriter writer = new BufferedWriter(new FileWriter(logFile))) {
            writer.write(String.format(Locale.US, "%% model: %s%n", modelName));
            writer.write(String.format(Locale.US, "%% external_dcb_mode: %s%n",
                    IonoSppNative.externalDcbModeName(externalDcbMode)));
            writer.write(String.format(Locale.US, "%% external_dcb_file: %s%n",
                    externalDcbFileForExport()));
            writer.write(String.format(Locale.US, "%% ionex_file: %s%n",
                    tecFilePath == null || tecFilePath.isEmpty() ?
                            "none" : new File(tecFilePath).getName()));
            writer.write("% ionex_header_dcb_policy: common-session when IONEX is loaded\n");
            for (SppResult result : results) {
                if (result == null) continue;
                if (BuildConfig.CPP_CORE) {
                    writer.write(ResearchText.iflcDiagnosticLine(modelName, result));
                    writer.newLine();
                    continue;
                }
                String line = result.diagMsg == null ? "" : result.diagMsg.trim();
                if (line.isEmpty()) {
                    line = buildIflcDiagLine(modelName, result);
                }
                writer.write(line);
                writer.newLine();
            }
        } catch (IOException ignore) {
            // Export failure should not block chart rendering.
        }
    }

    private void writeIflcDiagCsvFile(File csvFile, String modelName, SppResult[] results) {
        try (BufferedWriter writer = new BufferedWriter(new FileWriter(csvFile))) {
            writeCsvRow(writer,
                    "time", "model", "success", "status", "nsat", "pdop",
                    "diag_nobs", "no_eph", "prange_fail", "no_iflc_pair",
                    "ionocorr_fail", "valsol_fail", "nv", "nx", "iter", "stat",
                    "candidate_gps", "candidate_glo", "candidate_gal", "candidate_bds", "candidate_qzs",
                    "no_iflc_pair_gps", "no_iflc_pair_glo", "no_iflc_pair_gal", "no_iflc_pair_bds", "no_iflc_pair_qzs",
                    "no_eph_gps", "no_eph_glo", "no_eph_gal", "no_eph_bds", "no_eph_qzs",
                    "used_gps", "used_glo", "used_gal", "used_bds", "used_qzs",
                    "bds_obs", "bds_slot0_p", "bds_slot1_p", "bds_slot2_p",
                    "bds_code_c2", "bds_code_c6", "bds_code_c7", "bds_pair_26", "bds_pair_27",
                    "iflc_plan_valid", "iflc_reject_no_pair", "iflc_reject_no_eph",
                    "iflc_reject_clock_ref", "iflc_reject_missing_bias",
                    "iflc_reject_signal_health", "iflc_reject_variance",
                    "iflc_gal_fnav", "iflc_gal_inav", "iflc_bds_modern",
                    "iflc_bds_legacy", "iflc_bds_b1c_b2a", "iflc_bds_b1i_b2a",
                    "iflc_bds_b1i_b3i", "iflc_bds_b1i_b2i",
                    "iflc_bds_legacy_fallback",
                    "doppler_file_capability", "doppler_status", "doppler_raw",
                    "doppler_avail", "doppler_used",
                    "doppler_missing", "doppler_lsq_fail",
                    "doppler_wls_speed_mps", "clock_drift_mps",
                    "doppler_wls_clock_drift_mps", "doppler_rms_mps", "doppler_max_mps",
                    "error_msg", "diag_msg");
            for (SppResult result : results) {
                if (result == null) continue;
                if (BuildConfig.CPP_CORE) {
                    writer.write(ResearchText.iflcStateLine(modelName, result));
                    writer.newLine();
                    continue;
                }
                String pdop = Double.isFinite(result.pdop)
                        ? String.format(Locale.US, "%.3f", result.pdop)
                        : "";
                writeCsvRow(writer,
                        safeText(result.timeStr),
                        modelName,
                        isUsableSolution(result) ? "1" : "0",
                        Integer.toString(result.status),
                        Integer.toString(result.nsat),
                        pdop,
                        Integer.toString(result.diagNobs),
                        Integer.toString(result.diagNoEph),
                        Integer.toString(result.diagPrangeFail),
                        Integer.toString(result.diagNoIflcPair),
                        Integer.toString(result.diagIonocorrFail),
                        Integer.toString(result.diagValsolFail),
                        Integer.toString(result.diagNv),
                        Integer.toString(result.diagNx),
                        Integer.toString(result.diagIter),
                        Integer.toString(result.diagStat),
                        Integer.toString(result.candidateGps),
                        Integer.toString(result.candidateGlo),
                        Integer.toString(result.candidateGal),
                        Integer.toString(result.candidateBds),
                        Integer.toString(result.candidateQzs),
                        Integer.toString(result.noIflcPairGps),
                        Integer.toString(result.noIflcPairGlo),
                        Integer.toString(result.noIflcPairGal),
                        Integer.toString(result.noIflcPairBds),
                        Integer.toString(result.noIflcPairQzs),
                        Integer.toString(result.noEphGps),
                        Integer.toString(result.noEphGlo),
                        Integer.toString(result.noEphGal),
                        Integer.toString(result.noEphBds),
                        Integer.toString(result.noEphQzs),
                        Integer.toString(result.usedGps),
                        Integer.toString(result.usedGlo),
                        Integer.toString(result.usedGal),
                        Integer.toString(result.usedBds),
                        Integer.toString(result.usedQzs),
                        Integer.toString(result.bdsObs),
                        Integer.toString(result.bdsSlot0P),
                        Integer.toString(result.bdsSlot1P),
                        Integer.toString(result.bdsSlot2P),
                        Integer.toString(result.bdsCodeC2),
                        Integer.toString(result.bdsCodeC6),
                        Integer.toString(result.bdsCodeC7),
                        Integer.toString(result.bdsPair26),
                        Integer.toString(result.bdsPair27),
                        Integer.toString(result.iflcPlanValid),
                        Integer.toString(result.iflcRejectNoPair),
                        Integer.toString(result.iflcRejectNoEph),
                        Integer.toString(result.iflcRejectClockRef),
                        Integer.toString(result.iflcRejectMissingBias),
                        Integer.toString(result.iflcRejectSignalHealth),
                        Integer.toString(result.iflcRejectVariance),
                        Integer.toString(result.iflcGalFnav),
                        Integer.toString(result.iflcGalInav),
                        Integer.toString(result.iflcBdsModern),
                        Integer.toString(result.iflcBdsLegacy),
                        Integer.toString(result.iflcBdsB1cB2a),
                        Integer.toString(result.iflcBdsB1iB2a),
                        Integer.toString(result.iflcBdsB1iB3i),
                        Integer.toString(result.iflcBdsB1iB2i),
                        Integer.toString(result.iflcBdsLegacyFallback),
                        Integer.toString(result.dopplerFileCapability),
                        Integer.toString(result.dopplerStatus),
                        Integer.toString(result.dopplerRaw),
                        Integer.toString(result.dopplerAvail),
                        Integer.toString(result.dopplerUsed),
                        Integer.toString(result.dopplerMissing),
                        Integer.toString(result.dopplerLsqFail),
                        decimalText(result.speed, 4),
                        decimalText(result.clockDriftMps, 6),
                        decimalText(result.dopplerWlsClockDriftMps, 6),
                        decimalText(result.dopplerRms, 4),
                        decimalText(result.dopplerMaxResidual, 4),
                        safeText(result.errorMsg),
                        safeText(result.diagMsg));
            }
        } catch (IOException ignore) {
            // Export failure should not block chart rendering.
        }
    }

    private String buildIflcDiagLine(String modelName, SppResult result) {
        String msg = safeText(result.errorMsg);
        if (msg.isEmpty()) msg = "ok";
        return String.format(Locale.US,
                "diag model=%s time=%s nobs=%d no_eph=%d prange_fail=%d no_iflc_pair=%d ionocorr_fail=%d valsol_fail=%d nv=%d nx=%d iter=%d stat=%d candidate GPS=%d GLO=%d GAL=%d BDS=%d QZS=%d no_iflc_pair GPS=%d GLO=%d GAL=%d BDS=%d QZS=%d no_eph GPS=%d GLO=%d GAL=%d BDS=%d QZS=%d used GPS=%d GLO=%d GAL=%d BDS=%d QZS=%d bds obs=%d slot0P=%d slot1P=%d slot2P=%d C2=%d C6=%d C7=%d pair26=%d pair27=%d iflc plan=%d reject[np=%d eph=%d clk=%d bias=%d health=%d var=%d] gal[fnav=%d inav=%d] bds[modern=%d legacy=%d b1c_b2a=%d b1i_b2a=%d b1i_b3i=%d b1i_b2i=%d fallback=%d] doppler status=%d avail=%d used=%d missing=%d lsq_fail=%d rms=%.3f max=%.3f msg=%s",
                modelName,
                safeText(result.timeStr),
                result.diagNobs,
                result.diagNoEph,
                result.diagPrangeFail,
                result.diagNoIflcPair,
                result.diagIonocorrFail,
                result.diagValsolFail,
                result.diagNv,
                result.diagNx,
                result.diagIter,
                result.diagStat,
                result.candidateGps,
                result.candidateGlo,
                result.candidateGal,
                result.candidateBds,
                result.candidateQzs,
                result.noIflcPairGps,
                result.noIflcPairGlo,
                result.noIflcPairGal,
                result.noIflcPairBds,
                result.noIflcPairQzs,
                result.noEphGps,
                result.noEphGlo,
                result.noEphGal,
                result.noEphBds,
                result.noEphQzs,
                result.usedGps,
                result.usedGlo,
                result.usedGal,
                result.usedBds,
                result.usedQzs,
                result.bdsObs,
                result.bdsSlot0P,
                result.bdsSlot1P,
                result.bdsSlot2P,
                result.bdsCodeC2,
                result.bdsCodeC6,
                result.bdsCodeC7,
                result.bdsPair26,
                result.bdsPair27,
                result.iflcPlanValid,
                result.iflcRejectNoPair,
                result.iflcRejectNoEph,
                result.iflcRejectClockRef,
                result.iflcRejectMissingBias,
                result.iflcRejectSignalHealth,
                result.iflcRejectVariance,
                result.iflcGalFnav,
                result.iflcGalInav,
                result.iflcBdsModern,
                result.iflcBdsLegacy,
                result.iflcBdsB1cB2a,
                result.iflcBdsB1iB2a,
                result.iflcBdsB1iB3i,
                result.iflcBdsB1iB2i,
                result.iflcBdsLegacyFallback,
                result.dopplerStatus,
                result.dopplerAvail,
                result.dopplerUsed,
                result.dopplerMissing,
                result.dopplerLsqFail,
                result.dopplerRms,
                result.dopplerMaxResidual,
                msg);
    }

    private void writeCsvRow(BufferedWriter writer, String... values) throws IOException {
        for (int i = 0; i < values.length; i++) {
            if (i > 0) writer.write(',');
            writer.write(csvValue(values[i]));
        }
        writer.newLine();
    }

    private String csvValue(String value) {
        String text = value == null ? "" : value;
        boolean needsQuote = text.indexOf(',') >= 0 || text.indexOf('"') >= 0 ||
                text.indexOf('\n') >= 0 || text.indexOf('\r') >= 0;
        if (!needsQuote) return text;
        return "\"" + text.replace("\"", "\"\"") + "\"";
    }

    private String safeText(String value) {
        return value == null ? "" : value.trim();
    }

    private String decimalText(double value, int digits) {
        if (!Double.isFinite(value)) return "";
        return String.format(Locale.US, "%." + digits + "f", value);
    }

    private StationTruth loadStationTruth() {
        return loadStationTruth(getStationNameCandidates());
    }

    private StationTruth loadStationTruth(Set<String> stationCandidates) {
        StationTruth truth = readExternalStationTruth(stationCandidates);
        if (truth != null) return truth;
        truth = readInternalStationTruth(stationCandidates);
        return truth != null ? truth : readAssetStationTruth(stationCandidates);
    }

    private StationTruth readExternalStationTruth(Set<String> stationCandidates) {
        File externalDir = getExternalFilesDir(null);
        if (externalDir == null) return null;
        return parseStationTruthFromFile(
                new File(new File(externalDir, "data"), STATION_COORD_FILE_NAME), stationCandidates);
    }

    private StationTruth readInternalStationTruth(Set<String> stationCandidates) {
        File fromInternalInput = new File(new File(getFilesDir(), "input"), STATION_COORD_FILE_NAME);
        return parseStationTruthFromFile(fromInternalInput, stationCandidates);
    }

    private StationTruth readAssetStationTruth(Set<String> stationCandidates) {
        try (InputStream is = getAssets().open("data/" + STATION_COORD_FILE_NAME);
             BufferedReader reader = new BufferedReader(new InputStreamReader(is))) {
            return parseStationTruthFromReader(reader, stationCandidates);
        } catch (IOException e) {
            return null;
        }
    }

    private Set<String> getStationNameCandidates() {
        if (BuildConfig.CPP_CORE) {
            File observation = obsFilePath == null || obsFilePath.isEmpty() ? null : new File(obsFilePath);
            String name = observation == null ? "" : observation.getName();
            byte[] path = observation == null ? null : observation.getAbsolutePath()
                    .getBytes(java.nio.charset.StandardCharsets.UTF_8);
            String[] names = IonoSppNative.postStationCandidatesFromFile(path, name);
            return new LinkedHashSet<>(java.util.Arrays.asList(names));
        }
        Set<String> candidates = new LinkedHashSet<>();
        String markerName = readRinexMarkerName(obsFilePath);
        if (markerName != null && !markerName.isEmpty()) {
            candidates.add(normalizeStationName(markerName));
        // A RINEX marker may be longer; also try its first four characters (for example, bjfs).
            if (markerName.length() >= 4) {
                candidates.add(normalizeStationName(markerName.substring(0, 4)));
            }
        }

        if (obsFilePath != null && !obsFilePath.isEmpty()) {
            String baseName = new File(obsFilePath).getName();
            int dotIdx = baseName.indexOf('.');
            if (dotIdx > 0) {
                baseName = baseName.substring(0, dotIdx);
            }
            if (!baseName.isEmpty()) {
                candidates.add(normalizeStationName(baseName));
                if (baseName.length() >= 4) {
                    candidates.add(normalizeStationName(baseName.substring(0, 4)));
                }
            }
        }
        return candidates;
    }

    private String readRinexMarkerName(String rinexPath) {
        if (rinexPath == null || rinexPath.isEmpty()) return null;
        File obsFile = new File(rinexPath);
        if (!obsFile.exists() || !obsFile.isFile()) return null;

        try (BufferedReader reader = new BufferedReader(
                new InputStreamReader(new FileInputStream(obsFile)))) {
            String line;
            while ((line = reader.readLine()) != null) {
                if (line.contains("MARKER NAME")) {
                    String marker = line.length() >= 60 ? line.substring(0, 60) : line;
                    marker = marker.trim();
                    if (!marker.isEmpty()) return marker;
                }
                if (line.contains("END OF HEADER")) {
                    break;
                }
            }
        } catch (IOException ignore) {
                // Ignore header read failures and fall back to filename matching.
        }
        return null;
    }

    private String normalizeStationName(String stationName) {
        if (stationName == null) return "";
        return stationName.trim().toLowerCase(Locale.ROOT);
    }

    private StationTruth parseStationTruthFromFile(File file, Set<String> stationCandidates) {
        if (file == null || !file.exists() || !file.isFile()) {
            return null;
        }
        try (BufferedReader reader = new BufferedReader(new InputStreamReader(
                new FileInputStream(file)))) {
            return parseStationTruthFromReader(reader, stationCandidates);
        } catch (IOException e) {
            return null;
        }
    }

    private StationTruth parseStationTruthFromReader(BufferedReader reader, Set<String> stationCandidates)
            throws IOException {
        if (BuildConfig.CPP_CORE) {
            String[] name = new String[1];
            String[] candidates = stationCandidates == null ? new String[0] : stationCandidates.toArray(new String[0]);
            double[] position = IonoSppNative.postTextReference(reader, candidates, name);
            if (position == null) return null;
            double[] llh = ecefToGeodetic(position[0], position[1], position[2]);
            return new StationTruth(name[0], position[0], position[1], position[2], llh[0], llh[1], llh[2]);
        }
        String line;
        List<StationTruth> validTruths = new ArrayList<>();
        while ((line = reader.readLine()) != null) {
            String trimmed = line.trim();
            if (trimmed.isEmpty()) continue;
            if (trimmed.toLowerCase().startsWith("sta")) continue;

            String[] parts = trimmed.split("\\s+");
            if (parts.length < 4) continue;
            try {
                String stationName = normalizeStationName(parts[0]);
                double x = Double.parseDouble(parts[1]);
                double y = Double.parseDouble(parts[2]);
                double z = Double.parseDouble(parts[3]);
                double[] llh = ecefToGeodetic(x, y, z);
                StationTruth truth = new StationTruth(stationName, x, y, z, llh[0], llh[1], llh[2]);
                validTruths.add(truth);
                if (stationCandidates != null && stationCandidates.contains(stationName)) {
                    return truth;
                }
            } catch (NumberFormatException ignore) {
                // Skip malformed lines and continue with the next line.
            }
        }
        // Fall back only when the truth file contains exactly one usable station.
        return validTruths.size() == 1 ? validTruths.get(0) : null;
    }

    private boolean isUsableSolution(SppResult result) {
        return result != null && result.hasPositionObservationUpdate() &&
                Double.isFinite(result.x) && Double.isFinite(result.y) && Double.isFinite(result.z);
    }

    private double[] ecefDeltaToEnu(double dx, double dy, double dz, double latDeg, double lonDeg) {
        double lat = Math.toRadians(latDeg);
        double lon = Math.toRadians(lonDeg);
        double sinLat = Math.sin(lat);
        double cosLat = Math.cos(lat);
        double sinLon = Math.sin(lon);
        double cosLon = Math.cos(lon);

        double east = -sinLon * dx + cosLon * dy;
        double north = -sinLat * cosLon * dx - sinLat * sinLon * dy + cosLat * dz;
        double up = cosLat * cosLon * dx + cosLat * sinLon * dy + sinLat * dz;
        return new double[] { east, north, up };
    }

    private double[] ecefToGeodetic(double x, double y, double z) {
        if (BuildConfig.CPP_CORE) return IonoSppNative.postEcefToGeodetic(x, y, z);
        // WGS84
        final double a = 6378137.0;
        final double e2 = 6.69437999014e-3;
        final double b = a * Math.sqrt(1.0 - e2);
        final double ep2 = (a * a - b * b) / (b * b);

        double p = Math.sqrt(x * x + y * y);
        double th = Math.atan2(a * z, b * p);
        double lon = Math.atan2(y, x);
        double sinTh = Math.sin(th);
        double cosTh = Math.cos(th);
        double lat = Math.atan2(z + ep2 * b * sinTh * sinTh * sinTh,
                p - e2 * a * cosTh * cosTh * cosTh);
        double sinLat = Math.sin(lat);
        double n = a / Math.sqrt(1.0 - e2 * sinLat * sinLat);
        double h = p / Math.cos(lat) - n;

        return new double[] { Math.toDegrees(lat), Math.toDegrees(lon), h };
    }

    private static final class StationTruth {
        final String stationName;
        final double x;
        final double y;
        final double z;
        final double latDeg;
        final double lonDeg;
        final double heightM;
        final boolean absoluteReference;
        final String referenceSource;

        StationTruth(String stationName, double x, double y, double z,
                     double latDeg, double lonDeg, double heightM) {
            this(stationName, x, y, z, latDeg, lonDeg, heightM,
                    true, "known station coordinate");
        }

        StationTruth(String stationName, double x, double y, double z,
                     double latDeg, double lonDeg, double heightM,
                     boolean absoluteReference, String referenceSource) {
            this.stationName = stationName;
            this.x = x;
            this.y = y;
            this.z = z;
            this.latDeg = latDeg;
            this.lonDeg = lonDeg;
            this.heightM = heightM;
            this.absoluteReference = absoluteReference;
            this.referenceSource = referenceSource;
        }
    }

    private static final class SinexStationCoord {
        final String station;
        double x = Double.NaN;
        double y = Double.NaN;
        double z = Double.NaN;

        SinexStationCoord(String station) {
            this.station = station;
        }

        boolean complete() {
            return Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(z);
        }
    }

    private static final class Stats {
        final double mean;
        final double rms;
        final double std;
        final double p95Abs;
        final double maxAbs;
        final int count;

        Stats(double mean, double rms, double std,
              double p95Abs, double maxAbs, int count) {
            this.mean = mean;
            this.rms = rms;
            this.std = std;
            this.p95Abs = p95Abs;
            this.maxAbs = maxAbs;
            this.count = count;
        }
    }
}
