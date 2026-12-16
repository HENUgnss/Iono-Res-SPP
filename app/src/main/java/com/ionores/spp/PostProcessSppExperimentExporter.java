package com.ionores.spp;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/** Writes lossless post-processed SPP experiment tables. Base SPP models only. */
final class PostProcessSppExperimentExporter {
    static final String EPOCH_RESULTS_FILE = "post_spp_epoch_results.csv";
    static final String COMMON_MASK_FILE = "post_spp_common_epoch_mask.csv";
    static final String MODEL_SUMMARY_FILE = "post_spp_model_summary.csv";
    static final String RUN_MANIFEST_FILE = "post_spp_run_manifest.csv";

    static final class Config {
        final String runId;
        final String observationFile;
        final String navigationFile;
        final String cnavFile;
        final String ionexFile;
        final String sbasFile;
        final String dcbFile;
        final String truthFile;
        final String externalDcbMode;
        final double elevationMaskDeg;
        final int navSysMask;
        final String sourceFingerprint;
        final String buildUtc;

        Config(String runId, String observationFile, String navigationFile,
               String cnavFile, String ionexFile, String sbasFile,
               String dcbFile, String truthFile, String externalDcbMode,
               double elevationMaskDeg, int navSysMask,
               String sourceFingerprint, String buildUtc) {
            this.runId = safe(runId);
            this.observationFile = basename(observationFile);
            this.navigationFile = basename(navigationFile);
            this.cnavFile = basename(cnavFile);
            this.ionexFile = basename(ionexFile);
            this.sbasFile = basename(sbasFile);
            this.dcbFile = LegacyDcbFileSet.basenames(dcbFile);
            this.truthFile = basename(truthFile);
            this.externalDcbMode = safe(externalDcbMode);
            this.elevationMaskDeg = elevationMaskDeg;
            this.navSysMask = navSysMask;
            this.sourceFingerprint = safe(sourceFingerprint);
            this.buildUtc = safe(buildUtc);
        }
    }

    static final class ExportResult {
        final File directory;
        final int epochModelRows;
        final int expectedEpochModelRows;

        ExportResult(File directory, int epochModelRows, int expectedEpochModelRows) {
            this.directory = directory;
            this.epochModelRows = epochModelRows;
            this.expectedEpochModelRows = expectedEpochModelRows;
        }
    }

    private interface WriterAction {
        void write(BufferedWriter writer) throws IOException;
    }

    private PostProcessSppExperimentExporter() {}

    static ExportResult export(File runDirectory, SppResult[][] resultArrays,
                               String[] modelNames,
                               PostProcessSppAnalysis.Result analysis,
                               Config config) throws IOException {
        if (runDirectory == null) throw new IOException("Result directory is null");
        if (!runDirectory.exists() && !runDirectory.mkdirs()) {
            throw new IOException("Unable to create result directory: " + runDirectory);
        }
        if (!runDirectory.isDirectory()) {
            throw new IOException("Result path is not a directory: " + runDirectory);
        }

        int expectedRows = analysis.epochCount * analysis.modelCount;
        int rows = writeEpochResults(new File(runDirectory, EPOCH_RESULTS_FILE),
                resultArrays, modelNames, analysis, config);
        if (rows != expectedRows) {
            throw new IOException("Epoch-model row invariant failed: expected=" +
                    expectedRows + ", actual=" + rows);
        }
        writeCommonMask(new File(runDirectory, COMMON_MASK_FILE),
                resultArrays, modelNames, analysis, config);
        writeModelSummary(new File(runDirectory, MODEL_SUMMARY_FILE), analysis, config);
        String bdskTrace = "";
        for (int model = 0; model < resultArrays.length; model++) {
            if (!"BDSK".equals(modelName(modelNames, model)) || resultArrays[model] == null) continue;
            if (analysis.cppCore) {
                String trace = ResearchText.firstIonInputTrace(resultArrays[model]);
                if (!trace.isEmpty()) bdskTrace = trace;
            } else {
                for (SppResult result : resultArrays[model]) {
                    if (result != null && !safe(result.ionInputTrace).isEmpty()) {
                        bdskTrace = result.ionInputTrace;
                        break;
                    }
                }
            }
        }
        writeManifest(new File(runDirectory, RUN_MANIFEST_FILE), analysis, config,
                rows, expectedRows, bdskTrace);
        return new ExportResult(runDirectory, rows, expectedRows);
    }

    private static int writeEpochResults(File file, SppResult[][] resultArrays,
                                         String[] modelNames,
                                         PostProcessSppAnalysis.Result analysis,
                                         Config config) throws IOException {
        final int[] rowCount = {0};
        String[] provenance = {config.externalDcbMode,
                config.dcbFile.isEmpty() ? "none" : config.dcbFile,
                config.ionexFile.isEmpty() ? "none" : config.ionexFile,
                analysis.reference == null ? "" : analysis.reference.source,
                analysis.reference != null && analysis.reference.absolute ? "1" : "0",
                config.sourceFingerprint};
        writeAtomically(file, writer -> {
            writeCsvRow(writer, analysis.cppCore, list(
                    "run_id", "epoch_index", "gps_week", "gps_tow_s", "time_gpst",
                    "model_id", "model_name", "attempted", "success", "common_success",
                    "status", "failure_stage", "failure_code", "failure_name", "error_msg",
                    "x_m", "y_m", "z_m", "latitude_deg", "longitude_deg", "height_m",
                    "east_error_m", "north_error_m", "up_error_m",
                    "horizontal_error_m", "error_3d_m",
                    "nsat", "gdop", "pdop", "hdop", "vdop",
                    "used_gps", "used_glo", "used_gal", "used_bds", "used_qzs",
                    "used_satellites",
                    "diag_nobs", "diag_no_eph", "diag_prange_fail",
                    "diag_ionocorr_fail", "diag_valsol_fail",
                    "iflc_post_dcb_fallback",
                    "external_dcb_mode", "external_dcb_file", "ionex_file",
                    "ionex_header_dcb_policy",
                    "truth_source", "absolute_reference", "source_fingerprint",
                    "ion_input_trace", "bdsk_quality_flags", "bdsk_diagnostics_json"));

            for (int epoch = 0; epoch < analysis.epochCount; epoch++) {
                for (int model = 0; model < PostProcessSppAnalysis.BASE_MODEL_COUNT; model++) {
                    if ((analysis.modelMask & (1 << model)) == 0) continue;
                    SppResult result = resultArrays[model][epoch];
                    boolean success = PostProcessSppAnalysis.isSuccessfulSpp(result);
                    double[] errors = null;
                    if (success && analysis.reference != null) {
                        errors = analysis.cppCore
                                ? PostProcessSppAnalysis.positionErrorsForApp(result, analysis.reference)
                                : PostProcessSppAnalysis.positionErrors(result, analysis.reference);
                    }
                    if (analysis.cppCore) {
                        writer.write(ResearchText.postEpochRow(config.runId, epoch, model,
                                modelName(modelNames, model), analysis.commonEpochMask[epoch],
                                result, errors, provenance));
                        writer.newLine();
                        rowCount[0]++;
                        continue;
                    }
                    String failureName = success ? "" : safe(result.failureCodeName());
                    if (!success && failureName.isEmpty() && !safe(result.errorMsg).isEmpty()) {
                        failureName = "UNCLASSIFIED_FAILURE";
                    }
                    List<String> row = new ArrayList<>();
                    add(row, config.runId, Integer.toString(epoch),
                            Integer.toString(result.gpsWeek), finite(result.gpsTow),
                            safe(result.timeStr), Integer.toString(model),
                            modelName(modelNames, model),
                            result.attempted != 0 || success ? "1" : "0",
                            success ? "1" : "0",
                            analysis.commonEpochMask[epoch] ? "1" : "0",
                            Integer.toString(result.status), result.failureStageName(),
                            Integer.toString(result.failureCode), failureName,
                            safe(result.errorMsg));
                    add(row,
                            success ? finite(result.x) : "",
                            success ? finite(result.y) : "",
                            success ? finite(result.z) : "",
                            success ? finite(result.lat) : "",
                            success ? finite(result.lon) : "",
                            success ? finite(result.height) : "",
                            error(errors, 0), error(errors, 1), error(errors, 2),
                            error(errors, 3), error(errors, 4),
                            Integer.toString(result.nsat), finite(result.gdop),
                            finite(result.pdop), finite(result.hdop), finite(result.vdop),
                            Integer.toString(result.usedGps), Integer.toString(result.usedGlo),
                            Integer.toString(result.usedGal), Integer.toString(result.usedBds),
                            Integer.toString(result.usedQzs), safe(result.usedSatellites),
                            Integer.toString(result.diagNobs),
                            Integer.toString(result.diagNoEph),
                            Integer.toString(result.diagPrangeFail),
                            Integer.toString(result.diagIonocorrFail),
                            Integer.toString(result.diagValsolFail),
                            Integer.toString(result.iflcPostDcbFallback),
                            config.externalDcbMode,
                            config.dcbFile.isEmpty() ? "none" : config.dcbFile,
                            config.ionexFile.isEmpty() ? "none" : config.ionexFile,
                            "common-session_when_IONEX_is_loaded",
                            analysis.reference == null ? "" : analysis.reference.source,
                            analysis.reference != null && analysis.reference.absolute ? "1" : "0",
                            config.sourceFingerprint, safe(result.ionInputTrace),
                            Integer.toString(result.bdskQualityFlags), safe(result.bdskDiagnostics));
                    writeCsvRow(writer, false, row);
                    rowCount[0]++;
                }
            }
        });
        return rowCount[0];
    }

    private static void writeCommonMask(File file, SppResult[][] resultArrays,
                                        String[] modelNames,
                                        PostProcessSppAnalysis.Result analysis,
                                        Config config) throws IOException {
        writeAtomically(file, writer -> {
            writeCsvRow(writer, analysis.cppCore, list("run_id", "epoch_index", "gps_week", "gps_tow_s",
                    "time_gpst", "selected_model_count", "attempted_model_count",
                    "successful_model_count", "common_success", "model_status"));
            String[] selectedNames = new String[analysis.modelCount];
            int[] selectedModels = new int[analysis.modelCount];
            for (int model = 0, selected = 0; model < PostProcessSppAnalysis.BASE_MODEL_COUNT; model++) {
                if ((analysis.modelMask & (1 << model)) == 0) continue;
                selectedNames[selected] = modelName(modelNames, model);
                selectedModels[selected++] = model;
            }
            SppResult[] selectedRows = new SppResult[analysis.modelCount];
            for (int epoch = 0; epoch < analysis.epochCount; epoch++) {
                if (analysis.cppCore) {
                    for (int i = 0; i < selectedRows.length; i++) selectedRows[i] = resultArrays[selectedModels[i]][epoch];
                    writer.write(ResearchText.postCommonRow(config.runId, epoch, analysis.gpsWeeks[epoch],
                            analysis.gpsTows[epoch], analysis.epochTimes[epoch],
                            analysis.commonEpochMask[epoch], selectedNames, selectedRows));
                    writer.newLine();
                    continue;
                }
                int attempted = 0;
                int success = 0;
                StringBuilder statuses = new StringBuilder();
                for (int model = 0; model < PostProcessSppAnalysis.BASE_MODEL_COUNT; model++) {
                    if ((analysis.modelMask & (1 << model)) == 0) continue;
                    SppResult result = resultArrays[model][epoch];
                    boolean usable = PostProcessSppAnalysis.isSuccessfulSpp(result);
                    if (result.attempted != 0 || usable) attempted++;
                    if (usable) success++;
                    if (statuses.length() > 0) statuses.append(';');
                    statuses.append(modelName(modelNames, model)).append('=')
                            .append(usable ? '1' : '0');
                }
                writeCsvRow(writer, false, list(config.runId, Integer.toString(epoch),
                        Integer.toString(analysis.gpsWeeks[epoch]),
                        finite(analysis.gpsTows[epoch]), analysis.epochTimes[epoch],
                        Integer.toString(analysis.modelCount), Integer.toString(attempted),
                        Integer.toString(success),
                        analysis.commonEpochMask[epoch] ? "1" : "0", statuses.toString()));
            }
        });
    }

    private static void writeModelSummary(File file,
                                          PostProcessSppAnalysis.Result analysis,
                                          Config config) throws IOException {
        writeAtomically(file, writer -> {
            List<String> header = list("run_id", "scope", "model_id", "model_name",
                    "n_input", "n_attempted", "n_success", "n_common",
                    "availability", "common_epoch_coverage", "accuracy_eligible",
                    "reference_source");
            addMetricHeader(header, "east");
            addMetricHeader(header, "north");
            addMetricHeader(header, "up");
            addMetricHeader(header, "horizontal");
            addMetricHeader(header, "error_3d");
            add(header, "horizontal_rmse_improvement_vs_off_pct",
                    "error_3d_rmse_improvement_vs_off_pct",
                    "horizontal_rmse_improvement_vs_klobuchar_pct",
                    "error_3d_rmse_improvement_vs_klobuchar_pct");
            writeCsvRow(writer, analysis.cppCore, header);

            PostProcessSppAnalysis.ModelSummary off = analysis.summaryForModel(0);
            PostProcessSppAnalysis.ModelSummary klobuchar = analysis.summaryForModel(1);
            for (PostProcessSppAnalysis.ModelSummary summary : analysis.summaries) {
                writeSummaryRow(writer, config, analysis, summary, "operational",
                        summary.operational, null, null);
                writeSummaryRow(writer, config, analysis, summary, "common",
                        summary.common, off, klobuchar);
            }
        });
    }

    private static void writeSummaryRow(BufferedWriter writer, Config config,
                                        PostProcessSppAnalysis.Result analysis,
                                        PostProcessSppAnalysis.ModelSummary summary,
                                        String scope,
                                        PostProcessSppAnalysis.ErrorMetrics metrics,
                                        PostProcessSppAnalysis.ModelSummary off,
                                        PostProcessSppAnalysis.ModelSummary klobuchar)
            throws IOException {
        if (analysis.cppCore) {
            int[] counts = {summary.modelIndex, summary.inputCount, summary.attemptedCount,
                    summary.successCount, analysis.commonEpochCount, analysis.epochCount};
            double[] fields = new double[40];
            int i = 0;
            for (PostProcessSppAnalysis.Stats stats : new PostProcessSppAnalysis.Stats[]{
                    metrics.east, metrics.north, metrics.up, metrics.horizontal, metrics.error3d}) {
                fields[i++] = stats.mean;
                fields[i++] = stats.std;
                fields[i++] = stats.rms;
                fields[i++] = stats.median;
                fields[i++] = stats.p68Abs;
                fields[i++] = stats.p95Abs;
                fields[i++] = stats.maxAbs;
                fields[i++] = stats.count;
            }
            double[] baselines = {
                    off == null ? Double.NaN : off.common.horizontal.rms,
                    off == null ? Double.NaN : off.common.error3d.rms,
                    klobuchar == null ? Double.NaN : klobuchar.common.horizontal.rms,
                    klobuchar == null ? Double.NaN : klobuchar.common.error3d.rms};
            writer.write(ResearchText.postSummaryRow(config.runId, "common".equals(scope),
                    summary.modelName, counts, analysis.reference == null ? "" : analysis.reference.source,
                    analysis.reference != null && analysis.reference.absolute, fields, baselines));
            writer.newLine();
            return;
        }
        List<String> row = list(config.runId, scope, Integer.toString(summary.modelIndex),
                summary.modelName, Integer.toString(summary.inputCount),
                Integer.toString(summary.attemptedCount), Integer.toString(summary.successCount),
                Integer.toString(analysis.commonEpochCount),
                ratio(summary.successCount, summary.inputCount),
                ratio(analysis.commonEpochCount, analysis.epochCount),
                analysis.reference != null && analysis.reference.absolute ? "1" : "0",
                analysis.reference == null ? "" : analysis.reference.source);
        addStats(row, metrics.east);
        addStats(row, metrics.north);
        addStats(row, metrics.up);
        addStats(row, metrics.horizontal);
        addStats(row, metrics.error3d);
        if ("common".equals(scope)) {
            add(row,
                    improvement(off == null ? null : off.common.horizontal,
                            metrics.horizontal),
                    improvement(off == null ? null : off.common.error3d, metrics.error3d),
                    improvement(klobuchar == null ? null : klobuchar.common.horizontal,
                            metrics.horizontal),
                    improvement(klobuchar == null ? null : klobuchar.common.error3d,
                            metrics.error3d));
        } else {
            add(row, "", "", "", "");
        }
        writeCsvRow(writer, false, row);
    }

    private static void writeManifest(File file,
                                      PostProcessSppAnalysis.Result analysis,
                                      Config config, int rows, int expectedRows, String bdskTrace)
            throws IOException {
        if (analysis.cppCore) {
            String[] metadata = {config.runId, config.sourceFingerprint, config.buildUtc, bdskTrace,
                    config.observationFile, config.navigationFile, config.cnavFile, config.ionexFile,
                    config.sbasFile, config.externalDcbMode, config.dcbFile, config.truthFile,
                    analysis.reference == null ? "" : analysis.reference.source};
            int[] counts = {config.navSysMask, analysis.modelMask, analysis.modelCount, analysis.epochCount,
                    analysis.commonEpochCount, rows, expectedRows};
            writeAtomically(file, writer -> writer.write(ResearchText.postManifest(metadata, counts,
                    config.elevationMaskDeg, analysis.reference != null && analysis.reference.absolute)));
            return;
        }
        writeAtomically(file, writer -> {
            writeCsvRow(writer, analysis.cppCore, list("key", "value"));
            writeKeyValue(writer, analysis.cppCore, "run_id", config.runId);
            writeKeyValue(writer, analysis.cppCore, "source_fingerprint", config.sourceFingerprint);
            writeKeyValue(writer, analysis.cppCore, "build_utc", config.buildUtc);
            writeKeyValue(writer, analysis.cppCore, "bdsk_policy_basis", "ENGINEERING_POLICY");
            writeKeyValue(writer, analysis.cppCore, "bdsk_policy_and_first_selection", bdskTrace);
            writeKeyValue(writer, analysis.cppCore, "observation_file", config.observationFile);
            writeKeyValue(writer, analysis.cppCore, "navigation_file", config.navigationFile);
            writeKeyValue(writer, analysis.cppCore, "cnav_file", config.cnavFile);
            writeKeyValue(writer, analysis.cppCore, "ionex_file", config.ionexFile);
            writeKeyValue(writer, analysis.cppCore, "ionex_header_dcb_policy",
                    "common-session_when_IONEX_is_loaded");
            writeKeyValue(writer, analysis.cppCore, "sbas_file", config.sbasFile);
            writeKeyValue(writer, analysis.cppCore, "external_dcb_mode", config.externalDcbMode);
            writeKeyValue(writer, analysis.cppCore, "external_dcb_file", config.dcbFile);
            writeKeyValue(writer, analysis.cppCore, "truth_file", config.truthFile);
            writeKeyValue(writer, analysis.cppCore, "elevation_mask_deg", finite(config.elevationMaskDeg));
            writeKeyValue(writer, analysis.cppCore, "navsys_mask", Integer.toString(config.navSysMask));
            writeKeyValue(writer, analysis.cppCore, "base_model_mask", Integer.toString(analysis.modelMask));
            writeKeyValue(writer, analysis.cppCore, "selected_model_count", Integer.toString(analysis.modelCount));
            writeKeyValue(writer, analysis.cppCore, "input_epoch_count", Integer.toString(analysis.epochCount));
            writeKeyValue(writer, analysis.cppCore, "common_epoch_count",
                    Integer.toString(analysis.commonEpochCount));
            writeKeyValue(writer, analysis.cppCore, "common_epoch_coverage",
                    ratio(analysis.commonEpochCount, analysis.epochCount));
            writeKeyValue(writer, analysis.cppCore, "epoch_model_rows", Integer.toString(rows));
            writeKeyValue(writer, analysis.cppCore, "expected_epoch_model_rows", Integer.toString(expectedRows));
            writeKeyValue(writer, analysis.cppCore, "row_invariant_ok", rows == expectedRows ? "1" : "0");
            writeKeyValue(writer, analysis.cppCore, "reference_source",
                    analysis.reference == null ? "" : analysis.reference.source);
            writeKeyValue(writer, analysis.cppCore, "absolute_reference",
                    analysis.reference != null && analysis.reference.absolute ? "1" : "0");
            writeKeyValue(writer, analysis.cppCore, "pos_record_scope", "successful_solutions_only");
        });
    }

    private static void addMetricHeader(List<String> header, String prefix) {
        add(header, prefix + "_mean_m", prefix + "_std_m", prefix + "_rmse_m",
                prefix + "_median_m", prefix + "_p68_abs_m", prefix + "_p95_abs_m",
                prefix + "_max_abs_m", prefix + "_n");
    }

    private static void addStats(List<String> row, PostProcessSppAnalysis.Stats stats) {
        add(row, finite(stats.mean), finite(stats.std), finite(stats.rms),
                finite(stats.median), finite(stats.p68Abs), finite(stats.p95Abs),
                finite(stats.maxAbs), Integer.toString(stats.count));
    }

    private static String improvement(PostProcessSppAnalysis.Stats baseline,
                                      PostProcessSppAnalysis.Stats comparison) {
        if (baseline == null || comparison == null || !Double.isFinite(baseline.rms) ||
                !Double.isFinite(comparison.rms) || baseline.rms <= 0.0) return "";
        return finite((baseline.rms - comparison.rms) / baseline.rms * 100.0);
    }

    private static String error(double[] errors, int index) {
        return errors == null || index < 0 || index >= errors.length ? "" : finite(errors[index]);
    }

    private static String modelName(String[] names, int model) {
        return names != null && model >= 0 && model < names.length ?
                safe(names[model]) : "MODEL_" + model;
    }

    private static String ratio(int numerator, int denominator) {
        return denominator <= 0 ? "" : finite((double) numerator / denominator);
    }

    private static String finite(double value) {
        return Double.isFinite(value) ? String.format(Locale.US, "%.9f", value) : "";
    }

    private static void writeKeyValue(BufferedWriter writer, boolean cppCore, String key, String value)
            throws IOException {
        writeCsvRow(writer, cppCore, list(key, value));
    }

    private static void writeAtomically(File target, WriterAction action) throws IOException {
        File temporary = new File(target.getParentFile(), target.getName() + ".tmp");
        if (temporary.exists() && !temporary.delete()) {
            throw new IOException("Unable to replace temporary file: " + temporary);
        }
        try (BufferedWriter writer = new BufferedWriter(new OutputStreamWriter(
                new FileOutputStream(temporary), StandardCharsets.UTF_8))) {
            action.write(writer);
        } catch (IOException error) {
            temporary.delete();
            throw error;
        }
        if (target.exists() && !target.delete()) {
            temporary.delete();
            throw new IOException("Unable to replace result file: " + target);
        }
        if (!temporary.renameTo(target)) {
            temporary.delete();
            throw new IOException("Unable to finalize result file: " + target);
        }
    }

    private static void writeCsvRow(BufferedWriter writer, boolean cppCore, List<String> values)
            throws IOException {
        if (cppCore) {
            writer.write(ResearchText.csvRow(values.toArray(new String[0]), null));
            writer.newLine();
            return;
        }
        for (int index = 0; index < values.size(); index++) {
            if (index > 0) writer.write(',');
            writer.write(csv(values.get(index)));
        }
        writer.newLine();
    }

    private static String csv(String value) {
        String safe = value == null ? "" : value.replace('\r', ' ').replace('\n', ' ');
        if (safe.indexOf(',') >= 0 || safe.indexOf('"') >= 0) {
            return '"' + safe.replace("\"", "\"\"") + '"';
        }
        return safe;
    }

    private static List<String> list(String... values) {
        List<String> result = new ArrayList<>(values.length);
        add(result, values);
        return result;
    }

    private static void add(List<String> target, String... values) {
        for (String value : values) target.add(value == null ? "" : value);
    }

    private static String basename(String path) {
        if (path == null || path.trim().isEmpty()) return "";
        return new File(path).getName();
    }

    private static String safe(String value) {
        return value == null ? "" : value.trim();
    }
}
