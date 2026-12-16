package com.ionores.spp;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/** Common-epoch analysis and result types for the post-processed base SPP models. */
final class PostProcessSppAnalysis {
    static final int BASE_MODEL_COUNT = 10;
    private static final double TIME_TOLERANCE_SECONDS = 0.005;

    static final class Reference {
        final double x;
        final double y;
        final double z;
        final double latDeg;
        final double lonDeg;
        final boolean absolute;
        final String source;

        Reference(double x, double y, double z, double latDeg, double lonDeg,
                  boolean absolute, String source) {
            this.x = x;
            this.y = y;
            this.z = z;
            this.latDeg = latDeg;
            this.lonDeg = lonDeg;
            this.absolute = absolute;
            this.source = source == null ? "" : source;
        }
    }

    static final class Stats {
        final int count;
        final double mean;
        final double std;
        final double rms;
        final double median;
        final double p68Abs;
        final double p95Abs;
        final double maxAbs;

        Stats(int count, double mean, double std, double rms, double median,
              double p68Abs, double p95Abs, double maxAbs) {
            this.count = count;
            this.mean = mean;
            this.std = std;
            this.rms = rms;
            this.median = median;
            this.p68Abs = p68Abs;
            this.p95Abs = p95Abs;
            this.maxAbs = maxAbs;
        }
    }

    static final class ErrorMetrics {
        final Stats east;
        final Stats north;
        final Stats up;
        final Stats horizontal;
        final Stats error3d;

        ErrorMetrics(Stats east, Stats north, Stats up, Stats horizontal, Stats error3d) {
            this.east = east;
            this.north = north;
            this.up = up;
            this.horizontal = horizontal;
            this.error3d = error3d;
        }
    }

    static final class ModelSummary {
        final int modelIndex;
        final String modelName;
        final int inputCount;
        final int attemptedCount;
        final int successCount;
        final ErrorMetrics operational;
        final ErrorMetrics common;

        ModelSummary(int modelIndex, String modelName, int inputCount,
                     int attemptedCount, int successCount,
                     ErrorMetrics operational, ErrorMetrics common) {
            this.modelIndex = modelIndex;
            this.modelName = modelName;
            this.inputCount = inputCount;
            this.attemptedCount = attemptedCount;
            this.successCount = successCount;
            this.operational = operational;
            this.common = common;
        }
    }

    static final class Result {
        final int modelMask;
        final int modelCount;
        final int epochCount;
        final int commonEpochCount;
        final boolean[] commonEpochMask;
        final String[] epochTimes;
        final int[] gpsWeeks;
        final double[] gpsTows;
        final List<ModelSummary> summaries;
        final Reference reference;
        final boolean cppCore;

        Result(int modelMask, int modelCount, int epochCount, int commonEpochCount,
               boolean[] commonEpochMask, String[] epochTimes,
               int[] gpsWeeks, double[] gpsTows,
               List<ModelSummary> summaries, Reference reference, boolean cppCore) {
            this.modelMask = modelMask;
            this.modelCount = modelCount;
            this.epochCount = epochCount;
            this.commonEpochCount = commonEpochCount;
            this.commonEpochMask = commonEpochMask;
            this.epochTimes = epochTimes;
            this.gpsWeeks = gpsWeeks;
            this.gpsTows = gpsTows;
            this.summaries = Collections.unmodifiableList(summaries);
            this.reference = reference;
            this.cppCore = cppCore;
        }

        ModelSummary summaryForModel(int modelIndex) {
            for (ModelSummary summary : summaries) {
                if (summary.modelIndex == modelIndex) return summary;
            }
            return null;
        }
    }

    private PostProcessSppAnalysis() {}

    static Result analyzeForApp(SppResult[][] resultArrays, String[] modelNames,
                                int requestedModelMask, Reference reference) {
        if (!BuildConfig.CPP_CORE) return analyze(resultArrays, modelNames, requestedModelMask, reference);
        double[] coordinates = reference == null ? null :
                new double[]{reference.x, reference.y, reference.z, reference.latDeg, reference.lonDeg};
        double[] metrics = IonoSppNative.analyzePostSpp(resultArrays, requestedModelMask, coordinates);
        int mask = requestedModelMask & ((1 << BASE_MODEL_COUNT) - 1);
        SppResult[] canonical = resultArrays[Integer.numberOfTrailingZeros(mask)];
        int epochs = canonical.length;
        boolean[] common = new boolean[epochs];
        String[] labels = new String[epochs];
        int[] weeks = new int[epochs];
        double[] tows = new double[epochs];
        for (int i = 0; i < epochs; i++) {
            common[i] = metrics[i + 1] != 0;
            labels[i] = safe(canonical[i].timeStr);
            weeks[i] = canonical[i].gpsWeek;
            tows[i] = canonical[i].gpsTow;
        }
        int offset = epochs + 1;
        List<ModelSummary> summaries = new ArrayList<>();
        for (int model = 0; model < BASE_MODEL_COUNT; model++) {
            if ((mask & (1 << model)) == 0) continue;
            String name = modelNames != null && model < modelNames.length
                    ? safe(modelNames[model]) : "MODEL_" + model;
            summaries.add(new ModelSummary(model, name, epochs, (int) metrics[offset],
                    (int) metrics[offset + 1], unpackMetrics(metrics, offset + 2),
                    unpackMetrics(metrics, offset + 42)));
            offset += 82;
        }
        return new Result(mask, summaries.size(), epochs, (int) metrics[0],
                common, labels, weeks, tows, summaries, reference, true);
    }

    private static ErrorMetrics unpackMetrics(double[] values, int offset) {
        Stats[] metrics = new Stats[5];
        for (int i = 0; i < metrics.length; i++, offset += 8) {
            metrics[i] = new Stats((int) values[offset], values[offset + 1], values[offset + 2],
                    values[offset + 3], values[offset + 4], values[offset + 5],
                    values[offset + 6], values[offset + 7]);
        }
        return new ErrorMetrics(metrics[0], metrics[1], metrics[2], metrics[3], metrics[4]);
    }

    static double[] positionErrorsForApp(SppResult result, Reference reference) {
        return BuildConfig.CPP_CORE ? IonoSppNative.postSppPositionErrors(result.x, result.y, result.z,
                reference.x, reference.y, reference.z, reference.latDeg, reference.lonDeg)
                : positionErrors(result, reference);
    }

    static Result analyze(SppResult[][] resultArrays, String[] modelNames,
                          int requestedModelMask, Reference reference) {
        if (resultArrays == null) throw new IllegalArgumentException("resultArrays is null");
        int modelMask = requestedModelMask & ((1 << BASE_MODEL_COUNT) - 1);
        if (modelMask == 0) throw new IllegalArgumentException("No base SPP model selected");

        int epochCount = -1;
        int modelCount = 0;
        for (int model = 0; model < BASE_MODEL_COUNT; model++) {
            if ((modelMask & (1 << model)) == 0) continue;
            modelCount++;
            if (model >= resultArrays.length || resultArrays[model] == null) {
                throw new IllegalArgumentException("Missing result series for model " + model);
            }
            if (epochCount < 0) epochCount = resultArrays[model].length;
            if (resultArrays[model].length != epochCount) {
                throw new IllegalArgumentException("Epoch count mismatch for model " + model);
            }
        }
        if (epochCount <= 0) throw new IllegalArgumentException("No post-processed epochs");

        boolean[] commonMask = new boolean[epochCount];
        String[] epochTimes = new String[epochCount];
        int[] gpsWeeks = new int[epochCount];
        double[] gpsTows = new double[epochCount];
        int commonCount = 0;

        for (int epoch = 0; epoch < epochCount; epoch++) {
            SppResult canonical = null;
            boolean common = true;
            for (int model = 0; model < BASE_MODEL_COUNT; model++) {
                if ((modelMask & (1 << model)) == 0) continue;
                SppResult result = resultArrays[model][epoch];
                if (result == null) {
                    throw new IllegalArgumentException(
                            "Null result at model=" + model + ", epoch=" + epoch);
                }
                if (result.epochIndex != epoch) {
                    throw new IllegalArgumentException(
                            "Epoch index mismatch at model=" + model + ", expected=" + epoch +
                                    ", actual=" + result.epochIndex);
                }
                if (canonical == null) {
                    canonical = result;
                } else if (!sameEpoch(canonical, result)) {
                    throw new IllegalArgumentException(
                            "Epoch time mismatch at model=" + model + ", epoch=" + epoch);
                }
                if (!isSuccessfulSpp(result)) common = false;
            }
            epochTimes[epoch] = safe(canonical == null ? null : canonical.timeStr);
            gpsWeeks[epoch] = canonical == null ? 0 : canonical.gpsWeek;
            gpsTows[epoch] = canonical == null ? Double.NaN : canonical.gpsTow;
            commonMask[epoch] = common;
            if (common) commonCount++;
        }

        List<ModelSummary> summaries = new ArrayList<>();
        for (int model = 0; model < BASE_MODEL_COUNT; model++) {
            if ((modelMask & (1 << model)) == 0) continue;
            SppResult[] series = resultArrays[model];
            int attempted = 0;
            int success = 0;
            List<double[]> operationalErrors = new ArrayList<>();
            List<double[]> commonErrors = new ArrayList<>();
            for (int epoch = 0; epoch < epochCount; epoch++) {
                SppResult result = series[epoch];
                if (result.attempted != 0) attempted++;
                if (isSuccessfulSpp(result)) {
                    success++;
                    if (reference != null) {
                        double[] error = positionErrors(result, reference);
                        operationalErrors.add(error);
                        if (commonMask[epoch]) commonErrors.add(error);
                    }
                }
            }
            String name = modelNames != null && model < modelNames.length ?
                    safe(modelNames[model]) : "MODEL_" + model;
            summaries.add(new ModelSummary(model, name, epochCount, attempted, success,
                    metrics(operationalErrors), metrics(commonErrors)));
        }

        return new Result(modelMask, modelCount, epochCount, commonCount,
                commonMask, epochTimes, gpsWeeks, gpsTows, summaries, reference, false);
    }

    static boolean isSuccessfulSpp(SppResult result) {
        return result != null && result.status > 0 && result.isSuccess() &&
                Double.isFinite(result.x) && Double.isFinite(result.y) &&
                Double.isFinite(result.z);
    }

    static double[] positionErrors(SppResult result, Reference reference) {
        double dx = result.x - reference.x;
        double dy = result.y - reference.y;
        double dz = result.z - reference.z;
        double lat = Math.toRadians(reference.latDeg);
        double lon = Math.toRadians(reference.lonDeg);
        double sinLat = Math.sin(lat);
        double cosLat = Math.cos(lat);
        double sinLon = Math.sin(lon);
        double cosLon = Math.cos(lon);
        double east = -sinLon * dx + cosLon * dy;
        double north = -sinLat * cosLon * dx - sinLat * sinLon * dy + cosLat * dz;
        double up = cosLat * cosLon * dx + cosLat * sinLon * dy + sinLat * dz;
        double horizontal = Math.hypot(east, north);
        double error3d = Math.sqrt(east * east + north * north + up * up);
        return new double[]{east, north, up, horizontal, error3d};
    }

    private static boolean sameEpoch(SppResult a, SppResult b) {
        if (a.gpsWeek > 0 && b.gpsWeek > 0 &&
                Double.isFinite(a.gpsTow) && Double.isFinite(b.gpsTow)) {
            return a.gpsWeek == b.gpsWeek &&
                    Math.abs(a.gpsTow - b.gpsTow) <= TIME_TOLERANCE_SECONDS;
        }
        return safe(a.timeStr).equals(safe(b.timeStr));
    }

    private static ErrorMetrics metrics(List<double[]> errors) {
        List<Double> east = new ArrayList<>();
        List<Double> north = new ArrayList<>();
        List<Double> up = new ArrayList<>();
        List<Double> horizontal = new ArrayList<>();
        List<Double> error3d = new ArrayList<>();
        for (double[] error : errors) {
            if (error == null || error.length < 5) continue;
            east.add(error[0]);
            north.add(error[1]);
            up.add(error[2]);
            horizontal.add(error[3]);
            error3d.add(error[4]);
        }
        return new ErrorMetrics(stats(east), stats(north), stats(up),
                stats(horizontal), stats(error3d));
    }

    private static Stats stats(List<Double> values) {
        int n = values.size();
        if (n == 0) {
            return new Stats(0, Double.NaN, Double.NaN, Double.NaN,
                    Double.NaN, Double.NaN, Double.NaN, Double.NaN);
        }
        double sum = 0.0;
        double sumSq = 0.0;
        double maxAbs = 0.0;
        List<Double> sorted = new ArrayList<>(values);
        List<Double> sortedAbs = new ArrayList<>(n);
        for (double value : values) {
            sum += value;
            sumSq += value * value;
            double abs = Math.abs(value);
            sortedAbs.add(abs);
            maxAbs = Math.max(maxAbs, abs);
        }
        Collections.sort(sorted);
        Collections.sort(sortedAbs);
        double mean = sum / n;
        double variance = 0.0;
        if (n > 1) {
            for (double value : values) {
                double delta = value - mean;
                variance += delta * delta;
            }
            variance /= n - 1;
        }
        return new Stats(n, mean, Math.sqrt(variance), Math.sqrt(sumSq / n),
                median(sorted), nearestRank(sortedAbs, 0.68),
                ErrorPercentiles.linear(sortedAbs, 0.95), maxAbs);
    }

    private static double median(List<Double> sorted) {
        int n = sorted.size();
        return (n & 1) == 1 ? sorted.get(n / 2) :
                0.5 * (sorted.get(n / 2 - 1) + sorted.get(n / 2));
    }

    private static double nearestRank(List<Double> sorted, double probability) {
        int index = Math.min(sorted.size() - 1,
                Math.max(0, (int) Math.ceil(probability * sorted.size()) - 1));
        return sorted.get(index);
    }

    private static String safe(String value) {
        return value == null ? "" : value.trim();
    }
}
