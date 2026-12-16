package com.ionores.spp;

import java.util.ArrayList;
import java.util.List;

/** Plot samples use each model's successful epochs; research common masks stay in exports. */
final class PostSppChartData {
    static final class Point {
        final int epoch;
        final double value;
        Point(int epoch, double value) { this.epoch = epoch; this.value = value; }
    }
    static final class Series {
        final List<Point> east = new ArrayList<>(), north = new ArrayList<>(), up = new ArrayList<>();
        final List<Point> error3d = new ArrayList<>(), pdop = new ArrayList<>(), satellites = new ArrayList<>();
        int successCount;
    }
    static Series build(SppResult[] results, PostProcessSppAnalysis.Reference reference) {
        return buildLegacy(results, reference);
    }
    static Series buildForApp(SppResult[] results, PostProcessSppAnalysis.Reference reference) {
        if (!BuildConfig.CPP_CORE) return buildLegacy(results, reference);
        double[] ref = reference == null ? null : new double[]{
                reference.x, reference.y, reference.z, reference.latDeg, reference.lonDeg
        };
        double[] samples = IonoSppNative.postChartSamples(results, ref);
        Series output = new Series();
        output.successCount = samples.length / 7;
        for (int i = 0; i < samples.length; i += 7) {
            int epoch = (int) samples[i];
            addSample(output.pdop, epoch, samples[i + 1]);
            addSample(output.satellites, epoch, samples[i + 2]);
            addSample(output.east, epoch, samples[i + 3]);
            addSample(output.north, epoch, samples[i + 4]);
            addSample(output.up, epoch, samples[i + 5]);
            addSample(output.error3d, epoch, samples[i + 6]);
        }
        return output;
    }

    private static void addSample(List<Point> series, int epoch, double value) {
        if (!Double.isNaN(value)) series.add(new Point(epoch, value));
    }

    private static Series buildLegacy(SppResult[] results, PostProcessSppAnalysis.Reference reference) {
        Series out = new Series();
        if (results == null) return out;
        for (int epoch = 0; epoch < results.length; epoch++) {
            SppResult result = results[epoch];
            if (!PostProcessSppAnalysis.isSuccessfulSpp(result)) continue;
            out.successCount++;
            if (Double.isFinite(result.pdop) && result.pdop > 0) out.pdop.add(new Point(epoch, result.pdop));
            if (result.nsat > 0) out.satellites.add(new Point(epoch, result.nsat));
            if (reference == null) continue;
            double[] error = PostProcessSppAnalysis.positionErrors(result, reference);
            if (!Double.isFinite(error[0]) || !Double.isFinite(error[1]) ||
                    !Double.isFinite(error[2]) || !Double.isFinite(error[4])) continue;
            out.east.add(new Point(epoch, error[0])); out.north.add(new Point(epoch, error[1]));
            out.up.add(new Point(epoch, error[2])); out.error3d.add(new Point(epoch, error[4]));
        }
        return out;
    }
    static int successCount(SppResult[] results) {
        int count = 0;
        if (results != null) for (SppResult result : results)
            if (PostProcessSppAnalysis.isSuccessfulSpp(result)) count++;
        return count;
    }
    static boolean isVisible(int model, int visibleMask) { return (visibleMask & (1 << model)) != 0; }
    private PostSppChartData() {}
}
