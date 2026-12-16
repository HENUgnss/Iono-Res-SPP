package com.ionores.spp;

import java.util.List;

/** Error percentiles matching the manuscript and the shared C++ core. */
final class ErrorPercentiles {
    private ErrorPercentiles() {}

    /** The input must be sorted; errors are made absolute by each caller. */
    static double linear(List<Double> sorted, double probability) {
        if (sorted.isEmpty() || !Double.isFinite(probability)
                || probability < 0.0 || probability > 1.0) return Double.NaN;
        double rank = (sorted.size() - 1) * probability;
        int lower = (int) Math.floor(rank);
        int upper = (int) Math.ceil(rank);
        return sorted.get(lower) + (sorted.get(upper) - sorted.get(lower)) * (rank - lower);
    }
}
