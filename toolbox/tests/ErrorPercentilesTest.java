package com.ionores.spp;

import java.util.Arrays;
import java.util.Collections;

public final class ErrorPercentilesTest {
    private static void check(boolean condition) {
        if (!condition) throw new AssertionError("Manuscript percentile mismatch");
    }
    public static void main(String[] args) {
        check(Double.isNaN(ErrorPercentiles.linear(Collections.emptyList(), .95)));
        check(ErrorPercentiles.linear(Collections.singletonList(3.0), .95) == 3.0);
        check(ErrorPercentiles.linear(Arrays.asList(0.0, 100.0), .95) == 95.0);
        check(Math.abs(ErrorPercentiles.linear(Arrays.asList(0.0,10.0,20.0,100.0), .95)-88) < 1e-12);
        check(ErrorPercentiles.linear(Arrays.asList(0.0,100.0), 0) == 0.0);
        check(ErrorPercentiles.linear(Arrays.asList(0.0,100.0), 1) == 100.0);
        System.out.println("ErrorPercentiles: passed");
    }
}
