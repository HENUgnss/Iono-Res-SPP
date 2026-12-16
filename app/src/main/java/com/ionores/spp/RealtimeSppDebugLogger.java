package com.ionores.spp;

import androidx.annotation.NonNull;
import androidx.annotation.Nullable;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.ThreadPoolExecutor;
import java.util.concurrent.TimeUnit;

public class RealtimeSppDebugLogger {
    private final Object lock = new Object();
    private final ThreadPoolExecutor writerExecutor = new ThreadPoolExecutor(
            1, 1, 0L, TimeUnit.MILLISECONDS,
            new ArrayBlockingQueue<>(128),
            runnable -> {
                Thread thread = new Thread(runnable, "IonoSpp-SppDebugWriter");
                thread.setDaemon(true);
                return thread;
            },
            new ThreadPoolExecutor.DiscardOldestPolicy());
    private BufferedWriter resultWriter;
    private BufferedWriter failWriter;
    private BufferedWriter epochWriter;

    public void start(@NonNull File dir, long timestampMs) throws IOException {
        synchronized (lock) {
            closeLocked();
            resultWriter = new BufferedWriter(new FileWriter(new File(dir, "spp_results_" + timestampMs + ".csv"), false));
            failWriter = new BufferedWriter(new FileWriter(new File(dir, "spp_fail_reasons_" + timestampMs + ".csv"), false));
            epochWriter = new BufferedWriter(new FileWriter(new File(dir, "epoch_stats_" + timestampMs + ".csv"), false));
            resultWriter.write("time_ms,ok,nsat,lat,lon,height,x,y,z,elapsed_ms,doppler_status,used_gps,used_glo,used_gal,used_bds,used_qzs,iflc_plan_valid,iflc_gal_fnav,iflc_gal_inav,iflc_bds_modern,iflc_bds_legacy,iflc_bds_b1c_b2a,iflc_bds_b1i_b2a,iflc_bds_b1i_b3i,iflc_bds_b1i_b2i,iflc_bds_legacy_fallback,message\n");
            failWriter.write("time_ms,error,diag,nav_summary,stats\n");
            epochWriter.write("time_ms,state,input_slots,filtered_slots,unique_input_sats,unique_filtered_sats,drop_low_cn0,drop_bad_pr,drop_duplicate_freq,gps,glo,gal,bds,qzs,bds_b1i_code_fallback,bds_b2a_code_fallback,bds_unsupported_code,message\n");
            flushLocked();
        }
    }

    public void logStatus(@NonNull RealtimeSppEngine.State state,
                          @NonNull String message,
                          @Nullable RealtimeSppEngine.EpochStats stats) {
        synchronized (lock) {
            if (epochWriter == null) return;
        }
        enqueue(() -> logStatusNow(state, message, stats));
    }

    private void logStatusNow(@NonNull RealtimeSppEngine.State state,
                              @NonNull String message,
                              @Nullable RealtimeSppEngine.EpochStats stats) {
        synchronized (lock) {
            if (epochWriter == null) return;
            try {
                RealtimeSppEngine.EpochStats s = stats != null ? stats : new RealtimeSppEngine.EpochStats();
                if (BuildConfig.CPP_CORE) {
                    epochWriter.write(ResearchText.debugEpochRow(System.currentTimeMillis(), state.name(), s, message));
                } else epochWriter.write(String.format(Locale.US,
                        "%d,%s,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%s\n",
                        System.currentTimeMillis(), state.name(), s.inputSlots, s.filteredSlots,
                        s.uniqueInputSats, s.uniqueFilteredSats, s.dropLowCn0, s.dropBadPseudorange,
                        s.dropDuplicateFreq, s.gps, s.glo, s.gal, s.bds, s.qzs,
                        s.bdsB1iCodeFallback, s.bdsB2aCodeFallback,
                        s.bdsUnsupportedCode, csv(message)));
                epochWriter.flush();
            } catch (IOException ignored) {
            }
        }
    }

    public void logResult(@NonNull RealtimeSppEngine.ResultEvent event) {
        synchronized (lock) {
            if (resultWriter == null && failWriter == null) return;
        }
        enqueue(() -> logResultNow(event));
    }

    private void logResultNow(@NonNull RealtimeSppEngine.ResultEvent event) {
        synchronized (lock) {
            if (resultWriter == null && failWriter == null) return;
            SppResult r = event.result;
            try {
                if (resultWriter != null) {
                    if (BuildConfig.CPP_CORE) {
                        resultWriter.write(ResearchText.debugSppRow(System.currentTimeMillis(),
                                event.nativeOk, r, event.elapsedMs, event.message));
                    } else resultWriter.write(String.format(Locale.US,
                            "%d,%d,%d,%.10f,%.10f,%.4f,%.4f,%.4f,%.4f,%d,%s,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%s\n",
                            System.currentTimeMillis(), event.nativeOk, r != null ? r.nsat : 0,
                            r != null ? r.lat : 0.0, r != null ? r.lon : 0.0, r != null ? r.height : 0.0,
                            r != null ? r.x : 0.0, r != null ? r.y : 0.0, r != null ? r.z : 0.0,
                            event.elapsedMs, r != null ? r.dopplerStatusName() : "",
                            r != null ? r.usedGps : 0, r != null ? r.usedGlo : 0, r != null ? r.usedGal : 0,
                            r != null ? r.usedBds : 0, r != null ? r.usedQzs : 0,
                            r != null ? r.iflcPlanValid : 0,
                            r != null ? r.iflcGalFnav : 0,
                            r != null ? r.iflcGalInav : 0,
                            r != null ? r.iflcBdsModern : 0,
                            r != null ? r.iflcBdsLegacy : 0,
                            r != null ? r.iflcBdsB1cB2a : 0,
                            r != null ? r.iflcBdsB1iB2a : 0,
                            r != null ? r.iflcBdsB1iB3i : 0,
                            r != null ? r.iflcBdsB1iB2i : 0,
                            r != null ? r.iflcBdsLegacyFallback : 0,
                            csv(event.message)));
                    resultWriter.flush();
                }
                if (failWriter != null && event.state != RealtimeSppEngine.State.OK) {
                    String err = r != null && r.errorMsg != null ? r.errorMsg : event.message;
                    String diag = r != null && r.diagMsg != null ? r.diagMsg : "";
                    String stats = event.stats != null ? event.stats.compact() : "";
                    if (BuildConfig.CPP_CORE) {
                        failWriter.write(ResearchText.csvRow(new String[]{Long.toString(System.currentTimeMillis()),
                                err, diag, event.navSummary == null ? "" : event.navSummary, stats},
                                new boolean[]{false, true, true, true, true}));
                        failWriter.newLine();
                    } else {
                        failWriter.write(String.format(Locale.US, "%d,%s,%s,%s,%s\n",
                                System.currentTimeMillis(), csv(err), csv(diag), csv(event.navSummary), csv(stats)));
                    }
                    failWriter.flush();
                }
            } catch (IOException ignored) {
            }
        }
    }

    public void close() {
        if (writerExecutor.isShutdown()) {
            closeNow();
            return;
        }
        CountDownLatch closed = new CountDownLatch(1);
        writerExecutor.execute(() -> {
            closeNow();
            closed.countDown();
        });
        try {
            closed.await(3000L, TimeUnit.MILLISECONDS);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    public void shutdown() {
        close();
        writerExecutor.shutdownNow();
    }

    private void enqueue(@NonNull Runnable runnable) {
        if (!writerExecutor.isShutdown()) writerExecutor.execute(runnable);
    }

    private void closeNow() {
        synchronized (lock) {
            closeLocked();
        }
    }

    private void flushLocked() throws IOException {
        if (resultWriter != null) resultWriter.flush();
        if (failWriter != null) failWriter.flush();
        if (epochWriter != null) epochWriter.flush();
    }

    private void closeLocked() {
        closeQuietly(resultWriter);
        closeQuietly(failWriter);
        closeQuietly(epochWriter);
        resultWriter = null;
        failWriter = null;
        epochWriter = null;
    }

    private static void closeQuietly(@Nullable BufferedWriter writer) {
        if (writer == null) return;
        try {
            writer.close();
        } catch (IOException ignored) {
        }
    }

    @NonNull
    private static String csv(@Nullable String v) {
        String s = v != null ? v : "";
        return "\"" + s.replace("\"", "\"\"").replace("\r", " ").replace("\n", " ") + "\"";
    }
}
