package com.ionores.spp;

import android.content.Context;
import org.json.JSONArray;
import org.json.JSONObject;
import java.io.*;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.util.Arrays;
import java.util.HashSet;
import java.util.Set;

/** Offline-only run configuration and immutable input/sidecar fingerprints. */
public final class RotiBatchRunner {
    private RotiBatchRunner() {}
    private static native String hashFileNative(byte[] path) throws IOException;
    static native JSONObject nativeRunManifest(String[] inputs, int dcbMode, double elevation,
            int models, int systems, int outputs, int mode, int qc, int weight, int monitor,
            String[] platform, byte[] qcBytes, JSONObject qcParameters, byte[] weightBytes,
            JSONObject weightParameters, JSONObject configuration, byte[] configurationPath) throws Exception;
    private static native boolean finishNativeRunManifest(JSONObject manifest, byte[] directory,
            byte[] configuration, int success, JSONArray dcbLoadOrder) throws Exception;

    static String hashForApp(String path) throws Exception {
        return BuildConfig.CPP_CORE ? hashFileNative(path.getBytes(StandardCharsets.UTF_8)) : hashFile(path);
    }

    public static String hashFile(String path) throws Exception {
        MessageDigest digest = MessageDigest.getInstance("SHA-256");
        try (InputStream in = new FileInputStream(path)) {
            byte[] bytes = new byte[65536]; int count;
            while ((count=in.read(bytes))!=-1) digest.update(bytes,0,count);
        }
        return hex(digest.digest());
    }
    private static String hex(byte[] bytes) {
        StringBuilder out = new StringBuilder();
        for (byte b : bytes) out.append(String.format(java.util.Locale.ROOT,"%02x",b&255));
        return out.toString();
    }
    /** Called by the new JNI branch before its decompressed input is removed. */
    public static void savePreparedInputHash(String input, String directory) throws Exception {
        write(new File(directory,"roti_prepared_input.sha256"),hashForApp(input)+"\n");
    }
    private static void write(File file,String text) throws IOException {
        try (Writer writer=new OutputStreamWriter(new FileOutputStream(file),StandardCharsets.UTF_8)) {
            writer.write(text);
        }
    }
    private static JSONObject hashes(String... inputs) throws Exception {
        JSONObject value=new JSONObject();
        for(int i=0;i<inputs.length;i++) {
            String path=inputs[i];
            if(path==null||path.isEmpty()) {value.put(Integer.toString(i),JSONObject.NULL);continue;}
            // Legacy external DCB selections can contain several files.
            JSONObject files=new JSONObject();
            for(String part : i == 5 ? LegacyDcbFileSet.split(path) :
                    java.util.Collections.singletonList(path)) {
                if(new File(part).isFile()) files.put(part,hashForApp(part));
            }
            value.put(Integer.toString(i),files);
        }
        return value;
    }
    public static int run(Context context,IonoSppNative nativeLib,
            String obs,String nav,String cnav,String ionex,String sbas,String dcb,
            int dcbMode,double elevation,int models,int systems,int outputs,
            int mode,int qc,File directory,SppResult[][] results) throws Exception {
        return run(context,nativeLib,obs,nav,cnav,ionex,sbas,dcb,dcbMode,elevation,
                models,systems,outputs,mode,qc,
                IonoSppNative.ROTI_WEIGHT_DEFAULT,directory,results);
    }
    public static String weightProfileName(int profile) {
        switch(profile) {
            case 0:return "MONITOR_ONLY_NO_WEIGHT_MODEL";
            case 4:return "DISTURBANCE_IF_CODE_PLUS_OTHER_V1";
            case 5:return "QUIET_IF_CODE_PLUS_OTHER_V1";
            case 6:return "EQUAL_ROW_WEIGHT_CONTROL";
            default:throw new IllegalArgumentException("Removed or unknown ROTI weight profile: "+profile);
        }
    }
    public static int run(Context c,IonoSppNative n,String obs,String nav,String cn,String ion,String sbas,String dcb,
            int dm,double el,int models,int systems,int outputs,int mode,int qc,int weight,File dir,SppResult[][] result)throws Exception {
        return run(c,n,obs,nav,cn,ion,sbas,dcb,dm,el,models,systems,outputs,mode,qc,weight,null,dir,result);
    }
    public static int run(Context c,IonoSppNative n,String obs,String nav,String cn,String ion,String sbas,String dcb,
            int dm,double el,int models,int systems,int outputs,int mode,int qc,int weight,File config,File dir,SppResult[][] result)throws Exception {
        int monitor=4;
        return run(c,n,obs,nav,cn,ion,sbas,dcb,dm,el,models,systems,outputs,mode,qc,weight,monitor,config,dir,result);
    }
    /** Retained ROTI strategies only; old numeric IDs are not reassigned. */
    public static int run(Context context,IonoSppNative nativeLib,
            String obs,String nav,String cnav,String ionex,String sbas,String dcb,
            int dcbMode,double elevation,int models,int systems,int outputs,
            int mode,int qc,int weight,int monitor,File background,File directory,SppResult[][] results) throws Exception {
        if (BuildConfig.CPP_CORE) {
            IonoSppNative.validateRotiBatch(dcbMode, elevation, models, systems, outputs,
                    mode, qc, weight, monitor, background != null);
        } else {
            validateBatchJava(dcbMode, elevation, models, systems, outputs, mode, qc, weight,
                    monitor, background != null);
        }
        if(mode==IonoSppNative.ROTI_OFF)return nativeLib.runSppBatch(obs,nav,cnav,ionex,sbas,dcb,dcbMode,elevation,models,systems,outputs,results);
        if (background != null && dcbMode == IonoSppNative.EXTERNAL_DCB_SELECTED_ONLY &&
                !LegacyDcbFileSet.readableForApp(dcb)) {
            throw new IllegalArgumentException("Precise ROTI requires readable external DCB files in Selected file set only mode");
        }
        boolean weighted=IonoSppNative.isRotiWeightingProfile(weight);
        boolean deltaTecMonitor=monitor==IonoSppNative.ROTI_MONITOR_DELTA_TEC_5S_300S;
        String monitorName="DELTA_TEC_5S_300S",profile=weightProfileName(weight);
        if(directory==null || (!directory.isDirectory() && !directory.mkdirs()))
            throw new IOException("Cannot create ROTI result directory");
        if(new File(directory,"roti_run_manifest.json").exists())
            throw new IOException("ROTI result directory already contains a run");
        File preciseConfig=null;
        if(deltaTecMonitor&&background!=null) {
            try(InputStream in=context.getAssets().open("roti_weight_profiles.json")) {
                CompatibleFileIo.copyNew(in,new File(directory,"roti_default_weight_parameters.json"));
            }
            preciseConfig=RotiPreciseConfiguration.freeze(background,directory,hashForApp(obs),qc);
        }
        if (BuildConfig.CPP_CORE) {
            IonoSppNative.ensureLoaded();
            byte[] qcParameters = readAsset(context, "roti_qc_profiles.json");
            byte[] weightParameters = deltaTecMonitor ? readAsset(context, "roti_weight_profiles.json") : null;
            byte[] configurationPath = preciseConfig != null ? utf8(preciseConfig.getAbsolutePath()) : null;
            JSONObject configuration = preciseConfig != null ? new JSONObject(readText(
                    new File(directory, "roti_precise_configuration_copy.json"))) : null;
            JSONObject manifest = nativeRunManifest(new String[]{obs, nav, cnav, ionex, sbas, dcb},
                    dcbMode, elevation, models, systems, outputs, mode, qc, weight, monitor,
                    new String[]{BuildConfig.SOURCE_FINGERPRINT, BuildConfig.BUILD_UTC, android.os.Build.FINGERPRINT},
                    qcParameters, new JSONObject(new String(qcParameters, StandardCharsets.UTF_8)),
                    weightParameters, weightParameters == null ? null :
                    new JSONObject(new String(weightParameters, StandardCharsets.UTF_8)),
                    configuration, configurationPath);
            File output = new File(directory, "roti_run_manifest.json");
            write(output, manifest.toString(2) + "\n");
            int success = 0;
            JSONArray dcbLoadOrder = new JSONArray();
            try {
                success = nativeLib.runRotiBatchNative(obs, nav, cnav, ionex, sbas, dcb, dcbMode,
                        elevation, models, systems, outputs, mode, qc, weight, monitor,
                        preciseConfig == null ? null : preciseConfig.getAbsolutePath(),
                        directory.getAbsolutePath(), results, dcbLoadOrder);
                return success;
            } finally {
                boolean verifySelectedDcb = preciseConfig != null &&
                        dcbMode == IonoSppNative.EXTERNAL_DCB_SELECTED_ONLY && success == 1;
                boolean dcbIntact = !verifySelectedDcb || selectedDcbMatches(manifest, dcbLoadOrder);
                if (verifySelectedDcb) manifest.put("selected_dcb_inputs_intact", dcbIntact);
                boolean intact = finishNativeRunManifest(manifest,
                        utf8(directory.getAbsolutePath()), configurationPath,
                        dcbIntact ? success : 0, dcbLoadOrder);
                write(output, manifest.toString(2) + "\n");
                if (!intact) throw new IOException("ROTI frozen input changed during run");
                if (!dcbIntact) throw new IOException("Precise ROTI did not load all selected DCB files as recorded");
            }
        }
        JSONObject manifest=new JSONObject();
        manifest.put("schema","ionospp-roti-run-v3");
        manifest.put("mode",mode);manifest.put("qc_profile",qc);
        manifest.put("qc_contract","ROTI_CYCLE_SLIP_FOUR_METHODS_V3");
        manifest.put("lli_bit0_policy","diagnostic_only_reference_calc_ROTI");
        manifest.put("qc_profile_name",new String[]{"ORI_MW_GF","MW_GF","ADAPTIVE_GF_DI","ADAPTIVE_GF_ROTI"}
                [qc - IonoSppNative.ROTI_QC_ORI_MW_GF]);
        manifest.put("cycle_slip_action","DETECT_AND_REPAIR_integer_only_auxiliary_phase");
        manifest.put("weight_profile",profile);
        manifest.put("weight_profile_id",weight);

        manifest.put("monitor_profile",monitorName);
        manifest.put("monitor_parameters",new JSONObject().put("dt_seconds",5).put("rot_count",60).put("window_seconds",300).put("window_std_ddof",0));
        if(deltaTecMonitor)manifest.put("window_parameters",RotiPreciseConfiguration.windowParameters());
        manifest.put("monitor_elevation_cutoff_deg",15);
        manifest.put("roti_unit",deltaTecMonitor?"TECU_DELTA_5S":"TECU/min");
        manifest.put("algorithm_parameters_scope","QC detector contract; effective sampling is monitor_parameters");
        manifest.put("variance_domain","IF_CODE_DIRECT");
        manifest.put("fallback","legacy_on_missing_or_unsupported_roti_or_unready_geometry");
        manifest.put("source_fingerprint",BuildConfig.SOURCE_FINGERPRINT);
        manifest.put("solver_trace_schema","last_rescode_qr_v1; raw_H_v_variance_all_clock_constraints; read_only");
        manifest.put("build_utc",BuildConfig.BUILD_UTC);
        manifest.put("runtime",android.os.Build.FINGERPRINT);
        manifest.put("input_hashes",hashes(obs,nav,cnav,ionex,sbas,
                dcbMode==IonoSppNative.EXTERNAL_DCB_DISABLED?null:dcb));
        manifest.put("dataset_id",hashForApp(obs));
        manifest.put("model_mask",models);manifest.put("navsys_mask",systems);
        manifest.put("output_mask",outputs);
        manifest.put("elevation_mask_deg",elevation);manifest.put("external_dcb_mode",dcbMode);
        manifest.put("truth_used_by_solver",false);
        manifest.put("initialization","legacy_previous_success_else_header");
        manifest.put("base_random_model","Disturbance-dependent IF code noise; MONITOR retains original E/CN0");
        manifest.put("robust_fault_identification","global_test_failure_with_real_dof_below_2_returns_DETECTED_NOT_IDENTIFIABLE; artificial_clock_rows_not_counted");

        try(InputStream in=context.getAssets().open("roti_qc_profiles.json")) {
            ByteArrayOutputStream bytes=new ByteArrayOutputStream();byte[] buffer=new byte[4096];int n;
            while((n=in.read(buffer))!=-1)bytes.write(buffer,0,n);
            byte[] data=bytes.toByteArray();
            manifest.put("algorithm_parameters",new JSONObject(new String(data,StandardCharsets.UTF_8)));
            manifest.put("algorithm_parameters_sha256",hex(MessageDigest.getInstance("SHA-256").digest(data)));
        }

        if(deltaTecMonitor) {
            try(InputStream in=context.getAssets().open("roti_weight_profiles.json");ByteArrayOutputStream bytes=new ByteArrayOutputStream()) {
                byte[] buffer=new byte[4096];int n;while((n=in.read(buffer))!=-1)bytes.write(buffer,0,n);
                byte[] data=bytes.toByteArray();
                manifest.put("effective_weight_parameters",new JSONObject(new String(data,StandardCharsets.UTF_8)));
                manifest.put("weight_parameters_sha256",hex(MessageDigest.getInstance("SHA-256").digest(data)));
            }
            boolean applied=weighted&&mode==IonoSppNative.ROTI_AUGMENT;
            boolean strictEqual=weight==IonoSppNative.ROTI_WEIGHT_EQUAL_ROWS;
            manifest.put("variance_domain",applied?(strictEqual?"EQUAL_ROW_WEIGHT_CONTROL":"ROTI_IF_CODE_PLUS_OTHER_VARIANCE_V1"):"LEGACY_TOTAL_VARIANCE");
            manifest.put("fallback",applied?"exclude_invalid_ROTI_or_pair; temporary_legacy_only_before_geometry_ready":"legacy_monitor_only");
            manifest.put("base_random_model",applied?(strictEqual?"strict_real_row_variance_1m2_literature_control":"ROTI_IF_code_noise_once_plus_ephemeris_bias_iono_trop_once; no_CN0_floor_Pstd_or_IGG3"):"original_elevation_CN0_total_variance");
            manifest.put("algorithm_parameters_scope","QC detector contract only; effective_weight_parameters defines literal delta-TEC monitoring and published weighting");
            manifest.put("paper_experiment_reproduced",false);
            manifest.put("observation_corrections","IonoRes-Spp broadcast orbit/clock and Saastamoinen; paper uses precise products, calibration used Hopfield and antenna information");
            manifest.put("solver_trace_schema","last_rescode_qr_v1_with_roti_weight_terms_v1; read_only");
        }
        if(preciseConfig!=null) {
            JSONObject actual=new JSONObject(readText(new File(directory,"roti_precise_configuration_copy.json")));
            manifest.put("effective_precise_configuration",actual);
            JSONObject effective=manifest.getJSONObject("effective_weight_parameters");
            if(!actual.isNull("fitted_model"))effective.put("coefficients",actual.getJSONObject("fitted_model").getJSONArray("coefficients"));
            if(!actual.isNull("fitted_model"))effective.put("parameter_source","independently_fitted_training_model");
            manifest.put("precise_configuration_sha256",hashForApp(preciseConfig.getAbsolutePath()));
            manifest.put("observation_corrections","IGS precise SP3/CLK, satellite IF PCO, spherical-ray Hopfield with explicit surface meteorology");
            manifest.put("initialization","previous_success_else_configured_antenna_position; coordinates also used only for noise extraction");
            manifest.put("noise_extraction","Eq4; arithmetic mean receiver clock per epoch; independent known reference, not postfit positioning residual");
            manifest.put("parameter_source",effective.getString("parameter_source"));

            if(actual.optBoolean("solver_broadcast_corrections",false))manifest.put("observation_corrections","original broadcast orbit/clock and Saastamoinen; precise products only used in frozen noise extraction");
        }

        manifest.put("completed",false);
        File output=new File(directory,"roti_run_manifest.json");write(output,manifest.toString(2)+"\n");
        int success=0;
        try {
            success=preciseConfig!=null?nativeLib.runSppBatchV6(obs,nav,cnav,ionex,sbas,dcb,dcbMode,elevation,
                models,systems,outputs,mode,qc,weight,monitor,preciseConfig.getAbsolutePath(),directory.getAbsolutePath(),results):
                nativeLib.runSppBatchV5(obs,nav,cnav,ionex,sbas,dcb,dcbMode,elevation,
                models,systems,outputs,mode,qc,weight,monitor,directory.getAbsolutePath(),results);
            return success;
        } finally {
            JSONObject sidecars=new JSONObject();File[] files=directory.listFiles();
            if(files!=null) {
                Arrays.sort(files,java.util.Comparator.comparing(File::getName));
                for(File file:files) if(file.isFile()&&!file.equals(output))
                    sidecars.put(file.getName(),hashForApp(file.getAbsolutePath()));
            }
            manifest.put("sidecar_sha256",sidecars);manifest.put("completed",success==1);
            if(preciseConfig!=null) {
                JSONObject actual=manifest.getJSONObject("effective_precise_configuration");
                JSONObject expected=actual.getJSONObject("frozen_product_sha256");boolean intact=manifest.getString("precise_configuration_sha256").equals(hashForApp(preciseConfig.getAbsolutePath()));
                java.util.Iterator<String> keys=expected.keys();while(keys.hasNext()){String name=keys.next();intact &= expected.getString(name).equals(hashForApp(new File(directory,name).getAbsolutePath()));}
                manifest.put("frozen_inputs_intact",intact);
                if(!intact){manifest.put("completed",false);write(output,manifest.toString(2)+"\n");throw new IOException("ROTI frozen input changed during run");}
            }

            write(output,manifest.toString(2)+"\n");
        }
    }

    private static boolean selectedDcbMatches(JSONObject manifest, JSONArray loadOrder) {
        JSONObject inputs = manifest.optJSONObject("input_hashes");
        JSONObject expected = inputs == null ? null : inputs.optJSONObject("5");
        if (expected == null || expected.length() == 0) return false;
        Set<String> loaded = new HashSet<>();
        for (int i = 0; i < loadOrder.length(); i++) {
            JSONObject entry = loadOrder.optJSONObject(i);
            if (entry == null || !"selected".equals(entry.optString("origin"))) return false;
            String path = entry.optString("path");
            String hash = entry.optString("sha256");
            if (hash.isEmpty() || !hash.equals(expected.optString(path))) return false;
            loaded.add(path);
        }
        return loaded.size() == expected.length();
    }
    static void validateBatchJava(int dcbMode, double elevation, int models, int systems, int outputs,
                                  int mode, int qc, int weight, int monitor, boolean background) {
        if (!IonoSppNative.isSupportedRotiWeight(weight))
            throw new IllegalArgumentException("Removed or unknown ROTI weight profile: " + weight);
        if (mode == IonoSppNative.ROTI_OFF) return;
        if (monitor != IonoSppNative.ROTI_MONITOR_DELTA_TEC_5S_300S ||
                (weight == IonoSppNative.ROTI_WEIGHT_NONE && mode != IonoSppNative.ROTI_MONITOR))
            throw new IllegalArgumentException("Unsupported ROTI monitor/weight combination");
        if (mode < 1 || mode > 3 || models != (1 << 2) || outputs != IonoSppNative.BATCH_OUTPUT_SPP)
            throw new IllegalArgumentException("ROTI requires IF12-only and SPP-only");
        if (systems != IonoSppNative.NAVSYS_GPS)
            throw new IllegalArgumentException("ROTI IF weighting requires GPS-only");
        if ((mode != IonoSppNative.ROTI_MONITOR && mode != IonoSppNative.ROTI_AUGMENT) ||
                !Double.isFinite(elevation) || Math.abs(elevation - 15) > 1e-9 || !IonoSppNative.isSupportedRotiQc(qc))
            throw new IllegalArgumentException("ROTI requires GPS IF12 SPP, 15deg, QC2--5, 5s/300s monitor; use MONITOR or AUGMENT");
        if (IonoSppNative.isRotiWeightingProfile(weight) && mode == IonoSppNative.ROTI_AUGMENT && !background)
            throw new IllegalArgumentException("ROTI weighting requires precise configuration; import SP3/CLK/ANTEX, station and meteorology JSON");
        if (background && dcbMode != IonoSppNative.EXTERNAL_DCB_DISABLED &&
                dcbMode != IonoSppNative.EXTERNAL_DCB_SELECTED_ONLY)
            throw new IllegalArgumentException("Precise ROTI requires Disabled or Selected file set only for external DCB");
    }

    private static String readText(File file)throws IOException {
        try(InputStream in=new FileInputStream(file);ByteArrayOutputStream out=new ByteArrayOutputStream()) {
            byte[] b=new byte[4096];int n;while((n=in.read(b))!=-1)out.write(b,0,n);return new String(out.toByteArray(),StandardCharsets.UTF_8);
        }
    }

    static byte[] utf8(String value) {
        return value.getBytes(StandardCharsets.UTF_8);
    }

    private static String pathString(byte[] bytes) {
        return new String(bytes, StandardCharsets.UTF_8);
    }

    private static byte[] readAsset(Context context, String name) throws IOException {
        try (InputStream stream = context.getAssets().open(name);
             ByteArrayOutputStream bytes = new ByteArrayOutputStream()) {
            byte[] buffer = new byte[4096];
            int count;
            while ((count = stream.read(buffer)) != -1) bytes.write(buffer, 0, count);
            return bytes.toByteArray();
        }
    }
}
