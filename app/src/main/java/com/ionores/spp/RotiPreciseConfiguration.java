package com.ionores.spp;

import org.json.*;
import java.io.*;
import java.util.Locale;

/** Explicit, frozen precise correction and calibration configuration. */
public final class RotiPreciseConfiguration {
    public static final String WINDOW_CONTRACT="ROTI_VALID_PAIRS_300S_MIN24_V1";
    private static final String LEGACY_WINDOW_CONTRACT="WENG_VALID_PAIRS_300S_MIN24_V1";
    private static final String CONFIGURATION_SCHEMA="ionospp-roti-precise-v1";
    private static final String LEGACY_CONFIGURATION_SCHEMA="ionospp-weng-precise-v1";
    private static final String FITTED_SCHEMA="ionospp-roti-fitted-v1";
    private static final String LEGACY_FITTED_SCHEMA="ionospp-weng-fitted-v1";
    /** Fitted parameters must be developed under the actual window policy. */
    public static void requireWindowContract(JSONObject model) throws Exception {
        String contract = model.optString("window_contract");
        if ((!WINDOW_CONTRACT.equals(contract) && !LEGACY_WINDOW_CONTRACT.equals(contract)) ||
                model.optInt("minimum_valid_delta_count",-1)!=24)
            throw new IllegalArgumentException("ROTI calibration window differs: recalibrate for "+WINDOW_CONTRACT);
    }
    public static JSONObject windowParameters() throws Exception {
        return new JSONObject().put("window_contract",WINDOW_CONTRACT)
            .put("minimum_valid_delta_count",24).put("maximum_delta_count",60)
            .put("interval","(t-300s,t]").put("current_delta_required",false)
            .put("gap_policy","retain_only_valid_within_arc_differences; no_interpolation");
    }
    public static JSONObject load(File file) throws Exception {
        JSONObject j=new JSONObject(CompatibleFileIo.readUtf8(file));
        if (LEGACY_CONFIGURATION_SCHEMA.equals(j.optString("schema"))) {
            j.put("schema", CONFIGURATION_SCHEMA);
        }
        if (!IonoSppNative.isSupportedRotiQc(j.getInt("qc_profile"))) {
            throw new IllegalArgumentException("precise ROTI configuration requires QC 2 through 5");
        }
        if (BuildConfig.CPP_CORE) {
            IonoSppNative.ensureLoaded();
            JSONObject met = j.getJSONObject("meteorology");
            validateBaseNative(j.getString("schema"), values(j.getJSONArray("marker_xyz_m")),
                    values(j.getJSONArray("antenna_enu_m")), values(j.getJSONArray("valid_from_gpst")),
                    values(j.getJSONArray("valid_until_gpst")),
                    new double[]{met.getDouble("pressure_hpa"), met.getDouble("temperature_k"),
                            met.getDouble("relative_humidity")},
                    j.optString("receiver_type"), j.optString("station"),
                    j.getJSONArray("sp3_files").length(), j.getJSONArray("clock_files").length());
            return j;
        }
        if(!CONFIGURATION_SCHEMA.equals(j.getString("schema")))throw new IllegalArgumentException("precise ROTI configuration schema mismatch");
        vector(j.getJSONArray("marker_xyz_m"),3);vector(j.getJSONArray("antenna_enu_m"),3);
        vector(j.getJSONArray("valid_from_gpst"),2);vector(j.getJSONArray("valid_until_gpst"),2);
        JSONObject met=j.getJSONObject("meteorology");
        double p=finite(met.getDouble("pressure_hpa")),t=finite(met.getDouble("temperature_k")),h=finite(met.getDouble("relative_humidity"));
        if(p<100||p>1100||t<200||t>330||h<0||h>1)throw new IllegalArgumentException("ROTI meteorology outside supported domain");
        if(!j.has("receiver_type")||j.getString("receiver_type").isEmpty())throw new IllegalArgumentException("ROTI receiver type missing");
        if(!j.has("station")||j.getString("station").isEmpty())throw new IllegalArgumentException("ROTI station missing");
        if(j.getJSONArray("sp3_files").length()<1||j.getJSONArray("clock_files").length()<1)throw new IllegalArgumentException("Precise orbit and clock products missing");
        return j;
    }
    private static double[] values(JSONArray input) throws JSONException {
        double[] result = new double[input.length()];
        for (int i = 0; i < result.length; i++) result[i] = input.getDouble(i);
        return result;
    }
    private static native void validateBaseNative(String schema, double[] marker, double[] antenna,
            double[] from, double[] until, double[] meteorology, String receiver, String station,
            int sp3Count, int clockCount);
    private static double finite(double v) {if(!Double.isFinite(v))throw new IllegalArgumentException("ROTI non-finite parameter");return v;}
    private static String vector(JSONArray a,int n) throws Exception {
        if(a.length()!=n)throw new IllegalArgumentException("ROTI vector size mismatch");
        StringBuilder b=new StringBuilder();for(int i=0;i<n;i++){if(i>0)b.append(' ');b.append(String.format(Locale.ROOT,"%.17g",finite(a.getDouble(i))));}return b.toString();
    }
    private static String configNumber(double value) {
        return String.format(Locale.ROOT, "%.17g", value);
    }

    private static native String prepareNative(JSONObject config, byte[] configPath, byte[] directory,
            String printedPath, String observationHash, int qc) throws Exception;

    private static JSONObject readJson(String path) throws Exception {
        return new JSONObject(CompatibleFileIo.readUtf8(new File(path)));
    }

    private static JSONObject parseJson(byte[] bytes) throws JSONException {
        return new JSONObject(new String(bytes, java.nio.charset.StandardCharsets.UTF_8));
    }

    private static File resolve(File config,String path) {
        File f=new File(path);return f.isAbsolute()?f:new File(config.getParentFile(),path);
    }
    private static String copy(File source,File directory,String name,JSONObject hashes) throws Exception {
        if(!source.isFile())throw new IOException("ROTI product missing: "+source);
        File target=new File(directory,name);
        CompatibleFileIo.copyNew(source,target);String digest=RotiBatchRunner.hashFile(target.getAbsolutePath());
        if(!digest.equals(RotiBatchRunner.hashFile(source.getAbsolutePath())))throw new IOException("ROTI product changed during freezing");
        hashes.put(name,digest);String path=target.getAbsolutePath();if(path.contains("\n")||path.contains("\r"))throw new IllegalArgumentException("ROTI product path has newline");return path;
    }
    public static File freeze(File config,File directory,String observationHash,int qc) throws Exception {
        JSONObject j=load(config);
        if (BuildConfig.CPP_CORE) {
            String content = prepareNative(j, RotiBatchRunner.utf8(config.getAbsolutePath()),
                    RotiBatchRunner.utf8(directory.getAbsolutePath()),
                    new File(directory, "roti_default_weight_parameters.json").getAbsolutePath(),
                    observationHash, qc);
            CompatibleFileIo.writeUtf8(new File(directory, "roti_precise_configuration_copy.json"), j.toString(2));
            File nativeFile = new File(directory, "roti_precise_configuration.native");
            CompatibleFileIo.writeUtf8(nativeFile, content);
            return nativeFile;
        }
        JSONObject hashes=new JSONObject();
        boolean additive = j.has("additive_model_file") && !j.isNull("additive_model_file");
        if(j.getInt("qc_profile")!=qc)throw new IllegalArgumentException("ROTI QC identity mismatch");
        if(additive)throw new IllegalArgumentException("Standalone additive ROTI strategy has been removed");
        JSONObject model=null;
        String modelPath = null;
        if(j.has("model_file")&&!j.isNull("model_file")) {
            modelPath = j.getString("model_file");
            File f=resolve(config,modelPath);model=new JSONObject(CompatibleFileIo.readUtf8(f));
                String schema = model.getString("schema");
                if((!FITTED_SCHEMA.equals(schema) && !LEGACY_FITTED_SCHEMA.equals(schema))||!model.getBoolean("fit_complete")||model.getInt("qc_profile")!=qc||model.getInt("dt_seconds")!=5||model.getInt("window_seconds")!=300||model.getInt("ddof")!=0)throw new IllegalArgumentException("ROTI fitted model contract mismatch");
                requireWindowContract(model);
                if(!j.getString("receiver_type").equals(model.getString("receiver_type")))throw new IllegalArgumentException("ROTI receiver type differs from calibration");
                JSONArray training=model.getJSONArray("training_observation_sha256");for(int i=0;i<training.length();i++)if(observationHash.equals(training.getString(i)))throw new IllegalArgumentException("ROTI training/evaluation observation overlap");
                copy(resolve(config, modelPath), directory, "roti_fitted_model_copy.json", hashes);
        }
        JSONArray coefficients=model==null?new JSONObject(CompatibleFileIo.readUtf8(new File(directory,"roti_default_weight_parameters.json"))).getJSONArray("coefficients"):model.getJSONArray("coefficients");
        if(coefficients.length()!=4)throw new IllegalArgumentException("ROTI needs all four disturbance classes");
        boolean broadcast=j.optBoolean("solver_broadcast_corrections",false),v2=broadcast;
        String nativeText;
            StringBuilder b=new StringBuilder(v2?"IONOSPP_ROTI_PRECISE_V2\n":"IONOSPP_ROTI_PRECISE_V1\n");b.append(vector(j.getJSONArray("marker_xyz_m"),3)).append('\n').append(vector(j.getJSONArray("antenna_enu_m"),3)).append('\n');
            JSONArray from=j.getJSONArray("valid_from_gpst"),until=j.getJSONArray("valid_until_gpst");
            double fw=finite(from.getDouble(0)),uw=finite(until.getDouble(0));
            if(fw!=Math.rint(fw)||uw!=Math.rint(uw)||fw<0||uw<0||fw>Integer.MAX_VALUE||uw>Integer.MAX_VALUE)throw new IllegalArgumentException("ROTI GPS week must be a nonnegative integer");
            b.append(String.format(Locale.ROOT,"%d %.17g %d %.17g%n",(int)fw,from.getDouble(1),(int)uw,until.getDouble(1)));
            JSONObject met=j.getJSONObject("meteorology");b.append(String.format(Locale.ROOT,"%.17g %.17g %.17g%n",met.getDouble("pressure_hpa"),met.getDouble("temperature_k"),met.getDouble("relative_humidity")));
            b.append(model==null?"0\n":"1\n");
            String[] names={"Quiet","Moderate I","Moderate II","Severe"};
            for(int i=0;i<4;i++){JSONObject a=coefficients.getJSONObject(i);if(!names[i].equals(a.getString("class")))throw new IllegalArgumentException("ROTI class order mismatch");double a0=finite(a.getDouble("a0_m")),a1=finite(a.getDouble("a1_m")),tc=finite(a.getDouble("theta_c_deg"));if(a0<=0||a1<0||tc<=0)throw new IllegalArgumentException("ROTI invalid coefficients");b.append(String.format(Locale.ROOT,"%.17g %.17g %.17g%n",a0,a1,tc));}
            for (String key : new String[]{"sp3_files", "clock_files"}) {
                JSONArray paths = j.getJSONArray(key);
                if (paths.length() > 16) throw new IllegalArgumentException("Too many precise product files");
                boolean orbit = key.equals("sp3_files");
                b.append(paths.length()).append('\n');
                for (int i = 0; i < paths.length(); i++) {
                    String name = (orbit ? "precise_sp3_" : "precise_clock_") + i + (orbit ? ".sp3" : ".clk");
                    b.append(copy(resolve(config, paths.getString(i)), directory, name, hashes)).append('\n');
                }
            }
            b.append(copy(resolve(config,j.getString("antex_file")),directory,"precise_antenna.atx",hashes)).append('\n');
            if(v2)b.append(String.format(Locale.ROOT,"1 0 0 %.17g%n",(uw-fw)*604800+until.getDouble(1)-from.getDouble(1)));
            nativeText = b.toString();
            j.put("window_parameters",windowParameters());
            j.put("frozen_product_sha256",hashes);j.put("fitted_model",model==null?JSONObject.NULL:model);j.put("observation_sha256",observationHash);j.put("coordinate_use","noise extraction and initial seed; never fixed as position solution");
        CompatibleFileIo.writeUtf8(new File(directory,"roti_precise_configuration_copy.json"),j.toString(2));
        File nativeFile=new File(directory,"roti_precise_configuration.native");CompatibleFileIo.writeUtf8(nativeFile,nativeText);return nativeFile;
    }
}
