package com.ionores.spp;

import org.json.JSONArray;
import org.json.JSONObject;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;

/** Lossless Android metadata archive; independent of optional RINEX exports. */
final class RawEpochMetadata {
    private RawEpochMetadata(){}
    static String encodeForApp(GnssRawMeasurementHelper.RawEpoch epoch) throws Exception {
        if (!BuildConfig.CPP_CORE) return encode(epoch);
        String payload = ResearchText.rawEpochPayload(epoch);
        if (payload == null) throw new IllegalArgumentException("Incomplete normalized epoch");
        return ResearchText.rawEpochRecord(payload, payload.getBytes(StandardCharsets.UTF_8));
    }
    private static Object number(double v){return Double.isFinite(v)?v:Double.toString(v);}
    private static Object value(double[] a,int i){return a==null?JSONObject.NULL:number(a[i]);}
    private static Object value(float[] a,int i){return a==null?JSONObject.NULL:number(a[i]);}
    static String encode(GnssRawMeasurementHelper.RawEpoch e)throws Exception {
        JSONObject p=new JSONObject();p.put("version",1);p.put("epoch_sequence",e.realtimeEpochSequence);
        p.put("callback_elapsed_ns",e.callbackReceivedElapsedNanos);p.put("time_ns",e.timeNanos);p.put("full_bias_ns",e.fullBiasNanos);
        p.put("bias_ns",number(e.biasNanos));p.put("common_offset_ns",number(e.commonTimeOffsetNanos));
        p.put("aligned",e.timeAlignmentApplied);p.put("clock_segment",e.hardwareClockDiscontinuityCount);
        p.put("ref_constellation",e.isbReferenceConstellation);p.put("ref_code",e.isbReferenceCode);p.put("ref_hz",number(e.isbReferenceHz));
        p.put("device_profile",e.biasDeviceProfile==null?JSONObject.NULL:e.biasDeviceProfile);
        p.put("columns","constellation,svid,band,code,P_m,L_cycles,D_hz,rate_sigma_mps,CN0_dbhz,P_sigma_m,P_sigma_state,alignment_sigma_m,Full_s,Full_sigma_s,Satellite_s,Satellite_sigma_s,present,carrier_hz,raw_offset_ns,raw_rate_mps,alignment_flags");
        JSONArray rows=new JSONArray();for(int i=0;i<e.count;i++) {
            JSONArray a=new JSONArray();a.put(e.constTypes[i]);a.put(e.svids[i]);a.put(e.freqIndex[i]);a.put(e.codeIndicator[i]);
            a.put(number(e.pseudorangeM[i]));a.put(value(e.carrierPhaseCyc,i));a.put(value(e.dopplerHz,i));a.put(value(e.pseudorangeRateUncertaintyMps,i));
            a.put(value(e.cn0DbHz,i));a.put(value(e.pseudorangeUncertaintyM,i));a.put(e.pseudorangeUncertaintyState==null?0:e.pseudorangeUncertaintyState[i]);
            a.put(value(e.timeAlignmentUncertaintyM,i));a.put(value(e.rawFullIsbSeconds,i));a.put(value(e.rawFullIsbSigmaSeconds,i));
            a.put(value(e.rawSatelliteIsbSeconds,i));a.put(value(e.rawSatelliteIsbSigmaSeconds,i));a.put(e.rawBiasPresent==null?0:e.rawBiasPresent[i]);
            a.put(value(e.signalCarrierHz,i));a.put(value(e.rawTimeOffsetNanos,i));a.put(value(e.rawPseudorangeRateMps,i));
            a.put(e.timeAlignmentFlags==null?0:e.timeAlignmentFlags[i]);rows.put(a);
        }p.put("observations",rows);String payload=p.toString();
        JSONObject record=new JSONObject();record.put("sha256",sha256(payload));record.put("payload",payload);return record.toString();
    }

    private static String sha256(String payload) throws Exception {
        byte[] bytes=MessageDigest.getInstance("SHA-256").digest(payload.getBytes(StandardCharsets.UTF_8));StringBuilder sha=new StringBuilder();
        for(byte b:bytes)sha.append(String.format(java.util.Locale.US,"%02x",b&255));
        return sha.toString();
    }
}
