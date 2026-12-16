#include "ionospp_rtcm_nav.h"
#include "ionospp_raw_range.h"
#include "ionospp_android_lnav.h"
#include "ionospp_android_nav_clock.h"
#include "ionospp_android_constellation.h"
#include "ionospp_observation_metadata.h"
/*------------------------------------------------------------------------------
 * ionospp_jni.c : JNI interface for Android
 *-----------------------------------------------------------------------------*/
#include "android_compat.h"
#include <jni.h>
#include <memory>
#include <new>

#if defined(IONOSPP_ANDROID_CPP_SOLVER)
#include "ionospp_sha256.h"
#endif

/* Use the same JNI invocation table in the Android C++ target and host C fixtures. */
#ifdef __cplusplus
#define JNI_BINDING extern "C" JNIEXPORT
#define JNI_TABLE(env) ((env)->functions)
#else
#define JNI_BINDING JNIEXPORT
#define JNI_TABLE(env) (*(env))
#endif
#include <string.h>
#include <strings.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <limits.h>
#include <time.h>
#include <ctype.h>
#include <dirent.h>
#include <pthread.h>
#include <android/log.h>
#include "ionospp_gnss.h"
#include "common.h"
#include "cnav.h"
#include "bdgim.h"
#include "bds_b1i.h"
#include "ionospp_gim_cache.h"
#include "ionospp_android_nav.h"
#include "ionospp_gal_inav.h"
#include "ionospp_gal_fnav.h"
#include "ionospp_modern_nav.h"
#include "ionospp_rinex_writer.h"
#include "ionospp_ion_records.h"
#include "ionospp_receiver_bias.h"
#include "ionospp_observation.h"
#include "ionospp_bds_d1d2.h"
#include "ionospp_bds_cnav.h"
#include "ionospp_glo_l1ca.h"
#include "ionospp_qzss.h"
#include "ionospp_bdgim_pool.h"
#include "ionospp_sbas_pool.h"
#include "ionospp_iflc.h"
#include "ionospp_roti.h"
#include "ionospp_spp_integrity.h"
#include "ionospp_spp_outcome.h"
#include "ionospp_rinex_preprocess.h"
// ionex.h is unavailable; readtec is declared in ionospp_gnss.h.

// External function declarations.
extern int satno(int sys, int prn);
extern gtime_t gpst2time(int week, double sec);
#ifdef __cplusplus
extern "C" {
#endif
extern int rtcm_monitor_start(const char *host, int port, const char *mount, const char *user, const char *pass,
                              const char *ntrip_ver);
extern void rtcm_monitor_stop(void);
extern void rtcm_monitor_get_summary(char *out, int out_len);
extern void rtcm_monitor_feed(const unsigned char *data, int len);
extern void rtcm_monitor_set_connected(int connected);
extern void rtcm_monitor_set_state(const char *state);
extern void rtcm_monitor_reset_session(void);
extern void rtcm_monitor_note_connect_attempt(void);
extern void rtcm_monitor_note_reconnect(void);
extern void rtcm_monitor_set_last_error(const char *error);
#ifdef __cplusplus
}
#endif

static pthread_mutex_t g_spp_dump_mu = PTHREAD_MUTEX_INITIALIZER;
static char g_spp_dump_path[MAXSTRPATH] = {0};
static pthread_mutex_t g_spp_engine_mu = PTHREAD_MUTEX_INITIALIZER;
#include "ionospp_post_state.h"
#include "ionospp_realtime_state.h"

JNI_BINDING jint JNICALL Java_com_ionores_spp_IonoSppNative_detectCompression(
        JNIEnv *env, jclass self, jstring path)
{
    (void)self;
    const char *source = path ? JNI_TABLE(env)->GetStringUTFChars(env, path, NULL) : NULL;
    if (!source) return IONOSPP_COMPRESSION_UNREADABLE;
    const int format = ionospp_detect_compression(source);
    JNI_TABLE(env)->ReleaseStringUTFChars(env, path, source);
    return format;
}

JNI_BINDING jboolean JNICALL Java_com_ionores_spp_IonoSppNative_expandCompressedFile(
        JNIEnv *env, jclass self, jstring input, jstring output, jint format)
{
    (void)self;
    const char *source = input ? JNI_TABLE(env)->GetStringUTFChars(env, input, NULL) : NULL;
    if (!source) return JNI_FALSE;
    const char *destination = output ? JNI_TABLE(env)->GetStringUTFChars(env, output, NULL) : NULL;
    const int ok = destination && ionospp_expand_compressed_file(source, destination, format);
    if (destination) JNI_TABLE(env)->ReleaseStringUTFChars(env, output, destination);
    JNI_TABLE(env)->ReleaseStringUTFChars(env, input, source);
    return ok ? JNI_TRUE : JNI_FALSE;
}

JNI_BINDING jdouble JNICALL Java_com_ionores_spp_IonoSppNative_rawCodeRange(
        JNIEnv *env, jclass self, jint constellation, jlong time_ns,
        jlong full_bias_ns, jdouble bias_ns, jdouble offset_ns,
        jlong transmitter_ns, jint leap_seconds)
{
    (void)env;
    (void)self;
    return ionospp_raw_code_range(constellation, time_ns, full_bias_ns, bias_ns,
                                  offset_ns, transmitter_ns, leap_seconds);
}

JNI_BINDING jboolean JNICALL Java_com_ionores_spp_IonoSppNative_setBdsKPolicy(
        JNIEnv *env,jobject self,jdouble hold,jboolean require_time,jboolean require_service,jboolean detail)
{
    bds_b1i_policy_t p={(double)hold,require_time?1:0,require_service?1:0,detail?1:0};
    int ok;(void)env;(void)self;
    pthread_mutex_lock(&g_spp_engine_mu);ok=bds_b1i_set_policy(&p);pthread_mutex_unlock(&g_spp_engine_mu);
    return ok?JNI_TRUE:JNI_FALSE;
}
JNI_BINDING jdoubleArray JNICALL Java_com_ionores_spp_IonoSppNative_getBdsKPolicy(JNIEnv *env,jobject self)
{
    bds_b1i_policy_t p;(void)self;bds_b1i_get_policy(&p);
    jdouble values[4]={p.max_hold_s,(double)p.require_time,(double)p.require_service,(double)p.trace_detail};
    jdoubleArray result=JNI_TABLE(env)->NewDoubleArray(env, 4);
    if(result)JNI_TABLE(env)->SetDoubleArrayRegion(env, result,0,4,values);
    return result;
}
/* Scoped by Java try/finally; never shared between a live and a file worker. */
JNI_BINDING jboolean JNICALL Java_com_ionores_spp_IonoSppNative_setIfPolicyContext(
        JNIEnv *env,jobject self,jintArray pairs,jboolean legacy,jboolean bound,jstring metadata) {
    jint values[5];(void)self;
    memset(&if_policy_context,0,sizeof(if_policy_context));if_metadata_path[0]=0;
    if(!pairs)return JNI_TRUE;
    if(JNI_TABLE(env)->GetArrayLength(env, pairs)!=5)return JNI_FALSE;
    JNI_TABLE(env)->GetIntArrayRegion(env, pairs,0,5,values);
    if(JNI_TABLE(env)->ExceptionCheck(env) || ionospp_if12_invalid_pair(values)>=0)return JNI_FALSE;
    if(metadata){const char *s=JNI_TABLE(env)->GetStringUTFChars(env, metadata,NULL);if(!s)return JNI_FALSE;
        if(strlen(s)>=sizeof(if_metadata_path)){JNI_TABLE(env)->ReleaseStringUTFChars(env, metadata,s);return JNI_FALSE;}
        strcpy(if_metadata_path,s);JNI_TABLE(env)->ReleaseStringUTFChars(env, metadata,s);}
    memcpy(if_policy_context.if12_pairs,values,sizeof(values));
    if_policy_context.if12_legacy_compat=legacy?1:0;if_policy_context.if_covariance_bound=bound?1:0;
    return JNI_TRUE;
}
JNI_BINDING jint JNICALL Java_com_ionores_spp_IonoSppNative_invalidIf12Pair(
        JNIEnv *env, jclass self, jintArray pairs)
{
    (void)self;
    if (!pairs || JNI_TABLE(env)->GetArrayLength(env, pairs) != 5) return 5;
    jint values[5];
    JNI_TABLE(env)->GetIntArrayRegion(env, pairs, 0, 5, values);
    return JNI_TABLE(env)->ExceptionCheck(env) ? 5 : ionospp_if12_invalid_pair(values);
}

JNI_BINDING jintArray JNICALL Java_com_ionores_spp_IonoSppNative_defaultIf12Pairs(
        JNIEnv *env, jclass self)
{
    (void)self;
    jint values[5];
    ionospp_if12_default_pairs(values);
    jintArray result = JNI_TABLE(env)->NewIntArray(env, 5);
    if (result) JNI_TABLE(env)->SetIntArrayRegion(env, result, 0, 5, values);
    return result;
}

JNI_BINDING jint JNICALL Java_com_ionores_spp_IonoSppNative_feedBroadcastIonosphere(
        JNIEnv *env,jobject self,jint constellation,jint svid,jint model,jint region,
        jstring family,jint week,jdouble tow,jdoubleArray coefficients){
    int n=model==3?4:model==4?9:8,ok;double p[9];const char *f;(void)self;
    if(!family||!coefficients||JNI_TABLE(env)->GetArrayLength(env, coefficients)!=n||week<0||week>65535||!isfinite(tow)||tow<0||tow>=604800)return 0;
    JNI_TABLE(env)->GetDoubleArrayRegion(env, coefficients,0,n,p);f=JNI_TABLE(env)->GetStringUTFChars(env, family,NULL);if(!f)return 0;
    ok=ionospp_ion_publish(ionospp_android_const_to_sys(constellation),model,region,f,svid,gpst2time(week,tow),p,n);
    JNI_TABLE(env)->ReleaseStringUTFChars(env, family,f);return ok;
}

JNI_BINDING jboolean JNICALL Java_com_ionores_spp_IonoSppNative_setRawBiasContext(JNIEnv *env,jobject self,jobject epoch){
    jclass c;int n,i,k;ionospp_raw_bias_t *b;double *values=NULL;
    const char *names[]={"rawFullIsbSeconds","rawFullIsbSigmaSeconds","rawSatelliteIsbSeconds","rawSatelliteIsbSigmaSeconds","signalCarrierHz"};
    (void)self;free(raw_bias_context);raw_bias_context=NULL;raw_bias_count=0;if(!epoch)return JNI_TRUE;
    c=JNI_TABLE(env)->GetObjectClass(env, epoch);n=JNI_TABLE(env)->GetIntField(env, epoch,JNI_TABLE(env)->GetFieldID(env, c,"count","I"));
    if(n<0||n>MAXOBS*(NFREQ+NEXOBS))return JNI_FALSE;
    b=(ionospp_raw_bias_t *)calloc(n?n:1,sizeof(*b));values=(double *)malloc((n?n:1)*sizeof(double));if(!b||!values){free(b);free(values);return JNI_FALSE;}
    {int sys=JNI_TABLE(env)->GetIntField(env, epoch,JNI_TABLE(env)->GetFieldID(env, c,"isbReferenceConstellation","I"));
     int code=JNI_TABLE(env)->GetIntField(env, epoch,JNI_TABLE(env)->GetFieldID(env, c,"isbReferenceCode","I"));
     int segment=JNI_TABLE(env)->GetIntField(env, epoch,JNI_TABLE(env)->GetFieldID(env, c,"hardwareClockDiscontinuityCount","I"));
     double hz=JNI_TABLE(env)->GetDoubleField(env, epoch,JNI_TABLE(env)->GetFieldID(env, c,"isbReferenceHz","D"));
     jstring profile=(jstring)JNI_TABLE(env)->GetObjectField(env, epoch,JNI_TABLE(env)->GetFieldID(env, c,"biasDeviceProfile","Ljava/lang/String;"));
     const char *s=profile?JNI_TABLE(env)->GetStringUTFChars(env, profile,NULL):NULL;
     unsigned long long hash=ionospp_bias_profile(s);if(s)JNI_TABLE(env)->ReleaseStringUTFChars(env, profile,s);
     for(i=0;i<n;i++){b[i].metadata=1;b[i].ref_sys=ionospp_android_const_to_sys(sys);b[i].ref_code=code;b[i].ref_hz=hz;b[i].segment=segment;b[i].profile=hash;}}
    for(k=0;k<5;k++){
        jdoubleArray a=(jdoubleArray)JNI_TABLE(env)->GetObjectField(env, epoch,JNI_TABLE(env)->GetFieldID(env, c,names[k],"[D"));
        if(a&&JNI_TABLE(env)->GetArrayLength(env, a)!=n)goto fail;
        for(i=0;i<n;i++)values[i]=NAN;
        if(a)JNI_TABLE(env)->GetDoubleArrayRegion(env, a,0,n,values);
        for(i=0;i<n;i++){if(k==0)b[i].full=values[i];if(k==1)b[i].full_sigma=values[i];
            if(k==2)b[i].satellite=values[i];if(k==3)b[i].satellite_sigma=values[i];if(k==4)b[i].signal_hz=values[i];}
    }
    {jintArray a=(jintArray)JNI_TABLE(env)->GetObjectField(env, epoch,JNI_TABLE(env)->GetFieldID(env, c,"rawBiasPresent","[I"));
     if(a){jint *p;if(JNI_TABLE(env)->GetArrayLength(env, a)!=n)goto fail;p=JNI_TABLE(env)->GetIntArrayElements(env, a,NULL);
         if(!p)goto fail;for(i=0;i<n;i++)b[i].present=p[i]&15;JNI_TABLE(env)->ReleaseIntArrayElements(env, a,p,JNI_ABORT);}}
    {jintArray a=(jintArray)JNI_TABLE(env)->GetObjectField(env, epoch,JNI_TABLE(env)->GetFieldID(env, c,"pseudorangeUncertaintyState","[I"));
     if(a){jint *p;if(JNI_TABLE(env)->GetArrayLength(env, a)!=n)goto fail;p=JNI_TABLE(env)->GetIntArrayElements(env, a,NULL);
       if(!p)goto fail;for(i=0;i<n;i++){if(p[i]<0||p[i]>3){JNI_TABLE(env)->ReleaseIntArrayElements(env, a,p,JNI_ABORT);goto fail;}b[i].pstd_state=p[i];}
       JNI_TABLE(env)->ReleaseIntArrayElements(env, a,p,JNI_ABORT);}}
    {const char *fields[]={"pseudorangeUncertaintyM","timeAlignmentUncertaintyM"};
     for(k=0;k<2;k++){jfloatArray a=(jfloatArray)JNI_TABLE(env)->GetObjectField(env, epoch,JNI_TABLE(env)->GetFieldID(env, c,fields[k],"[F"));
       if(a){jfloat *p;if(JNI_TABLE(env)->GetArrayLength(env, a)!=n)goto fail;p=JNI_TABLE(env)->GetFloatArrayElements(env, a,NULL);if(!p)goto fail;
         for(i=0;i<n;i++){if(k==0)b[i].pstd=p[i];else b[i].alignment_std=p[i];}
         JNI_TABLE(env)->ReleaseFloatArrayElements(env, a,p,JNI_ABORT);}}}
    {const char *fields[]={"rawTimeOffsetNanos","rawPseudorangeRateMps"};
     for(k=0;k<2;k++){jdoubleArray a=(jdoubleArray)JNI_TABLE(env)->GetObjectField(env, epoch,JNI_TABLE(env)->GetFieldID(env, c,fields[k],"[D"));
       if(a){if(JNI_TABLE(env)->GetArrayLength(env, a)!=n)goto fail;JNI_TABLE(env)->GetDoubleArrayRegion(env, a,0,n,values);
         for(i=0;i<n;i++){if(k==0)b[i].raw_time_offset_ns=values[i];else b[i].raw_rate_mps=values[i];}}}}
    {jintArray a=(jintArray)JNI_TABLE(env)->GetObjectField(env, epoch,JNI_TABLE(env)->GetFieldID(env, c,"timeAlignmentFlags","[I"));
     if(a){jint *p;if(JNI_TABLE(env)->GetArrayLength(env, a)!=n)goto fail;p=JNI_TABLE(env)->GetIntArrayElements(env, a,NULL);if(!p)goto fail;
       for(i=0;i<n;i++)b[i].alignment_flags=p[i];JNI_TABLE(env)->ReleaseIntArrayElements(env, a,p,JNI_ABORT);}}
    if(JNI_TABLE(env)->ExceptionCheck(env))goto fail;free(values);raw_bias_context=b;raw_bias_count=n;return JNI_TRUE;
fail:free(values);free(b);return JNI_FALSE;
}
JNI_BINDING jstring JNICALL Java_com_ionores_spp_IonoSppNative_loadReceiverBiasModel(JNIEnv *env,jobject self,jstring path){
    const char *p=path?JNI_TABLE(env)->GetStringUTFChars(env, path,NULL):NULL;char error[256];(void)self;
    if(pthread_mutex_trylock(&g_spp_engine_mu))snprintf(error,sizeof(error),"engine busy; receiver-bias model unchanged");
    else {ionospp_receiver_bias_load(p,error,sizeof(error));pthread_mutex_unlock(&g_spp_engine_mu);}
    if(p)JNI_TABLE(env)->ReleaseStringUTFChars(env, path,p);return JNI_TABLE(env)->NewStringUTF(env, error);
}
JNI_BINDING jint JNICALL Java_com_ionores_spp_IonoSppNative_clearReceiverBiasModel(JNIEnv *env,jobject self){
    (void)env;(void)self;if(pthread_mutex_trylock(&g_spp_engine_mu))return 0;
    ionospp_receiver_bias_clear();pthread_mutex_unlock(&g_spp_engine_mu);return 1;
}
JNI_BINDING jstring JNICALL Java_com_ionores_spp_IonoSppNative_getReceiverBiasModelSummary(JNIEnv *env,jobject self){
    char out[128];(void)self;ionospp_receiver_bias_summary(out,sizeof(out));return JNI_TABLE(env)->NewStringUTF(env, out);
}
JNI_BINDING jstring JNICALL Java_com_ionores_spp_IonoSppNative_receiverBiasProfileId(JNIEnv *env,jobject self,jstring profile){
    const char *s=profile?JNI_TABLE(env)->GetStringUTFChars(env, profile,NULL):NULL;char out[24];(void)self;
    snprintf(out,sizeof(out),"%016llx",ionospp_bias_profile(s));if(s)JNI_TABLE(env)->ReleaseStringUTFChars(env, profile,s);return JNI_TABLE(env)->NewStringUTF(env, out);
}
IONOSPP_DRIVER_API void spp_debug_append_line(const char *line)
{
    FILE *fp;
    if (!line || !line[0]) return;
    pthread_mutex_lock(&g_spp_dump_mu);
    if (!g_spp_dump_path[0]) {
        pthread_mutex_unlock(&g_spp_dump_mu);
        return;
    }
    fp = fopen(g_spp_dump_path, "a");
    if (fp) {
        fputs(line, fp);
        fclose(fp);
    }
    pthread_mutex_unlock(&g_spp_dump_mu);
}

IONOSPP_DRIVER_API int spp_debug_dump_enabled(void)
{
    int enabled;
    pthread_mutex_lock(&g_spp_dump_mu);
    enabled = g_spp_dump_path[0] != '\0';
    pthread_mutex_unlock(&g_spp_dump_mu);
    return enabled;
}

#define LOG_TAG "IonoSpp"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)
#ifndef SQR
#define SQR(x) ((x) * (x))
#endif

// Message output redirected to Android Log.
int showmsg(char *format, ...)
{
    va_list arg;
    char buffer[1024];
    va_start(arg, format);
    vsnprintf(buffer, sizeof(buffer), format, arg);
    va_end(arg);
    LOGI("%s", buffer);
    return 0;
}

void settspan(gtime_t ts, gtime_t te) {}
void settime(gtime_t time) {}

// Read the configuration file.
static int read_iono_config(const char *config_file, int *ionoopt, char *cnav_path)
{
    FILE *fp;
    char line[MAXSTRPATH];
    char *p, *key, *value;
    int found_iono = 0;
    int found_cnav = 0;

    if (!config_file || !ionoopt) {
        return 0;
    }

    if ((fp = fopen(config_file, "r")) == NULL) {
        return 0;
    }

    while (fgets(line, sizeof(line), fp) != NULL) {
        p = line;
        while (*p == ' ' || *p == '\t') p++;
        if (*p == '#' || *p == '\n' || *p == '\r' || *p == '\0') {
            continue;
        }

        p = strchr(line, '=');
        if (p == NULL) {
            continue;
        }

        *p = '\0';
        key = line;
        value = p + 1;

        while (*key == ' ' || *key == '\t') key++;
        p = key + strlen(key) - 1;
        while (p > key && (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r')) {
            *p = '\0';
            p--;
        }

        while (*value == ' ' || *value == '\t') value++;
        p = value + strlen(value) - 1;
        while (p > value && (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r')) {
            *p = '\0';
            p--;
        }

        if (strcmp(key, "iono_model") == 0) {
            int model_num = atoi(value);
            switch (model_num) {
                case 0:  *ionoopt = IONOOPT_OFF;     found_iono = 1; break;
                case 1:  *ionoopt = IONOOPT_KLOBUCHAR;    found_iono = 1; break;
                case 2:  *ionoopt = IONOOPT_IF12;    found_iono = 1; break;
                case 5:  *ionoopt = IONOOPT_TEC;     found_iono = 1; break;
                case 9:  *ionoopt = IONOOPT_BDGIM;   found_iono = 1; break;
                case 10: *ionoopt = IONOOPT_NEQUICK; found_iono = 1; break;
                case 11: *ionoopt = IONOOPT_NTCMG;  found_iono = 1; break;
                case 12: *ionoopt = IONOOPT_SBAS;   found_iono = 1; break;
                case 13: *ionoopt = IONOOPT_IFLC_AUTO; found_iono = 1; break;
                case 14: *ionoopt = IONOOPT_RT_GIM; found_iono = 1; break;
                case 15: *ionoopt = IONOOPT_BDS_B1I; found_iono = 1; break;
                default: break;
            }
        }
        else if (strcmp(key, "cnav_path") == 0 && cnav_path) {
            strncpy(cnav_path, value, MAXSTRPATH - 1);
            cnav_path[MAXSTRPATH - 1] = '\0';
            found_cnav = 1;
        }
    }

    fclose(fp);
    return found_iono;
}

#include "ionospp_post_support.h"

// Run the SPP calculation.
static void set_optional_int_field(JNIEnv *env, jobject obj, jclass cls, const char *name, jint value)
{
    jfieldID fid;
    if (!env || !obj || !cls || !name) return;
    fid = JNI_TABLE(env)->GetFieldID(env, cls, name, "I");
    if (JNI_TABLE(env)->ExceptionCheck(env)) {
        JNI_TABLE(env)->ExceptionClear(env);
        return;
    }
    if (fid) {
        JNI_TABLE(env)->SetIntField(env, obj, fid, value);
    }
}

static void set_optional_double_field(JNIEnv *env, jobject obj, jclass cls, const char *name, jdouble value)
{
    jfieldID fid;
    if (!env || !obj || !cls || !name) return;
    fid = JNI_TABLE(env)->GetFieldID(env, cls, name, "D");
    if (JNI_TABLE(env)->ExceptionCheck(env)) {
        JNI_TABLE(env)->ExceptionClear(env);
        return;
    }
    if (fid) {
        JNI_TABLE(env)->SetDoubleField(env, obj, fid, value);
    }
}

static void set_optional_int_array_field(JNIEnv *env, jobject obj, jclass cls,
                                         const char *name, const int *values, int count)
{
    jfieldID fid;
    jintArray array;
    if (!env || !obj || !cls || !name || !values || count < 0) return;
    fid = JNI_TABLE(env)->GetFieldID(env, cls, name, "[I");
    if (JNI_TABLE(env)->ExceptionCheck(env)) { JNI_TABLE(env)->ExceptionClear(env); return; }
    if (!fid || !(array = JNI_TABLE(env)->NewIntArray(env, count))) return;
    if (count > 0) JNI_TABLE(env)->SetIntArrayRegion(env, array, 0, count, (const jint *)values);
    JNI_TABLE(env)->SetObjectField(env, obj, fid, array);
    JNI_TABLE(env)->DeleteLocalRef(env, array);
}

static void set_optional_double_array_field(JNIEnv *env, jobject obj, jclass cls,
                                            const char *name, const double *values,
                                            int count)
{
    jfieldID fid;
    jdoubleArray array;
    if (!env || !obj || !cls || !name || !values || count < 0) return;
    fid = JNI_TABLE(env)->GetFieldID(env, cls, name, "[D");
    if (JNI_TABLE(env)->ExceptionCheck(env)) { JNI_TABLE(env)->ExceptionClear(env); return; }
    if (!fid || !(array = JNI_TABLE(env)->NewDoubleArray(env, count))) return;
    if (count > 0) JNI_TABLE(env)->SetDoubleArrayRegion(env, array, 0, count, values);
    JNI_TABLE(env)->SetObjectField(env, obj, fid, array);
    JNI_TABLE(env)->DeleteLocalRef(env, array);
}

static void set_optional_string_field(JNIEnv *env, jobject obj, jclass cls, const char *name, const char *value)
{
    jfieldID fid;
    jstring str;
    if (!env || !obj || !cls || !name) return;
    fid = JNI_TABLE(env)->GetFieldID(env, cls, name, "Ljava/lang/String;");
    if (JNI_TABLE(env)->ExceptionCheck(env)) {
        JNI_TABLE(env)->ExceptionClear(env);
        return;
    }
    if (!fid) return;
    str = JNI_TABLE(env)->NewStringUTF(env, value ? value : "");
    if (!str) return;
    JNI_TABLE(env)->SetObjectField(env, obj, fid, str);
    JNI_TABLE(env)->DeleteLocalRef(env, str);
}

static void set_result_velocity_java_fields(JNIEnv *env, jobject obj, jclass cls, const SppResult *result)
{
    if (!result) return;
    set_optional_double_field(env, obj, cls, "vx", result->vx);
    set_optional_double_field(env, obj, cls, "vy", result->vy);
    set_optional_double_field(env, obj, cls, "vz", result->vz);
    set_optional_double_field(env, obj, cls, "speed", result->speed);
    set_optional_double_field(env, obj, cls, "clockDrift", result->clock_drift);
    set_optional_double_field(env, obj, cls, "clockDriftMps", result->clock_drift_mps);
    set_optional_double_field(env, obj, cls, "dopplerWlsClockDriftMps",
                              result->doppler_wls_clock_drift_mps);
    set_optional_double_field(env, obj, cls, "dopplerRms", result->doppler_rms);
    set_optional_double_field(env, obj, cls, "dopplerMaxResidual", result->doppler_max);
    set_optional_int_field(env, obj, cls, "dopplerAvail", result->doppler_avail);
    set_optional_int_field(env, obj, cls, "dopplerUsed", result->doppler_used);
    set_optional_int_field(env, obj, cls, "dopplerMissing", result->doppler_missing);
    set_optional_int_field(env, obj, cls, "dopplerLsqFail", result->doppler_lsq_fail);
    set_optional_int_field(env, obj, cls, "dopplerStatus", result->doppler_status);
    set_optional_int_field(env, obj, cls, "dopplerRaw", result->doppler_raw);
    set_optional_int_field(env, obj, cls, "dopplerFileCapability",
                           result->doppler_file_capability);
    set_optional_double_field(env, obj, cls, "sppPositionVarianceX", result->spp_position_cov[0]);
    set_optional_double_field(env, obj, cls, "sppPositionVarianceY", result->spp_position_cov[1]);
    set_optional_double_field(env, obj, cls, "sppPositionVarianceZ", result->spp_position_cov[2]);
    set_optional_double_field(env, obj, cls, "sppPositionCovarianceXY", result->spp_position_cov[3]);
    set_optional_double_field(env, obj, cls, "sppPositionCovarianceYZ", result->spp_position_cov[4]);
    set_optional_double_field(env, obj, cls, "sppPositionCovarianceZX", result->spp_position_cov[5]);
    set_optional_double_field(env, obj, cls, "sppVelocityVarianceX", result->spp_velocity_cov[0]);
    set_optional_double_field(env, obj, cls, "sppVelocityVarianceY", result->spp_velocity_cov[1]);
    set_optional_double_field(env, obj, cls, "sppVelocityVarianceZ", result->spp_velocity_cov[2]);
    set_optional_double_field(env, obj, cls, "sppVelocityCovarianceXY", result->spp_velocity_cov[3]);
    set_optional_double_field(env, obj, cls, "sppVelocityCovarianceYZ", result->spp_velocity_cov[4]);
    set_optional_double_field(env, obj, cls, "sppVelocityCovarianceZX", result->spp_velocity_cov[5]);
    set_optional_double_field(env, obj, cls, "sppClockBiasVarianceM2",
                              result->spp_clock_bias_variance_m2);
    set_optional_double_field(env, obj, cls, "sppClockDriftVarianceM2ps2",
                              result->spp_clock_drift_variance_m2ps2);
    set_optional_double_field(env, obj, cls, "sppIsbGloM", result->spp_isb_m[0]);
    set_optional_double_field(env, obj, cls, "sppIsbGalM", result->spp_isb_m[1]);
    set_optional_double_field(env, obj, cls, "sppIsbBdsM", result->spp_isb_m[2]);
    set_optional_double_field(env, obj, cls, "sppIsbGloVarianceM2", result->spp_isb_variance_m2[0]);
    set_optional_double_field(env, obj, cls, "sppIsbGalVarianceM2", result->spp_isb_variance_m2[1]);
    set_optional_double_field(env, obj, cls, "sppIsbBdsVarianceM2", result->spp_isb_variance_m2[2]);

}

static void set_result_diag_java_fields(JNIEnv *env, jobject obj, jclass cls, const SppResult *result)
{
    if (!result) return;
    set_optional_int_field(env, obj, cls, "epochIndex", result->epoch_index);
    set_optional_int_field(env, obj, cls, "attempted", result->attempted);
    set_optional_int_field(env, obj, cls, "gpsWeek", result->gps_week);
    set_optional_double_field(env, obj, cls, "gpsTow", result->gps_tow);
    set_optional_int_field(env, obj, cls, "diagNobs", result->diag_nobs);
    set_optional_int_field(env, obj, cls, "diagNoEph", result->diag_no_eph);
    set_optional_int_field(env, obj, cls, "diagPrangeFail", result->diag_prange_fail);
    set_optional_int_field(env, obj, cls, "diagNoIflcPair", result->diag_no_iflc_pair);
    set_optional_int_field(env, obj, cls, "diagIonocorrFail", result->diag_ionocorr_fail);
    set_optional_int_field(env, obj, cls, "diagValsolFail", result->diag_valsol_fail);
    set_optional_int_field(env, obj, cls, "diagNv", result->diag_nv);
    set_optional_int_field(env, obj, cls, "diagNx", result->diag_nx);
    set_optional_int_field(env, obj, cls, "diagIter", result->diag_iter);
    set_optional_int_field(env, obj, cls, "diagStat", result->diag_stat);
    set_optional_int_field(env, obj, cls, "failureStage", result->failure_stage);
    set_optional_int_field(env, obj, cls, "failureCode", result->failure_code);
    set_optional_int_field(env, obj, cls, "integrityStatus", result->integrity_status);
    set_optional_int_field(env, obj, cls, "navSnapshotSequence",
                           result->nav_snapshot_sequence);
    set_optional_int_field(env, obj, cls, "navSourceMask", result->nav_source_mask);
    set_optional_int_field(env, obj, cls, "robustIterations", result->robust_iterations);
    set_optional_int_field(env, obj, cls, "robustDownweighted", result->robust_downweighted);
    set_optional_int_field(env, obj, cls, "robustExcluded", result->robust_excluded);
    set_optional_int_field(env, obj, cls, "worstSat", result->worst_sat);
    set_optional_double_field(env, obj, cls, "worstStandardizedResidual",
                              result->worst_standardized_residual);
    set_optional_double_field(env, obj, cls, "globalTestStatistic",
                              result->global_test_statistic);
    set_optional_double_field(env, obj, cls, "globalTestThreshold",
                              result->global_test_threshold);
    set_optional_string_field(env, obj, cls, "excludedSatellites",
                              result->excluded_satellites);
    set_optional_string_field(env, obj, cls, "usedSatellites", result->used_satellites);
    set_optional_string_field(env,obj,cls,"signalDiagnostics",result->signal_diagnostics?result->signal_diagnostics:"");
    set_optional_string_field(env,obj,cls,"solverDiagnostics",result->solver_diagnostics?result->solver_diagnostics:"");
    set_optional_string_field(env,obj,cls,"ionInputTrace",result->ion_input_trace);
    set_optional_string_field(env,obj,cls,"bdskDiagnostics",result->bdsk_diagnostics?result->bdsk_diagnostics:"");
    set_optional_int_field(env,obj,cls,"bdskQualityFlags",result->bdsk_quality_flags);
    set_optional_string_field(env,obj,cls,"gimTrace",result->gim_trace);
    set_optional_int_field(env,obj,cls,"degradationReasons",result->degradation_reasons);
    set_optional_int_field(env,obj,cls,"residualDof",result->residual_dof);
    set_optional_int_field(env,obj,cls,"healthUnknown",result->health_unknown);
    set_optional_int_field(env, obj, cls, "candidateGps", result->candidate_gps);
    set_optional_int_field(env, obj, cls, "candidateGlo", result->candidate_glo);
    set_optional_int_field(env, obj, cls, "candidateGal", result->candidate_gal);
    set_optional_int_field(env, obj, cls, "candidateBds", result->candidate_bds);
    set_optional_int_field(env, obj, cls, "candidateQzs", result->candidate_qzs);
    set_optional_int_field(env, obj, cls, "noIflcPairGps", result->no_iflc_pair_gps);
    set_optional_int_field(env, obj, cls, "noIflcPairGlo", result->no_iflc_pair_glo);
    set_optional_int_field(env, obj, cls, "noIflcPairGal", result->no_iflc_pair_gal);
    set_optional_int_field(env, obj, cls, "noIflcPairBds", result->no_iflc_pair_bds);
    set_optional_int_field(env, obj, cls, "noIflcPairQzs", result->no_iflc_pair_qzs);
    set_optional_int_field(env, obj, cls, "noEphGps", result->no_eph_gps);
    set_optional_int_field(env, obj, cls, "noEphGlo", result->no_eph_glo);
    set_optional_int_field(env, obj, cls, "noEphGal", result->no_eph_gal);
    set_optional_int_field(env, obj, cls, "noEphBds", result->no_eph_bds);
    set_optional_int_field(env, obj, cls, "noEphQzs", result->no_eph_qzs);
    set_optional_int_field(env, obj, cls, "bdsObs", result->bds_obs);
    set_optional_int_field(env, obj, cls, "bdsSlot0P", result->bds_slot0_p);
    set_optional_int_field(env, obj, cls, "bdsSlot1P", result->bds_slot1_p);
    set_optional_int_field(env, obj, cls, "bdsSlot2P", result->bds_slot2_p);
    set_optional_int_field(env, obj, cls, "bdsCodeC2", result->bds_code_c2);
    set_optional_int_field(env, obj, cls, "bdsCodeC6", result->bds_code_c6);
    set_optional_int_field(env, obj, cls, "bdsCodeC7", result->bds_code_c7);
    set_optional_int_field(env, obj, cls, "bdsPair26", result->bds_pair_26);
    set_optional_int_field(env, obj, cls, "bdsPair27", result->bds_pair_27);
    set_optional_int_field(env, obj, cls, "iflcPlanValid", result->iflc_plan_valid);
    set_optional_int_field(env, obj, cls, "iflcRejectNoPair", result->iflc_reject_no_pair);
    set_optional_int_field(env, obj, cls, "iflcRejectNoEph", result->iflc_reject_no_eph);
    set_optional_int_field(env, obj, cls, "iflcRejectClockRef", result->iflc_reject_clock_ref);
    set_optional_int_field(env, obj, cls, "iflcRejectMissingBias", result->iflc_reject_missing_bias);
    set_optional_int_field(env, obj, cls, "iflcRejectSignalHealth", result->iflc_reject_signal_health);
    set_optional_int_field(env, obj, cls, "iflcRejectVariance", result->iflc_reject_variance);
    set_optional_int_field(env, obj, cls, "iflcPostDcbFallback", result->iflc_post_dcb_fallback);
    set_optional_int_field(env, obj, cls, "iflcQzsPlanValid", result->iflc_qzs_plan_valid);
    set_optional_int_field(env, obj, cls, "iflcQzsRejectNoPair", result->iflc_qzs_reject_no_pair);
    set_optional_int_field(env, obj, cls, "iflcQzsRejectNoEph", result->iflc_qzs_reject_no_eph);
    set_optional_int_field(env, obj, cls, "iflcQzsRejectClockRef", result->iflc_qzs_reject_clock_ref);
    set_optional_int_field(env, obj, cls, "iflcQzsRejectMissingBias", result->iflc_qzs_reject_missing_bias);
    set_optional_int_field(env, obj, cls, "iflcQzsRejectSignalHealth", result->iflc_qzs_reject_signal_health);
    set_optional_int_field(env, obj, cls, "iflcQzsRejectVariance", result->iflc_qzs_reject_variance);
    set_optional_int_field(env, obj, cls, "ifSfClassification", result->if_sf_classification);
    set_optional_int_field(env, obj, cls, "ifSfSuspect", result->if_sf_suspect);
    set_optional_int_field(env, obj, cls, "ifSeedRetry", result->if_seed_retry);
    set_optional_double_field(env, obj, cls, "ifSfDeltaM", result->if_sf_delta_m);
    set_optional_double_field(env, obj, cls, "ifSfHorizontalM", result->if_sf_horizontal_m);
    set_optional_double_field(env, obj, cls, "ifSfVerticalM", result->if_sf_vertical_m);
    set_optional_double_field(env, obj, cls, "ifSfDiagnosticLimitM", result->if_sf_diagnostic_limit_m);
    set_optional_int_field(env, obj, cls, "iflcGalFnav", result->iflc_gal_fnav);
    set_optional_int_field(env, obj, cls, "iflcGalInav", result->iflc_gal_inav);
    set_optional_int_field(env, obj, cls, "iflcBdsModern", result->iflc_bds_modern);
    set_optional_int_field(env, obj, cls, "iflcBdsLegacy", result->iflc_bds_legacy);
    set_optional_int_field(env, obj, cls, "iflcBdsB1cB2a", result->iflc_bds_b1c_b2a);
    set_optional_int_field(env, obj, cls, "iflcBdsB1iB2a", result->iflc_bds_b1i_b2a);
    set_optional_int_field(env, obj, cls, "iflcBdsB1iB3i", result->iflc_bds_b1i_b3i);
    set_optional_int_field(env, obj, cls, "iflcBdsB1iB2i", result->iflc_bds_b1i_b2i);
    set_optional_int_field(env, obj, cls, "iflcBdsLegacyFallback", result->iflc_bds_legacy_fallback);
    set_optional_int_field(env, obj, cls, "usedGps", result->used_gps);
    set_optional_int_field(env, obj, cls, "usedGlo", result->used_glo);
    set_optional_int_field(env, obj, cls, "usedGal", result->used_gal);
    set_optional_int_field(env, obj, cls, "usedBds", result->used_bds);
    set_optional_int_field(env, obj, cls, "usedQzs", result->used_qzs);
    set_optional_string_field(env, obj, cls, "diagMsg", result->diag_msg);
}

#include "ionospp_post_single.h"

#include "ionospp_realtime_solve.h"
#include "ionospp_realtime_batch.h"

static int jni_array_has_count(JNIEnv *env,jarray array,jint count,int required);
// JNI entry point for SPP from raw measurements, preserving alternate tracking codes.
JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_runSppFromRaw(JNIEnv *env, jclass clazz,
    jstring navFile, jint ionoModel, jstring cnavPath, jstring tecPath, jstring dcbPath,
    jlong timeNanos, jlong fullBiasNanos, jdouble biasNanos,
    jintArray constTypes, jintArray svids, jintArray freqIndex,
    jdoubleArray pseudorangeM, jdoubleArray carrierPhaseCyc, jfloatArray dopplerHz, jfloatArray cn0DbHz,
    jdouble snrMaskDbHz, jdouble elMaskDeg,
    jintArray codeIndicator, jint count,
    jobject resultObj)
{
    const char *nav_file = NULL;
    const char *cnav_path = NULL;
    const char *tec_path = NULL;
    const char *dcb_path = NULL;
    int *c_const_types = NULL;
    int *c_svids = NULL;
    int *c_freq_index = NULL;
    double *c_pseudorange = NULL;
    double *c_carrier = NULL;
    float *c_doppler = NULL;
    int *c_code_indicator = NULL;
    SppResult result = {0};
    int success = 0;
    jclass resultClass;
    jint *arr_const = NULL;
    jint *arr_svid = NULL;
    jint *arr_freq = NULL;
    jdouble *arr_pr = NULL;
    jdouble *arr_cp = NULL;
    jfloat *arr_dop = NULL;
    jfloat *arr_cn0 = NULL;
    jint *arr_code = NULL;

    if (count <= 0 || count>MAXRAWSIG || !resultObj ||
        !jni_array_has_count(env,(jarray)constTypes,count,1) ||
        !jni_array_has_count(env,(jarray)svids,count,1) ||
        !jni_array_has_count(env,(jarray)freqIndex,count,1) ||
        !jni_array_has_count(env,(jarray)codeIndicator,count,1) ||
        !jni_array_has_count(env,(jarray)pseudorangeM,count,1) ||
        !jni_array_has_count(env,(jarray)carrierPhaseCyc,count,0) ||
        !jni_array_has_count(env,(jarray)dopplerHz,count,0) ||
        !jni_array_has_count(env,(jarray)cn0DbHz,count,0)) {
        return 0;
    }

    if (navFile != NULL) {
        nav_file = JNI_TABLE(env)->GetStringUTFChars(env, navFile, NULL);
    }
    if (cnavPath != NULL) {
        cnav_path = JNI_TABLE(env)->GetStringUTFChars(env, cnavPath, NULL);
    }
    if (tecPath != NULL) {
        tec_path = JNI_TABLE(env)->GetStringUTFChars(env, tecPath, NULL);
    }
    if (dcbPath != NULL) {
        dcb_path = JNI_TABLE(env)->GetStringUTFChars(env, dcbPath, NULL);
    }

    arr_const = JNI_TABLE(env)->GetIntArrayElements(env, constTypes, NULL);
    arr_svid = JNI_TABLE(env)->GetIntArrayElements(env, svids, NULL);
    arr_freq = freqIndex != NULL ? JNI_TABLE(env)->GetIntArrayElements(env, freqIndex, NULL) : NULL;
    arr_pr = JNI_TABLE(env)->GetDoubleArrayElements(env, pseudorangeM, NULL);
    arr_cp = carrierPhaseCyc != NULL ? JNI_TABLE(env)->GetDoubleArrayElements(env, carrierPhaseCyc, NULL) : NULL;
    arr_dop = dopplerHz != NULL ? JNI_TABLE(env)->GetFloatArrayElements(env, dopplerHz, NULL) : NULL;
    arr_cn0 = cn0DbHz != NULL ? JNI_TABLE(env)->GetFloatArrayElements(env, cn0DbHz, NULL) : NULL;
    arr_code = codeIndicator != NULL ? JNI_TABLE(env)->GetIntArrayElements(env, codeIndicator, NULL) : NULL;

    if (!arr_const || !arr_svid || !arr_pr) {
        if (arr_const) JNI_TABLE(env)->ReleaseIntArrayElements(env, constTypes, arr_const, JNI_ABORT);
        if (arr_svid) JNI_TABLE(env)->ReleaseIntArrayElements(env, svids, arr_svid, JNI_ABORT);
        if (arr_freq) JNI_TABLE(env)->ReleaseIntArrayElements(env, freqIndex, arr_freq, JNI_ABORT);
        if (arr_pr) JNI_TABLE(env)->ReleaseDoubleArrayElements(env, pseudorangeM, arr_pr, JNI_ABORT);
        if (arr_cp) JNI_TABLE(env)->ReleaseDoubleArrayElements(env, carrierPhaseCyc, arr_cp, JNI_ABORT);
        if (arr_dop) JNI_TABLE(env)->ReleaseFloatArrayElements(env, dopplerHz, arr_dop, JNI_ABORT);
        if (arr_cn0) JNI_TABLE(env)->ReleaseFloatArrayElements(env, cn0DbHz, arr_cn0, JNI_ABORT);
        if (arr_code) JNI_TABLE(env)->ReleaseIntArrayElements(env, codeIndicator, arr_code, JNI_ABORT);
        if (nav_file) JNI_TABLE(env)->ReleaseStringUTFChars(env, navFile, nav_file);
        if (cnav_path) JNI_TABLE(env)->ReleaseStringUTFChars(env, cnavPath, cnav_path);
        if (tec_path) JNI_TABLE(env)->ReleaseStringUTFChars(env, tecPath, tec_path);
        if (dcb_path) JNI_TABLE(env)->ReleaseStringUTFChars(env, dcbPath, dcb_path);
        return 0;
    }

    /* Realtime work is already submitted on a dedicated solver thread. Wait
     * for the native core instead of reporting ordinary contention as SPP. */
    pthread_mutex_lock(&g_spp_engine_mu);
    init_global();
    success = run_spp_from_raw(nav_file, ionoModel, cnav_path, tec_path, dcb_path,
        (int64_t)timeNanos, (int64_t)fullBiasNanos, (double)biasNanos,
        arr_const, arr_svid, arr_freq, arr_pr, arr_cp, arr_dop, NULL, arr_cn0,
        NULL, NULL, NULL, NULL, 0, NULL,
        (double)snrMaskDbHz, (double)elMaskDeg,
        arr_code, count, &result);
    pthread_mutex_unlock(&g_spp_engine_mu);

    JNI_TABLE(env)->ReleaseIntArrayElements(env, constTypes, arr_const, JNI_ABORT);
    JNI_TABLE(env)->ReleaseIntArrayElements(env, svids, arr_svid, JNI_ABORT);
    if (arr_freq) JNI_TABLE(env)->ReleaseIntArrayElements(env, freqIndex, arr_freq, JNI_ABORT);
    JNI_TABLE(env)->ReleaseDoubleArrayElements(env, pseudorangeM, arr_pr, JNI_ABORT);
    if (arr_cp) JNI_TABLE(env)->ReleaseDoubleArrayElements(env, carrierPhaseCyc, arr_cp, JNI_ABORT);
    if (arr_dop) JNI_TABLE(env)->ReleaseFloatArrayElements(env, dopplerHz, arr_dop, JNI_ABORT);
    if (arr_cn0) JNI_TABLE(env)->ReleaseFloatArrayElements(env, cn0DbHz, arr_cn0, JNI_ABORT);
    if (arr_code) JNI_TABLE(env)->ReleaseIntArrayElements(env, codeIndicator, arr_code, JNI_ABORT);
    if (nav_file) JNI_TABLE(env)->ReleaseStringUTFChars(env, navFile, nav_file);
    if (cnav_path) JNI_TABLE(env)->ReleaseStringUTFChars(env, cnavPath, cnav_path);
    if (tec_path) JNI_TABLE(env)->ReleaseStringUTFChars(env, tecPath, tec_path);
    if (dcb_path) JNI_TABLE(env)->ReleaseStringUTFChars(env, dcbPath, dcb_path);

    resultClass = JNI_TABLE(env)->GetObjectClass(env, resultObj);
    if (success) {
        jfieldID fid;
        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "x", "D");
        JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result.x);
        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "y", "D");
        JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result.y);
        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "z", "D");
        JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result.z);
        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "lat", "D");
        JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result.lat);
        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "lon", "D");
        JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result.lon);
        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "height", "D");
        JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result.height);
        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "status", "I");
        JNI_TABLE(env)->SetIntField(env, resultObj, fid, result.status);
        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "nsat", "I");
        JNI_TABLE(env)->SetIntField(env, resultObj, fid, result.nsat);
        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "gdop", "D");
        JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result.gdop);
        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "pdop", "D");
        JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result.pdop);
        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "hdop", "D");
        JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result.hdop);
        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "vdop", "D");
        JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result.vdop);
        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "clockBias", "D");
        JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result.clock_bias);
        set_optional_string_field(env, resultObj, resultClass, "timeStr", result.time_str);
        set_optional_string_field(env, resultObj, resultClass, "modelName", result.model_name);
    } else {
        set_optional_string_field(env, resultObj, resultClass, "errorMsg", result.error_msg);
    }
    set_result_velocity_java_fields(env, resultObj, resultClass, &result);
    set_result_diag_java_fields(env, resultObj, resultClass, &result);
    free_result_extras(&result);
    JNI_TABLE(env)->DeleteLocalRef(env, resultClass);
    return success ? 1 : 0;
}

static jint write_raw_result_v2(JNIEnv *env, jobject resultObj,
                                int success, SppResult *result)
{
    jclass resultClass = JNI_TABLE(env)->GetObjectClass(env, resultObj);
    if (!resultClass) {free_result_extras(result);return 0;}
    if (success) {
        jfieldID fid;
#define SET_DBL_FIELD(name, value) do { \
        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, name, "D"); \
        if (fid) JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, value); \
    } while (0)
#define SET_INT_FIELD(name, value) do { \
        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, name, "I"); \
        if (fid) JNI_TABLE(env)->SetIntField(env, resultObj, fid, value); \
    } while (0)
        SET_DBL_FIELD("x", result->x);
        SET_DBL_FIELD("y", result->y);
        SET_DBL_FIELD("z", result->z);
        SET_DBL_FIELD("lat", result->lat);
        SET_DBL_FIELD("lon", result->lon);
        SET_DBL_FIELD("height", result->height);
        SET_INT_FIELD("status", result->status);
        SET_INT_FIELD("nsat", result->nsat);
        SET_DBL_FIELD("gdop", result->gdop);
        SET_DBL_FIELD("pdop", result->pdop);
        SET_DBL_FIELD("hdop", result->hdop);
        SET_DBL_FIELD("vdop", result->vdop);
        SET_DBL_FIELD("clockBias", result->clock_bias);
#undef SET_DBL_FIELD
#undef SET_INT_FIELD
        set_optional_string_field(env, resultObj, resultClass,
                                  "timeStr", result->time_str);
        set_optional_string_field(env, resultObj, resultClass,
                                  "modelName", result->model_name);
    }
    else {
        set_optional_string_field(env, resultObj, resultClass,
                                  "errorMsg", result->error_msg);
    }
    set_result_velocity_java_fields(env, resultObj, resultClass, result);
    set_result_diag_java_fields(env, resultObj, resultClass, result);
    free_result_extras(result);
    JNI_TABLE(env)->DeleteLocalRef(env, resultClass);
    return success ? 1 : 0;
}

static int jni_array_has_count(JNIEnv *env, jarray array, jint count,
                               int required)
{
    if (!array) return required ? 0 : 1;
    return JNI_TABLE(env)->GetArrayLength(env, array) >= count;
}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_runSppFromRawV2(
        JNIEnv *env, jclass clazz,
        jstring navFile, jint ionoModel, jstring cnavPath,
        jstring tecPath, jstring dcbPath,
        jlong timeNanos, jlong fullBiasNanos, jdouble biasNanos,
        jintArray constTypes, jintArray svids, jintArray freqIndex,
        jdoubleArray pseudorangeM, jdoubleArray carrierPhaseCyc,
        jfloatArray dopplerHz, jfloatArray pseudorangeRateUncertaintyMps,
        jfloatArray cn0DbHz,
        jfloatArray pseudorangeUncertaintyM,
        jdoubleArray satelliteIsbSeconds,
        jdoubleArray satelliteIsbUncertaintySeconds,
        jbooleanArray satelliteIsbValid,
        jint isbReferenceConstellation,
        jdouble initialX, jdouble initialY, jdouble initialZ,
        jdouble snrMaskDbHz, jdouble elMaskDeg,
        jintArray codeIndicator, jint count, jobject resultObj)
{
    const char *nav_file = NULL, *cnav_path = NULL;
    const char *tec_path = NULL, *dcb_path = NULL;
    jint *arr_const = NULL, *arr_svid = NULL, *arr_freq = NULL, *arr_code = NULL;
    jdouble *arr_pr = NULL, *arr_cp = NULL, *arr_isb = NULL, *arr_isb_std = NULL;
    jfloat *arr_dop = NULL, *arr_dop_std = NULL, *arr_cn0 = NULL, *arr_pr_std = NULL;
    jboolean *arr_isb_valid = NULL;
    SppResult result = {0};
    double initial_rr[3];
    int success = 0, locked = 0;
    (void)clazz;

    initial_rr[0] = (double)initialX;
    initial_rr[1] = (double)initialY;
    initial_rr[2] = (double)initialZ;

    if (!resultObj) return 0;
    if (count <= 0 || count > MAXRAWSIG ||
        !jni_array_has_count(env, (jarray)constTypes, count, 1) ||
        !jni_array_has_count(env, (jarray)svids, count, 1) ||
        !jni_array_has_count(env, (jarray)freqIndex, count, 1) ||
        !jni_array_has_count(env, (jarray)pseudorangeM, count, 1) ||
        !jni_array_has_count(env, (jarray)carrierPhaseCyc, count, 0) ||
        !jni_array_has_count(env, (jarray)dopplerHz, count, 0) ||
        !jni_array_has_count(env, (jarray)pseudorangeRateUncertaintyMps, count, 0) ||
        !jni_array_has_count(env, (jarray)cn0DbHz, count, 0) ||
        !jni_array_has_count(env, (jarray)pseudorangeUncertaintyM, count, 0) ||
        !jni_array_has_count(env, (jarray)satelliteIsbSeconds, count, 0) ||
        !jni_array_has_count(env, (jarray)satelliteIsbUncertaintySeconds, count, 0) ||
        !jni_array_has_count(env, (jarray)satelliteIsbValid, count, 0) ||
        !jni_array_has_count(env, (jarray)codeIndicator, count, 0) ||
        ((satelliteIsbSeconds == NULL) != (satelliteIsbValid == NULL)) ||
        (satelliteIsbSeconds != NULL && satelliteIsbUncertaintySeconds == NULL)) {
        strncpy(result.error_msg,
                "invalid raw signal count or JNI array length mismatch",
                sizeof(result.error_msg) - 1);
        return write_raw_result_v2(env, resultObj, 0, &result);
    }
    if (navFile) nav_file = JNI_TABLE(env)->GetStringUTFChars(env, navFile, NULL);
    if (cnavPath) cnav_path = JNI_TABLE(env)->GetStringUTFChars(env, cnavPath, NULL);
    if (tecPath) tec_path = JNI_TABLE(env)->GetStringUTFChars(env, tecPath, NULL);
    if (dcbPath) dcb_path = JNI_TABLE(env)->GetStringUTFChars(env, dcbPath, NULL);

    arr_const = JNI_TABLE(env)->GetIntArrayElements(env, constTypes, NULL);
    arr_svid = JNI_TABLE(env)->GetIntArrayElements(env, svids, NULL);
    if (freqIndex) arr_freq = JNI_TABLE(env)->GetIntArrayElements(env, freqIndex, NULL);
    arr_pr = JNI_TABLE(env)->GetDoubleArrayElements(env, pseudorangeM, NULL);
    if (carrierPhaseCyc) arr_cp = JNI_TABLE(env)->GetDoubleArrayElements(env, carrierPhaseCyc, NULL);
    if (dopplerHz) arr_dop = JNI_TABLE(env)->GetFloatArrayElements(env, dopplerHz, NULL);
    if (pseudorangeRateUncertaintyMps) {
        arr_dop_std = JNI_TABLE(env)->GetFloatArrayElements(env, pseudorangeRateUncertaintyMps, NULL);
    }
    if (cn0DbHz) arr_cn0 = JNI_TABLE(env)->GetFloatArrayElements(env, cn0DbHz, NULL);
    if (pseudorangeUncertaintyM) {
        arr_pr_std = JNI_TABLE(env)->GetFloatArrayElements(env, pseudorangeUncertaintyM, NULL);
    }
    if (satelliteIsbSeconds) {
        arr_isb = JNI_TABLE(env)->GetDoubleArrayElements(env, satelliteIsbSeconds, NULL);
    }
    if (satelliteIsbUncertaintySeconds) {
        arr_isb_std = JNI_TABLE(env)->GetDoubleArrayElements(env, satelliteIsbUncertaintySeconds, NULL);
    }
    if (satelliteIsbValid) {
        arr_isb_valid = JNI_TABLE(env)->GetBooleanArrayElements(env, satelliteIsbValid, NULL);
    }
    if (codeIndicator) arr_code = JNI_TABLE(env)->GetIntArrayElements(env, codeIndicator, NULL);

    if (arr_const && arr_svid && arr_pr) {
        pthread_mutex_lock(&g_spp_engine_mu);
        locked = 1;
        init_global();
        success = run_spp_from_raw(
                nav_file, ionoModel, cnav_path, tec_path, dcb_path,
                (int64_t)timeNanos, (int64_t)fullBiasNanos, (double)biasNanos,
                arr_const, arr_svid, arr_freq, arr_pr, arr_cp, arr_dop,
                arr_dop_std, arr_cn0,
                arr_pr_std, arr_isb, arr_isb_std,
                (const unsigned char *)arr_isb_valid,
                isbReferenceConstellation,
                initial_rr,
                (double)snrMaskDbHz, (double)elMaskDeg,
                arr_code, count, &result);
    }
    if (locked) pthread_mutex_unlock(&g_spp_engine_mu);

    if (arr_const) JNI_TABLE(env)->ReleaseIntArrayElements(env, constTypes, arr_const, JNI_ABORT);
    if (arr_svid) JNI_TABLE(env)->ReleaseIntArrayElements(env, svids, arr_svid, JNI_ABORT);
    if (arr_freq) JNI_TABLE(env)->ReleaseIntArrayElements(env, freqIndex, arr_freq, JNI_ABORT);
    if (arr_pr) JNI_TABLE(env)->ReleaseDoubleArrayElements(env, pseudorangeM, arr_pr, JNI_ABORT);
    if (arr_cp) JNI_TABLE(env)->ReleaseDoubleArrayElements(env, carrierPhaseCyc, arr_cp, JNI_ABORT);
    if (arr_dop) JNI_TABLE(env)->ReleaseFloatArrayElements(env, dopplerHz, arr_dop, JNI_ABORT);
    if (arr_dop_std) JNI_TABLE(env)->ReleaseFloatArrayElements(env, pseudorangeRateUncertaintyMps, arr_dop_std, JNI_ABORT);
    if (arr_cn0) JNI_TABLE(env)->ReleaseFloatArrayElements(env, cn0DbHz, arr_cn0, JNI_ABORT);
    if (arr_pr_std) {
        JNI_TABLE(env)->ReleaseFloatArrayElements(env, pseudorangeUncertaintyM, arr_pr_std, JNI_ABORT);
    }
    if (arr_isb) {
        JNI_TABLE(env)->ReleaseDoubleArrayElements(env, satelliteIsbSeconds, arr_isb, JNI_ABORT);
    }
    if (arr_isb_std) {
        JNI_TABLE(env)->ReleaseDoubleArrayElements(env, satelliteIsbUncertaintySeconds, arr_isb_std, JNI_ABORT);
    }
    if (arr_isb_valid) {
        JNI_TABLE(env)->ReleaseBooleanArrayElements(env, satelliteIsbValid, arr_isb_valid, JNI_ABORT);
    }
    if (arr_code) JNI_TABLE(env)->ReleaseIntArrayElements(env, codeIndicator, arr_code, JNI_ABORT);
    if (nav_file) JNI_TABLE(env)->ReleaseStringUTFChars(env, navFile, nav_file);
    if (cnav_path) JNI_TABLE(env)->ReleaseStringUTFChars(env, cnavPath, cnav_path);
    if (tec_path) JNI_TABLE(env)->ReleaseStringUTFChars(env, tecPath, tec_path);
    if (dcb_path) JNI_TABLE(env)->ReleaseStringUTFChars(env, dcbPath, dcb_path);

    return write_raw_result_v2(env, resultObj, success, &result);
}

typedef struct {
    JNIEnv *env;
    jobjectArray results;
} realtime_jni_results;

static void write_realtime_batch_result(void *context, int index, int success, SppResult *result)
{
    realtime_jni_results *destination = (realtime_jni_results *)context;
    JNIEnv *env = destination->env;
    jobject row = JNI_TABLE(env)->GetObjectArrayElement(env, destination->results, index);
    if (row) {
        write_raw_result_v2(env, row, success, result);
        JNI_TABLE(env)->DeleteLocalRef(env, row);
    }
}

static jint write_realtime_batch_error(JNIEnv *env, jobjectArray results,
                                       jintArray model_statuses,
                                       jlongArray model_elapsed,
                                       const char *message)
{
    SppResult *result = NULL;
    jsize i, count;
    if (!results || !model_statuses || !model_elapsed) return 0;
    result = (SppResult *)calloc(1, sizeof(*result));
    if (!result) return 0;
    count = JNI_TABLE(env)->GetArrayLength(env, results);
    if (JNI_TABLE(env)->GetArrayLength(env, model_statuses) < count)
        count = JNI_TABLE(env)->GetArrayLength(env, model_statuses);
    if (JNI_TABLE(env)->GetArrayLength(env, model_elapsed) < count)
        count = JNI_TABLE(env)->GetArrayLength(env, model_elapsed);
    for (i = 0; i < count; i++) {
        jint status = REALTIME_MODEL_INPUT_UNAVAILABLE;
        jlong elapsed = 0;
        jobject result_obj = JNI_TABLE(env)->GetObjectArrayElement(env, results, i);
        memset(result, 0, sizeof(*result));
        strncpy(result->error_msg, message, sizeof(result->error_msg) - 1);
        if (result_obj) {
            write_raw_result_v2(env, result_obj, 0, result);
            JNI_TABLE(env)->DeleteLocalRef(env, result_obj);
        }
        JNI_TABLE(env)->SetIntArrayRegion(env, model_statuses, i, 1, &status);
        JNI_TABLE(env)->SetLongArrayRegion(env, model_elapsed, i, 1, &elapsed);
    }
    free(result);
    return 0;
}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_runRealtimeSppBatchV3(
        JNIEnv *env, jclass clazz,
        jstring navFile, jintArray modelIds, jstring cnavPath,
        jstring tecPath, jstring dcbPath,
        jlong timeNanos, jlong fullBiasNanos, jdouble biasNanos,
        jintArray constTypes, jintArray svids, jintArray freqIndex,
        jdoubleArray pseudorangeM, jdoubleArray carrierPhaseCyc,
        jfloatArray dopplerHz, jfloatArray pseudorangeRateUncertaintyMps,
        jfloatArray cn0DbHz,
        jfloatArray pseudorangeUncertaintyM,
        jdoubleArray satelliteIsbSeconds,
        jdoubleArray satelliteIsbUncertaintySeconds,
        jbooleanArray satelliteIsbValid,
        jint isbReferenceConstellation,
        jboolean strictComparison,
        jdouble initialX, jdouble initialY, jdouble initialZ,
        jdouble snrMaskDbHz, jdouble elMaskDeg,
        jintArray codeIndicator, jint count,
        jobjectArray results, jintArray modelStatuses,
        jlongArray modelElapsedMs)
{
    const char *nav_file = NULL, *cnav_path = NULL;
    const char *tec_path = NULL, *dcb_path = NULL;
    jint *arr_models = NULL, *arr_const = NULL, *arr_svid = NULL;
    jint *arr_freq = NULL, *arr_code = NULL;
    jdouble *arr_pr = NULL, *arr_cp = NULL, *arr_isb = NULL, *arr_isb_std = NULL;
    jfloat *arr_dop = NULL, *arr_dop_std = NULL, *arr_cn0 = NULL, *arr_pr_std = NULL;
    jboolean *arr_isb_valid = NULL;
    jint statuses[REALTIME_BATCH_MAX_MODELS] = {0};
    jlong elapsed[REALTIME_BATCH_MAX_MODELS] = {0};
    long long native_elapsed[REALTIME_BATCH_MAX_MODELS] = {0};
    jsize model_count;
    int i, processed = 0;
    ionospp_realtime_batch_input batch;
    realtime_jni_results destination = {env, results};
    (void)clazz;

    if (!modelIds || !results || !modelStatuses || !modelElapsedMs) return 0;
    if (!constTypes || !svids || !freqIndex || !pseudorangeM ||
        count <= 0 || count > MAXRAWSIG) {
        return write_realtime_batch_error(env, results, modelStatuses,
                modelElapsedMs, "invalid raw signal count or null arrays");
    }
    model_count = JNI_TABLE(env)->GetArrayLength(env, modelIds);
    if (model_count <= 0 || model_count > REALTIME_BATCH_MAX_MODELS ||
        JNI_TABLE(env)->GetArrayLength(env, results) < model_count ||
        JNI_TABLE(env)->GetArrayLength(env, modelStatuses) < model_count ||
        JNI_TABLE(env)->GetArrayLength(env, modelElapsedMs) < model_count ||
        !jni_array_has_count(env, (jarray)constTypes, count, 1) ||
        !jni_array_has_count(env, (jarray)svids, count, 1) ||
        !jni_array_has_count(env, (jarray)freqIndex, count, 1) ||
        !jni_array_has_count(env, (jarray)pseudorangeM, count, 1) ||
        !jni_array_has_count(env, (jarray)carrierPhaseCyc, count, 0) ||
        !jni_array_has_count(env, (jarray)dopplerHz, count, 0) ||
        !jni_array_has_count(env, (jarray)pseudorangeRateUncertaintyMps, count, 0) ||
        !jni_array_has_count(env, (jarray)cn0DbHz, count, 0) ||
        !jni_array_has_count(env, (jarray)pseudorangeUncertaintyM, count, 0) ||
        !jni_array_has_count(env, (jarray)satelliteIsbSeconds, count, 0) ||
        !jni_array_has_count(env, (jarray)satelliteIsbUncertaintySeconds, count, 0) ||
        !jni_array_has_count(env, (jarray)satelliteIsbValid, count, 0) ||
        !jni_array_has_count(env, (jarray)codeIndicator, count, 0) ||
        ((satelliteIsbSeconds == NULL) != (satelliteIsbValid == NULL)) ||
        (satelliteIsbSeconds != NULL && satelliteIsbUncertaintySeconds == NULL)) {
        return write_realtime_batch_error(env, results, modelStatuses,
                modelElapsedMs, "JNI raw signal array length mismatch");
    }

    if (navFile) nav_file = JNI_TABLE(env)->GetStringUTFChars(env, navFile, NULL);
    if (cnavPath) cnav_path = JNI_TABLE(env)->GetStringUTFChars(env, cnavPath, NULL);
    if (tecPath) tec_path = JNI_TABLE(env)->GetStringUTFChars(env, tecPath, NULL);
    if (dcbPath) dcb_path = JNI_TABLE(env)->GetStringUTFChars(env, dcbPath, NULL);
    arr_models = JNI_TABLE(env)->GetIntArrayElements(env, modelIds, NULL);
    arr_const = JNI_TABLE(env)->GetIntArrayElements(env, constTypes, NULL);
    arr_svid = JNI_TABLE(env)->GetIntArrayElements(env, svids, NULL);
    arr_freq = JNI_TABLE(env)->GetIntArrayElements(env, freqIndex, NULL);
    arr_pr = JNI_TABLE(env)->GetDoubleArrayElements(env, pseudorangeM, NULL);
    if (carrierPhaseCyc) arr_cp = JNI_TABLE(env)->GetDoubleArrayElements(env, carrierPhaseCyc, NULL);
    if (dopplerHz) arr_dop = JNI_TABLE(env)->GetFloatArrayElements(env, dopplerHz, NULL);
    if (pseudorangeRateUncertaintyMps) {
        arr_dop_std = JNI_TABLE(env)->GetFloatArrayElements(env, pseudorangeRateUncertaintyMps, NULL);
    }
    if (cn0DbHz) arr_cn0 = JNI_TABLE(env)->GetFloatArrayElements(env, cn0DbHz, NULL);
    if (pseudorangeUncertaintyM) arr_pr_std = JNI_TABLE(env)->GetFloatArrayElements(env, pseudorangeUncertaintyM, NULL);
    if (satelliteIsbSeconds) arr_isb = JNI_TABLE(env)->GetDoubleArrayElements(env, satelliteIsbSeconds, NULL);
    if (satelliteIsbUncertaintySeconds) {
        arr_isb_std = JNI_TABLE(env)->GetDoubleArrayElements(env, satelliteIsbUncertaintySeconds, NULL);
    }
    if (satelliteIsbValid) arr_isb_valid = JNI_TABLE(env)->GetBooleanArrayElements(env, satelliteIsbValid, NULL);
    if (codeIndicator) arr_code = JNI_TABLE(env)->GetIntArrayElements(env, codeIndicator, NULL);

    if (!arr_models || !arr_const || !arr_svid || !arr_freq || !arr_pr) goto release;
    batch = (ionospp_realtime_batch_input){
        .nav_file = nav_file, .cnav_path = cnav_path, .tec_path = tec_path, .dcb_path = dcb_path,
        .time_ns = timeNanos, .full_bias_ns = fullBiasNanos, .bias_ns = biasNanos,
        .models = arr_models, .systems = arr_const, .svids = arr_svid,
        .frequencies = arr_freq, .codes = arr_code,
        .range = arr_pr, .phase = arr_cp, .isb = arr_isb, .isb_std = arr_isb_std,
        .doppler = arr_dop, .doppler_std = arr_dop_std, .cn0 = arr_cn0, .range_std = arr_pr_std,
        .isb_valid = (const unsigned char *)arr_isb_valid, .isb_system = isbReferenceConstellation,
        .strict = strictComparison, .model_count = model_count, .signal_count = count,
        .seed = {initialX, initialY, initialZ}, .snr = snrMaskDbHz, .elevation = elMaskDeg
    };
    pthread_mutex_lock(&g_spp_engine_mu);
    processed = ionospp_realtime_batch_execute(&batch, statuses, native_elapsed,
                                               write_realtime_batch_result, &destination);
    pthread_mutex_unlock(&g_spp_engine_mu);
    if (processed > 0) {
        for (i = 0; i < model_count; ++i) elapsed[i] = (jlong)native_elapsed[i];
        JNI_TABLE(env)->SetIntArrayRegion(env, modelStatuses, 0, model_count, statuses);
        JNI_TABLE(env)->SetLongArrayRegion(env, modelElapsedMs, 0, model_count, elapsed);
    }

release:
    if (arr_models) JNI_TABLE(env)->ReleaseIntArrayElements(env, modelIds, arr_models, JNI_ABORT);
    if (arr_const) JNI_TABLE(env)->ReleaseIntArrayElements(env, constTypes, arr_const, JNI_ABORT);
    if (arr_svid) JNI_TABLE(env)->ReleaseIntArrayElements(env, svids, arr_svid, JNI_ABORT);
    if (arr_freq) JNI_TABLE(env)->ReleaseIntArrayElements(env, freqIndex, arr_freq, JNI_ABORT);
    if (arr_pr) JNI_TABLE(env)->ReleaseDoubleArrayElements(env, pseudorangeM, arr_pr, JNI_ABORT);
    if (arr_cp) JNI_TABLE(env)->ReleaseDoubleArrayElements(env, carrierPhaseCyc, arr_cp, JNI_ABORT);
    if (arr_dop) JNI_TABLE(env)->ReleaseFloatArrayElements(env, dopplerHz, arr_dop, JNI_ABORT);
    if (arr_dop_std) JNI_TABLE(env)->ReleaseFloatArrayElements(env, pseudorangeRateUncertaintyMps, arr_dop_std, JNI_ABORT);
    if (arr_cn0) JNI_TABLE(env)->ReleaseFloatArrayElements(env, cn0DbHz, arr_cn0, JNI_ABORT);
    if (arr_pr_std) JNI_TABLE(env)->ReleaseFloatArrayElements(env, pseudorangeUncertaintyM, arr_pr_std, JNI_ABORT);
    if (arr_isb) JNI_TABLE(env)->ReleaseDoubleArrayElements(env, satelliteIsbSeconds, arr_isb, JNI_ABORT);
    if (arr_isb_std) JNI_TABLE(env)->ReleaseDoubleArrayElements(env, satelliteIsbUncertaintySeconds, arr_isb_std, JNI_ABORT);
    if (arr_isb_valid) JNI_TABLE(env)->ReleaseBooleanArrayElements(env, satelliteIsbValid, arr_isb_valid, JNI_ABORT);
    if (arr_code) JNI_TABLE(env)->ReleaseIntArrayElements(env, codeIndicator, arr_code, JNI_ABORT);
    if (nav_file) JNI_TABLE(env)->ReleaseStringUTFChars(env, navFile, nav_file);
    if (cnav_path) JNI_TABLE(env)->ReleaseStringUTFChars(env, cnavPath, cnav_path);
    if (tec_path) JNI_TABLE(env)->ReleaseStringUTFChars(env, tecPath, tec_path);
    if (dcb_path) JNI_TABLE(env)->ReleaseStringUTFChars(env, dcbPath, dcb_path);
    return processed > 0 ? 1 : 0;
}

// JNI entry point for an SPP calculation.
JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_runSpp(JNIEnv *env, jclass clazz,
                                            jstring obsFile, jstring navFile,
                                            jint ionoModel, jstring cnavPath,
                                            jstring tecPath,
                                            jstring sbasPath,
                                            jstring dcbPath,
                                            jint externalDcbMode,
                                            jdouble elMaskDeg,
                                            jobject resultObj)
{
    const char *obs_file = JNI_TABLE(env)->GetStringUTFChars(env, obsFile, NULL);
    const char *nav_file = NULL;
    const char *cnav_path = NULL;
    const char *tec_path = NULL;
    const char *sbas_path = NULL;
    const char *dcb_path = NULL;

    if (navFile != NULL) {
        nav_file = JNI_TABLE(env)->GetStringUTFChars(env, navFile, NULL);
    }
    if (cnavPath != NULL) {
        cnav_path = JNI_TABLE(env)->GetStringUTFChars(env, cnavPath, NULL);
    }
    if (tecPath != NULL) {
        tec_path = JNI_TABLE(env)->GetStringUTFChars(env, tecPath, NULL);
    }
    if (sbasPath != NULL) {
        sbas_path = JNI_TABLE(env)->GetStringUTFChars(env, sbasPath, NULL);
    }
    if (dcbPath != NULL) {
        dcb_path = JNI_TABLE(env)->GetStringUTFChars(env, dcbPath, NULL);
    }

    pthread_mutex_lock(&g_spp_engine_mu);
    ionospp_iflc_reset_selector_domain(IONOSPP_SPP_DOMAIN_POSTPROCESSED);
    g_batch_cancel_requested = 0;

    // Initialize global variables.
    init_global();

    // Run the calculation.
    SppResult result = {0};
    int success = run_spp_calculation(obs_file, nav_file, ionoModel, cnav_path, tec_path,
                                      sbas_path, dcb_path, (int)externalDcbMode,
                                      (double)elMaskDeg,
                                      &result);

    // Copy the result into the Java object.
    jclass resultClass = JNI_TABLE(env)->GetObjectClass(env, resultObj);

    if (success) {
        jfieldID fid;

        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "x", "D");
        JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result.x);

        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "y", "D");
        JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result.y);

        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "z", "D");
        JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result.z);

        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "lat", "D");
        JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result.lat);

        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "lon", "D");
        JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result.lon);

        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "height", "D");
        JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result.height);

        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "status", "I");
        JNI_TABLE(env)->SetIntField(env, resultObj, fid, result.status);

        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "nsat", "I");
        JNI_TABLE(env)->SetIntField(env, resultObj, fid, result.nsat);

        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "gdop", "D");
        JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result.gdop);

        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "pdop", "D");
        JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result.pdop);

        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "hdop", "D");
        JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result.hdop);

        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "vdop", "D");
        JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result.vdop);

        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "clockBias", "D");
        JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result.clock_bias);

        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "timeStr", "Ljava/lang/String;");
        jstring timeStr = JNI_TABLE(env)->NewStringUTF(env, result.time_str);
        JNI_TABLE(env)->SetObjectField(env, resultObj, fid, timeStr);
        JNI_TABLE(env)->DeleteLocalRef(env, timeStr);

        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "modelName", "Ljava/lang/String;");
        jstring modelName = JNI_TABLE(env)->NewStringUTF(env, result.model_name);
        JNI_TABLE(env)->SetObjectField(env, resultObj, fid, modelName);
        JNI_TABLE(env)->DeleteLocalRef(env, modelName);
    } else {
        jfieldID fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "errorMsg", "Ljava/lang/String;");
        jstring errorMsg = JNI_TABLE(env)->NewStringUTF(env, result.error_msg);
        JNI_TABLE(env)->SetObjectField(env, resultObj, fid, errorMsg);
        JNI_TABLE(env)->DeleteLocalRef(env, errorMsg);

        fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "modelName", "Ljava/lang/String;");
        jstring modelName = JNI_TABLE(env)->NewStringUTF(env, result.model_name);
        JNI_TABLE(env)->SetObjectField(env, resultObj, fid, modelName);
        JNI_TABLE(env)->DeleteLocalRef(env, modelName);
    }

    // Release strings.
    JNI_TABLE(env)->ReleaseStringUTFChars(env, obsFile, obs_file);
    if (nav_file) JNI_TABLE(env)->ReleaseStringUTFChars(env, navFile, nav_file);
    if (cnav_path) JNI_TABLE(env)->ReleaseStringUTFChars(env, cnavPath, cnav_path);
    set_result_velocity_java_fields(env, resultObj, resultClass, &result);
    set_result_diag_java_fields(env, resultObj, resultClass, &result);
    free_result_extras(&result);
    if (tec_path) JNI_TABLE(env)->ReleaseStringUTFChars(env, tecPath, tec_path);
    if (sbas_path) JNI_TABLE(env)->ReleaseStringUTFChars(env, sbasPath, sbas_path);
    if (dcb_path) JNI_TABLE(env)->ReleaseStringUTFChars(env, dcbPath, dcb_path);
    pthread_mutex_unlock(&g_spp_engine_mu);
    JNI_TABLE(env)->DeleteLocalRef(env, resultClass);

    return success ? 1 : 0;
}

// Batch calculation for every epoch and model.
// Progress-update helper.
static void update_progress(JNIEnv *env, int current_epoch, int total_epochs, int current_model, int total_models) {
    if (env == NULL) return;

    jclass chartClass = JNI_TABLE(env)->FindClass(env, "com/ionores/spp/ChartActivity");
    if (chartClass == NULL) {
        if (JNI_TABLE(env)->ExceptionCheck(env)) JNI_TABLE(env)->ExceptionClear(env);
        return; // The class is unavailable, possibly because the Activity has not started.
    }

    jmethodID updateMethod = JNI_TABLE(env)->GetStaticMethodID(env, chartClass, "updateProgress", "(IIII)V");
    if (updateMethod == NULL) {
        JNI_TABLE(env)->ExceptionClear(env);
        JNI_TABLE(env)->DeleteLocalRef(env, chartClass);
        return; // The method was not found.
    }

    JNI_TABLE(env)->CallStaticVoidMethod(env, chartClass, updateMethod, 
                                 (jint)current_epoch, (jint)total_epochs,
                                 (jint)current_model, (jint)total_models);

    if (JNI_TABLE(env)->ExceptionCheck(env)) {
        JNI_TABLE(env)->ExceptionClear(env);
    }
    JNI_TABLE(env)->DeleteLocalRef(env, chartClass);
}

#include "ionospp_post_batch.h"

static void post_jni_progress(void *context, int epoch, int epochs, int model, int models)
{
    update_progress((JNIEnv *)context, epoch, epochs, model, models);
}

static void post_jni_argument_error(void *context, const char *message)
{
    JNIEnv *env = (JNIEnv *)context;
    jclass cls = JNI_TABLE(env)->FindClass(env, "java/lang/IllegalArgumentException");
    if (cls) JNI_TABLE(env)->ThrowNew(env, cls, message);
}

static int post_jni_save_input_hash(void *context, const char *prepared_obs,
                                    const char *roti_directory)
{
#if defined(IONOSPP_ANDROID_CPP_SOLVER)
    auto env = static_cast<JNIEnv *>(context);
    std::string digest;
    if (ionospp::sha256_file(prepared_obs, digest)) {
        const std::string path = std::string(roti_directory) + "/roti_prepared_input.sha256";
        if (FILE *output = fopen(path.c_str(), "wb")) {
            const bool written = fprintf(output, "%s\n", digest.c_str()) == 65;
            const bool closed = fclose(output) == 0;
            if (written && closed) return 1;
        }
    }
    if (const auto type = env->FindClass("java/io/IOException"))
        env->ThrowNew(type, "Cannot preserve the prepared ROTI observation hash");
    return 0;
#else
    JNIEnv *env = (JNIEnv *)context;
    jclass manifest = JNI_TABLE(env)->FindClass(env, "com/ionores/spp/RotiBatchRunner");
    jmethodID hash = manifest ? JNI_TABLE(env)->GetStaticMethodID(env, manifest,
            "savePreparedInputHash", "(Ljava/lang/String;Ljava/lang/String;)V") : NULL;
    if (!hash) return 0;
    jstring input_path = JNI_TABLE(env)->NewStringUTF(env, prepared_obs);
    jstring output_path = JNI_TABLE(env)->NewStringUTF(env, roti_directory);
    if (input_path && output_path)
        JNI_TABLE(env)->CallStaticVoidMethod(env, manifest, hash, input_path, output_path);
    if (input_path) JNI_TABLE(env)->DeleteLocalRef(env, input_path);
    if (output_path) JNI_TABLE(env)->DeleteLocalRef(env, output_path);
    JNI_TABLE(env)->DeleteLocalRef(env, manifest);
    return !JNI_TABLE(env)->ExceptionCheck(env);
#endif
}

// Return one result array per model.
static int run_spp_batch_calculation(JNIEnv *env, const char *obs_file, const char *nav_file,
                                     const char *cnav_path, const char *tec_file,
                                     const char *sbas_file, const char *dcb_file,
                                     int external_dcb_mode, double elmask_deg,
                                     int model_mask, int navsys_mask,
                                     int output_mask,
                                     int roti_mode, int roti_qc, int roti_weight, int roti_monitor, const char *roti_directory,
                                     const char *roti_precise_configuration,
                                     SppResult ***results, int *num_epochs, int *num_models,
                                     const ionospp_dcb_audit_t *dcb_audit)
{
    ionospp_post_hooks_t hooks = {env, post_jni_progress, post_jni_argument_error,
                                  post_jni_save_input_hash, dcb_audit, nullptr, true};
    return ionospp_run_post_batch(env ? &hooks : NULL, obs_file, nav_file, cnav_path,
        tec_file, sbas_file, dcb_file, external_dcb_mode, elmask_deg, model_mask,
        navsys_mask, output_mask, roti_mode, roti_qc, roti_weight, roti_monitor,
        roti_directory, roti_precise_configuration, results, num_epochs, num_models);
}

// JNI entry point for batch calculation of all epochs and models.
static jint run_spp_batch_jni(JNIEnv *env, jclass clazz,
                                                 jstring obsFile, jstring navFile,
                                                  jstring cnavPath, jstring tecFile,
                                                  jstring sbasFile, jstring dcbFile,
                                                  jint externalDcbMode,
                                                  jdouble elMaskDeg, jint modelMask,
                                                  jint navSysMask,
                                                  jint outputMask,
                                                  jobjectArray resultArrays,
                                                  int roti_mode, int roti_qc, int roti_weight, int roti_monitor,
                                                  const char *roti_directory,const char *roti_precise_configuration,
                                                  const ionospp_dcb_audit_t *dcb_audit)
{
    if (!ionospp_roti_weight_supported(roti_weight) || !ionospp_roti_monitor_supported(roti_monitor) ||
        roti_mode<ROTI_OFF || roti_mode>ROTI_AUGMENT || roti_mode==ROTI_GATE_ONLY ||
        (roti_mode!=ROTI_OFF &&
         (modelMask!=(1<<2)||outputMask!=BATCH_OUTPUT_SPP||navSysMask!=SYS_GPS||
          !isfinite(elMaskDeg)||fabs(elMaskDeg-15)>1e-9||!roti_directory||!roti_directory[0]||
          !ionospp_roti_qc_supported(roti_qc))) ||
        (roti_mode!=ROTI_OFF && roti_weight==ROTI_WEIGHT_NONE && roti_mode!=ROTI_MONITOR) ||
        (ionospp_roti_is_weighting_profile(roti_weight) && roti_monitor!=ROTI_MONITOR_DELTA_TEC_5S_300S)) {
        jclass error=JNI_TABLE(env)->FindClass(env, "java/lang/IllegalArgumentException");
        if(error)JNI_TABLE(env)->ThrowNew(env, error,"Unsupported ROTI profile; ROTI requires GPS IF12 SPP,15deg,matching QC/monitor/configuration");
        return 0;
    }
    if (resultArrays == NULL) {
        LOGE("resultArrays is NULL");
        return 0;
    }

    if(!obsFile) {
        jclass cls=JNI_TABLE(env)->FindClass(env, "java/lang/IllegalArgumentException");
        if(cls)JNI_TABLE(env)->ThrowNew(env, cls,"Missing observation file");return 0;
    }

    const char *obs_file = JNI_TABLE(env)->GetStringUTFChars(env, obsFile, NULL);
    const char *nav_file = NULL;
    const char *cnav_path = NULL;
    const char *tec_file = NULL;
    const char *sbas_file = NULL;
    const char *dcb_file = NULL;

    if (navFile != NULL) {
        nav_file = JNI_TABLE(env)->GetStringUTFChars(env, navFile, NULL);
    }
    if (cnavPath != NULL) {
        cnav_path = JNI_TABLE(env)->GetStringUTFChars(env, cnavPath, NULL);
    }
    if (tecFile != NULL) {
        tec_file = JNI_TABLE(env)->GetStringUTFChars(env, tecFile, NULL);
    }
    if (sbasFile != NULL) {
        sbas_file = JNI_TABLE(env)->GetStringUTFChars(env, sbasFile, NULL);
    }
    if (dcbFile != NULL) {
        dcb_file = JNI_TABLE(env)->GetStringUTFChars(env, dcbFile, NULL);
    }

    pthread_mutex_lock(&g_spp_engine_mu);
    ionospp_iflc_reset_selector_domain(IONOSPP_SPP_DOMAIN_POSTPROCESSED);
    g_batch_cancel_requested = 0;

    // Initialize global variables.
    init_global();

    // Run the batch calculation.
    SppResult **results = NULL;
    int num_epochs = 0;
    int num_models = 0;
    int success = run_spp_batch_calculation(env, obs_file, nav_file, cnav_path, 
                                           tec_file, sbas_file, dcb_file,
                                           (int)externalDcbMode, (double)elMaskDeg,
                                           (int)modelMask, (int)navSysMask, (int)outputMask,
                                           roti_mode, roti_qc, roti_weight, roti_monitor, roti_directory,
                                           roti_precise_configuration,
                                           &results, &num_epochs, &num_models, dcb_audit);

    if (success && results) {
    // Resolve the SppResult class.
        jclass resultClass = JNI_TABLE(env)->FindClass(env, "com/ionores/spp/SppResult");
        if (resultClass == NULL) {
            LOGE("Failed to find SppResult class");
            free_result_rows(results,num_models,num_epochs);
            JNI_TABLE(env)->ReleaseStringUTFChars(env, obsFile, obs_file);
            if (nav_file) JNI_TABLE(env)->ReleaseStringUTFChars(env, navFile, nav_file);
            if (cnav_path) JNI_TABLE(env)->ReleaseStringUTFChars(env, cnavPath, cnav_path);
            if (tec_file) JNI_TABLE(env)->ReleaseStringUTFChars(env, tecFile, tec_file);
            if (sbas_file) JNI_TABLE(env)->ReleaseStringUTFChars(env, sbasFile, sbas_file);
            if (dcb_file) JNI_TABLE(env)->ReleaseStringUTFChars(env, dcbFile, dcb_file);
            pthread_mutex_unlock(&g_spp_engine_mu);
            return 0;
        }

    // Check the resultArrays length.
        jsize array_len = JNI_TABLE(env)->GetArrayLength(env, resultArrays);
        if (array_len < num_models) {
            LOGE("resultArrays length (%d) < num_models (%d)", array_len, num_models);
            free_result_rows(results,num_models,num_epochs);
            JNI_TABLE(env)->ReleaseStringUTFChars(env, obsFile, obs_file);
            if (nav_file) JNI_TABLE(env)->ReleaseStringUTFChars(env, navFile, nav_file);
            if (cnav_path) JNI_TABLE(env)->ReleaseStringUTFChars(env, cnavPath, cnav_path);
            if (tec_file) JNI_TABLE(env)->ReleaseStringUTFChars(env, tecFile, tec_file);
            if (sbas_file) JNI_TABLE(env)->ReleaseStringUTFChars(env, sbasFile, sbas_file);
            if (dcb_file) JNI_TABLE(env)->ReleaseStringUTFChars(env, dcbFile, dcb_file);
            pthread_mutex_unlock(&g_spp_engine_mu);
            return 0;
        }

        // Create one result array for each model.
        for (int model_idx = 0; model_idx < num_models; model_idx++) {
            if (!results[model_idx]) continue;
            jobjectArray epochArray = JNI_TABLE(env)->NewObjectArray(env, num_epochs, resultClass, NULL);
            if (epochArray == NULL) {
                LOGE("Failed to create epoch array for model %d", model_idx);
                continue;
            }
            jmethodID constructor = JNI_TABLE(env)->GetMethodID(env, resultClass, "<init>", "()V");
            if (constructor == NULL) {
                LOGE("Failed to get SppResult constructor");
                JNI_TABLE(env)->DeleteLocalRef(env, epochArray);
                continue;
            }

            for (int epoch_idx = 0; epoch_idx < num_epochs; epoch_idx++) {
                SppResult *result = &results[model_idx][epoch_idx];

            // Create an SppResult object.
                jobject resultObj = JNI_TABLE(env)->NewObject(env, resultClass, constructor);
                if (resultObj == NULL) {
                    LOGE("Failed to create SppResult object for model %d epoch %d", model_idx, epoch_idx);
                    continue;
                }

            // Set result fields.
                jfieldID fid;

            // Check for pending exceptions.
                if (JNI_TABLE(env)->ExceptionCheck(env)) {
                    JNI_TABLE(env)->ExceptionClear(env);
                    LOGE("Exception occurred before setting fields for model %d epoch %d", model_idx, epoch_idx);
                    continue;
                }

                fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "x", "D");
                if (fid == NULL) {
                    LOGE("Failed to get field ID: x");
                    continue;
                }
                JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result->x);

                fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "y", "D");
                if (fid == NULL) {
                    LOGE("Failed to get field ID: y");
                    continue;
                }
                JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result->y);

                fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "z", "D");
                if (fid == NULL) {
                    LOGE("Failed to get field ID: z");
                    continue;
                }
                JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result->z);

                fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "lat", "D");
                if (fid == NULL) {
                    LOGE("Failed to get field ID: lat");
                    continue;
                }
                JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result->lat);

                fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "lon", "D");
                if (fid == NULL) {
                    LOGE("Failed to get field ID: lon");
                    continue;
                }
                JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result->lon);

                fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "height", "D");
                if (fid == NULL) {
                    LOGE("Failed to get field ID: height");
                    continue;
                }
                JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result->height);

                fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "status", "I");
                if (fid == NULL) {
                    LOGE("Failed to get field ID: status");
                    continue;
                }
                JNI_TABLE(env)->SetIntField(env, resultObj, fid, result->status);

                fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "nsat", "I");
                if (fid == NULL) {
                    LOGE("Failed to get field ID: nsat");
                    continue;
                }
                JNI_TABLE(env)->SetIntField(env, resultObj, fid, result->nsat);

                fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "gdop", "D");
                if (fid == NULL) {
                    LOGE("Failed to get field ID: gdop");
                    continue;
                }
                JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result->gdop);

                fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "pdop", "D");
                if (fid == NULL) {
                    LOGE("Failed to get field ID: pdop");
                    continue;
                }
                JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result->pdop);

                fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "hdop", "D");
                if (fid == NULL) {
                    LOGE("Failed to get field ID: hdop");
                    continue;
                }
                JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result->hdop);

                fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "vdop", "D");
                if (fid == NULL) {
                    LOGE("Failed to get field ID: vdop");
                    continue;
                }
                JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result->vdop);

                fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "clockBias", "D");
                if (fid == NULL) {
                    LOGE("Failed to get field ID: clockBias");
                    continue;
                }
                JNI_TABLE(env)->SetDoubleField(env, resultObj, fid, result->clock_bias);

                fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "timeStr", "Ljava/lang/String;");
                if (fid == NULL) {
                    LOGE("Failed to get field ID: timeStr");
                    continue;
                }
                jstring timeStr = JNI_TABLE(env)->NewStringUTF(env, result->time_str);
                if (timeStr == NULL) {
                    LOGE("Failed to create timeStr string");
                    continue;
                }
                JNI_TABLE(env)->SetObjectField(env, resultObj, fid, timeStr);
                JNI_TABLE(env)->DeleteLocalRef(env, timeStr);

                fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "modelName", "Ljava/lang/String;");
                if (fid == NULL) {
                    LOGE("Failed to get field ID: modelName");
                    continue;
                }
                jstring modelName = JNI_TABLE(env)->NewStringUTF(env, result->model_name);
                if (modelName == NULL) {
                    LOGE("Failed to create modelName string");
                    continue;
                }
                JNI_TABLE(env)->SetObjectField(env, resultObj, fid, modelName);
                JNI_TABLE(env)->DeleteLocalRef(env, modelName);

                fid = JNI_TABLE(env)->GetFieldID(env, resultClass, "errorMsg", "Ljava/lang/String;");
                if (fid == NULL) {
                    LOGE("Failed to get field ID: errorMsg");
                    continue;
                }
                jstring errorMsg = JNI_TABLE(env)->NewStringUTF(env, result->error_msg);
                if (errorMsg == NULL) {
                    LOGE("Failed to create errorMsg string");
                    continue;
                }
                JNI_TABLE(env)->SetObjectField(env, resultObj, fid, errorMsg);
                JNI_TABLE(env)->DeleteLocalRef(env, errorMsg);
                set_result_velocity_java_fields(env, resultObj, resultClass, result);
                set_result_diag_java_fields(env, resultObj, resultClass, result);

    // Check for pending exceptions.
                if (JNI_TABLE(env)->ExceptionCheck(env)) {
                    JNI_TABLE(env)->ExceptionClear(env);
                    LOGE("Exception occurred while setting fields for model %d epoch %d", model_idx, epoch_idx);
                    continue;
                }

                JNI_TABLE(env)->SetObjectArrayElement(env, epochArray, epoch_idx, resultObj);

    // Check for pending exceptions.
                if (JNI_TABLE(env)->ExceptionCheck(env)) {
                    JNI_TABLE(env)->ExceptionClear(env);
                    LOGE("Exception occurred while setting array element for model %d epoch %d", model_idx, epoch_idx);
                    JNI_TABLE(env)->DeleteLocalRef(env, resultObj);
                    continue;
                }
                JNI_TABLE(env)->DeleteLocalRef(env, resultObj);
            }

            if (epochArray != NULL) {
                JNI_TABLE(env)->SetObjectArrayElement(env, resultArrays, model_idx, epochArray);
                JNI_TABLE(env)->DeleteLocalRef(env, epochArray);

        // Check for pending exceptions.
                if (JNI_TABLE(env)->ExceptionCheck(env)) {
                    JNI_TABLE(env)->ExceptionClear(env);
                    LOGE("Exception occurred while setting resultArrays element for model %d", model_idx);
                }
            } else {
                LOGE("epochArray is NULL for model %d, cannot set resultArrays element", model_idx);
            }
        }

        free_result_rows(results,num_models,num_epochs);
        JNI_TABLE(env)->DeleteLocalRef(env, resultClass);
    }

    // Release strings.
    JNI_TABLE(env)->ReleaseStringUTFChars(env, obsFile, obs_file);
    if (nav_file) JNI_TABLE(env)->ReleaseStringUTFChars(env, navFile, nav_file);
    if (cnav_path) JNI_TABLE(env)->ReleaseStringUTFChars(env, cnavPath, cnav_path);
    if (tec_file) JNI_TABLE(env)->ReleaseStringUTFChars(env, tecFile, tec_file);
    if (sbas_file) JNI_TABLE(env)->ReleaseStringUTFChars(env, sbasFile, sbas_file);
    if (dcb_file) JNI_TABLE(env)->ReleaseStringUTFChars(env, dcbFile, dcb_file);
    pthread_mutex_unlock(&g_spp_engine_mu);

    return success ? 1 : 0;
}

JNI_BINDING void JNICALL
Java_com_ionores_spp_IonoSppNative_cancelSppBatch(JNIEnv *env, jclass clazz)
{
    (void)env;
    (void)clazz;
    g_batch_cancel_requested = 1;
}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_runSppBatch(JNIEnv *env,jclass clazz,
        jstring obs,jstring nav,jstring cnav,jstring tec,jstring sbas,jstring dcb,
        jint dcbMode,jdouble elevation,jint models,jint systems,jint outputs,
        jobjectArray results)
{
    return run_spp_batch_jni(env,clazz,obs,nav,cnav,tec,sbas,dcb,dcbMode,
                            elevation,models,systems,outputs,results,
                            ROTI_OFF,ROTI_QC_ORI_MW_GF,ROTI_WEIGHT_NONE,0,NULL,NULL,NULL);
}

static jint run_roti_monitor_batch(JNIEnv *env,jclass clazz,
        jstring obs,jstring nav,jstring cnav,jstring tec,jstring sbas,jstring dcb,
        jint dcbMode,jdouble elevation,jint models,jint systems,jint outputs,
        jint rotiMode,jint qcProfile,jint weightProfile,
        jint monitorProfile,jstring directory,jobjectArray results, const ionospp_dcb_audit_t *audit)
{
    if(monitorProfile!=ROTI_MONITOR_DELTA_TEC_5S_300S ||
       !ionospp_roti_weight_supported(weightProfile) || rotiMode!=ROTI_MONITOR ||
       systems!=SYS_GPS || models!=(1<<2) || outputs!=BATCH_OUTPUT_SPP ||
       !isfinite(elevation)||fabs(elevation-15)>1e-9 || !ionospp_roti_qc_supported(qcProfile)) {
        jclass cls=JNI_TABLE(env)->FindClass(env, "java/lang/IllegalArgumentException");
        if(cls)JNI_TABLE(env)->ThrowNew(env, cls,"ROTI monitoring requires GPS IF12 SPP, 15deg, QC2--5, 5s/300s delta-TEC monitor and MONITOR mode");
        return 0;
    }
    const char *dir=directory?JNI_TABLE(env)->GetStringUTFChars(env, directory,NULL):NULL;
    int ret=run_spp_batch_jni(env,clazz,obs,nav,cnav,tec,sbas,dcb,dcbMode,
        elevation,models,systems,outputs,results,rotiMode,qcProfile,weightProfile,monitorProfile,dir,NULL,audit);
    if(dir)JNI_TABLE(env)->ReleaseStringUTFChars(env, directory,dir);
    return ret;
}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_runSppBatchV5(JNIEnv *env,jclass clazz,
        jstring obs,jstring nav,jstring cnav,jstring tec,jstring sbas,jstring dcb,
        jint dcbMode,jdouble elevation,jint models,jint systems,jint outputs,
        jint rotiMode,jint qcProfile,jint weightProfile,
        jint monitorProfile,jstring directory,jobjectArray results)
{
    return run_roti_monitor_batch(env, clazz, obs, nav, cnav, tec, sbas, dcb, dcbMode, elevation,
        models, systems, outputs, rotiMode, qcProfile, weightProfile, monitorProfile,
        directory, results, NULL);
}

static jint run_roti_precise_batch(JNIEnv *env,jclass clazz,
        jstring obs,jstring nav,jstring cnav,jstring tec,jstring sbas,jstring dcb,
        jint dcbMode,jdouble elevation,jint models,jint systems,jint outputs,
        jint rotiMode,jint qcProfile,jint weightProfile,
        jint monitorProfile,jstring configuration,jstring directory,jobjectArray results,
        const ionospp_dcb_audit_t *audit)
{
    if(!configuration || !directory || monitorProfile!=4 ||
       !(ionospp_roti_uses_precise_config(weightProfile)||(weightProfile==0&&rotiMode==ROTI_MONITOR)) ||
       (rotiMode!=ROTI_MONITOR&&rotiMode!=ROTI_AUGMENT) || systems!=SYS_GPS || models!=(1<<2) ||
       outputs!=BATCH_OUTPUT_SPP || !isfinite(elevation)||fabs(elevation-15)>1e-9 || !ionospp_roti_qc_supported(qcProfile)) {
        jclass cls=JNI_TABLE(env)->FindClass(env, "java/lang/IllegalArgumentException");
        if(cls)JNI_TABLE(env)->ThrowNew(env, cls,"Precise ROTI requires frozen precise configuration, GPS IF12 SPP, 15deg, QC2--5 and monitor4");return 0;
    }
    if (!ionospp_precise_roti_dcb_mode_supported(dcbMode) ||
        (dcbMode == EXTERNAL_DCB_SELECTED_ONLY && (!dcb || JNI_TABLE(env)->GetStringLength(env, dcb) == 0))) {
        jclass cls = JNI_TABLE(env)->FindClass(env, "java/lang/IllegalArgumentException");
        if (cls) JNI_TABLE(env)->ThrowNew(env, cls,
            "Precise ROTI requires Disabled or Selected file set only with external DCB files");
        return 0;
    }
    const char *dir=JNI_TABLE(env)->GetStringUTFChars(env, directory,NULL);
    const char *cfg=JNI_TABLE(env)->GetStringUTFChars(env, configuration,NULL);
    int ret=0;
    if(dir&&cfg)ret=run_spp_batch_jni(env,clazz,obs,nav,cnav,tec,sbas,dcb,dcbMode,elevation,
        models,systems,outputs,results,rotiMode,qcProfile,weightProfile,monitorProfile,dir,cfg,audit);
    if(cfg)JNI_TABLE(env)->ReleaseStringUTFChars(env, configuration,cfg);
    if(dir)JNI_TABLE(env)->ReleaseStringUTFChars(env, directory,dir);return ret;
}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_runSppBatchV6(JNIEnv *env,jclass clazz,
        jstring obs,jstring nav,jstring cnav,jstring tec,jstring sbas,jstring dcb,
        jint dcbMode,jdouble elevation,jint models,jint systems,jint outputs,
        jint rotiMode,jint qcProfile,jint weightProfile,
        jint monitorProfile,jstring configuration,jstring directory,jobjectArray results)
{
    return run_roti_precise_batch(env, clazz, obs, nav, cnav, tec, sbas, dcb, dcbMode,
        elevation, models, systems, outputs, rotiMode, qcProfile, weightProfile,
        monitorProfile, configuration, directory, results, nullptr);
}

typedef struct {
    JNIEnv *env;
    jobject files;
} post_dcb_audit_jni;

/* Implemented by the existing ROTI JSON adapter. */
#ifdef __cplusplus
extern "C"
#endif
int ionospp_record_dcb_input(JNIEnv *env, jobject files, const char *path,
                            const char *hash, const char *origin);

static int record_post_dcb_input(void *context, const char *path, const char *hash,
                                const char *origin)
{
    const post_dcb_audit_jni *audit = (const post_dcb_audit_jni *)context;
    return ionospp_record_dcb_input(audit->env, audit->files, path, hash, origin);
}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_runRotiBatchNative(JNIEnv *env, jclass clazz,
        jstring obs, jstring nav, jstring cnav, jstring tec, jstring sbas, jstring dcb,
        jint dcbMode, jdouble elevation, jint models, jint systems, jint outputs,
        jint rotiMode, jint qc, jint weight, jint monitor, jstring configuration,
        jstring directory, jobjectArray results, jobject dcbLoadOrder)
{
    post_dcb_audit_jni destination = {env, dcbLoadOrder};
    const ionospp_dcb_audit_t audit = {&destination, record_post_dcb_input};
    const auto *audit_ptr = dcbLoadOrder ? &audit : nullptr;
    if (configuration) {
        return run_roti_precise_batch(env, clazz, obs, nav, cnav, tec,
            sbas, dcb, dcbMode, elevation, models, systems, outputs, rotiMode, qc, weight,
            monitor, configuration, directory, results, audit_ptr);
    }
    return run_roti_monitor_batch(env, clazz, obs, nav, cnav, tec,
        sbas, dcb, dcbMode, elevation, models, systems, outputs, rotiMode, qc, weight,
        monitor, directory, results, audit_ptr);
}

JNI_BINDING jstring JNICALL
Java_com_ionores_spp_IonoSppNative_runRotiPreciseConfigurationSelfTest(JNIEnv *env,jclass clazz,jstring configuration) {
    (void)clazz;char error[256]={0};if(!configuration)return JNI_TABLE(env)->NewStringUTF(env, "missing configuration");
    const char *p=JNI_TABLE(env)->GetStringUTFChars(env, configuration,NULL);int ok=0;
    pthread_mutex_lock(&g_spp_engine_mu);init_global();if(p)ok=ionospp_roti_precise_config_selftest(p,error,sizeof(error));pthread_mutex_unlock(&g_spp_engine_mu);
    if(p)JNI_TABLE(env)->ReleaseStringUTFChars(env, configuration,p);return JNI_TABLE(env)->NewStringUTF(env, ok?"OK":error);
}

JNI_BINDING jstring JNICALL
Java_com_ionores_spp_IonoSppNative_runRotiSelfTest(JNIEnv *env,jclass clazz)
{
    char reason[256]={0};(void)clazz;
    return JNI_TABLE(env)->NewStringUTF(env, ionospp_roti_selftest(reason,sizeof(reason))?"OK":reason);
}

JNI_BINDING jstring JNICALL
Java_com_ionores_spp_IonoSppNative_runRotiFileSelfTest(JNIEnv *env,jclass clazz,
        jstring obs,jstring nav,jstring directory)
{
    char reason[256]={0};(void)clazz;
    if(!obs||!nav||!directory)return JNI_TABLE(env)->NewStringUTF(env, "missing test input");
    const char *o=JNI_TABLE(env)->GetStringUTFChars(env, obs,NULL);
    const char *n=JNI_TABLE(env)->GetStringUTFChars(env, nav,NULL);
    const char *d=JNI_TABLE(env)->GetStringUTFChars(env, directory,NULL);
    pthread_mutex_lock(&g_spp_engine_mu);init_global();
    int ok=o&&n&&d&&ionospp_roti_file_selftest(o,n,d,reason,sizeof(reason));
    ionospp_iflc_reset_selector_domain(IONOSPP_SPP_DOMAIN_POSTPROCESSED);
    pthread_mutex_unlock(&g_spp_engine_mu);
    if(o)JNI_TABLE(env)->ReleaseStringUTFChars(env, obs,o);
    if(n)JNI_TABLE(env)->ReleaseStringUTFChars(env, nav,n);
    if(d)JNI_TABLE(env)->ReleaseStringUTFChars(env, directory,d);
    return JNI_TABLE(env)->NewStringUTF(env, ok?"OK":reason);
}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_startRtcmBroadcastMonitor(JNIEnv *env, jclass clazz,
                                                             jstring host, jint port, jstring mountPoint,
                                                             jstring user, jstring password, jstring ntripVersion)
{
    const char *c_host = NULL;
    const char *c_mount = NULL;
    const char *c_user = NULL;
    const char *c_pass = NULL;
    const char *c_ntrip_ver = NULL;
    int ok;
    (void)clazz;
    if (!host || !mountPoint || port <= 0) return 0;
    c_host = JNI_TABLE(env)->GetStringUTFChars(env, host, NULL);
    c_mount = JNI_TABLE(env)->GetStringUTFChars(env, mountPoint, NULL);
    if (user) c_user = JNI_TABLE(env)->GetStringUTFChars(env, user, NULL);
    if (password) c_pass = JNI_TABLE(env)->GetStringUTFChars(env, password, NULL);
    if (ntripVersion) c_ntrip_ver = JNI_TABLE(env)->GetStringUTFChars(env, ntripVersion, NULL);
    ok = rtcm_monitor_start(c_host, (int)port, c_mount, c_user, c_pass, c_ntrip_ver);
    JNI_TABLE(env)->ReleaseStringUTFChars(env, host, c_host);
    JNI_TABLE(env)->ReleaseStringUTFChars(env, mountPoint, c_mount);
    if (c_user) JNI_TABLE(env)->ReleaseStringUTFChars(env, user, c_user);
    if (c_pass) JNI_TABLE(env)->ReleaseStringUTFChars(env, password, c_pass);
    if (c_ntrip_ver) JNI_TABLE(env)->ReleaseStringUTFChars(env, ntripVersion, c_ntrip_ver);
    return ok ? 1 : 0;
}

JNI_BINDING void JNICALL
Java_com_ionores_spp_IonoSppNative_stopRtcmBroadcastMonitor(JNIEnv *env, jclass clazz)
{
    (void)env;
    (void)clazz;
    rtcm_monitor_stop();
}

JNI_BINDING jstring JNICALL
Java_com_ionores_spp_IonoSppNative_getRtcmBroadcastMonitorSummary(JNIEnv *env, jclass clazz)
{
    char summary[768];
    (void)clazz;
    memset(summary, 0, sizeof(summary));
    rtcm_monitor_get_summary(summary, (int)sizeof(summary));
    return JNI_TABLE(env)->NewStringUTF(env, summary);
}

JNI_BINDING void JNICALL
Java_com_ionores_spp_IonoSppNative_resetRtcmBroadcastMonitorSession(JNIEnv *env, jclass clazz)
{
    (void)env;
    (void)clazz;
    rtcm_monitor_reset_session();
}

JNI_BINDING void JNICALL
Java_com_ionores_spp_IonoSppNative_deferRealtimeModelSeeds(JNIEnv *env, jclass clazz, jboolean defer)
{
    (void)env;
    (void)clazz;
    g_realtime_defer_model_seeds = defer != JNI_FALSE;
}

#ifdef __cplusplus
extern "C"
#endif
void ionospp_commit_verified_realtime_seeds(const int *models, const double *positions, int count)
{
    int i;
    pthread_mutex_lock(&g_spp_engine_mu);
    for (i = 0; i < count; ++i) {
        int slot = realtime_model_seed_slot(models[i]);
        const double *position = positions + 3*i;
        if (slot < 0 || !valid_realtime_seed(position)) continue;
        g_realtime_model_seeds[slot].valid = 1;
        memcpy(g_realtime_model_seeds[slot].rr, position, 3*sizeof(double));
    }
    pthread_mutex_unlock(&g_spp_engine_mu);
}

JNI_BINDING jdoubleArray JNICALL
Java_com_ionores_spp_IonoSppNative_getRealtimeModelSeed(JNIEnv *env, jclass clazz, jint model)
{
    double position[3];
    int slot = realtime_model_seed_slot(model), valid;
    jdoubleArray output;
    (void)clazz;
    if (slot < 0) return NULL;
    pthread_mutex_lock(&g_spp_engine_mu);
    valid = g_realtime_model_seeds[slot].valid;
    memcpy(position, g_realtime_model_seeds[slot].rr, sizeof(position));
    pthread_mutex_unlock(&g_spp_engine_mu);
    if (!valid) return NULL;
    output = JNI_TABLE(env)->NewDoubleArray(env, 3);
    if (output) JNI_TABLE(env)->SetDoubleArrayRegion(env, output, 0, 3, position);
    return output;
}

JNI_BINDING void JNICALL
Java_com_ionores_spp_IonoSppNative_resetRealtimeSppSession(JNIEnv *env, jclass clazz)
{
    (void)env;
    (void)clazz;
    pthread_mutex_lock(&g_spp_engine_mu);
    ionospp_iflc_reset_selector_domain(IONOSPP_SPP_DOMAIN_REALTIME);
    ionospp_cnav_clear_realtime_cache();
    memset(g_realtime_model_seeds, 0, sizeof(g_realtime_model_seeds));
    pthread_mutex_unlock(&g_spp_engine_mu);
}

static int run_gps_iflc_dcb_domain_case(int selector_domain, int with_dcb,
                                        ionospp_iflc_plan_t *out_plan)
{
    nav_t *nav = NULL;
    prcopt_t *opt = NULL;
    eph_t eph;
    obsd_t obs;
    ionospp_iflc_plan_t plan;
    int sat = satno(SYS_GPS, 1);
    int valid;
    gtime_t time = gpst2time(2400, 100000.0);
    nav = (nav_t *)calloc(1, sizeof(*nav));
    opt = (prcopt_t *)malloc(sizeof(*opt));
    if (!nav || !opt || sat <= 0) {
        free(nav);
        free(opt);
        return 0;
    }
    memset(&eph, 0, sizeof(eph));
    memset(&obs, 0, sizeof(obs));
    memset(&plan, 0, sizeof(plan));
    memcpy(opt, &prcopt_default, sizeof(*opt));
    apply_if_policy(opt);
    eph.sat = sat;
    eph.toe = eph.toc = time;
    nav->n = nav->nmax = 1;
    nav->eph = &eph;
    nav->lam[sat - 1][0] = CLIGHT / FREQ1;
    nav->lam[sat - 1][1] = CLIGHT / FREQ2;
    if (with_dcb) {
        nav->cbias[sat - 1][1] = 0.75;
        nav->cbias[sat - 1][2] = -0.50;
        nav->cbias_valid[sat - 1][1] = 1;
        nav->cbias_valid[sat - 1][2] = 1;
    }
    obs.time = time;
    obs.sat = (unsigned char)sat;
    obs.P[0] = 22000000.0;
    obs.P[1] = 22000012.0;
    obs.Pstd[0] = obs.Pstd[1] = 2.0f;
    obs.SNR[0] = obs.SNR[1] = 160;
    obs.code[0] = CODE_L1C;
    obs.code[1] = CODE_L2C;
    opt->navsys = SYS_GPS;
    opt->ionoopt = IONOOPT_IFLC_AUTO;
    ionospp_iflc_reset_selector_domain(selector_domain);
    valid = ionospp_iflc_build_epoch(&obs, 1, nav, opt,
                                     selector_domain, &plan);
    if (out_plan) *out_plan = plan;
    free(nav);
    free(opt);
    return valid > 0 && plan.valid;
}

/* Xiaomi Redmi K60 Ultra, open-sky static capture, GPS 18 at Android
 * TimeNanos=175293000000.  Keep this measured L1/L5/Full-ISB tuple as a
 * regression vector for the realtime Auto pair, including Android's
 * correctedPseudorange = rawPseudorange - c * FullInterSignalBias rule. */
static int run_gps_iflc_android_capture_case(ionospp_iflc_plan_t *out_plan)
{
    nav_t *nav = NULL;
    prcopt_t *opt = NULL;
    eph_t eph;
    obsd_t obs;
    ionospp_iflc_plan_t plan;
    int sat = satno(SYS_GPS, 18);
    gtime_t time = gpst2time(2435, 131240.0);
    int valid;
    nav = (nav_t *)calloc(1, sizeof(*nav));
    opt = (prcopt_t *)malloc(sizeof(*opt));
    if (!nav || !opt || sat <= 0) {
        free(nav);
        free(opt);
        return 0;
    }
    memset(&eph, 0, sizeof(eph));
    memset(&obs, 0, sizeof(obs));
    memset(&plan, 0, sizeof(plan));
    memcpy(opt, &prcopt_default, sizeof(*opt));
    apply_if_policy(opt);
    eph.sat = sat;
    eph.toe = eph.toc = time;
    nav->n = nav->nmax = 1;
    nav->eph = &eph;
    nav->lam[sat - 1][0] = CLIGHT / FREQ1;
    nav->lam[sat - 1][2] = CLIGHT / FREQ5;
    obs.time = time;
    obs.sat = (unsigned char)sat;
    obs.P[0] = 25533699.88739479;
    obs.P[2] = 25533713.67784786;
    obs.Pstd[0] = obs.Pstd[2] = 15.289415358f;
    obs.SNR[0] = obs.SNR[2] = 160;
    obs.code[0] = CODE_L1C;
    obs.code[2] = CODE_L5Q;
    obs.sat_isb_ref_sys = SYS_GPS;
    obs.sat_isb[0] = 0.0;
    obs.sat_isb[2] = -32.322360824700936E-9;
    obs.sat_isb_std[0] = 1.0E-12;
    obs.sat_isb_std[2] = 16.161180412350468E-9;
    obs.sat_isb_valid[0] = obs.sat_isb_valid[2] = 1;
    opt->navsys = SYS_GPS;
    opt->ionoopt = IONOOPT_IFLC_AUTO;
    ionospp_iflc_reset_selector_domain(IONOSPP_SPP_DOMAIN_REALTIME);
    valid = ionospp_iflc_build_epoch(&obs, 1, nav, opt,
                                     IONOSPP_SPP_DOMAIN_REALTIME, &plan);
    if (out_plan) *out_plan = plan;
    free(nav);
    free(opt);
    return valid > 0 && plan.valid;
}

JNI_BINDING jstring JNICALL
Java_com_ionores_spp_IonoSppNative_runSppIntegritySelfTest(JNIEnv *env, jclass clazz)
{
    const double a[6] = {1.0, 0.0, 0.0, 1.0, 1.0, 1.0};
    const double y[3] = {1.0, 2.0, 3.0};
    double x[2] = {0.0, 0.0};
    double q[4] = {0.0, 0.0, 0.0, 0.0};
    const double guard_ecef[3] = {6378137.0, 0.0, 0.0};
    const double near_if_ecef[3] = {6378137.0, 20.0, 0.0};
    const double soft_if_ecef[3] = {6378137.0, 30.0, 0.0};
    const double far_horizontal_if_ecef[3] = {6378137.0, 60.0, 0.0};
    const double far_vertical_if_ecef[3] = {6378238.0, 0.0, 0.0};
    ionospp_if_separation_t separation;
    ionospp_iflc_plan_t realtime_missing, post_missing, post_with_dcb, captured;
    double scale;
    const char *failure = NULL;
    (void)clazz;

    if (ionospp_igg3_action(1.0, 1.8, 4.0) != IONOSPP_IGG3_KEEP) {
        failure = "IGG3 small residual was not kept";
    } else if (ionospp_igg3_action(2.0, 1.8, 4.0) !=
               IONOSPP_IGG3_DOWNWEIGHT) {
        failure = "IGG3 transition residual was not downweighted";
    } else if (ionospp_igg3_action(4.0, 1.8, 4.0) !=
               IONOSPP_IGG3_EXCLUDE) {
        failure = "IGG3 large residual was not excluded";
    } else if (!isfinite(scale = ionospp_igg3_variance_scale(2.0, 1.8, 4.0)) ||
               scale <= 1.0) {
        failure = "IGG3 variance scale invalid";
    } else if (ionospp_qr_lsq(a, y, 2, 3, x, q) != 0 ||
               fabs(x[0] - 1.0) > 1e-10 || fabs(x[1] - 2.0) > 1e-10) {
        failure = "QR least-squares regression failed";
    } else if (!isfinite(q[0]) || !isfinite(q[3]) ||
               q[0] <= 0.0 || q[3] <= 0.0 ||
               fabs(q[1] - q[2]) > 1e-12) {
        failure = "QR covariance regression failed";
    } else if (!(ionospp_chisq_threshold_001(1) > 0.0)) {
        failure = "chi-square threshold regression failed";
    } else if (!ionospp_if_solution_separation(near_if_ecef, guard_ecef,
                                                 &separation) ||
               fabs(separation.horizontal_m - 20.0) > 1e-6 ||
               fabs(separation.up_m) > 1e-6) {
        failure = "IF guard accepted-separation regression failed";
    } else if (ionospp_if_solution_separation_classify(
                       soft_if_ecef, guard_ecef, &separation) !=
               IONOSPP_IF_GUARD_SOFT) {
        failure = "IF guard soft-separation regression failed";
    } else if (ionospp_if_solution_separation(far_horizontal_if_ecef,
                                               guard_ecef, &separation)) {
        failure = "IF guard horizontal rejection regression failed";
    } else if (ionospp_if_solution_separation(far_vertical_if_ecef,
                                               guard_ecef, &separation)) {
        failure = "IF guard vertical rejection regression failed";
    } else if (run_gps_iflc_dcb_domain_case(
                       IONOSPP_SPP_DOMAIN_REALTIME, 0, &realtime_missing)) {
        failure = "Realtime GPS Auto admitted missing civil-code DCB";
    } else if (realtime_missing.reject !=
               IONOSPP_IFLC_REJECT_MISSING_BIAS) {
        failure = "Realtime GPS Auto missing DCB classification changed";
    } else if (!run_gps_iflc_dcb_domain_case(
                       IONOSPP_SPP_DOMAIN_POSTPROCESSED, 0, &post_missing)) {
        failure = "Postprocessed GPS Auto did not apply zero-DCB fallback";
    } else if (!post_missing.allow_missing_gps_civil_dcb ||
               !post_missing.used_missing_dcb_fallback ||
               (post_missing.bias_sources &
                IONOSPP_BIAS_SRC_POST_DCB_FALLBACK) == 0U ||
               (post_missing.bias_sources & IONOSPP_BIAS_SRC_DCB) != 0U ||
               fabs(post_missing.add1) > 1E-12 ||
               fabs(post_missing.add2) > 1E-12) {
        failure = "Postprocessed GPS Auto fallback metadata/correction invalid";
    } else if (!run_gps_iflc_dcb_domain_case(
                       IONOSPP_SPP_DOMAIN_POSTPROCESSED, 1, &post_with_dcb)) {
        failure = "Postprocessed GPS Auto rejected complete DCB";
    } else if (post_with_dcb.used_missing_dcb_fallback ||
               (post_with_dcb.bias_sources & IONOSPP_BIAS_SRC_DCB) == 0U ||
               (post_with_dcb.bias_sources &
                IONOSPP_BIAS_SRC_POST_DCB_FALLBACK) != 0U ||
               fabs(post_with_dcb.add1 - 0.75) > 1E-12 ||
               fabs(post_with_dcb.add2 + 0.50) > 1E-12) {
        failure = "Postprocessed GPS Auto did not prefer available DCB";
    } else if (!run_gps_iflc_android_capture_case(&captured)) {
        failure = "Captured K60u GPS L1/L5 Full ISB vector was rejected";
    } else if (captured.pair != IONOSPP_IFPAIR_GPS_L1_L5 ||
               captured.slot1 != 0 || captured.slot2 != 2 ||
               (captured.bias_sources & IONOSPP_BIAS_SRC_ANDROID_ISB) == 0U) {
        failure = "Captured K60u GPS vector bound to the wrong IF plan";
    } else if (fabs(captured.coeff1 - 2.2606043275188252) > 1E-12 ||
               fabs(captured.coeff2 + 1.2606043275188255) > 1E-12 ||
               fabs(captured.add1) > 1E-9 ||
               fabs(captured.add2 - 9.6900000000000) > 1E-6 ||
               fabs(captured.pseudorange - 25533670.28783403) > 1E-5) {
        failure = "Captured K60u GPS IF coefficients/ISB sign regressed";
    } else if (!captured.has_raw_variance || captured.raw_variance <= 0.0 ||
               captured.bias_variance <= 0.09) {
        failure = "Captured K60u GPS uncertainty propagation regressed";
    }
    return JNI_TABLE(env)->NewStringUTF(env, failure ? failure : "OK");
}

static int run_bds_iflc_isb_case(int slot1, unsigned char code1,
                                 int with_isb,
                                 ionospp_iflc_plan_t *out_plan)
{
    std::unique_ptr<prcopt_t> opt_storage(new (std::nothrow) prcopt_t);
    if (!opt_storage) return 0;
    prcopt_t &opt=*opt_storage;
    nav_t *nav = NULL;
    eph_t eph;
    obsd_t obs;
    ionospp_iflc_plan_t plan;
    int sat = satno(SYS_CMP, 1);
    gtime_t time = gpst2time(2400, 100000.0);
    nav = (nav_t *)calloc(1, sizeof(*nav));
    if (!nav) return 0;
    memset(&eph, 0, sizeof(eph));
    memset(&obs, 0, sizeof(obs));
    memcpy(&opt, &prcopt_default, sizeof(opt));
    eph.sat = sat;
    eph.toe = time;
    eph.toc = time;
    eph.flag = BDS_NAV_TYPE_D1;
    eph.signal_bad_known=BDS_SIGNAL_B1C|BDS_SIGNAL_B2A; /* synthetic selftest health */
    eph.bias_valid = BDS_BIAS_TGD_B1I | BDS_BIAS_TGD_B2I;
    nav->n = nav->nmax = 1;
    nav->eph = &eph;
    nav->lam[sat - 1][0] = CLIGHT / FREQ1;
    nav->lam[sat - 1][1] = CLIGHT / FREQ1_CMP;
    nav->lam[sat - 1][2] = CLIGHT / FREQ5;
    obs.time = time;
    obs.sat = (unsigned char)sat;
    obs.P[slot1] = 22000000.0;
    obs.P[2] = 22000012.0;
    obs.Pstd[slot1] = obs.Pstd[2] = 2.0f;
    obs.SNR[slot1] = obs.SNR[2] = 160;
    obs.code[slot1] = code1;
    obs.code[2] = CODE_L5P;
    if (with_isb) {
        obs.sat_isb_ref_sys = SYS_GPS;
        obs.sat_isb[slot1] = 4.0E-8;
        obs.sat_isb[2] = 3.0E-8;
        obs.sat_isb_std[slot1] = obs.sat_isb_std[2] = 6.0E-8;
        obs.sat_isb_valid[slot1] = obs.sat_isb_valid[2] = 1;
    }
    opt.navsys = SYS_CMP;
    opt.ionoopt = IONOOPT_IFLC_AUTO;
    ionospp_iflc_reset_selector_domain(IONOSPP_SPP_DOMAIN_REALTIME);
    if (!ionospp_iflc_build_epoch(&obs, 1, nav, &opt,
                                  IONOSPP_SPP_DOMAIN_REALTIME, &plan)) {
        free(nav);
        return 0;
    }
    if (out_plan) *out_plan = plan;
    free(nav);
    return plan.valid;
}

static int run_bds_legacy_if12_case(ionospp_iflc_plan_t *out_plan)
{
    std::unique_ptr<prcopt_t> opt_storage(new (std::nothrow) prcopt_t);
    if (!opt_storage) return 0;
    prcopt_t &opt=*opt_storage;
    nav_t *nav = NULL;
    eph_t eph;
    obsd_t obs;
    ionospp_iflc_plan_t plan;
    int sat = satno(SYS_CMP, 1);
    gtime_t time = gpst2time(2400, 100000.0);
    nav = (nav_t *)calloc(1, sizeof(*nav));
    if (!nav) return 0;
    memset(&eph, 0, sizeof(eph));
    memset(&obs, 0, sizeof(obs));
    memcpy(&opt, &prcopt_default, sizeof(opt));
    eph.sat = sat;
    eph.toe = eph.toc = time;
    eph.flag = BDS_NAV_TYPE_D1;
    eph.bias_valid = BDS_BIAS_TGD_B1I | BDS_BIAS_TGD_B2I;
    eph.tgd[0] = 12E-9;
    eph.tgd[1] = -4E-9;
    nav->n = nav->nmax = 1;
    nav->eph = &eph;
    nav->lam[sat - 1][0] = CLIGHT / FREQ1;
    nav->lam[sat - 1][1] = CLIGHT / FREQ1_CMP;
    nav->lam[sat - 1][2] = CLIGHT / FREQ5;
    nav->lam[sat - 1][4] = CLIGHT / FREQ2_CMP;
    obs.time = time;
    obs.sat = (unsigned char)sat;
    obs.P[0] = 22000003.0;
    obs.P[1] = 22000000.0;
    obs.P[2] = 22000012.0;
    obs.P[4] = 22000008.0;
    obs.code[0] = CODE_L1P;
    obs.code[1] = CODE_L2I;
    obs.code[2] = CODE_L5P;
    obs.code[4] = CODE_L7I;
    obs.Pstd[0] = obs.Pstd[1] = obs.Pstd[2] = obs.Pstd[4] = 2.0f;
    obs.SNR[0] = obs.SNR[1] = obs.SNR[2] = obs.SNR[4] = 160;
    obs.sat_isb_ref_sys = SYS_GPS;
    obs.sat_isb[0] = obs.sat_isb[1] = obs.sat_isb[2] = obs.sat_isb[4] = 4.0E-8;
    obs.sat_isb_std[0] = obs.sat_isb_std[1] =
            obs.sat_isb_std[2] = obs.sat_isb_std[4] = 6.0E-8;
    obs.sat_isb_valid[0] = obs.sat_isb_valid[1] =
            obs.sat_isb_valid[2] = obs.sat_isb_valid[4] = 1;
    opt.navsys = SYS_CMP;
    opt.ionoopt = IONOOPT_IF12;
    opt.if12_legacy_compat=1; /* Explicit historical regression vector. */
    if (!ionospp_iflc_build_epoch(&obs, 1, nav, &opt,
                                  IONOSPP_SPP_DOMAIN_REALTIME, &plan)) {
        free(nav);
        return 0;
    }
    if (out_plan) *out_plan = plan;
    free(nav);
    return plan.valid;
}

JNI_BINDING jstring JNICALL
Java_com_ionores_spp_IonoSppNative_runBdsIflcIsbSelfTest(JNIEnv *env, jclass clazz)
{
    ionospp_iflc_plan_t modern, hybrid, fixed;
    const char *failure = NULL;
    (void)clazz;
    pthread_mutex_lock(&g_spp_engine_mu);
    if (run_bds_iflc_isb_case(0, CODE_L1P, 0, NULL)) {
        failure = "B1C+B2a admitted without complete Android ISB";
    } else if (!run_bds_iflc_isb_case(0, CODE_L1P, 1, &modern) ||
               modern.pair != IONOSPP_IFPAIR_BDS_B1C_B2A) {
        failure = "B1C+B2a not admitted with complete Android ISB";
    } else if (run_bds_iflc_isb_case(1, CODE_L2I, 0, NULL)) {
        failure = "B1I+B2a admitted without complete Android ISB";
    } else if (!run_bds_iflc_isb_case(1, CODE_L2I, 1, &hybrid) ||
               hybrid.pair != IONOSPP_IFPAIR_BDS_B1I_B2A) {
        failure = "B1I+B2a not admitted with complete Android ISB";
    } else if (modern.clock_ref != IONOSPP_CLKREF_ANDROID_GPS_ISB ||
               hybrid.clock_ref != IONOSPP_CLKREF_ANDROID_GPS_ISB) {
        failure = "BDS Android ISB clock reference not bound";
    } else if (modern.bias_variance <= 1.0 || hybrid.bias_variance <= 1.0) {
        failure = "Android ISB uncertainty was not propagated";
    } else if (!run_bds_legacy_if12_case(&fixed) ||
               fixed.pair != IONOSPP_IFPAIR_BDS_B1I_B2I ||
               fixed.slot1 != 1 || fixed.slot2 != 4) {
        failure = "Legacy IF12 did not retain the B1I+B2I pair";
    } else if (!fixed.if12_legacy_compat || fixed.allow_android_isb ||
               (fixed.bias_sources & IONOSPP_BIAS_SRC_ANDROID_ISB) != 0U ||
               fixed.clock_ref == IONOSPP_CLKREF_ANDROID_GPS_ISB) {
        failure = "IF12 incorrectly used Android ISB/Auto semantics";
    } else if (fixed.has_raw_variance || fabs(fixed.noise_factor - 9.0) > 1E-12 ||
               fabs(fixed.bias_variance - 0.09) > 1E-12) {
        failure = "Legacy IF12 variance no longer matches the reference vector";
    } else if (fabs(fixed.add1 + CLIGHT * 12E-9) > 1E-10 ||
               fabs(fixed.add2 - CLIGHT * 4E-9) > 1E-10) {
        failure = "Broadcast BeiDou IF12 did not apply B3I-referenced TGD";
    }
    pthread_mutex_unlock(&g_spp_engine_mu);
    return JNI_TABLE(env)->NewStringUTF(env, failure ? failure : "OK");
}

static int run_qzss_iflc_isb_case(int with_isb, int raw_svh,
                                   ionospp_iflc_plan_t *out_plan)
{
    nav_t *nav = NULL;
    prcopt_t *opt = NULL;
    eph_t eph;
    obsd_t obs;
    ionospp_iflc_plan_t plan;
    int sat = satno(SYS_QZS, 194);
    gtime_t time = gpst2time(2433, 52032.0);
    int valid;
    nav = (nav_t *)calloc(1, sizeof(*nav));
    opt = (prcopt_t *)malloc(sizeof(*opt));
    if (!nav || !opt || sat <= 0) {
        free(nav);
        free(opt);
        return 0;
    }
    memset(&eph, 0, sizeof(eph));
    memset(&obs, 0, sizeof(obs));
    memset(&plan, 0, sizeof(plan));
    memcpy(opt, &prcopt_default, sizeof(*opt));
    apply_if_policy(opt);
    eph.sat = sat;
    eph.toe = eph.toc = time;
    eph.svh = raw_svh;
    ionospp_qzss_decode_health(&eph);
    nav->n = nav->nmax = 1;
    nav->eph = &eph;
    nav->lam[sat - 1][0] = CLIGHT / FREQ1;
    nav->lam[sat - 1][2] = CLIGHT / FREQ5;
    obs.time = time;
    obs.sat = (unsigned char)sat;
    obs.P[0] = 22000000.0;
    obs.P[2] = 22000010.0;
    obs.Pstd[0] = obs.Pstd[2] = 2.0f;
    obs.SNR[0] = 160;
    obs.SNR[2] = 140;
    obs.code[0] = CODE_L1C;
    obs.code[2] = CODE_L5Q;
    if (with_isb) {
        obs.sat_isb_ref_sys = SYS_GPS;
        obs.sat_isb[0] = 0.0;
        obs.sat_isb[2] = -32.35571723422075E-9;
        obs.sat_isb_std[0] = 1.0E-12;
        obs.sat_isb_std[2] = 20.0E-9;
        obs.sat_isb_valid[0] = obs.sat_isb_valid[2] = 1;
    }
    opt->navsys = SYS_QZS;
    opt->ionoopt = IONOOPT_IFLC_AUTO;
    ionospp_iflc_reset_selector_domain(IONOSPP_SPP_DOMAIN_REALTIME);
    valid = ionospp_iflc_build_epoch(&obs, 1, nav, opt,
                                     IONOSPP_SPP_DOMAIN_REALTIME, &plan);
    if (out_plan) *out_plan = plan;
    free(nav);
    free(opt);
    return valid > 0 && plan.valid;
}

JNI_BINDING jstring JNICALL
Java_com_ionores_spp_IonoSppNative_runQzssIflcIsbSelfTest(JNIEnv *env,
                                                           jclass clazz)
{
    ionospp_iflc_plan_t rejected, accepted;
    const char *failure = NULL;
    (void)clazz;
    pthread_mutex_lock(&g_spp_engine_mu);
    if (run_qzss_iflc_isb_case(0, 0, &rejected)) {
        failure = "QZSS L1C+L5Q admitted without complete Full ISB";
    } else if (rejected.reject != IONOSPP_IFLC_REJECT_MISSING_BIAS) {
        failure = "QZSS missing Full ISB was not classified as missing bias";
    } else if (!run_qzss_iflc_isb_case(1, 0, &accepted)) {
        failure = "QZSS L1C+L5Q rejected with complete Full ISB";
    } else if (accepted.pair != IONOSPP_IFPAIR_QZS_L1_L5 ||
               accepted.slot1 != 0 || accepted.slot2 != 2) {
        failure = "QZSS L1C+L5Q bound to the wrong IF pair";
    } else if ((accepted.bias_sources & IONOSPP_BIAS_SRC_ANDROID_ISB) == 0U) {
        failure = "QZSS Full ISB was not applied to the IF pair";
    } else if (!isfinite(accepted.pseudorange) ||
               accepted.bias_variance <= 0.09) {
        failure = "QZSS Full ISB uncertainty was not propagated";
    } else {
        double expected = accepted.coeff1 * 22000000.0 +
                accepted.coeff2 * (22000010.0 +
                CLIGHT * 32.35571723422075E-9);
        if (fabs(accepted.pseudorange - expected) > 1E-6) {
            failure = "QZSS Full ISB sign or application count is incorrect";
        }
    }
    if (!failure && !run_qzss_iflc_isb_case(1, 0x01, &accepted)) {
        failure = "QZSS L1C+L5Q rejected by unrelated L1C/B health bit";
    }
    if (!failure && run_qzss_iflc_isb_case(1, 0x04, &rejected)) {
        failure = "QZSS L1C+L5Q admitted with unhealthy L5 signal";
    }
    if (!failure && rejected.reject != IONOSPP_IFLC_REJECT_SIGNAL_HEALTH) {
        failure = "QZSS unhealthy L5 was not classified as signal health";
    }
    pthread_mutex_unlock(&g_spp_engine_mu);
    return JNI_TABLE(env)->NewStringUTF(env, failure ? failure : "OK");
}

JNI_BINDING void JNICALL
Java_com_ionores_spp_IonoSppNative_setRtcmBroadcastMonitorConnected(JNIEnv *env, jclass clazz, jint connected)
{
    (void)env;
    (void)clazz;
    rtcm_monitor_set_connected((int)connected);
}

JNI_BINDING void JNICALL
Java_com_ionores_spp_IonoSppNative_setRtcmBroadcastMonitorState(JNIEnv *env, jclass clazz,
                                                                jstring state)
{
    const char *value = NULL;
    (void)clazz;
    if (state) value = JNI_TABLE(env)->GetStringUTFChars(env, state, NULL);
    rtcm_monitor_set_state(value ? value : "");
    if (value) JNI_TABLE(env)->ReleaseStringUTFChars(env, state, value);
}

JNI_BINDING void JNICALL
Java_com_ionores_spp_IonoSppNative_noteRtcmBroadcastMonitorConnectAttempt(JNIEnv *env, jclass clazz)
{
    (void)env;
    (void)clazz;
    rtcm_monitor_note_connect_attempt();
}

JNI_BINDING void JNICALL
Java_com_ionores_spp_IonoSppNative_noteRtcmBroadcastMonitorReconnect(JNIEnv *env, jclass clazz)
{
    (void)env;
    (void)clazz;
    rtcm_monitor_note_reconnect();
}

JNI_BINDING void JNICALL
Java_com_ionores_spp_IonoSppNative_setRtcmBroadcastMonitorLastError(JNIEnv *env, jclass clazz,
                                                                    jstring error)
{
    const char *value = NULL;
    (void)clazz;
    if (error) value = JNI_TABLE(env)->GetStringUTFChars(env, error, NULL);
    rtcm_monitor_set_last_error(value ? value : "");
    if (value) JNI_TABLE(env)->ReleaseStringUTFChars(env, error, value);
}

JNI_BINDING void JNICALL
Java_com_ionores_spp_IonoSppNative_feedRtcmBroadcastMonitor(JNIEnv *env, jclass clazz,
                                                            jbyteArray arr, jint offset, jint length)
{
    jbyte *p;
    jsize alen;
    (void)clazz;
    if (!arr || length <= 0) return;
    alen = JNI_TABLE(env)->GetArrayLength(env, arr);
    if (offset < 0 || (jsize)offset + (jsize)length > alen) return;
    p = JNI_TABLE(env)->GetByteArrayElements(env, arr, NULL);
    if (!p) return;
    pthread_mutex_lock(&g_spp_engine_mu);
    rtcm_monitor_feed((const unsigned char *)p + offset, (int)length);
    pthread_mutex_unlock(&g_spp_engine_mu);
    JNI_TABLE(env)->ReleaseByteArrayElements(env, arr, p, JNI_ABORT);
}

JNI_BINDING void JNICALL
Java_com_ionores_spp_IonoSppNative_setSppDebugDumpPath(JNIEnv *env, jclass clazz, jstring path)
{
    const char *p = NULL;
    (void)clazz;
    pthread_mutex_lock(&g_spp_dump_mu);
    g_spp_dump_path[0] = '\0';
    if (path) {
        p = JNI_TABLE(env)->GetStringUTFChars(env, path, NULL);
        if (p) {
            snprintf(g_spp_dump_path, sizeof(g_spp_dump_path), "%s", p);
            JNI_TABLE(env)->ReleaseStringUTFChars(env, path, p);
        }
    }
    pthread_mutex_unlock(&g_spp_dump_mu);
}

JNI_BINDING jstring JNICALL
Java_com_ionores_spp_IonoSppNative_getGimCacheSummary(JNIEnv *env, jclass clazz)
{
    char summary[1536];
    (void)clazz;
    memset(summary, 0, sizeof(summary));
    ionospp_gim_cache_get_summary(summary, (int)sizeof(summary));
    return JNI_TABLE(env)->NewStringUTF(env, summary);
}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_dumpRtcmNavSnapshot(JNIEnv *env, jclass clazz, jstring path)
{
    const char *p = NULL;
    int ok = 0;
    (void)clazz;
    if (!path) return 0;
    p = JNI_TABLE(env)->GetStringUTFChars(env, path, NULL);
    if (!p) return 0;
    ok = ionospp_rtcm_nav_dump_snapshot(p);
    JNI_TABLE(env)->ReleaseStringUTFChars(env, path, p);
    return ok ? 1 : 0;
}

JNI_BINDING jstring JNICALL
Java_com_ionores_spp_IonoSppNative_getRtcmNavPoolSummary(JNIEnv *env, jclass clazz)
{
    char summary[512];
    (void)clazz;
    memset(summary, 0, sizeof(summary));
    ionospp_rtcm_nav_get_summary(summary, (int)sizeof(summary));
    return JNI_TABLE(env)->NewStringUTF(env, summary);
}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_feedGpsL1CaEphemeris(JNIEnv *env, jclass clazz,
        jint prn, jint week, jint iode, jint iodc, jint sva, jint svh,
        jint code, jint flag, jdouble toes, jdouble toc, jdouble A, jdouble e,
        jdouble i0, jdouble OMG0, jdouble omg, jdouble M0, jdouble deln,
        jdouble OMGd, jdouble idot, jdouble crc, jdouble crs, jdouble cuc,
        jdouble cus, jdouble cic, jdouble cis, jdouble f0, jdouble f1,
        jdouble f2, jdouble tgd, jdouble fit,jdouble transmitted_tow)
{
    int ok;
    (void)env;
    (void)clazz;
    pthread_mutex_lock(&g_spp_engine_mu);
    ok = feed_gps_l1ca_ephemeris(prn, week, iode, iodc, sva, svh, code, flag,
        toes, toc, A, e, i0, OMG0, omg, M0, deln, OMGd, idot, crc, crs,
        cuc, cus, cic, cis, f0, f1, f2, tgd, fit, transmitted_tow);
    pthread_mutex_unlock(&g_spp_engine_mu);
    return ok;
}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_feedGpsL1CaIonosphericModel(JNIEnv *env, jclass clazz,
        jdouble alpha0, jdouble alpha1, jdouble alpha2, jdouble alpha3,
        jdouble beta0, jdouble beta1, jdouble beta2, jdouble beta3)
{
    double ion[8];
    (void)env;
    (void)clazz;
    ion[0] = (double)alpha0;
    ion[1] = (double)alpha1;
    ion[2] = (double)alpha2;
    ion[3] = (double)alpha3;
    ion[4] = (double)beta0;
    ion[5] = (double)beta1;
    ion[6] = (double)beta2;
    ion[7] = (double)beta3;
    pthread_mutex_lock(&g_spp_engine_mu);
    {
        int result = ionospp_android_nav_set_gps_ion(ion) ? 1 : 0;
        pthread_mutex_unlock(&g_spp_engine_mu);
        return result;
    }
}

int ionospp_android_publish_lnav_ionosphere(int constellation, int svid, int region,
        int week, double tow, const double ion[8])
{
    int sys=ionospp_android_const_to_sys(constellation),i,ok;
    if((sys!=SYS_GPS&&sys!=SYS_QZS)||!satno(sys,svid)||week<0||week>65535||
       !isfinite(tow)||tow<0||tow>=604800)return 0;
    for(i=0;i<8;i++)if(!isfinite(ion[i]))return 0;
    if(sys==SYS_QZS&&region!=ION_REGION_WIDE&&region!=ION_REGION_JAPAN)return 0;
    ok=ionospp_ion_publish(sys,ION_RECORD_KLOB,sys==SYS_QZS?region:0,"LNAV",svid,gpst2time(week,tow),ion,8);
    if(ok&&sys==SYS_GPS)ionospp_android_nav_set_gps_ion(ion);
    if(ok&&sys==SYS_QZS&&region==ION_REGION_WIDE)ionospp_android_nav_set_qzs_ion(ion);
    return ok;
}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_feedLnavIonosphere(JNIEnv *env,jclass clazz,
        jint constellation,jint svid,jint region,jint week,jdouble tow,jdoubleArray values)
{
    double ion[8];
    (void)clazz;
    if(!values||JNI_TABLE(env)->GetArrayLength(env, values)!=8)return 0;
    JNI_TABLE(env)->GetDoubleArrayRegion(env, values,0,8,ion);
    if(JNI_TABLE(env)->ExceptionCheck(env))return 0;
    return ionospp_android_publish_lnav_ionosphere(constellation,svid,region,week,tow,ion);
}
JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_feedQzssL1CaEphemeris(JNIEnv *env, jclass clazz,
        jint svid, jint week, jint iode, jint iodc, jint sva, jint health_raw,
        jint ephemeris_status, jint l2p_flag, jdouble toes, jdouble toc, jdouble ttr,
        jdouble A, jdouble e, jdouble i0, jdouble OMG0, jdouble omg, jdouble M0,
        jdouble deln, jdouble OMGd, jdouble idot, jdouble crc, jdouble crs,
        jdouble cuc, jdouble cus, jdouble cic, jdouble cis, jdouble f0,
        jdouble f1, jdouble f2, jdouble tgd, jdouble fit)
{
    (void)env;
    (void)clazz;
    const double fields[23] = {toes,toc,A,e,i0,OMG0,omg,M0,deln,OMGd,idot,crc,crs,
        cuc,cus,cic,cis,f0,f1,f2,tgd,fit,ttr};
    return ionospp_android_publish_lnav_ephemeris(4,svid,week,iode,iodc,sva,health_raw,
        ephemeris_status,l2p_flag,fields);
}

int ionospp_android_publish_lnav_ephemeris(int constellation, int svid, int week,
        int iode, int iodc, int ura, int health, int code, int flag, const double p[23])
{
    int result;
    if (constellation == 4) {
        eph_t eph;
        if (!ionospp_qzss_lnav_ephemeris(svid,week,iode,iodc,ura,health,code,flag,p,&eph)) return 0;
        pthread_mutex_lock(&g_spp_engine_mu);
        result = ionospp_android_nav_add_qzs_eph(&eph);
        pthread_mutex_unlock(&g_spp_engine_mu);
        return result != 0;
    }
    if (constellation != 1) return 0;
    pthread_mutex_lock(&g_spp_engine_mu);
    result = feed_gps_l1ca_ephemeris(svid,week,iode,iodc,ura,health,code,flag,
        p[0],p[1],p[2],p[3],p[4],p[5],p[6],p[7],p[8],p[9],p[10],p[11],
        p[12],p[13],p[14],p[15],p[16],p[17],p[18],p[19],p[20],p[21],p[22]);
    pthread_mutex_unlock(&g_spp_engine_mu);
    return result;
}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_feedQzssL1CaIonosphericModel(JNIEnv *env, jclass clazz,
        jdouble alpha0, jdouble alpha1, jdouble alpha2, jdouble alpha3,
        jdouble beta0, jdouble beta1, jdouble beta2, jdouble beta3)
{
    double ion[8];
    int result;
    (void)env;
    (void)clazz;
    ion[0] = alpha0; ion[1] = alpha1; ion[2] = alpha2; ion[3] = alpha3;
    ion[4] = beta0; ion[5] = beta1; ion[6] = beta2; ion[7] = beta3;
    pthread_mutex_lock(&g_spp_engine_mu);
    result = ionospp_android_nav_set_qzs_ion(ion) ? 1 : 0;
    pthread_mutex_unlock(&g_spp_engine_mu);
    return result;
}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_feedGalileoINavMessage(JNIEnv *env, jclass clazz,
        jint svid, jint status, jint message_id, jint submessage_id,
        jbyteArray data, jlong elapsed_realtime_ns)
{
    jbyte *bytes;
    jsize len;
    int result;
    (void)clazz;
    if (!data) {
        pthread_mutex_lock(&g_spp_engine_mu);
        result = ionospp_gal_inav_feed((int)svid, (int)status, (int)message_id,
                                       (int)submessage_id, NULL, 0,
                                       (long long)elapsed_realtime_ns);
        pthread_mutex_unlock(&g_spp_engine_mu);
        return result;
    }
    len = JNI_TABLE(env)->GetArrayLength(env, data);
    bytes = JNI_TABLE(env)->GetByteArrayElements(env, data, NULL);
    if (!bytes) return 0;
    pthread_mutex_lock(&g_spp_engine_mu);
    result = ionospp_gal_inav_feed((int)svid, (int)status, (int)message_id,
                                   (int)submessage_id,
                                   (const unsigned char *)bytes, (int)len,
                                   (long long)elapsed_realtime_ns);
    pthread_mutex_unlock(&g_spp_engine_mu);
    JNI_TABLE(env)->ReleaseByteArrayElements(env, data, bytes, JNI_ABORT);
    return result;
}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_feedGpsModernNavMessage(JNIEnv *env,jclass clazz,
        jint svid,jint type,jint status,jint sid,jbyteArray data,jlong elapsed)
{
    int len,result;jbyte *bytes;(void)clazz;
    if(!data)return 0;
    len=JNI_TABLE(env)->GetArrayLength(env, data);
    if(len!=38&&len!=75&&len!=35)return 0;
    bytes=JNI_TABLE(env)->GetByteArrayElements(env, data,NULL);if(!bytes)return 0;
    result=type==260?ionospp_gps_cnav2_feed(svid,sid,(const unsigned char *)bytes,len,elapsed):
        ionospp_gps_cnav_feed(svid,type,status,(const unsigned char *)bytes,len,elapsed);
    JNI_TABLE(env)->ReleaseByteArrayElements(env, data,bytes,JNI_ABORT);return result;
}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_feedGalileoFNavMessage(JNIEnv *env,jclass clazz,
        jint svid,jint status,jint mid,jint sid,jbyteArray data,jlong elapsed)
{
    jbyte *bytes;int result;jsize len;(void)clazz;
    if(!data)return 0;
    len=JNI_TABLE(env)->GetArrayLength(env, data);bytes=JNI_TABLE(env)->GetByteArrayElements(env, data,NULL);
    if(!bytes)return 0;
    pthread_mutex_lock(&g_spp_engine_mu);
    result=ionospp_gal_fnav_feed(svid,status,mid,sid,(const unsigned char *)bytes,len,elapsed);
    pthread_mutex_unlock(&g_spp_engine_mu);
    JNI_TABLE(env)->ReleaseByteArrayElements(env, data,bytes,JNI_ABORT);return result;
}

int ionospp_android_feed_bds(int svid, int type, int status, int message_id, int submessage_id,
        const unsigned char *data, int length, long long elapsed, int mtk_compat)
{
    int result;
    pthread_mutex_lock(&g_spp_engine_mu);
    if (type == 1283 || type == 1284) {
        result = ionospp_bds_cnav_feed(svid, type, status, message_id, submessage_id, data, length, elapsed);
    } else {
        result = ionospp_bds_d1d2_feed_with_profile(svid, type, status, message_id, submessage_id,
            data, length, elapsed, mtk_compat);
    }
    pthread_mutex_unlock(&g_spp_engine_mu);
    return result;
}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_feedBeiDouLegacyMtkCompatMessage(JNIEnv *env,jclass clazz,
        jint svid,jint type,jint status,jint mid,jint sid,jbyteArray data,jlong elapsed)
{
    int len,result;jbyte *bytes;(void)clazz;
    if(!data||(type!=1281&&type!=1282))return 0;
    len=JNI_TABLE(env)->GetArrayLength(env, data);if(len!=40)return 0;
    bytes=JNI_TABLE(env)->GetByteArrayElements(env, data,NULL);if(!bytes)return 0;
    result=ionospp_android_feed_bds(svid,type,status,mid,sid,
        (const unsigned char *)bytes,len,elapsed,1);
    JNI_TABLE(env)->ReleaseByteArrayElements(env, data,bytes,JNI_ABORT);return result;
}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_feedBeiDouNavMessage(JNIEnv *env, jclass clazz,
        jint svid, jint type, jint status, jint message_id, jint submessage_id,
        jbyteArray data, jlong elapsed_realtime_ns)
{
    jbyte *bytes;
    jsize len;
    int result;
    (void)clazz;
    if (!data) return ionospp_android_feed_bds(svid, type, status, message_id, submessage_id,
                                              NULL, 0, elapsed_realtime_ns, 0);
    len = JNI_TABLE(env)->GetArrayLength(env, data);
    bytes = JNI_TABLE(env)->GetByteArrayElements(env, data, NULL);
    if (!bytes) return 0;
    result = ionospp_android_feed_bds(svid, type, status, message_id, submessage_id,
        (const unsigned char *)bytes, len, elapsed_realtime_ns, 0);
    JNI_TABLE(env)->ReleaseByteArrayElements(env, data, bytes, JNI_ABORT);
    return result;
}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_feedGlonassL1CaMessage(JNIEnv *env, jclass clazz,
        jint svid, jint status, jint message_id, jint submessage_id,
        jbyteArray data, jlong elapsed_realtime_ns)
{
    jbyte *bytes;
    jsize len;
    int result;
    (void)clazz;
    if (!data) {
        pthread_mutex_lock(&g_spp_engine_mu);
        result = ionospp_glo_l1ca_feed((int)svid, (int)status, (int)message_id,
                                       (int)submessage_id, NULL, 0,
                                       (long long)elapsed_realtime_ns);
        pthread_mutex_unlock(&g_spp_engine_mu);
        return result;
    }
    len = JNI_TABLE(env)->GetArrayLength(env, data);
    bytes = JNI_TABLE(env)->GetByteArrayElements(env, data, NULL);
    if (!bytes) return 0;
    pthread_mutex_lock(&g_spp_engine_mu);
    result = ionospp_glo_l1ca_feed((int)svid, (int)status, (int)message_id,
                                   (int)submessage_id,
                                   (const unsigned char *)bytes, (int)len,
                                   (long long)elapsed_realtime_ns);
    pthread_mutex_unlock(&g_spp_engine_mu);
    JNI_TABLE(env)->ReleaseByteArrayElements(env, data, bytes, JNI_ABORT);
    return result;
}

int ionospp_android_update_glonass_context(int week, double tow, const int *svids,
        const double *frequencies, int count, long long elapsed)
{
    int result;
    pthread_mutex_lock(&g_spp_engine_mu);
    result = ionospp_glo_l1ca_update_context(week, tow, svids, frequencies, count, elapsed);
    pthread_mutex_unlock(&g_spp_engine_mu);
    return result;
}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_feedGlonassMeasurementContext(JNIEnv *env, jclass clazz,
        jint gps_week, jdouble gps_tow, jintArray svids,
        jdoubleArray carrier_frequency_hz, jlong elapsed_realtime_ns)
{
    jint *svid_values = NULL;
    jdouble *frequency_values = NULL;
    jsize svid_count = 0, frequency_count = 0;
    int count = 0, result;
    (void)clazz;
    if (svids) svid_count = JNI_TABLE(env)->GetArrayLength(env, svids);
    if (carrier_frequency_hz) frequency_count = JNI_TABLE(env)->GetArrayLength(env, carrier_frequency_hz);
    count = svid_count < frequency_count ? (int)svid_count : (int)frequency_count;
    if (count > 0) {
        svid_values = JNI_TABLE(env)->GetIntArrayElements(env, svids, NULL);
        frequency_values = JNI_TABLE(env)->GetDoubleArrayElements(env, carrier_frequency_hz, NULL);
        if (!svid_values || !frequency_values) {
            if (svid_values) JNI_TABLE(env)->ReleaseIntArrayElements(env, svids, svid_values, JNI_ABORT);
            if (frequency_values) JNI_TABLE(env)->ReleaseDoubleArrayElements(env, carrier_frequency_hz, frequency_values, JNI_ABORT);
            return 0;
        }
    }
    result = ionospp_android_update_glonass_context(
            (int)gps_week, (double)gps_tow,
            (const int *)svid_values, (const double *)frequency_values, count,
            (long long)elapsed_realtime_ns);
    if (svid_values) JNI_TABLE(env)->ReleaseIntArrayElements(env, svids, svid_values, JNI_ABORT);
    if (frequency_values) JNI_TABLE(env)->ReleaseDoubleArrayElements(env, carrier_frequency_hz, frequency_values, JNI_ABORT);
    return result;
}

JNI_BINDING void JNICALL
Java_com_ionores_spp_IonoSppNative_resetGlonassDecoder(JNIEnv *env, jclass clazz)
{
    (void)env;
    (void)clazz;
    ionospp_glo_l1ca_reset();
}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_feedSbasMessage(JNIEnv *env, jclass clazz,
        jint svid, jint status, jint message_type, jbyteArray data,
        jint gps_week, jint tow, jlong elapsed_realtime_ns)
{
    jbyte *bytes;
    jsize len;
    int result;
    (void)clazz;
    if (!data) {
        pthread_mutex_lock(&g_spp_engine_mu);
        result = ionospp_sbas_pool_feed((int)svid, (int)status, (int)message_type,
                                        NULL, 0, (int)gps_week, (int)tow,
                                        (long long)elapsed_realtime_ns);
        pthread_mutex_unlock(&g_spp_engine_mu);
        return result;
    }
    len = JNI_TABLE(env)->GetArrayLength(env, data);
    bytes = JNI_TABLE(env)->GetByteArrayElements(env, data, NULL);
    if (!bytes) return 0;
    pthread_mutex_lock(&g_spp_engine_mu);
    result = ionospp_sbas_pool_feed((int)svid, (int)status, (int)message_type,
                                    (const unsigned char *)bytes, (int)len,
                                    (int)gps_week, (int)tow,
                                    (long long)elapsed_realtime_ns);
    pthread_mutex_unlock(&g_spp_engine_mu);
    JNI_TABLE(env)->ReleaseByteArrayElements(env, data, bytes, JNI_ABORT);
    return result;
}

JNI_BINDING jboolean JNICALL
Java_com_ionores_spp_IonoSppNative_setRealtimeCnavCoverage(JNIEnv *env,jobject self,
        jdouble start,jdouble end)
{
    (void)env;(void)self;return ionospp_cnav_set_realtime_coverage(start,end)?JNI_TRUE:JNI_FALSE;
}
int ionospp_android_feed_sbas_reception(int prn, int status, int type,
        const unsigned char *data, int length, int week, double tow,
        long long elapsed, unsigned long long sequence, double uncertainty)
{
    int result;
    pthread_mutex_lock(&g_spp_engine_mu);
    result = ionospp_sbas_pool_feed_ex(prn, status, type, data, length, week, tow,
        elapsed, sequence, 1, IONOSPP_SBAS_TIME_RECEPTION, uncertainty);
    pthread_mutex_unlock(&g_spp_engine_mu);
    return result;
}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_feedSbasMessageV2(JNIEnv *env,jclass clazz,
        jint prn,jint status,jint type,jbyteArray data,jint week,jdouble tow,
        jlong elapsed,jlong sequence,jdouble sigma)
{
    jbyte *bytes;int ret;jsize len;(void)clazz;
    if(!data||sequence<0)return 0;len=JNI_TABLE(env)->GetArrayLength(env, data);
    bytes=JNI_TABLE(env)->GetByteArrayElements(env, data,NULL);if(!bytes)return 0;
    ret=ionospp_android_feed_sbas_reception(prn,status,type,(const unsigned char*)bytes,len,
        week,tow,elapsed,(unsigned long long)sequence,sigma);
    JNI_TABLE(env)->ReleaseByteArrayElements(env, data,bytes,JNI_ABORT);return ret;
}
JNI_BINDING void JNICALL
Java_com_ionores_spp_IonoSppNative_configureRealtimeSbasPolicy(JNIEnv *env,jclass clazz,
        jboolean test,jboolean strict)
{
    (void)env;(void)clazz;pthread_mutex_lock(&g_spp_engine_mu);
    ionospp_sbas_pool_set_policy(test,strict);pthread_mutex_unlock(&g_spp_engine_mu);
}
JNI_BINDING void JNICALL
Java_com_ionores_spp_IonoSppNative_resetSbasPool(JNIEnv *env, jclass clazz)
{
    (void)env;
    (void)clazz;
    ionospp_sbas_pool_reset();
}

JNI_BINDING jstring JNICALL
Java_com_ionores_spp_IonoSppNative_getAndroidNavPoolSummary(JNIEnv *env, jclass clazz)
{
    char pool[2048];
    char gal_decoder[1024];
    char bds_decoder[2048];
    char bds_cnav[2048];
    char bdgim_pool[1024];
    char sbas_pool[1024];
    char glo_decoder[2048];
    char summary[14336];
    char rinex_io[256];
    (void)clazz;
    memset(pool, 0, sizeof(pool));
    memset(gal_decoder, 0, sizeof(gal_decoder));
    memset(bds_decoder, 0, sizeof(bds_decoder));
    memset(bds_cnav, 0, sizeof(bds_cnav));
    memset(bdgim_pool, 0, sizeof(bdgim_pool));
    memset(sbas_pool, 0, sizeof(sbas_pool));
    memset(glo_decoder, 0, sizeof(glo_decoder));
    memset(summary, 0, sizeof(summary));
    ionospp_android_nav_get_summary(pool, (int)sizeof(pool));
    ionospp_gal_inav_get_summary(gal_decoder, (int)sizeof(gal_decoder));
    ionospp_bds_d1d2_get_summary(bds_decoder, (int)sizeof(bds_decoder));
    ionospp_bds_cnav_get_summary(bds_cnav, (int)sizeof(bds_cnav));
    ionospp_bdgim_pool_get_summary(bdgim_pool, (int)sizeof(bdgim_pool));
    ionospp_sbas_pool_get_summary(sbas_pool, (int)sizeof(sbas_pool));
    ionospp_glo_l1ca_get_summary(glo_decoder, (int)sizeof(glo_decoder));
    ionospp_rinex_logger_summary(rinex_io,sizeof(rinex_io));
    snprintf(summary, sizeof(summary), "%s,%s,%s,%s,%s,%s,%s,%s", pool, gal_decoder,
             bds_decoder, bds_cnav, bdgim_pool, sbas_pool, glo_decoder,rinex_io);
    return JNI_TABLE(env)->NewStringUTF(env, summary);
}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_startAndroidRinexObsLogger(JNIEnv *env,jclass clazz,jstring path)
{
    const char *p;int result;(void)clazz;if(!path)return 0;
    p=JNI_TABLE(env)->GetStringUTFChars(env, path,NULL);if(!p)return 0;
    result=ionospp_android_obs_start(p);JNI_TABLE(env)->ReleaseStringUTFChars(env, path,p);return result;
}
JNI_BINDING void JNICALL
Java_com_ionores_spp_IonoSppNative_stopAndroidRinexObsLogger(JNIEnv *env,jclass clazz)
{(void)env;(void)clazz;ionospp_android_obs_stop();}
JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_logAndroidRinexObs(JNIEnv *env,jclass clazz,
    jlong time,jlong full_bias,jdouble bias,jintArray systems,jintArray svids,
    jintArray bands,jintArray codes,jdoubleArray ranges,jdoubleArray phases,
    jfloatArray doppler,jfloatArray cn0,jint count,jint discontinuity)
{
    jint *sys=NULL,*sv=NULL,*band=NULL,*code=NULL;jdouble *p=NULL,*l=NULL;
    jfloat *d=NULL,*snr=NULL;int result=0;
    (void)clazz;
    if(count<=0||count>MAXRAWSIG||
       !jni_array_has_count(env,(jarray)systems,count,1)||!jni_array_has_count(env,(jarray)svids,count,1)||
       !jni_array_has_count(env,(jarray)bands,count,1)||!jni_array_has_count(env,(jarray)codes,count,1)||
       !jni_array_has_count(env,(jarray)ranges,count,1)||!jni_array_has_count(env,(jarray)phases,count,0)||
       !jni_array_has_count(env,(jarray)doppler,count,0)||!jni_array_has_count(env,(jarray)cn0,count,0))return 0;
    sys=JNI_TABLE(env)->GetIntArrayElements(env, systems,NULL);sv=JNI_TABLE(env)->GetIntArrayElements(env, svids,NULL);
    band=JNI_TABLE(env)->GetIntArrayElements(env, bands,NULL);code=JNI_TABLE(env)->GetIntArrayElements(env, codes,NULL);
    p=JNI_TABLE(env)->GetDoubleArrayElements(env, ranges,NULL);
    if(phases)l=JNI_TABLE(env)->GetDoubleArrayElements(env, phases,NULL);
    if(doppler)d=JNI_TABLE(env)->GetFloatArrayElements(env, doppler,NULL);
    if(cn0)snr=JNI_TABLE(env)->GetFloatArrayElements(env, cn0,NULL);
    if(!sys||!sv||!band||!code||!p||(phases&&!l)||(doppler&&!d)||(cn0&&!snr))goto done;
    result = ionospp_android_obs_from_signals(time, full_bias, bias, sys, sv, band, code, p, l, d, snr,
            raw_bias_context, raw_bias_count, count, discontinuity);
done:
    if(sys)JNI_TABLE(env)->ReleaseIntArrayElements(env, systems,sys,JNI_ABORT);
    if(sv)JNI_TABLE(env)->ReleaseIntArrayElements(env, svids,sv,JNI_ABORT);
    if(band)JNI_TABLE(env)->ReleaseIntArrayElements(env, bands,band,JNI_ABORT);
    if(code)JNI_TABLE(env)->ReleaseIntArrayElements(env, codes,code,JNI_ABORT);
    if(p)JNI_TABLE(env)->ReleaseDoubleArrayElements(env, ranges,p,JNI_ABORT);
    if(l)JNI_TABLE(env)->ReleaseDoubleArrayElements(env, phases,l,JNI_ABORT);
    if(d)JNI_TABLE(env)->ReleaseFloatArrayElements(env, doppler,d,JNI_ABORT);
    if(snr)JNI_TABLE(env)->ReleaseFloatArrayElements(env, cn0,snr,JNI_ABORT);
    return result;
}
JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_startAndroidRinexNavLogger(JNIEnv *env,jclass clazz,jstring path)
{
    const char *p;int result;(void)clazz;if(!path)return 0;
    p=JNI_TABLE(env)->GetStringUTFChars(env, path,NULL);if(!p)return 0;
    result=ionospp_android_rinex_start(p);JNI_TABLE(env)->ReleaseStringUTFChars(env, path,p);return result;
}
JNI_BINDING void JNICALL
Java_com_ionores_spp_IonoSppNative_stopAndroidRinexNavLogger(JNIEnv *env,jclass clazz)
{(void)env;(void)clazz;ionospp_android_rinex_stop();}

JNI_BINDING jint JNICALL
Java_com_ionores_spp_IonoSppNative_startRtcmRinexNavLogger(JNIEnv *env, jclass clazz, jstring path)
{
    const char *p = NULL;
    int ok = 0;
    (void)clazz;
    if (!path) return 0;
    p = JNI_TABLE(env)->GetStringUTFChars(env, path, NULL);
    if (!p) return 0;
    ok = ionospp_rtcm_rinex_logger_start(p);
    JNI_TABLE(env)->ReleaseStringUTFChars(env, path, p);
    return ok ? 1 : 0;
}

JNI_BINDING void JNICALL
Java_com_ionores_spp_IonoSppNative_stopRtcmRinexNavLogger(JNIEnv *env, jclass clazz)
{
    (void)env;
    (void)clazz;
    ionospp_rtcm_rinex_logger_stop();
}
