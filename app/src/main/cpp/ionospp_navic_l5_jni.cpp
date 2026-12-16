#include <jni.h>

#include "ionospp_navic_l5.h"

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_IonoSppNative_feedNavicL5(JNIEnv *env, jclass, jint svid, jint status,
    jint subframe, jbyteArray data, jlong elapsed_ns, jlong utc_ms)
{
    unsigned char words[40];
    if (!data || env->GetArrayLength(data) != sizeof(words) || utc_ms <= 0) return 0;
    env->GetByteArrayRegion(data, 0, sizeof(words), reinterpret_cast<jbyte *>(words));
    if (env->ExceptionCheck()) return 0;
    gtime_t utc{};
    utc.time = static_cast<time_t>(utc_ms / 1000);
    utc.sec = (utc_ms % 1000) * 0.001;
    return ionospp::feed_navic_l5(svid, status, subframe, words, sizeof(words), elapsed_ns, utc2gpst(utc));
}
