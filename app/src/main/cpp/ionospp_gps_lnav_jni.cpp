#include "ionospp_gps_lnav.h"
#include "ionospp_android_lnav.h"

#include <jni.h>
#include <limits>
#include <mutex>
#include <new>

namespace {
constexpr int64_t week_nanos = 604800000000000LL;
constexpr double no_tow = std::numeric_limits<double>::quiet_NaN();

struct NavigationTime {
    int week = -1;
    double tow = no_tow;
    std::array<int, 4> leap{-1, 0, 0, 0};
};

NavigationTime navigation_time;
std::mutex navigation_time_mutex;

struct NavigationSession {
    explicit NavigationSession(bool qzss) : decoder(qzss), system(qzss ? 4 : 1) {}
    ionospp::GpsLnavDecoder decoder;
    const int system;
};

NavigationSession *session(jlong handle)
{
    return reinterpret_cast<NavigationSession *>(static_cast<uintptr_t>(handle));
}

jint signed_hash(uint32_t value)
{
    return value <= INT32_MAX ? static_cast<jint>(value) :
        static_cast<jint>(static_cast<int64_t>(value) - (INT64_C(1) << 32));
}
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_IonoSppNative_observeLnavClock(JNIEnv *, jclass, jlong time, jlong full_bias)
{
    jlong gps_nanos;
    if (__builtin_sub_overflow(time, full_bias, &gps_nanos) || gps_nanos < 0) return;
    const auto week = gps_nanos / week_nanos;
    if (week >= 65536) return;
    std::lock_guard<std::mutex> lock(navigation_time_mutex);
    navigation_time.week = static_cast<int>(week);
    navigation_time.tow = (gps_nanos % week_nanos) * 1e-9;
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_IonoSppNative_ensureLnavLiveAnchor(JNIEnv *, jclass, jlong wall_ms)
{
    constexpr int64_t gps_epoch_ms = 315964800000LL;
    constexpr int64_t week_ms = 604800000LL;
    if (wall_ms < gps_epoch_ms) return;
    const auto week = (wall_ms - gps_epoch_ms) / week_ms;
    if (week >= 65536) return;
    std::lock_guard<std::mutex> lock(navigation_time_mutex);
    if (navigation_time.week < 0) navigation_time.week = static_cast<int>(week);
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_IonoSppNative_lnavBroadcastLeap(JNIEnv *, jclass)
{
    std::lock_guard<std::mutex> lock(navigation_time_mutex);
    return navigation_time.leap[0];
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_IonoSppNative_setRecordedLnavWeek(JNIEnv *, jclass, jint week, jboolean reset)
{
    std::lock_guard<std::mutex> lock(navigation_time_mutex);
    if (reset) navigation_time = {};
    if (week >= 0 && week < 65536) {
        navigation_time.week = week;
        navigation_time.tow = no_tow;
    }
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_CppGpsLnav_decodeFrame(JNIEnv *env, jclass, jbyteArray source,
                                          jboolean parity_first_only, jintArray metadata,
                                          jdoubleArray fields)
{
    std::array<jbyte, 40> bytes;
    if (!source || env->GetArrayLength(source) != bytes.size() ||
        !metadata || env->GetArrayLength(metadata) != 16 ||
        !fields || env->GetArrayLength(fields) != 31) return 0;
    env->GetByteArrayRegion(source, 0, bytes.size(), bytes.data());
    if (env->ExceptionCheck()) return 0;
    const auto frame = ionospp::decode_gps_lnav(
        reinterpret_cast<const uint8_t *>(bytes.data()), bytes.size(), parity_first_only);
    const jint header[] = {frame.subframe, frame.issue, frame.sow, frame.week10,
        frame.ura, frame.health, frame.code, frame.flag, signed_hash(frame.frame_hash),
        frame.page18, signed_hash(frame.page_hash), frame.leap[0], frame.leap[1],
        frame.leap[2], frame.leap[3], frame.parity_first_structure};
    env->SetIntArrayRegion(metadata, 0, 16, header);
    if (frame.layout != ionospp::LnavLayout::invalid) {
        env->SetDoubleArrayRegion(fields, 0, frame.eph.size(), frame.eph.data());
        if (frame.page18)
            env->SetDoubleArrayRegion(fields, frame.eph.size(), frame.ion.size(), frame.ion.data());
    }
    return static_cast<jint>(frame.layout);
}

extern "C" JNIEXPORT jlong JNICALL
Java_com_ionores_spp_CppLnavSession_create(JNIEnv *, jclass, jboolean qzss)
{
    return reinterpret_cast<uintptr_t>(new (std::nothrow) NavigationSession(qzss != JNI_FALSE));
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_CppLnavSession_destroy(JNIEnv *, jclass, jlong handle)
{
    delete session(handle);
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_CppLnavSession_feedNative(JNIEnv *env, jclass, jlong handle,
    jint svid, jint status, jint subframe, jbyteArray data)
{
    auto *state = session(handle);
    if (!state) return 0;
    const int length = data ? env->GetArrayLength(data) : 0;
    std::array<jbyte, 40> bytes{};
    if (length == 40) env->GetByteArrayRegion(data, 0, 40, bytes.data());
    if (env->ExceptionCheck()) return 0;
    {
        std::lock_guard<std::mutex> lock(navigation_time_mutex);
        state->decoder.set_clock(navigation_time.week, navigation_time.tow);
    }
    const int system = state->system;
    const ionospp::GpsLnavDecoder::EphemerisSink ephemeris = [system](const ionospp::LnavEphemeris &e) {
        return ionospp_android_publish_lnav_ephemeris(system, e.prn, e.week, e.iode, e.iodc,
            e.ura, e.health, e.code, e.flag, e.fields.data()) != 0;
    };
    const ionospp::GpsLnavDecoder::IonosphereSink ionosphere = [system](int prn, int week, double tow,
        const std::array<double, 8> &values) {
        return ionospp_android_publish_lnav_ionosphere(system, prn, system == 4 ? 2 : 0,
            week, tow, values.data()) != 0;
    };
    std::array<int, 4> leap{-1, 0, 0, 0};
    const int flags = state->decoder.feed(svid, status,
        length == 40 ? reinterpret_cast<const uint8_t *>(bytes.data()) : nullptr,
        length, ephemeris, ionosphere, subframe, &leap);
    if (system == 1 && leap[0] >= 0 && leap[0] <= 100) {
        if (leap[3] < 0 || leap[3] > 100) leap[3] = leap[0];
        std::lock_guard<std::mutex> lock(navigation_time_mutex);
        navigation_time.leap = leap;
    }
    return flags;
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_CppLnavSession_summaryNative(JNIEnv *env, jclass, jlong handle)
{
    const auto *state = session(handle);
    return env->NewStringUTF(state ? state->decoder.summary().c_str() : "");
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_CppLnavSession_hasEphemerisNative(JNIEnv *, jclass, jlong handle)
{
    const auto *state = session(handle);
    return state && state->decoder.has_ephemeris() ? JNI_TRUE : JNI_FALSE;
}
