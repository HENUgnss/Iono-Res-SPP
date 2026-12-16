#include "ionospp_android_nav_clock.h"
#include "ionospp_glo_l1ca.h"

#include <jni.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <new>
#include <vector>

#include "ionospp_sbas_pool.h"

namespace {
constexpr double week_seconds = 604800.0;
constexpr jlong max_sbas_clock_age = 10000000000LL;
constexpr jint no_discontinuity = std::numeric_limits<jint>::min();

struct GpsTime {
    int week = 0;
    double tow = 0.0;
};

GpsTime to_gps_time(double seconds)
{
    const double week = std::floor(seconds / week_seconds);
    if (!(week >= 1.0 && week <= std::numeric_limits<int>::max())) return {};
    const double tow = seconds - week * week_seconds;
    if (!(tow >= 0.0 && tow < week_seconds)) return {};
    return {static_cast<int>(week), tow};
}

struct NavigationClock {
    jint discontinuity = no_discontinuity;
    GpsTime anchor{};
    jlong anchor_elapsed = 0;
    double uncertainty = -1.0;

    bool update_discontinuity(jint next)
    {
        const bool changed = discontinuity != no_discontinuity && next != discontinuity;
        discontinuity = next;
        return changed;
    }
};

NavigationClock *clock_from(jlong handle)
{
    return reinterpret_cast<NavigationClock *>(static_cast<uintptr_t>(handle));
}
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_IonoSppNative_resolveMeasurementLeapSecond(JNIEnv *, jclass,
    jint reported, jint broadcast, jlong time, jlong full_bias)
{
    if (reported >= 0 && reported <= 100) return reported;
    if (broadcast >= 0 && broadcast <= 100) return broadcast;
    jlong gps_nanos;
    if (__builtin_sub_overflow(time, full_bias, &gps_nanos)) return 18;
    if (gps_nanos < 0) return 0;
    const int64_t gps_seconds = gps_nanos / 1000000000LL + 315964800;
    const auto seconds = std::min(gps_seconds, static_cast<int64_t>(std::numeric_limits<time_t>::max()));
    const gtime_t gpst{static_cast<time_t>(seconds), 0.0};
    return static_cast<jint>(timediff(gpst, gpst2utc(gpst)));
}

extern "C" JNIEXPORT jlong JNICALL
Java_com_ionores_spp_CppNavClock_create(JNIEnv *, jclass)
{
    return reinterpret_cast<uintptr_t>(new (std::nothrow) NavigationClock);
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_CppNavClock_destroy(JNIEnv *, jclass, jlong handle)
{
    delete clock_from(handle);
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_CppNavClock_resetGlonass(JNIEnv *, jclass, jlong handle)
{
    if (auto *clock = clock_from(handle)) *clock = {};
    ionospp_glo_l1ca_reset();
}

extern "C" JNIEXPORT jintArray JNICALL
Java_com_ionores_spp_CppNavClock_updateGlonass(JNIEnv *env, jclass, jlong handle,
    jlong time, jlong full_bias, jdouble bias, jint discontinuity, jlong elapsed,
    jintArray svids, jdoubleArray frequencies)
{
    auto *clock = clock_from(handle);
    if (!clock || !svids || !frequencies) return nullptr;
    const bool reset = clock->update_discontinuity(discontinuity);
    if (reset) ionospp_glo_l1ca_reset();
    // Preserve the GLONASS adapter's double clock conversion.
    const GpsTime gps = to_gps_time((static_cast<double>(time) -
        (static_cast<double>(full_bias) + bias)) / 1.0e9);
    const jsize size = env->GetArrayLength(svids);
    if (size != env->GetArrayLength(frequencies)) return nullptr;
    jint result[4] = {gps.week > 0, reset, 0, 0};
    if (gps.week > 0) {
        std::vector<jint> ids(size);
        std::vector<jdouble> hz(size);
        if (size > 0) {
            env->GetIntArrayRegion(svids, 0, size, ids.data());
            env->GetDoubleArrayRegion(frequencies, 0, size, hz.data());
            if (env->ExceptionCheck()) return nullptr;
        }
        int count = 0;
        for (jsize i = 0; i < size; ++i) {
            if (ids[i] < 1 || ids[i] > 24 || !std::isfinite(hz[i]) || hz[i] <= 0.0) continue;
            ids[count] = ids[i];
            hz[count++] = hz[i];
        }
        result[2] = count;
        result[3] = ionospp_android_update_glonass_context(
            gps.week, gps.tow, ids.data(), hz.data(), count, elapsed);
    }
    jintArray output = env->NewIntArray(4);
    if (output) env->SetIntArrayRegion(output, 0, 4, result);
    return output;
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_CppNavClock_updateSbas(JNIEnv *, jclass, jlong handle,
    jboolean has_clock, jlong time, jlong full_bias, jdouble bias, jint discontinuity,
    jlong elapsed, jdouble uncertainty_nanos)
{
    auto *clock = clock_from(handle);
    if (!clock) return 0;
    jlong gps_nanos;
    clock->anchor = {};
    if (!has_clock || full_bias == std::numeric_limits<jlong>::min() ||
        !std::isfinite(bias) || __builtin_sub_overflow(time, full_bias, &gps_nanos)) return 0;
    clock->anchor = to_gps_time(gps_nanos * 1e-9 - bias * 1e-9);
    if (clock->anchor.week == 0) return 0;
    const bool reset = clock->update_discontinuity(discontinuity);
    if (reset) ionospp_sbas_pool_reset();
    clock->anchor_elapsed = elapsed;
    clock->uncertainty = std::isfinite(uncertainty_nanos) && uncertainty_nanos >= 0.0
        ? uncertainty_nanos * 1e-9 : -1.0;
    return reset ? 3 : 1;
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_com_ionores_spp_CppNavClock_feedSbas(JNIEnv *env, jclass, jlong handle,
    jint prn, jint status, jint type, jbyteArray data, jlong elapsed, jlong sequence)
{
    auto *clock = clock_from(handle);
    std::array<jbyte, 32> bytes;
    if (!clock || !data || env->GetArrayLength(data) != bytes.size() || sequence < 0 ||
        clock->anchor.week <= 0 || clock->anchor_elapsed <= 0 || elapsed < clock->anchor_elapsed ||
        elapsed - clock->anchor_elapsed > max_sbas_clock_age) return nullptr;
    env->GetByteArrayRegion(data, 0, bytes.size(), bytes.data());
    if (env->ExceptionCheck()) return nullptr;
    double tow = clock->anchor.tow + (elapsed - clock->anchor_elapsed) * 1e-9;
    int week = clock->anchor.week;
    if (tow >= week_seconds) {
        if (week == std::numeric_limits<int>::max()) return nullptr;
        ++week;
        tow -= week_seconds;
    }
    const int result = ionospp_android_feed_sbas_reception(prn, status, type,
        reinterpret_cast<const unsigned char *>(bytes.data()), bytes.size(),
        week, tow, elapsed, sequence, clock->uncertainty);
    const jdouble values[] = {static_cast<double>(week), tow, static_cast<double>(result)};
    jdoubleArray output = env->NewDoubleArray(3);
    if (output) env->SetDoubleArrayRegion(output, 0, 3, values);
    return output;
}
