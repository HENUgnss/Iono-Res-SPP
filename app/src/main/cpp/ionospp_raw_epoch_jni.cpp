#include "ionospp_raw_epoch.h"
#include "ionospp_gnss.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <jni.h>
#include <limits>
#include <vector>

extern "C" JNIEXPORT jobjectArray JNICALL
Java_com_ionores_spp_IonoSppNative_recordedSignalCode(JNIEnv *env, jclass, jint system,
    jdouble hz, jint attribute, jint device)
{
    int level = 0;
    const int code = ionospp::recorded_signal_code(system, hz, attribute, device, level);
    const auto string = env->FindClass("java/lang/String");
    if (!string) return nullptr;
    auto result = env->NewObjectArray(2, string, nullptr);
    if (!result) return nullptr;
    const char *levels[] = {"unknown_record_only", "spp_candidate",
                            "device_compatibility_candidate", "record_only"};
    for (int i = 0; i < 2; ++i) {
        auto value = env->NewStringUTF(i ? levels[level] : code2obs(code, nullptr));
        if (!value) return nullptr;
        env->SetObjectArrayElement(result, i, value);
        env->DeleteLocalRef(value);
        if (env->ExceptionCheck()) return nullptr;
    }
    return result;
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_IonoSppNative_realtimeObservationHash(JNIEnv *env, jclass, jint count,
    jintArray systems, jintArray svids, jintArray slots, jintArray codes)
{
    uint64_t hash = UINT64_C(0xcbf29ce484222325);
    const jintArray inputs[] = {systems, svids, slots, codes};
    int lengths[4]{};
    for (int i = 0; i < 4; ++i) if (inputs[i]) lengths[i] = env->GetArrayLength(inputs[i]);
    constexpr int block_size = 64;
    for (int start = 0; start < count;) {
        const int size = std::min(count - start, block_size);
        jint rows[4][block_size]{};
        std::fill_n(rows[2], size, -1);
        for (int i = 0; i < 4; ++i) {
            const int length = std::min(lengths[i] - start, size);
            if (length > 0) env->GetIntArrayRegion(inputs[i], start, length, rows[i]);
            if (env->ExceptionCheck()) return nullptr;
        }
        for (int i = 0; i < size; ++i) {
            for (const auto &row : rows) {
                const auto value = static_cast<uint32_t>(row[i]);
                for (int shift = 0; shift < 32; shift += 8) {
                    hash ^= (value >> shift) & 255;
                    hash *= UINT64_C(0x100000001b3);
                }
            }
        }
        start += size;
    }
    char text[17];
    std::snprintf(text, sizeof(text), "%llx", static_cast<unsigned long long>(hash));
    return env->NewStringUTF(text);
}

extern "C" JNIEXPORT jdouble JNICALL
Java_com_ionores_spp_IonoSppNative_realtimePositionSigma(JNIEnv *, jclass, jboolean vertical,
    jdouble lat, jdouble lon, jdouble xx, jdouble yy, jdouble zz, jdouble xy, jdouble yz, jdouble zx)
{
    const double trace = xx + yy + zz;
    if (!std::isfinite(lat) || !std::isfinite(lon) || !(trace > 0)) return NAN;
    constexpr double radians = 3.14159265358979323846 / 180.0;
    const double phi = lat * radians, lambda = lon * radians;
    const double x = std::cos(phi) * std::cos(lambda), y = std::cos(phi) * std::sin(lambda), z = std::sin(phi);
    const double up = x*x*xx + y*y*yy + z*z*zz + 2*x*y*xy + 2*y*z*yz + 2*z*x*zx;
    const double variance = vertical ? up : trace - up;
    return std::isfinite(variance) && variance >= 0 ? std::sqrt(variance) : NAN;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_IonoSppNative_realtimeModelInputAvailable(JNIEnv *env, jclass, jstring trace)
{
    if (!trace) return false;
    const auto chars = env->GetStringUTFChars(trace, nullptr);
    if (!chars) return false;
    const bool available = std::strstr(chars, "state=VALID") || std::strstr(chars, "state=SELECTED");
    env->ReleaseStringUTFChars(trace, chars);
    return available;
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_IonoSppNative_realtimeSignalHash(JNIEnv *env, jclass, jbyteArray source)
{
    if (!source) return nullptr;
    uint64_t hash = UINT64_C(0xcbf29ce484222325);
    constexpr int block_size = 64;
    const int count = env->GetArrayLength(source);
    for (int start = 0; start < count;) {
        jbyte bytes[block_size];
        const int size = std::min(count - start, block_size);
        env->GetByteArrayRegion(source, start, size, bytes);
        if (env->ExceptionCheck()) return nullptr;
        for (int i = 0; i < size; ++i) {
            hash ^= static_cast<uint8_t>(bytes[i]);
            hash *= UINT64_C(0x100000001b3);
        }
        start += size;
    }
    char text[17];
    std::snprintf(text, sizeof(text), "%llx", static_cast<unsigned long long>(hash));
    return env->NewStringUTF(text);
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_com_ionores_spp_IonoSppNative_realtimeCoarseEcef(JNIEnv *env, jclass, jdouble lat,
    jdouble lon, jdouble altitude, jfloat accuracy, jboolean has_accuracy)
{
    if (!std::isfinite(lat) || !std::isfinite(lon) || (has_accuracy && accuracy > 10000.0f))
        return nullptr;
    if (!std::isfinite(altitude)) altitude = 0.0;
    constexpr double radians = 3.14159265358979323846 / 180.0;
    constexpr double a = 6378137.0, e2 = 6.6943799901413165e-3;
    const double latitude = lat * radians, longitude = lon * radians;
    const double sin_lat = std::sin(latitude), cos_lat = std::cos(latitude);
    const double n = a / std::sqrt(1.0 - e2 * sin_lat * sin_lat);
    const double position[] = {(n + altitude) * cos_lat * std::cos(longitude),
                               (n + altitude) * cos_lat * std::sin(longitude),
                               (n * (1.0 - e2) + altitude) * sin_lat};
    auto result = env->NewDoubleArray(3);
    if (result) env->SetDoubleArrayRegion(result, 0, 3, position);
    return result;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_IonoSppNative_realtimeCoarseSeedFresh(JNIEnv *, jclass, jlong sampled_at, jlong now)
{
    return sampled_at > 0 && now >= sampled_at && now - sampled_at <= 60000;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_IonoSppNative_alignRealtimeEpoch(JNIEnv *env, jclass, jobject epoch)
{
    using namespace ionospp;
    if (!epoch) return false;
    const auto type = env->GetObjectClass(epoch);
    const auto count_field = env->GetFieldID(type, "count", "I");
    const auto applied_field = env->GetFieldID(type, "timeAlignmentApplied", "Z");
    const auto common_field = env->GetFieldID(type, "commonTimeOffsetNanos", "D");
    const auto ranges_field = env->GetFieldID(type, "pseudorangeM", "[D");
    if (env->ExceptionCheck()) return false;
    const int count = env->GetIntField(epoch, count_field);
    if (count <= 0) return false;
    auto ranges = static_cast<jdoubleArray>(env->GetObjectField(epoch, ranges_field));
    if (env->GetBooleanField(epoch, applied_field)) {
        if (!ranges || !std::isfinite(env->GetDoubleField(epoch, common_field))) return false;
        const int size = std::min(count, env->GetArrayLength(ranges));
        if (size == 0) return false;
        double values[16];
        for (int offset = 0; offset < size; offset += 16) {
            const int length = std::min(size - offset, 16);
            env->GetDoubleArrayRegion(ranges, offset, length, values);
            if (env->ExceptionCheck()) return false;
            if (std::any_of(values, values + length, [](double p) { return std::isfinite(p); })) return true;
        }
        return false;
    }
    const auto offsets_field = env->GetFieldID(type, "rawTimeOffsetNanos", "[D");
    if (!offsets_field) return false;
    auto offsets = static_cast<jdoubleArray>(env->GetObjectField(epoch, offsets_field));
    if (!offsets) {
        env->SetBooleanField(epoch, applied_field, true);
        return true;
    }
    if (!ranges || env->GetArrayLength(offsets) < count || env->GetArrayLength(ranges) < count) return false;
    const auto phase_field = env->GetFieldID(type, "carrierPhaseCyc", "[D");
    const auto rate_field = env->GetFieldID(type, "rawPseudorangeRateMps", "[D");
    const auto doppler_field = env->GetFieldID(type, "dopplerHz", "[F");
    const auto sigma_field = env->GetFieldID(type, "pseudorangeRateUncertaintyMps", "[F");
    const auto alignment_sigma_field = env->GetFieldID(type, "timeAlignmentUncertaintyM", "[F");
    const auto flags_field = env->GetFieldID(type, "timeAlignmentFlags", "[I");
    if (env->ExceptionCheck()) return false;

    const auto read = [&](auto array, auto getter, auto missing, int size) {
        std::vector<decltype(missing)> values(size, missing);
        const int present = array ? std::min(size, env->GetArrayLength(array)) : 0;
        if (present) (env->*getter)(array, 0, present, values.data());
        return values;
    };
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const auto times = read(offsets, &JNIEnv::GetDoubleArrayRegion, nan, count);
    auto sorted = times;
    sorted.erase(std::remove_if(sorted.begin(), sorted.end(), [](double t) { return !std::isfinite(t); }), sorted.end());
    if (sorted.empty()) return false;
    std::sort(sorted.begin(), sorted.end(), [](double a, double b) {
        return a < b || (a == 0.0 && b == 0.0 && std::signbit(a) && !std::signbit(b));
    });
    const double common = sorted[sorted.size() / 2];
    auto pr = read(ranges, &JNIEnv::GetDoubleArrayRegion, nan, env->GetArrayLength(ranges));
    auto phase_array = static_cast<jdoubleArray>(env->GetObjectField(epoch, phase_field));
    auto phase = read(phase_array, &JNIEnv::GetDoubleArrayRegion, 0.0,
                      phase_array ? env->GetArrayLength(phase_array) : 0);
    const auto rates = read(static_cast<jdoubleArray>(env->GetObjectField(epoch, rate_field)),
                            &JNIEnv::GetDoubleArrayRegion, nan, count);
    const auto doppler = read(static_cast<jfloatArray>(env->GetObjectField(epoch, doppler_field)),
                              &JNIEnv::GetFloatArrayRegion, static_cast<float>(nan), count);
    const auto sigmas = read(static_cast<jfloatArray>(env->GetObjectField(epoch, sigma_field)),
                             &JNIEnv::GetFloatArrayRegion, 0.0f, count);
    if (env->ExceptionCheck()) return false;
    std::vector<jfloat> uncertainty(count);
    std::vector<jint> flags(count);
    bool usable = false;
    for (int i = 0; i < count; ++i) {
        const bool has_phase = static_cast<size_t>(i) < phase.size();
        EpochMeasurement row{};
        row.offset_ns = times[i];
        row.pr_m = pr[i];
        row.rate_mps = rates[i];
        row.phase_cycles = has_phase ? phase[i] : 0.0;
        row.doppler_hz = doppler[i];
        row.rate_sigma_mps = sigmas[i];
        align_epoch_measurement(row, common);
        pr[i] = row.pr_m;
        if (has_phase) phase[i] = row.phase_cycles;
        uncertainty[i] = row.alignment_sigma_m;
        flags[i] = row.alignment;
        usable |= std::isfinite(row.pr_m);
    }
    auto output_pr = env->NewDoubleArray(pr.size());
    auto output_phase = phase_array && output_pr ? env->NewDoubleArray(phase.size()) : nullptr;
    if (!output_pr || (phase_array && !output_phase)) return false;
    auto output_sigma = env->NewFloatArray(count);
    auto output_flags = output_sigma ? env->NewIntArray(count) : nullptr;
    if (!output_flags) return false;
    env->SetDoubleArrayRegion(output_pr, 0, pr.size(), pr.data());
    if (!phase.empty()) env->SetDoubleArrayRegion(output_phase, 0, phase.size(), phase.data());
    env->SetFloatArrayRegion(output_sigma, 0, count, uncertainty.data());
    env->SetIntArrayRegion(output_flags, 0, count, flags.data());
    if (env->ExceptionCheck()) return false;
    env->SetObjectField(epoch, ranges_field, output_pr);
    env->SetObjectField(epoch, phase_field, output_phase);
    env->SetObjectField(epoch, alignment_sigma_field, output_sigma);
    env->SetObjectField(epoch, flags_field, output_flags);
    env->SetDoubleField(epoch, common_field, common);
    env->SetBooleanField(epoch, applied_field, true);
    return usable;
}

namespace {
int android_attribute(JNIEnv *env, jstring code)
{
    if (!code) return 0;
    const auto length = env->GetStringLength(code);
    const auto chars = env->GetStringChars(code, nullptr);
    if (!chars) return -1;
    const int result = ionospp::android_code_attribute(
        {reinterpret_cast<const char16_t *>(chars), static_cast<size_t>(length)});
    env->ReleaseStringChars(code, chars);
    return result;
}

jboolean normalize_epoch(JNIEnv *env, jobject input, jobject output, jstring reference,
                         jobjectArray attributes)
{
    using namespace ionospp;
    auto *source = static_cast<const unsigned char *>(env->GetDirectBufferAddress(input));
    auto *target = static_cast<unsigned char *>(env->GetDirectBufferAddress(output));
    if (!source || !target || env->GetDirectBufferCapacity(input) < sizeof(RawClock))
        return JNI_FALSE;
    RawClock clock;
    std::memcpy(&clock, source, sizeof(clock));
    if (clock.version != raw_epoch_version || clock.count < 0)
        return JNI_FALSE;
    const jlong bytes_in = sizeof(clock) + static_cast<jlong>(clock.count) * sizeof(RawMeasurement);
    const jlong bytes_out = sizeof(EpochHeader) + static_cast<jlong>(clock.count) * sizeof(EpochMeasurement);
    if (env->GetDirectBufferCapacity(input) < bytes_in ||
        env->GetDirectBufferCapacity(output) < bytes_out) return JNI_FALSE;
    std::vector<RawMeasurement> measurements(clock.count);
    std::vector<EpochMeasurement> rows(clock.count);
    if (clock.count) std::memcpy(measurements.data(), source + sizeof(clock), bytes_in - sizeof(clock));
    if (attributes) {
        if (env->GetArrayLength(attributes) != clock.count) return JNI_FALSE;
        clock.reference_attribute = android_attribute(env, reference);
        if (env->ExceptionCheck()) return JNI_FALSE;
        for (jsize i = 0; i < clock.count; ++i) {
            const auto code = static_cast<jstring>(env->GetObjectArrayElement(attributes, i));
            if (env->ExceptionCheck()) return JNI_FALSE;
            measurements[i].attribute = android_attribute(env, code);
            if (code) env->DeleteLocalRef(code);
            if (env->ExceptionCheck()) return JNI_FALSE;
        }
    }
    EpochHeader epoch;
    if (!normalize_raw_epoch(clock, measurements.data(), epoch, rows.data())) return JNI_FALSE;
    std::memcpy(target, &epoch, sizeof(epoch));
    if (epoch.count) std::memcpy(target + sizeof(epoch), rows.data(), epoch.count * sizeof(EpochMeasurement));
    return JNI_TRUE;
}
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_IonoSppNative_normalizeRawEpoch(JNIEnv *env, jclass, jobject input, jobject output)
{
    return normalize_epoch(env, input, output, nullptr, nullptr);
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_IonoSppNative_normalizeAndroidRawEpoch(JNIEnv *env, jclass, jobject input,
    jobject output, jstring reference, jobjectArray attributes)
{
    return attributes && normalize_epoch(env, input, output, reference, attributes);
}

extern "C" JNIEXPORT jintArray JNICALL
Java_com_ionores_spp_IonoSppNative_selectRealtimeSignals(JNIEnv *env, jclass,
    jint count, jdouble mask, jintArray systems, jintArray svids, jintArray slots, jintArray codes,
    jdoubleArray ranges, jfloatArray cn0, jfloatArray sigmas, jbooleanArray isb,
    jdoubleArray phase, jfloatArray doppler, jlongArray excluded)
{
    using namespace ionospp;
    if (count < 0 || (count > max_epoch_measurements &&
        (!systems || env->GetArrayLength(systems) < count))) return nullptr;
    std::vector<EpochMeasurement> rows(count);
    const auto copy = [&](auto *input, auto default_value, auto getter, auto member) {
        using Value = decltype(default_value);
        const int size = input ? std::min(count, env->GetArrayLength(input)) : 0;
        std::vector<Value> values(count, default_value);
        if (size) (env->*getter)(input, 0, size, values.data());
        for (int i = 0; i < count; ++i) rows[i].*member = values[i];
    };
    copy(systems, jint(0), &JNIEnv::GetIntArrayRegion, &EpochMeasurement::system);
    copy(svids, jint(0), &JNIEnv::GetIntArrayRegion, &EpochMeasurement::svid);
    copy(slots, jint(-1), &JNIEnv::GetIntArrayRegion, &EpochMeasurement::slot);
    copy(codes, jint(0), &JNIEnv::GetIntArrayRegion, &EpochMeasurement::code);
    copy(ranges, jdouble(NAN), &JNIEnv::GetDoubleArrayRegion, &EpochMeasurement::pr_m);
    copy(cn0, jfloat(0), &JNIEnv::GetFloatArrayRegion, &EpochMeasurement::cn0_dbhz);
    copy(sigmas, jfloat(0), &JNIEnv::GetFloatArrayRegion, &EpochMeasurement::pr_sigma_m);
    copy(isb, jboolean(0), &JNIEnv::GetBooleanArrayRegion, &EpochMeasurement::isb_valid);
    copy(phase, jdouble(0), &JNIEnv::GetDoubleArrayRegion, &EpochMeasurement::phase_cycles);
    copy(doppler, jfloat(0), &JNIEnv::GetFloatArrayRegion, &EpochMeasurement::doppler_hz);
    std::vector<jlong> keys(excluded ? env->GetArrayLength(excluded) : 0);
    if (!keys.empty()) env->GetLongArrayRegion(excluded, 0, keys.size(), keys.data());
    if (env->ExceptionCheck()) return nullptr;
    const std::vector<uint64_t> quarantine(keys.begin(), keys.end());
    const auto selected = select_realtime_signal_indices(rows.data(), count, mask,
                                                          quarantine.data(), quarantine.size());
    std::vector<jint> result{
        selected.unique_input, selected.unique_selected, selected.bad_range,
        selected.low_cn0, selected.duplicates, selected.quarantined,
        selected.by_system[1], selected.by_system[3], selected.by_system[6],
        selected.by_system[5], selected.by_system[4]
    };
    result.insert(result.end(), selected.indices.begin(), selected.indices.end());
    jintArray output = env->NewIntArray(result.size());
    if (output) env->SetIntArrayRegion(output, 0, result.size(), result.data());
    return output;
}
