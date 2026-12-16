#include "ionospp_bds_d1d2.h"
#include "ionospp_raw_epoch.h"
#include "ionospp_android_constellation.h"
#include "ionospp_gal_inav.h"
#include "ionospp_glo_l1ca.h"
#include "ionospp_sbas_pool.h"

#include <jni.h>

#include <array>
#include <string>

namespace {
std::string handset_field(JNIEnv *env, jstring value, bool trim_space = true)
{
    if (!value) return {};
    const auto *chars = env->GetStringUTFChars(value, nullptr);
    if (!chars) return {};
    std::string field(chars);
    env->ReleaseStringUTFChars(value, chars);
    if (trim_space) {
        const auto start = field.find_first_not_of(" \t\r\n\f\v");
        if (start == std::string::npos) return {};
        field = field.substr(start, field.find_last_not_of(" \t\r\n\f\v") - start + 1);
    }
    for (char &ch : field) if (ch >= 'a' && ch <= 'z') ch -= 'a' - 'A';
    return field;
}

bool xiaomi(const std::string &manufacturer)
{
    return manufacturer == "XIAOMI" || manufacturer == "REDMI";
}

bool k60_ultra(const std::string &model)
{
    return model == "23078RKD5C" || model == "REDMI K60 ULTRA";
}

int expected_length(int type, int submessage)
{
    switch (type) {
    case 1281: case 1282: return 40;
    case 1284: return 36;
    case 1283:
        constexpr int lengths[] = {2, 75, 33};
        if (submessage >= 1 && submessage <= 3) return lengths[submessage - 1];
        break;
    }
    return -1;
}
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_IonoSppNative_feedBeiDouAndroidMessage(JNIEnv *env, jclass,
    jint svid, jint type, jint status, jint message_id, jint submessage, jbyteArray data,
    jlong elapsed, jstring manufacturer, jstring model)
{
    const int length = expected_length(type, submessage);
    if (svid < 1 || svid > 63 || length < 0 || !data || env->GetArrayLength(data) != length) return -1;
    std::array<jbyte, 75> bytes;
    env->GetByteArrayRegion(data, 0, length, bytes.data());
    bool compatibility = false;
    if (type == 1281 || type == 1282) {
        const auto maker = handset_field(env, manufacturer);
        const auto device = handset_field(env, model);
        compatibility = xiaomi(maker) && k60_ultra(device);
    }
    if (env->ExceptionCheck()) return -1;
    return ionospp_android_feed_bds(svid, type, status, message_id, submessage,
        reinterpret_cast<const unsigned char *>(bytes.data()), length, elapsed, compatibility);
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_IonoSppNative_rawObservationDevice(JNIEnv *env, jclass,
    jstring manufacturer, jstring model)
{
    if (!xiaomi(handset_field(env, manufacturer, false))) return ionospp::generic_device;
    const auto device = handset_field(env, model);
    if (device == "MI 8") return ionospp::mi8;
    return k60_ultra(device) ? ionospp::k60_ultra : ionospp::generic_device;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_IonoSppNative_validAndroidNavEnvelope(JNIEnv *, jclass, jint constellation,
    jint svid, jint submessage, jint length)
{
    switch (ionospp_android_const_to_sys(constellation)) {
    case SYS_SBS: return length == 32; // PRN and frame checks are in the decoder.
    case SYS_GLO: return length == 11 && svid >= 1 && svid <= 24 && submessage >= 1 && submessage <= 15;
    case SYS_GAL: return length >= 29 && svid >= 1 && svid <= 36; // Galileo I/NAV
    default: return false;
    }
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_IonoSppNative_recordAndroidNavDiagnostic(JNIEnv *env, jclass, jint constellation,
    jlongArray counters, jint phase, jint reported_type, jint result, jint svid, jint submessage,
    jint channels, jint updates, jboolean clock_valid)
{
    constexpr int decoded = 0, malformed = 1, no_clock = 2, measurement = 3;
    const char *prefix;
    const char *const *fields;
    int count;
    const auto system = ionospp_android_const_to_sys(constellation);
    constexpr const char *galileo[] = {"total", "inav", "fnav", "accepted", "rejected", "layout240",
        "eph_updates", "iono_updates", "last_result"};
    constexpr const char *beidou[] = {"total", "d1", "d2", "cnav1", "cnav2", "accepted",
        "rejected", "eph_updates", "iono_updates", "payload_d1", "payload_d2", "d2_as_d1", "last_result"};
    constexpr const char *glonass[] = {"total", "accepted", "rejected", "standard", "legacy",
        "duplicates", "wait_context", "eph_updates", "measurement_contexts", "channel_measurements",
        "context_eph_updates", "clock_unavailable", "last_result"};
    constexpr const char *sbas[] = {"total", "accepted", "rejected", "ignored", "mt18", "mt26",
        "parity_rebuilt", "clock_unavailable", "length_rejected", "clock_valid", "last_svid",
        "last_type", "last_result"};
    switch (system) {
    case SYS_GAL: prefix = "android_gal_nav="; fields = galileo; count = std::size(galileo); break;
    case SYS_CMP: prefix = "android_bds_nav="; fields = beidou; count = std::size(beidou); break;
    case SYS_GLO: prefix = "android_glo_nav="; fields = glonass; count = std::size(glonass); break;
    case SYS_SBS: prefix = "android_sbas="; fields = sbas; count = std::size(sbas); break;
    default: return nullptr;
    }
    if (!counters || env->GetArrayLength(counters) != count) return nullptr;
    jlong values[13]{};
    env->GetLongArrayRegion(counters, 0, count, values);
    if (env->ExceptionCheck()) return nullptr;
    const auto bit = [&](int mask) { return (result & mask) != 0; };
    if (phase >= 0) {
        switch (system) {
        case SYS_GAL:
            ++values[0];
            ++values[reported_type == 0 ? 1 : 2];
            if (phase == malformed) ++values[4];
            else if (phase == decoded) {
                ++values[bit(IONOSPP_GAL_FEED_ACCEPTED) ? 3 : 4];
                values[5] += reported_type == 0 && bit(IONOSPP_GAL_FEED_LAYOUT_240);
                values[6] += bit(IONOSPP_GAL_FEED_EPH_UPDATED);
                values[7] += bit(IONOSPP_GAL_FEED_ION_UPDATED);
                values[8] = result;
            }
            break;
        case SYS_CMP:
            ++values[0];
            if (reported_type >= 1281 && reported_type <= 1284) ++values[reported_type - 1280];
            if (phase == malformed) ++values[6];
            else if (phase == decoded) {
                ++values[bit(IONOSPP_BDS_FEED_ACCEPTED) ? 5 : 6];
                values[7] += bit(IONOSPP_BDS_FEED_EPH_UPDATED);
                values[8] += bit(IONOSPP_BDS_FEED_ION_UPDATED);
                values[9] += bit(IONOSPP_BDS_FEED_D1);
                values[10] += bit(IONOSPP_BDS_FEED_D2);
                values[11] += reported_type == 1282 && bit(IONOSPP_BDS_FEED_D1);
                values[12] = result;
            }
            break;
        case SYS_GLO:
            if (phase == measurement) {
                ++values[8];
                values[9] += channels;
                values[10] += updates > 0 ? updates : 0;
                values[7] += updates > 0 ? updates : 0;
            } else if (phase == no_clock) {
                ++values[11];
            } else {
                ++values[0];
                if (phase == malformed) ++values[2];
                else if (phase == decoded) {
                    ++values[bit(IONOSPP_GLO_FEED_ACCEPTED) ? 1 : 2];
                    values[3] += bit(IONOSPP_GLO_FEED_LAYOUT_STANDARD);
                    values[4] += bit(IONOSPP_GLO_FEED_LAYOUT_LEGACY);
                    values[5] += bit(IONOSPP_GLO_FEED_DUPLICATE);
                    values[6] += bit(IONOSPP_GLO_FEED_WAIT_CONTEXT);
                    values[7] += bit(IONOSPP_GLO_FEED_EPH_UPDATED);
                    values[12] = result;
                }
            }
            break;
        case SYS_SBS:
            ++values[0];
            values[10] = svid;
            values[11] = submessage;
            if (phase == malformed || phase == no_clock) {
                ++values[2];
                ++values[phase == malformed ? 8 : 7];
            } else if (phase == decoded) {
                ++values[bit(IONOSPP_SBAS_FEED_ACCEPTED) ? 1 : 2];
                values[3] += bit(IONOSPP_SBAS_FEED_IGNORED_TYPE);
                values[4] += bit(IONOSPP_SBAS_FEED_MT18_UPDATED);
                values[5] += bit(IONOSPP_SBAS_FEED_MT26_UPDATED);
                values[6] += bit(IONOSPP_SBAS_FEED_PARITY_REBUILT);
                values[12] = result;
            }
            break;
        }
        env->SetLongArrayRegion(counters, 0, count, values);
        if (env->ExceptionCheck()) return nullptr;
    }
    if (system == SYS_SBS) values[9] = clock_valid != JNI_FALSE;
    std::string summary(prefix);
    for (int i = 0; i < count; ++i) {
        if (i) summary += ',';
        summary += fields[i];
        summary += '=';
        summary += std::to_string(values[i]);
    }
    return env->NewStringUTF(summary.c_str());
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_IonoSppNative_recordGpsNavDiagnostic(JNIEnv *env, jclass, jlongArray counters,
    jint type, jint result)
{
    if (!counters || env->GetArrayLength(counters) != 5) return;
    jlong values[5]{};
    env->GetLongArrayRegion(counters, 0, 5, values);
    if (env->ExceptionCheck()) return;
    ++values[0];
    if (type >= 258 && type <= 260) {
        ++values[(result & 0x01) ? 2 : 3];
        values[4] += (result & 0x02) != 0;
    } else if (type != 257) {
        ++values[1];
    }
    env->SetLongArrayRegion(counters, 0, 5, values);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_IonoSppNative_gpsNavDiagnosticSummary(JNIEnv *env, jclass,
    jlongArray counters, jstring lnav, jstring pool)
{
    if (!counters || env->GetArrayLength(counters) != 5) return nullptr;
    jlong values[5]{};
    env->GetLongArrayRegion(counters, 0, 5, values);
    if (env->ExceptionCheck()) return nullptr;
    const auto append = [&](jstring text, std::string &output) {
        if (!text || env->ExceptionCheck()) return;
        const auto chars = env->GetStringUTFChars(text, nullptr);
        if (chars) {
            output += chars;
            env->ReleaseStringUTFChars(text, chars);
        }
    };
    auto summary = "android_nav=gps_l1ca,total=" + std::to_string(values[0]) +
        ",ignored_non_gps=" + std::to_string(values[1]) + ",";
    append(lnav, summary);
    summary += ",modern_logical_accepted=" + std::to_string(values[2]) +
        ",modern_layout_or_crc_rejected=" + std::to_string(values[3]) +
        ",modern_eph=" + std::to_string(values[4]) + ",";
    append(pool, summary);
    return env->ExceptionCheck() ? nullptr : env->NewStringUTF(summary.c_str());
}
