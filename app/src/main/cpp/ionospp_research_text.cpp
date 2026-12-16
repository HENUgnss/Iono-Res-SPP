#include <jni.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

#include "ionospp_sha256.h"
#include "ionospp_raw_epoch.h"
#include "ionospp_gnss.h"

namespace {
std::u16string read_text(JNIEnv *env, jstring value)
{
    if (!value) return {};
    const auto chars = env->GetStringChars(value, nullptr);
    if (!chars) return {};
    std::u16string text(chars, chars + env->GetStringLength(value));
    env->ReleaseStringChars(value, chars);
    return text;
}

class JavaFields {
public:
    JavaFields(JNIEnv *env, jobject object) : env_(env), object_(object),
        type_(object && !env->ExceptionCheck() ? env->GetObjectClass(object) : nullptr) {}

    jobject object(const char *name, const char *signature) const {
        const auto field = id(name, signature);
        return field ? env_->GetObjectField(object_, field) : nullptr;
    }
    jlong long_value(const char *name) const {
        const auto field = id(name, "J");
        return field ? env_->GetLongField(object_, field) : 0;
    }
    jint int_value(const char *name) const {
        const auto field = id(name, "I");
        return field ? env_->GetIntField(object_, field) : 0;
    }
    double double_value(const char *name) const {
        const auto field = id(name, "D");
        return field ? env_->GetDoubleField(object_, field) : NAN;
    }
    bool boolean(const char *name) const {
        const auto field = id(name, "Z");
        return field && env_->GetBooleanField(object_, field);
    }
    jstring string(const char *name) const {
        return static_cast<jstring>(object(name, "Ljava/lang/String;"));
    }
private:
    JNIEnv *env_;
    jobject object_;
    jclass type_;
    jfieldID id(const char *name, const char *signature) const {
        return type_ && !env_->ExceptionCheck() ? env_->GetFieldID(type_, name, signature) : nullptr;
    }
};

jstring java_text(JNIEnv *env, std::u16string_view text)
{
    return env->ExceptionCheck() ? nullptr :
        env->NewString(reinterpret_cast<const jchar *>(text.data()), text.size());
}

void append_json_string(std::u16string &output, std::u16string_view value, bool android_json = false)
{
    constexpr std::u16string_view hex = u"0123456789abcdef";
    output += u'"';
    for (char16_t ch : value) {
        switch (ch) {
        case u'\\': output += u"\\\\"; break;
        case u'"': output += u"\\\""; break;
        case u'\r': output += u"\\r"; break;
        case u'\n': output += u"\\n"; break;
        case u'\t': output += u"\\t"; break;
        default:
            if (android_json && ch == u'/') output += u"\\/";
            else if (android_json && ch == u'\b') output += u"\\b";
            else if (android_json && ch == u'\f') output += u"\\f";
            else if (ch < 0x20) {
                output += u"\\u00";
                output += hex[ch >> 4];
                output += hex[ch & 15];
            } else output += ch;
        }
    }
    output += u'"';
}

std::u16string integer(jlong value)
{
    const auto ascii = std::to_string(value);
    return {ascii.begin(), ascii.end()};
}

std::u16string_view trim(std::u16string_view value)
{
    while (!value.empty() && value.front() <= u' ') value.remove_prefix(1);
    while (!value.empty() && value.back() <= u' ') value.remove_suffix(1);
    return value;
}

bool mark_once(JNIEnv *env, jobject set, jobject value)
{
    if (!set || !value || env->ExceptionCheck()) return false;
    const auto type = env->FindClass("java/util/Set");
    const auto add = type ? env->GetMethodID(type, "add", "(Ljava/lang/Object;)Z") : nullptr;
    return add && env->CallBooleanMethod(set, add, value);
}

std::string hash_bytes(JNIEnv *env, jbyteArray data)
{
    if (!data) return {};
    std::string bytes(env->GetArrayLength(data), '\0');
    if (!bytes.empty())
        env->GetByteArrayRegion(data, 0, bytes.size(), reinterpret_cast<jbyte *>(bytes.data()));
    return env->ExceptionCheck() ? std::string{} : ionospp::sha256_bytes(bytes);
}

void append_csv_field(std::u16string &output, std::u16string_view value, bool force_quotes = false)
{
    const bool enclose = force_quotes || value.find_first_of(u",\"") != std::u16string_view::npos;
    if (enclose) output += u'"';
    for (char16_t ch : value) {
        if (ch == u'"') output += u'"';
        output += ch == u'\r' || ch == u'\n' ? u' ' : ch;
    }
    if (enclose) output += u'"';
}

class RealtimeRow {
public:
    RealtimeRow(JNIEnv *e, jint schema, jstring session) : env(e), output(integer(schema)) { text(session); }
    void cell(std::u16string_view val, bool quoted = false) {
        output += u',';
        append_csv_field(output, val, quoted);
    }
    void text(jstring val, bool local = false) {
        if (!env->ExceptionCheck()) cell(read_text(env, val), val != nullptr);
        if (local && val) env->DeleteLocalRef(val);
    }
    void number(jlong val) { cell(integer(val)); }
    void positive(jlong val) { if (val > 0) number(val); else cell({}); }
    void decimal(jclass encoder, jmethodID format, double val) {
        if (env->ExceptionCheck()) return;
        const auto str = std::isfinite(val) && format ?
            static_cast<jstring>(env->CallStaticObjectMethod(encoder, format, val)) : nullptr;
        if (!env->ExceptionCheck()) cell(read_text(env, str));
        if (str) env->DeleteLocalRef(str);
    }
    void enum_name(jobject val, std::u16string_view if_null) {
        if (env->ExceptionCheck()) return;
        if (!val) { cell(if_null, true); return; }
        const auto type = env->FindClass("java/lang/Enum");
        const auto name = type ? env->GetMethodID(type, "name", "()Ljava/lang/String;") : nullptr;
        if (name) text(static_cast<jstring>(env->CallObjectMethod(val, name)), true);
        env->DeleteLocalRef(val);
    }
    jstring finish() const { return java_text(env, output); }
private:
    JNIEnv *env;
    std::u16string output;
};

void append_unquoted_fields(JNIEnv *env, std::u16string &output, jobjectArray fields)
{
    const auto object = env->FindClass("java/lang/Object");
    if (!object) return;
    const auto to_string = env->GetMethodID(object, "toString", "()Ljava/lang/String;");
    if (!to_string) return;
    const jsize count = env->GetArrayLength(fields);
    for (jsize i = 0; i < count; ++i) {
        output += u',';
        const auto field = env->GetObjectArrayElement(fields, i);
        if (env->ExceptionCheck()) return;
        if (!field) continue;
        const auto value = static_cast<jstring>(env->CallObjectMethod(field, to_string));
        if (env->ExceptionCheck()) return;
        output += read_text(env, value);
        if (value) env->DeleteLocalRef(value);
        env->DeleteLocalRef(field);
    }
}
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_rawMeasurementLine(JNIEnv *env, jclass,
                                                     jobjectArray measurement, jobjectArray reference)
{
    if (!measurement || !reference || env->GetArrayLength(measurement) != 37 ||
        env->GetArrayLength(reference) != 3) return nullptr;
    std::u16string output = u"Raw";
    append_unquoted_fields(env, output, measurement);
    if (env->ExceptionCheck()) return nullptr;
    // Reserved extension fields in the legacy raw measurement log schema.
    output.append(16, u',');
    append_unquoted_fields(env, output, reference);
    return java_text(env, output);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_navigationLine(JNIEnv *env, jclass, jint svid,
    jint type, jint status, jint message, jint submessage, jbyteArray payload)
{
    if (!payload) return nullptr;
    std::u16string output = u"Nav";
    for (const auto field : {svid, type, status, message, submessage}) output += u',' + integer(field);
    std::vector<jbyte> data(env->GetArrayLength(payload));
    if (!data.empty()) env->GetByteArrayRegion(payload, 0, data.size(), data.data());
    if (env->ExceptionCheck()) return nullptr;
    for (const auto byte : data) output += u',' + integer(byte);
    return java_text(env, output);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_rawCallbackRow(JNIEnv *env, jclass encoder, jstring type,
                                                jobjectArray values)
{
    if (!type || !values) return nullptr;
    auto output = read_text(env, type);
    if (env->ExceptionCheck()) return nullptr;
    const bool fix = output == u"Fix", status = output == u"Status";
    if (!fix && !status) {
        append_unquoted_fields(env, output, values);
        return java_text(env, output);
    }
    const auto object = env->FindClass("java/lang/Object");
    const auto to_string = object ? env->GetMethodID(object, "toString", "()Ljava/lang/String;") : nullptr;
    if (!to_string) return nullptr;
    const auto number = env->FindClass("java/lang/Number");
    const auto double_value = number ? env->GetMethodID(number, "doubleValue", "()D") : nullptr;
    if (!double_value) return nullptr;
    const auto format = env->GetStaticMethodID(encoder, "diagnosticNumber", "(DI)Ljava/lang/String;");
    if (!format) return nullptr;
    for (jsize i = 0, count = env->GetArrayLength(values); i < count; ++i) {
        output += u',';
        const auto field = env->GetObjectArrayElement(values, i);
        if (env->ExceptionCheck()) return nullptr;
        if (!field) continue;
        const jint precision = fix && (i == 1 || i == 2) ? 10 : status && i >= 6 && i <= 8 ? 2 : 0;
        jstring encoded;
        if (precision) {
            const auto val = env->CallDoubleMethod(field, double_value);
            if (env->ExceptionCheck()) return nullptr;
            encoded = static_cast<jstring>(env->CallStaticObjectMethod(encoder, format, val, precision));
        } else {
            encoded = static_cast<jstring>(env->CallObjectMethod(field, to_string));
        }
        if (env->ExceptionCheck()) return nullptr;
        output += read_text(env, encoded);
        if (encoded) env->DeleteLocalRef(encoded);
        env->DeleteLocalRef(field);
    }
    return java_text(env, output);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_rawNmeaRow(JNIEnv *env, jclass, jstring sentence, jlong timestamp)
{
    const auto message = read_text(env, sentence);
    return java_text(env, u"NMEA," + std::u16string(trim(message)) + u',' + integer(timestamp));
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_rawSignalSupportRow(JNIEnv *env, jclass, jint system,
    jint svid, jdouble carrier, jstring code_type, jint device, jobject seen)
{
    const auto raw = read_text(env, code_type);
    if (env->ExceptionCheck()) return nullptr;
    const double bucket = std::floor(carrier / 10000.0 + 0.5);
    const jlong rounded = std::isnan(bucket) ? 0 :
        bucket >= 0x1p63 ? INT64_MAX : bucket <= -0x1p63 ? INT64_MIN : static_cast<jlong>(bucket);
    const auto key = integer(system) + u':' + integer(svid) + u':' + integer(rounded) +
        u':' + (code_type ? raw : u"null");
    if (!mark_once(env, seen, java_text(env, key)) || env->ExceptionCheck()) return nullptr;
    const int chr = ionospp::android_code_attribute(raw);
    int level = 0;
    const auto rinex = ionospp::recorded_signal_code(system, carrier, chr, device, level);
    constexpr std::u16string_view levels[] = {u"unknown_record_only", u"spp_candidate",
        u"device_compatibility_candidate", u"record_only"};
    auto output = u"SignalSupport," + integer(system) + u',' + integer(svid) + u',';
    if (std::isfinite(carrier)) {
        const auto doubles = env->FindClass("java/lang/Double");
        const auto number = doubles ? env->GetStaticMethodID(doubles, "toString", "(D)Ljava/lang/String;") : nullptr;
        if (!number) return nullptr;
        const auto text = static_cast<jstring>(env->CallStaticObjectMethod(doubles, number, carrier));
        if (env->ExceptionCheck()) return nullptr;
        output += read_text(env, text);
    }
    output += u',';
    append_csv_field(output, raw, true);
    output += u',';
    for (auto ch = code2obs(rinex, nullptr); *ch; ++ch) output += static_cast<char16_t>(*ch);
    output += u',';
    output += levels[level];
    return java_text(env, output);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_firstModelInputDetail(JNIEnv *env, jclass, jint model,
                                                       jstring epoch, jstring trace, jobject seen)
{
    const auto state = read_text(env, trace);
    if (env->ExceptionCheck() || state.empty()) return nullptr;
    if (state.find(u"state=VALID") == state.npos && state.find(u"state=SELECTED") == state.npos)
        return nullptr;
    const auto integer_type = env->FindClass("java/lang/Integer");
    const auto box = integer_type ? env->GetStaticMethodID(integer_type, "valueOf", "(I)Ljava/lang/Integer;") : nullptr;
    if (!box) return nullptr;
    const auto value = env->CallStaticObjectMethod(integer_type, box, model);
    if (env->ExceptionCheck() || !mark_once(env, seen, value) || env->ExceptionCheck()) return nullptr;
    return java_text(env, u"model=" + integer(model) + u" epoch=" + read_text(env, epoch) + u' ' + state);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_rawIngressLine(JNIEnv *env, jclass, jlong sequence,
    jlong utc, jlong elapsed, jstring hash)
{
    return java_text(env, u"RawIngress," + integer(sequence) + u',' + integer(utc) +
                     u',' + integer(elapsed) + u',' + (hash ? read_text(env, hash) : u"null"));
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_navigationMetadata(JNIEnv *env, jclass, jlong sequence,
    jlong utc, jlong elapsed, jint sdk, jlong write_utc, jlong write_elapsed, jlong ingress, jstring hash)
{
    return java_text(env, u"NavMeta," + integer(sequence) + u',' + integer(utc) + u',' +
        integer(elapsed) + u',' + integer(sdk) + u"\nNavWriteMeta," + integer(sequence) + u',' +
        integer(write_utc) + u',' + integer(write_elapsed) + u',' + integer(ingress) +
        u',' + (hash ? read_text(env, hash) : u"null"));
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_rawSppResult(JNIEnv *env, jclass encoder, jlong utc,
    jstring state, jint ok, jboolean success, jobject row, jlong elapsed, jstring nav, jstring message)
{
    const auto type = row ? env->GetObjectClass(row) : nullptr;
    if (env->ExceptionCheck()) return nullptr;
    const auto format = env->GetStaticMethodID(encoder, "diagnosticNumber", "(DI)Ljava/lang/String;");
    if (!format) return nullptr;
    std::u16string output = u"SppResult," + integer(utc) + u',' + read_text(env, state) + u',' +
                            integer(ok) + u',' + integer(success != 0);
    const auto whole = [&](const char *name) {
        if (env->ExceptionCheck()) return;
        const auto field = type ? env->GetFieldID(type, name, "I") : nullptr;
        if (!env->ExceptionCheck()) output += u',' + integer(field ? env->GetIntField(row, field) : 0);
    };
    const auto decimal = [&](const char *name, jint precision) {
        if (env->ExceptionCheck()) return;
        const auto field = type ? env->GetFieldID(type, name, "D") : nullptr;
        if (env->ExceptionCheck()) return;
        const auto val = static_cast<jstring>(env->CallStaticObjectMethod(encoder, format,
            field ? env->GetDoubleField(row, field) : 0.0, precision));
        if (!env->ExceptionCheck()) output += u',' + read_text(env, val);
        if (val) env->DeleteLocalRef(val);
    };
    const auto string_field = [&](const char *name) -> jstring {
        if (!type || env->ExceptionCheck()) return nullptr;
        const auto field = env->GetFieldID(type, name, "Ljava/lang/String;");
        return field ? static_cast<jstring>(env->GetObjectField(row, field)) : nullptr;
    };
    whole("nsat");
    decimal("lat", 10);
    decimal("lon", 10);
    decimal("height", 4);
    output += u',' + integer(elapsed);
    constexpr const char *fields[] = {"usedGps", "usedGlo", "usedGal", "usedBds", "usedQzs",
        "noEphGps", "noEphGlo", "noEphGal", "noEphBds", "noEphQzs", "iflcPlanValid",
        "iflcRejectNoPair", "iflcRejectNoEph", "iflcRejectClockRef", "iflcRejectMissingBias",
        "iflcRejectSignalHealth", "iflcRejectVariance", "iflcGalFnav", "iflcGalInav",
        "iflcBdsModern", "iflcBdsLegacy", "iflcBdsB1cB2a", "iflcBdsB1iB2a", "iflcBdsB1iB3i",
        "iflcBdsB1iB2i", "iflcBdsLegacyFallback", "ifSfClassification", "ifSfSuspect", "ifSeedRetry"};
    for (const auto name : fields) whole(name);
    for (const auto name : {"ifSfDeltaM", "ifSfHorizontalM", "ifSfVerticalM", "ifSfDiagnosticLimitM"})
        decimal(name, 3);
    const auto model = string_field("modelName");
    const auto error = string_field("errorMsg");
    const auto diagnostic = string_field("diagMsg");
    if (env->ExceptionCheck()) return nullptr;
    for (const auto value : {model, nav, error ? error : message, diagnostic}) {
        output += u',';
        append_csv_field(output, read_text(env, value), true);
        if (env->ExceptionCheck()) return nullptr;
    }
    return java_text(env, output);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_debugEpochRow(JNIEnv *env, jclass, jlong time, jstring state,
                                               jobject stats, jstring message)
{
    if (!stats) return nullptr;
    const auto type = env->GetObjectClass(stats);
    if (!type) return nullptr;
    auto output = integer(time) + u',' + read_text(env, state);
    for (const auto name : {"inputSlots", "filteredSlots", "uniqueInputSats", "uniqueFilteredSats",
                            "dropLowCn0", "dropBadPseudorange", "dropDuplicateFreq", "gps", "glo",
                            "gal", "bds", "qzs", "bdsB1iCodeFallback", "bdsB2aCodeFallback",
                            "bdsUnsupportedCode"}) {
        if (env->ExceptionCheck()) return nullptr;
        const auto field = env->GetFieldID(type, name, "I");
        if (!field) return nullptr;
        output += u',' + integer(env->GetIntField(stats, field));
    }
    output += u',';
    append_csv_field(output, read_text(env, message), true);
    output += u'\n';
    return java_text(env, output);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_debugSppRow(JNIEnv *env, jclass encoder, jlong time, jint ok,
    jobject row, jlong elapsed, jstring message)
{
    const auto type = row ? env->GetObjectClass(row) : nullptr;
    if (env->ExceptionCheck()) return nullptr;
    const auto format = env->GetStaticMethodID(encoder, "diagnosticNumber", "(DI)Ljava/lang/String;");
    if (!format) return nullptr;
    auto output = integer(time) + u',' + integer(ok);
    const auto number = [&](const char *name) {
        const auto field = !env->ExceptionCheck() && type ? env->GetFieldID(type, name, "I") : nullptr;
        return field ? env->GetIntField(row, field) : 0;
    };
    output += u',' + integer(number("nsat"));
    for (const auto name : {"lat", "lon", "height", "x", "y", "z"}) {
        if (env->ExceptionCheck()) return nullptr;
        const auto field = type ? env->GetFieldID(type, name, "D") : nullptr;
        if (env->ExceptionCheck()) return nullptr;
        const jint precision = name[0] == 'l' ? 10 : 4;
        const auto text = static_cast<jstring>(env->CallStaticObjectMethod(encoder, format,
            field ? env->GetDoubleField(row, field) : 0.0, precision));
        if (env->ExceptionCheck()) return nullptr;
        output += u',' + read_text(env, text);
        if (text) env->DeleteLocalRef(text);
    }
    output += u',' + integer(elapsed) + u',';
    if (type) {
        constexpr std::u16string_view names[] = {u"unavailable", u"ok", u"insufficient", u"lsq_error", u"no_converge"};
        const auto code = number("dopplerStatus");
        output += code > 0 && static_cast<size_t>(code) < std::size(names) ? names[code] : names[0];
    }
    for (const auto field : {"usedGps", "usedGlo", "usedGal", "usedBds", "usedQzs",
                             "iflcPlanValid", "iflcGalFnav", "iflcGalInav", "iflcBdsModern",
                             "iflcBdsLegacy", "iflcBdsB1cB2a", "iflcBdsB1iB2a", "iflcBdsB1iB3i",
                             "iflcBdsB1iB2i", "iflcBdsLegacyFallback"})
        output += u',' + integer(number(field));
    if (env->ExceptionCheck()) return nullptr;
    output += u',';
    append_csv_field(output, read_text(env, message), true);
    output += u'\n';
    return java_text(env, output);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_firstIonInputTrace(JNIEnv *env, jclass, jobjectArray series)
{
    if (!series) return env->NewStringUTF("");
    const auto type = env->FindClass("com/ionores/spp/SppResult");
    if (!type) return nullptr;
    const auto trace = env->GetFieldID(type, "ionInputTrace", "Ljava/lang/String;");
    if (!trace) return nullptr;
    for (jsize i = 0, count = env->GetArrayLength(series); i < count; ++i) {
        const auto row = env->GetObjectArrayElement(series, i);
        if (env->ExceptionCheck()) return nullptr;
        if (!row) continue;
        const auto value = static_cast<jstring>(env->GetObjectField(row, trace));
        env->DeleteLocalRef(row);
        if (env->ExceptionCheck()) return nullptr;
        if (!value) continue;
        const auto text = read_text(env, value);
        if (std::any_of(text.begin(), text.end(), [](char16_t ch) { return ch > u' '; }))
            return value;
        env->DeleteLocalRef(value);
    }
    return env->NewStringUTF("");
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_postManifest(JNIEnv *env, jclass encoder,
    jobjectArray values, jintArray counts, jdouble elevation, jboolean absolute)
{
    if (!values || env->GetArrayLength(values) != 13 || !counts || env->GetArrayLength(counts) != 7)
        return nullptr;
    jint metrics[7];
    env->GetIntArrayRegion(counts, 0, 7, metrics);
    const auto numeric = env->GetStaticMethodID(encoder, "fixed", "(D)Ljava/lang/String;");
    if (!numeric || env->ExceptionCheck()) return nullptr;
    std::u16string output = u"key,value\n";
    const auto row = [&](std::u16string_view key, std::u16string_view value) {
        output += key;
        output += u',';
        append_csv_field(output, value);
        output += u'\n';
    };
    const auto string_row = [&](std::u16string_view key, int i) {
        if (env->ExceptionCheck()) return;
        const auto value = static_cast<jstring>(env->GetObjectArrayElement(values, i));
        row(key, read_text(env, value));
        if (value) env->DeleteLocalRef(value);
    };
    const auto number_row = [&](std::u16string_view key, double number) {
        if (env->ExceptionCheck()) return;
        const auto value = std::isfinite(number) ? static_cast<jstring>(
            env->CallStaticObjectMethod(encoder, numeric, number)) : nullptr;
        if (!env->ExceptionCheck()) row(key, read_text(env, value));
        if (value) env->DeleteLocalRef(value);
    };
    string_row(u"run_id", 0);
    string_row(u"source_fingerprint", 1);
    string_row(u"build_utc", 2);
    row(u"bdsk_policy_basis", u"ENGINEERING_POLICY");
    string_row(u"bdsk_policy_and_first_selection", 3);
    string_row(u"observation_file", 4);
    string_row(u"navigation_file", 5);
    string_row(u"cnav_file", 6);
    string_row(u"ionex_file", 7);
    row(u"ionex_header_dcb_policy", u"common-session_when_IONEX_is_loaded");
    string_row(u"sbas_file", 8);
    string_row(u"external_dcb_mode", 9);
    string_row(u"external_dcb_file", 10);
    string_row(u"truth_file", 11);
    number_row(u"elevation_mask_deg", elevation);
    row(u"navsys_mask", integer(metrics[0]));
    row(u"base_model_mask", integer(metrics[1]));
    row(u"selected_model_count", integer(metrics[2]));
    row(u"input_epoch_count", integer(metrics[3]));
    row(u"common_epoch_count", integer(metrics[4]));
    number_row(u"common_epoch_coverage", metrics[3] > 0 ?
        static_cast<double>(metrics[4]) / metrics[3] : std::numeric_limits<double>::quiet_NaN());
    row(u"epoch_model_rows", integer(metrics[5]));
    row(u"expected_epoch_model_rows", integer(metrics[6]));
    row(u"row_invariant_ok", metrics[5] == metrics[6] ? u"1" : u"0");
    string_row(u"reference_source", 12);
    row(u"absolute_reference", absolute ? u"1" : u"0");
    row(u"pos_record_scope", u"successful_solutions_only");
    return java_text(env, output);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_realtimeRecordRow(JNIEnv *env, jclass encoder, jobjectArray fields)
{
    if (!fields) return nullptr;
    const auto string_type = env->FindClass("java/lang/String");
    const auto double_type = env->FindClass("java/lang/Double");
    const auto object_type = env->FindClass("java/lang/Object");
    if (!string_type || !double_type || !object_type) return nullptr;
    const auto double_value = env->GetMethodID(double_type, "doubleValue", "()D");
    const auto to_string = env->GetMethodID(object_type, "toString", "()Ljava/lang/String;");
    const auto format = env->GetStaticMethodID(encoder, "realtimeNumber", "(D)Ljava/lang/String;");
    if (env->ExceptionCheck()) return nullptr;
    std::u16string output;
    const jsize count = env->GetArrayLength(fields);
    for (jsize i = 0; i < count; ++i) {
        if (i) output += u',';
        const auto field = env->GetObjectArrayElement(fields, i);
        if (env->ExceptionCheck()) return nullptr;
        if (!field) continue;
        const bool quote = env->IsInstanceOf(field, string_type);
        jstring value = nullptr;
        if (quote) value = static_cast<jstring>(field);
        else if (env->IsInstanceOf(field, double_type)) {
            const auto number = env->CallDoubleMethod(field, double_value);
            if (std::isfinite(number))
                value = static_cast<jstring>(env->CallStaticObjectMethod(encoder, format, number));
        } else value = static_cast<jstring>(env->CallObjectMethod(field, to_string));
        if (env->ExceptionCheck()) return nullptr;
        append_csv_field(output, read_text(env, value), quote);
        if (value && !quote) env->DeleteLocalRef(value);
        env->DeleteLocalRef(field);
        if (env->ExceptionCheck()) return nullptr;
    }
    return java_text(env, output);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_postPositionRecord(JNIEnv *env, jclass encoder, jobject result)
{
    if (!result) return nullptr;
    const auto type = env->GetObjectClass(result);
    const auto status = env->GetFieldID(type, "status", "I");
    const auto failure = env->GetFieldID(type, "failureCode", "I");
    const auto message = env->GetFieldID(type, "errorMsg", "Ljava/lang/String;");
    const auto time = env->GetFieldID(type, "timeStr", "Ljava/lang/String;");
    const auto nsat = env->GetFieldID(type, "nsat", "I");
    const auto format = env->GetStaticMethodID(encoder, "postPositionNumbers",
                                               "(DDDIID)Ljava/lang/String;");
    if (env->ExceptionCheck()) return nullptr;
    const jint quality = env->GetIntField(result, status);
    if (quality <= 0 || env->GetIntField(result, failure)) return nullptr;
    const auto reason = static_cast<jstring>(env->GetObjectField(result, message));
    if (reason && env->GetStringLength(reason) > 0) return nullptr;
    const auto number = [&](const char *name) {
        const auto field = env->GetFieldID(type, name, "D");
        return field ? env->GetDoubleField(result, field) : std::numeric_limits<double>::quiet_NaN();
    };
    for (const char *field : {"x", "y", "z"}) if (!std::isfinite(number(field))) return nullptr;
    const double lat = number("lat"), lon = number("lon"), height = number("height");
    if (!std::isfinite(lat) || !std::isfinite(lon) || !std::isfinite(height)) return nullptr;
    const auto original = static_cast<jstring>(env->GetObjectField(result, time));
    auto stamp = read_text(env, original);
    const auto begin = stamp.find_first_not_of(u" \t\r\n");
    if (begin == stamp.npos) return nullptr;
    stamp = stamp.substr(begin, stamp.find_last_not_of(u" \t\r\n") + 1 - begin);
    if (stamp.size() < 24) stamp.append(24 - stamp.size(), u' ');
    const double pdop = number("pdop");
    if (env->ExceptionCheck()) return nullptr;
    const auto values = static_cast<jstring>(env->CallStaticObjectMethod(encoder, format,
                                  lat, lon, height, quality, env->GetIntField(result, nsat), pdop));
    stamp += read_text(env, values);
    return java_text(env, stamp);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_csvRow(JNIEnv *env, jclass, jobjectArray fields, jbooleanArray quoted)
{
    if (!fields) return nullptr;
    const int size = env->GetArrayLength(fields);
    if (quoted && env->GetArrayLength(quoted) != size) return nullptr;
    std::vector<jboolean> force_quotes(size);
    if (quoted && size) env->GetBooleanArrayRegion(quoted, 0, size, force_quotes.data());
    if (env->ExceptionCheck()) return nullptr;
    std::u16string output;
    for (int i = 0; i < size; ++i) {
        if (i) output += u',';
        auto field = static_cast<jstring>(env->GetObjectArrayElement(fields, i));
        if (env->ExceptionCheck()) return nullptr;
        if (!field) continue;
        const auto value = read_text(env, field);
        env->DeleteLocalRef(field);
        if (env->ExceptionCheck()) return nullptr;
        append_csv_field(output, value, force_quotes[i]);
    }
    return java_text(env, output);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_sha256(JNIEnv *env, jclass, jbyteArray bytes)
{
    const auto digest = hash_bytes(env, bytes);
    return digest.empty() ? nullptr : env->NewStringUTF(digest.c_str());
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_rawEpochRecord(JNIEnv *env, jclass, jstring payload, jbyteArray bytes)
{
    const auto digest = hash_bytes(env, bytes);
    if (digest.empty()) return nullptr;
    std::u16string output = u"{\"sha256\":";
    append_json_string(output, std::u16string(digest.begin(), digest.end()), true);
    if (env->ExceptionCheck()) return nullptr;
    output += u",\"payload\":";
    append_json_string(output, read_text(env, payload), true);
    output += u'}';
    return java_text(env, output);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_rawEpochPayload(JNIEnv *env, jclass, jobject epoch)
{
    if (!epoch) return nullptr;
    const auto type = env->GetObjectClass(epoch);
    const auto count_id = env->GetFieldID(type, "count", "I");
    if (!count_id) return nullptr;
    const int count = std::max(0, env->GetIntField(epoch, count_id));
    const auto double_type = env->FindClass("java/lang/Double");
    if (!double_type) return nullptr;
    const auto decimal = env->GetStaticMethodID(double_type, "toString", "(D)Ljava/lang/String;");
    if (!decimal) return nullptr;
    const auto number = [&](double value) -> std::u16string {
        if (env->ExceptionCheck()) return {};
        if (std::isnan(value)) return u"\"NaN\"";
        if (std::isinf(value)) return value < 0 ? u"\"-Infinity\"" : u"\"Infinity\"";
        if (value == 0.0 && std::signbit(value)) return u"-0";
        // Android JSONObject.numberToString shortens integral doubles to long.
        constexpr double long_upper_bound = 9223372036854775808.0;
        if (value == long_upper_bound) return integer(INT64_MAX);
        if (value >= -long_upper_bound && value < long_upper_bound && std::trunc(value) == value)
            return integer(static_cast<jlong>(value));
        auto text = static_cast<jstring>(env->CallStaticObjectMethod(double_type, decimal, value));
        if (env->ExceptionCheck()) return {};
        auto result = read_text(env, text);
        if (text) env->DeleteLocalRef(text);
        return result;
    };
    bool complete = true;
    std::u16string output = u"{\"version\":1";
    const auto key = [&](const char16_t *name) {
        output += u',';
        append_json_string(output, name);
        output += u':';
    };
    const auto scalar = [&](const char16_t *name, const char *field, const char *signature) {
        if (env->ExceptionCheck()) return;
        const auto id = env->GetFieldID(type, field, signature);
        if (!id) return;
        key(name);
        switch (signature[0]) {
        case 'J': output += integer(env->GetLongField(epoch, id)); break;
        case 'I': output += integer(env->GetIntField(epoch, id)); break;
        case 'Z': output += env->GetBooleanField(epoch, id) ? u"true" : u"false"; break;
        case 'D': output += number(env->GetDoubleField(epoch, id)); break;
        default: {
            auto text = static_cast<jstring>(env->GetObjectField(epoch, id));
            if (text) {
                append_json_string(output, read_text(env, text), true);
                env->DeleteLocalRef(text);
            } else output += u"null";
        }
        }
    };
    scalar(u"epoch_sequence", "realtimeEpochSequence", "J");
    scalar(u"callback_elapsed_ns", "callbackReceivedElapsedNanos", "J");
    scalar(u"time_ns", "timeNanos", "J");
    scalar(u"full_bias_ns", "fullBiasNanos", "J");
    scalar(u"bias_ns", "biasNanos", "D");
    scalar(u"common_offset_ns", "commonTimeOffsetNanos", "D");
    scalar(u"aligned", "timeAlignmentApplied", "Z");
    scalar(u"clock_segment", "hardwareClockDiscontinuityCount", "I");
    scalar(u"ref_constellation", "isbReferenceConstellation", "I");
    scalar(u"ref_code", "isbReferenceCode", "I");
    scalar(u"ref_hz", "isbReferenceHz", "D");
    scalar(u"device_profile", "biasDeviceProfile", "Ljava/lang/String;");
    key(u"columns");
    append_json_string(output, u"constellation,svid,band,code,P_m,L_cycles,D_hz,rate_sigma_mps,"
        u"CN0_dbhz,P_sigma_m,P_sigma_state,alignment_sigma_m,Full_s,Full_sigma_s,Satellite_s,"
        u"Satellite_sigma_s,present,carrier_hz,raw_offset_ns,raw_rate_mps,alignment_flags");

    const auto read_array = [&](const char *field, const char *signature, auto array_type,
                               auto value_type, auto get, bool required = false) {
        std::vector<decltype(value_type)> values;
        if (!complete || count == 0 || env->ExceptionCheck()) return values;
        const auto id = env->GetFieldID(type, field, signature);
        if (!id) return values;
        auto array = static_cast<decltype(array_type)>(env->GetObjectField(epoch, id));
        if (!array) {
            complete = !required;
        } else {
            complete = env->GetArrayLength(array) >= count;
            if (complete) {
                values.resize(count);
                (env->*get)(array, 0, count, values.data());
            }
            env->DeleteLocalRef(array);
        }
        return values;
    };
    const auto ints = [&](const char *field, bool required = false) {
        return read_array(field, "[I", jintArray{}, jint{}, &JNIEnv::GetIntArrayRegion, required);
    };
    const auto doubles = [&](const char *field, bool required = false) {
        return read_array(field, "[D", jdoubleArray{}, jdouble{}, &JNIEnv::GetDoubleArrayRegion, required);
    };
    const auto floats = [&](const char *field) {
        return read_array(field, "[F", jfloatArray{}, jfloat{}, &JNIEnv::GetFloatArrayRegion);
    };
    const auto system = ints("constTypes", true), svid = ints("svids", true),
               band = ints("freqIndex", true), code = ints("codeIndicator", true);
    const auto range = doubles("pseudorangeM", true), phase = doubles("carrierPhaseCyc");
    const auto doppler = floats("dopplerHz"), rate_sigma = floats("pseudorangeRateUncertaintyMps"),
               cn0 = floats("cn0DbHz"), range_sigma = floats("pseudorangeUncertaintyM");
    const auto range_state = ints("pseudorangeUncertaintyState");
    const auto alignment_sigma = floats("timeAlignmentUncertaintyM");
    const auto full = doubles("rawFullIsbSeconds"), full_sigma = doubles("rawFullIsbSigmaSeconds"),
               satellite = doubles("rawSatelliteIsbSeconds"), satellite_sigma = doubles("rawSatelliteIsbSigmaSeconds");
    const auto present = ints("rawBiasPresent"), flags = ints("timeAlignmentFlags");
    const auto carrier = doubles("signalCarrierHz"), offset = doubles("rawTimeOffsetNanos"),
               rate = doubles("rawPseudorangeRateMps");
    if (!complete || env->ExceptionCheck()) return nullptr;
    key(u"observations");
    output += u'[';
    for (int i = 0; i < count && !env->ExceptionCheck(); ++i) {
        if (i) output += u',';
        output += u'[';
        const auto field = [&](const auto &values) {
            output += u',';
            if (values.empty()) output += u"null";
            else output += number(values[i]);
        };
        output += integer(system[i]) + u',' + integer(svid[i]) + u',' + integer(band[i]) + u',' + integer(code[i]);
        field(range);
        field(phase);
        field(doppler);
        field(rate_sigma);
        field(cn0);
        field(range_sigma);
        output += u',' + integer(range_state.empty() ? 0 : range_state[i]);
        field(alignment_sigma);
        field(full);
        field(full_sigma);
        field(satellite);
        field(satellite_sigma);
        output += u',' + integer(present.empty() ? 0 : present[i]);
        field(carrier);
        field(offset);
        field(rate);
        output += u',' + integer(flags.empty() ? 0 : flags[i]) + u']';
    }
    output += u"]}";
    return java_text(env, output);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_postCommonRow(JNIEnv *env, jclass encoder, jstring run_id,
    jint epoch, jint week, jdouble tow, jstring time, jboolean common,
    jobjectArray names, jobjectArray rows)
{
    if (!names || !rows) return nullptr;
    const int count = env->GetArrayLength(names);
    if (env->GetArrayLength(rows) != count) return nullptr;
    const auto type = env->FindClass("com/ionores/spp/SppResult");
    if (!type) return nullptr;
    const auto attempted_id = env->GetFieldID(type, "attempted", "I");
    const auto status = env->GetFieldID(type, "status", "I");
    const auto failure = env->GetFieldID(type, "failureCode", "I");
    const auto message = env->GetFieldID(type, "errorMsg", "Ljava/lang/String;");
    const auto x = env->GetFieldID(type, "x", "D"), y = env->GetFieldID(type, "y", "D"),
               z = env->GetFieldID(type, "z", "D");
    const auto format = env->GetStaticMethodID(encoder, "fixed", "(D)Ljava/lang/String;");
    if (env->ExceptionCheck()) return nullptr;
    int attempted = 0, successful = 0;
    std::u16string statuses;
    for (int i = 0; i < count; ++i) {
        auto row = env->GetObjectArrayElement(rows, i);
        if (!row || env->ExceptionCheck()) return nullptr;
        auto error = static_cast<jstring>(env->GetObjectField(row, message));
        const bool usable = env->GetIntField(row, status) > 0 &&
            env->GetIntField(row, failure) == 0 && (!error || env->GetStringLength(error) == 0) &&
            std::isfinite(env->GetDoubleField(row, x)) && std::isfinite(env->GetDoubleField(row, y)) &&
            std::isfinite(env->GetDoubleField(row, z));
        attempted += env->GetIntField(row, attempted_id) != 0 || usable;
        successful += usable;
        if (error) env->DeleteLocalRef(error);
        env->DeleteLocalRef(row);
        auto name = static_cast<jstring>(env->GetObjectArrayElement(names, i));
        if (i) statuses += u';';
        statuses += read_text(env, name);
        if (name) env->DeleteLocalRef(name);
        statuses += usable ? u"=1" : u"=0";
        if (env->ExceptionCheck()) return nullptr;
    }
    const auto tow_text = std::isfinite(tow) ?
        static_cast<jstring>(env->CallStaticObjectMethod(encoder, format, tow)) : nullptr;
    if (env->ExceptionCheck()) return nullptr;
    const std::u16string fields[] = {read_text(env, run_id), integer(epoch), integer(week),
        read_text(env, tow_text), read_text(env, time), integer(count), integer(attempted),
        integer(successful), common ? u"1" : u"0", std::move(statuses)};
    std::u16string output;
    for (size_t i = 0; i < std::size(fields); ++i) {
        if (i) output += u',';
        append_csv_field(output, fields[i]);
    }
    return java_text(env, output);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_jsonMember(JNIEnv *env, jclass, jstring key, jstring value,
                                            jboolean literal, jboolean comma)
{
    std::u16string output = u"  ";
    append_json_string(output, read_text(env, key));
    if (env->ExceptionCheck()) return nullptr;
    output += u": ";
    if (!value) output += u"null";
    else if (literal) output += read_text(env, value);
    else append_json_string(output, read_text(env, value));
    output += comma ? u",\n" : u"\n";
    return java_text(env, output);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_archivedGimJson(JNIEnv *env, jclass, jstring hash,
    jstring path, jstring original, jlong bytes, jlong utc, jint week, jstring tow)
{
    std::u16string output = u"{\"sha256\":";
    append_json_string(output, read_text(env, hash));
    if (env->ExceptionCheck()) return nullptr;
    output += u",\"path\":";
    append_json_string(output, read_text(env, path));
    if (env->ExceptionCheck()) return nullptr;
    output += u",\"original_path\":";
    append_json_string(output, read_text(env, original));
    if (env->ExceptionCheck()) return nullptr;
    output += u",\"bytes\":" + integer(bytes) + u",\"first_use_utc_ms\":" + integer(utc) +
              u",\"first_gps_week\":" + integer(week) + u",\"first_gps_tow\":" + read_text(env, tow) + u"}";
    return java_text(env, output);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_modelStatisticsJson(JNIEnv *env, jclass encoder,
    jint model, jstring name, jlong attempts, jlong success, jlong eligible,
    jlong failed, jlong unavailable, jlong deadlines, jlong superseded)
{
    const auto percentage = env->GetStaticMethodID(encoder, "percentage", "(D)Ljava/lang/String;");
    if (!percentage) return nullptr;
    std::u16string output = u"    {\"model_id\": " + integer(model) + u", \"model_name\": ";
    append_json_string(output, read_text(env, name));
    const auto add_rate = [&](jlong numerator) {
        if (env->ExceptionCheck()) return;
        const double rate = attempts > 0 ? 100.0 * numerator / attempts : 0.0;
        auto value = static_cast<jstring>(env->CallStaticObjectMethod(encoder, percentage, rate));
        if (env->ExceptionCheck()) return;
        output += read_text(env, value);
        if (value) env->DeleteLocalRef(value);
    };
    output += u", \"attempt_count\": " + integer(attempts) +
              u", \"success_count\": " + integer(success) + u", \"success_rate_percent\": ";
    add_rate(success);
    output += u", \"integrity_eligible_count\": " + integer(eligible) +
              u", \"integrity_eligible_rate_percent\": ";
    add_rate(eligible);
    output += u", \"solve_failed_count\": " + integer(failed) +
              u", \"input_unavailable_count\": " + integer(unavailable) +
              u", \"deadline_exceeded_count\": " + integer(deadlines) +
              u", \"superseded_count\": " + integer(superseded) + u"}";
    return java_text(env, output);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_realtimeEpochId(JNIEnv *env, jclass encoder, jint week,
                                                 jdouble tow, jlong android_time)
{
    if (week < 0 || !std::isfinite(tow))
        return java_text(env, u"android:" + integer(android_time));
    const auto format = env->GetStaticMethodID(encoder, "diagnosticNumber", "(DI)Ljava/lang/String;");
    if (!format) return nullptr;
    const auto value = static_cast<jstring>(env->CallStaticObjectMethod(encoder, format, tow, 3));
    return env->ExceptionCheck() ? nullptr : java_text(env, integer(week) + u':' + read_text(env, value));
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_ResearchText_countPrimaryResult(JNIEnv *env, jclass, jlongArray counts,
    jboolean superseded, jboolean success, jboolean eligible)
{
    if (!counts || env->GetArrayLength(counts) != 5) return false;
    jlong totals[5]{};
    env->GetLongArrayRegion(counts, 0, 5, totals);
    if (env->ExceptionCheck()) return false;
    ++totals[0];
    if (superseded) ++totals[1];
    else {
        ++totals[success ? 2 : 4];
        totals[3] += eligible != JNI_FALSE;
    }
    env->SetLongArrayRegion(counts, 0, 5, totals);
    return !env->ExceptionCheck() && totals[0] % 30 == 0;
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_ResearchText_resultFlags(JNIEnv *env, jclass, jint native_ok, jobject result)
{
    if (!native_ok || !result) return 0;
    const JavaFields row(env, result);
    if (row.int_value("failureCode") != SPP_FAILURE_NONE ||
        !read_text(env, row.string("errorMsg")).empty()) return 0;
    const auto status = row.int_value("integrityStatus");
    return (status == SPP_INTEGRITY_MONITORED || status == SPP_INTEGRITY_ROBUST) ? 3 : 1;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_ResearchText_shouldWriteNavigation(JNIEnv *env, jclass, jstring snapshot, jobject seen)
{
    if (!snapshot || !env->GetStringLength(snapshot) || !seen) return false;
    const auto type = env->FindClass("java/util/Set");
    const auto contains = type ? env->GetMethodID(type, "contains", "(Ljava/lang/Object;)Z") : nullptr;
    return contains && !env->CallBooleanMethod(seen, contains, snapshot);
}

extern "C" JNIEXPORT jlong JNICALL
Java_com_ionores_spp_ResearchText_utcAtElapsed(JNIEnv *, jclass, jlong elapsed, jlong start_elapsed,
                                              jlong start_utc, jlong fallback)
{
    if (elapsed <= 0 || start_elapsed <= 0) return fallback;
    return start_utc + (elapsed - start_elapsed) / 1000000L;
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_realtimeEpochRow(JNIEnv *env, jclass encoder, jint schema,
    jstring session, jstring epoch, jobject event, jobject statistics, jlong ready_utc)
{
    if (!event || !statistics) return nullptr;
    const auto number = env->GetStaticMethodID(encoder, "realtimeNumber", "(D)Ljava/lang/String;");
    if (!number) return nullptr;
    constexpr const char *disposition = "Lcom/ionores/spp/RealtimeSppEngine$EpochDisposition;";
    const JavaFields e(env, event), s(env, statistics);
    RealtimeRow row(env, schema, session);
    row.text(epoch);
    row.number(e.long_value("epochSequence"));
    row.positive(e.long_value("attemptId"));
    const auto week = e.int_value("gpsWeek");
    if (week >= 0) row.number(week);
    else row.cell({});
    row.decimal(encoder, number, e.double_value("gpsTowSeconds"));
    row.number(e.long_value("epochTimeNanos"));
    row.number(e.long_value("epochFullBiasNanos"));
    const auto bias = e.double_value("epochBiasNanos");
    row.decimal(encoder, number, bias);
    row.number(e.int_value("hardwareClockDiscontinuityCount"));
    if (e.long_value("resultReadyElapsedNanos") > 0) row.number(ready_utc);
    else row.cell({});
    for (const auto name : {"inputSlots", "filteredSlots", "uniqueInputSats", "uniqueFilteredSats"})
        row.number(s.int_value(name));
    row.number(e.long_value("elapsedMs"));
    for (const auto name : {"selectedModelCount", "successfulModelCount", "integrityEligibleModelCount"})
        row.number(e.int_value(name));
    for (const auto name : {"navSnapshotId", "navTransportState", "navSnapshotState"})
        row.text(e.string(name), true);
    row.enum_name(e.object("disposition", disposition), u"SOLVED");
    for (const auto name : {"supersededByEpochSequence", "callbackReceivedElapsedNanos",
            "epochBuiltElapsedNanos", "engineSubmittedElapsedNanos", "ingressStartedElapsedNanos",
            "admittedElapsedNanos", "queueEnteredElapsedNanos", "solveStartedElapsedNanos",
            "nativeBatchStartedElapsedNanos", "nativeBatchFinishedElapsedNanos", "resultReadyElapsedNanos",
            "dispatchPostedElapsedNanos", "listenerDeliveredElapsedNanos", "deadlineElapsedNanos"})
        row.positive(e.long_value(name));
    for (const auto name : {"deadlineMissed", "solveOverrun", "strictComparison"})
        row.number(e.boolean(name));
    for (const auto name : {"seedX", "seedY", "seedZ"})
        row.decimal(encoder, number, e.double_value(name));
    row.text(e.string("candidateObservationHash"), true);
    const auto offset = e.double_value("epochCommonTimeOffsetNanos");
    row.decimal(encoder, number, offset);
    row.decimal(encoder, number, bias - offset);
    row.number(e.int_value("timeAlignedSlots"));
    row.number(e.int_value("timeRejectedSlots"));
    return row.finish();
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_realtimeFailureRow(JNIEnv *env, jclass encoder, jint schema,
    jstring session, jobject event, jlong ready_utc, jint model, jstring model_name, jstring error)
{
    if (!event) return nullptr;
    const auto number = env->GetStaticMethodID(encoder, "realtimeNumber", "(D)Ljava/lang/String;");
    if (!number) return nullptr;
    const JavaFields e(env, event);
    const auto result = e.object("result", "Lcom/ionores/spp/SppResult;");
    const JavaFields r(env, result);
    RealtimeRow row(env, schema, session);
    row.positive(e.long_value("attemptId"));
    const auto week = e.int_value("gpsWeek");
    if (week >= 0) row.number(week);
    else row.cell({});
    row.decimal(encoder, number, e.double_value("gpsTowSeconds"));
    row.number(e.long_value("epochTimeNanos"));
    row.number(e.long_value("epochFullBiasNanos"));
    row.decimal(encoder, number, e.double_value("epochBiasNanos"));
    if (result) row.text(r.string("timeStr"), true);
    else row.cell({}, true);
    if (e.long_value("resultReadyElapsedNanos") > 0) row.number(ready_utc);
    else row.cell({});
    row.number(model);
    row.text(model_name);
    row.enum_name(e.object("state", "Lcom/ionores/spp/RealtimeSppEngine$State;"), {});
    row.number(e.int_value("nativeOk"));
    row.text(error);
    if (result) row.text(r.string("diagMsg"), true);
    else row.cell({}, true);
    for (const auto name : {"navSnapshotId", "navTransportState", "navSnapshotState"})
        row.text(e.string(name), true);
    const auto stats = e.object("stats", "Lcom/ionores/spp/RealtimeSppEngine$EpochStats;");
    if (!stats) row.cell({}, true);
    else {
        const JavaFields s(env, stats);
        constexpr std::pair<std::u16string_view, const char *> fields[] = {
            {u"in=", "inputSlots"}, {u",filtered=", "filteredSlots"}, {u",unique=", "uniqueFilteredSats"},
            {u",drop_cn0=", "dropLowCn0"}, {u",drop_pr=", "dropBadPseudorange"},
            {u",drop_dup=", "dropDuplicateFreq"}, {u",drop_quarantine=", "dropQuarantinedSatellite"},
            {u",G=", "gps"}, {u",R=", "glo"}, {u",E=", "gal"}, {u",C=", "bds"}, {u",J=", "qzs"},
            {u",bds_code[b1i=", "bdsB1iCodeFallback"}, {u",b2a=", "bdsB2aCodeFallback"},
            {u",reject=", "bdsUnsupportedCode"}
        };
        std::u16string description;
        for (const auto &[key, field] : fields) {
            description += key;
            description += integer(s.int_value(field));
        }
        row.cell(description + u']', true);
    }
    return row.finish();
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_realtimeNavigationRow(JNIEnv *env, jclass, jint schema,
    jstring session, jobject event, jlong ready_utc)
{
    if (!event) return nullptr;
    const JavaFields e(env, event);
    RealtimeRow row(env, schema, session);
    row.text(e.string("navSnapshotId"), true);
    row.positive(e.long_value("resultReadyElapsedNanos"));
    row.number(ready_utc);
    row.text(e.string("navTransportState"), true);
    row.text(e.string("navSnapshotState"), true);
    row.number(e.int_value("navSourceMask"));
    row.text(e.string("navSummary"), true);
    return row.finish();
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_realtimeManifest(JNIEnv *env, jclass, jint schema, jobject config,
    jstring state, jlongArray timestamps, jobjectArray utc, jdoubleArray bdsk,
    jlongArray counts, jobjectArray products, jobjectArray models)
{
    if (!config || !timestamps || !utc || !counts || !products || !models ||
        env->GetArrayLength(timestamps) != 5 || env->GetArrayLength(utc) != 3 ||
        env->GetArrayLength(counts) != 10) return nullptr;
    const auto type = env->GetObjectClass(config);
    if (!type) return nullptr;
    jlong clock[5], tally[10];
    env->GetLongArrayRegion(timestamps, 0, 5, clock);
    if (env->ExceptionCheck()) return nullptr;
    env->GetLongArrayRegion(counts, 0, 10, tally);
    if (env->ExceptionCheck()) return nullptr;
    std::u16string output = u"{\n";
    const auto key = [&](std::u16string_view name) {
        output += u"  ";
        append_json_string(output, name);
        output += u": ";
    };
    const auto literal = [&](std::u16string_view name, std::u16string_view val) {
        key(name);
        output += val;
        output += u",\n";
    };
    const auto number = [&](std::u16string_view name, jlong val) { literal(name, integer(val)); };
    const auto boolean = [&](std::u16string_view name, bool val) { literal(name, val ? u"true" : u"false"); };
    const auto text = [&](std::u16string_view name, std::u16string_view val) {
        key(name);
        append_json_string(output, val);
        output += u",\n";
    };
    const auto data = [&](std::u16string_view name, jstring val) {
        if (val) text(name, read_text(env, val));
        else literal(name, u"null");
    };
    const auto utc_text = [&](std::u16string_view name, jsize i) {
        if (env->ExceptionCheck()) return;
        const auto val = static_cast<jstring>(env->GetObjectArrayElement(utc, i));
        if (!env->ExceptionCheck()) data(name, val);
        if (val) env->DeleteLocalRef(val);
    };
    const auto field = [&](const char *name, const char *signature) {
        return env->ExceptionCheck() ? nullptr : env->GetFieldID(type, name, signature);
    };
    const auto string_field = [&](std::u16string_view key, const char *name) {
        if (const auto id = field(name, "Ljava/lang/String;")) {
            const auto val = static_cast<jstring>(env->GetObjectField(config, id));
            if (!env->ExceptionCheck()) data(key, val);
            if (val) env->DeleteLocalRef(val);
        }
    };
    const auto bool_field = [&](std::u16string_view key, const char *name) {
        const auto id = field(name, "Z");
        const bool val = id && env->GetBooleanField(config, id);
        boolean(key, val);
        return val;
    };
    const auto int_field = [&](std::u16string_view key, const char *name) {
        if (const auto id = field(name, "I")) number(key, env->GetIntField(config, id));
    };
    const auto long_field = [&](std::u16string_view key, const char *name) {
        const auto id = field(name, "J");
        const jlong val = id ? env->GetLongField(config, id) : 0;
        number(key, val);
        return val;
    };
    const auto doubles = env->FindClass("java/lang/Double");
    const auto double_to_string = doubles ? env->GetStaticMethodID(doubles, "toString", "(D)Ljava/lang/String;") : nullptr;
    if (!double_to_string) return nullptr;
    const auto decimal = [&](std::u16string_view key, double val) {
        if (env->ExceptionCheck()) return;
        const auto str = static_cast<jstring>(env->CallStaticObjectMethod(doubles, double_to_string, val));
        if (!env->ExceptionCheck()) literal(key, read_text(env, str));
        if (str) env->DeleteLocalRef(str);
    };
    const auto double_field = [&](std::u16string_view key, const char *name) {
        if (const auto id = field(name, "D")) decimal(key, env->GetDoubleField(config, id));
    };
    const auto array = [&](std::u16string_view name, jobjectArray entries, bool multiline) {
        if (env->ExceptionCheck()) return;
        key(name);
        output += multiline ? u"[\n" : u"[";
        for (jsize i = 0, n = env->GetArrayLength(entries); i < n; ++i) {
            if (i) output += multiline ? u",\n" : u",";
            const auto entry = static_cast<jstring>(env->GetObjectArrayElement(entries, i));
            if (env->ExceptionCheck()) return;
            output += read_text(env, entry);
            if (entry) env->DeleteLocalRef(entry);
        }
        output += multiline ? u"\n  ],\n" : u"],\n";
    };
    number(u"schema_version", schema);
    string_field(u"session_id", "sessionId");
    data(u"state", state);
    number(u"started_at_utc_ms", clock[0]);
    utc_text(u"started_at_utc", 0);
    number(u"started_at_elapsed_ns", clock[1]);
    text(u"latency_clock", u"SystemClock.elapsedRealtimeNanos/CLOCK_BOOTTIME");
    literal(u"ended_at_utc_ms", clock[4] ? integer(clock[2]) : u"null");
    utc_text(u"ended_at_utc", 1);
    literal(u"ended_at_elapsed_ns", clock[4] ? integer(clock[3]) : u"null");
    string_field(u"app_version", "appVersion");
    string_field(u"source_fingerprint", "sourceFingerprint");
    string_field(u"build_utc", "buildUtc");
    string_field(u"native_abi", "nativeAbi");
    string_field(u"realtime_chain_version", "realtimeChainVersion");
    string_field(u"if12_policy", "if12Policy");
    text(u"raw_observation_metadata", u"raw_observation_metadata.jsonl v1; SHA256 per normalized epoch; independent of OBS/NAV export");
    text(u"observation_metadata", u"optional .if12meta v1; SHA256 bound to OBS; exact normalized ranges and Android fields");
    text(u"time_alignment_policy", u"median_offset_rate_extrapolation_max_1ms");
    text(u"qzss_missing_full_sigma_policy", u"engineering_prior_20ns_source_bit_64");
    text(u"callback_snapshot_policy", u"immutable_parcel_at_provider_ingress");
    string_field(u"device_manufacturer", "deviceManufacturer");
    string_field(u"device_model", "deviceModel");
    string_field(u"android_version", "androidVersion");
    int_field(u"android_sdk", "androidSdk");
    int_field(u"iono_model_id", "ionoModelId");
    string_field(u"iono_model_name", "ionoModelName");
    if (!env->ExceptionCheck() && bdsk && env->GetArrayLength(bdsk) == 4) {
        jdouble policy[4];
        env->GetDoubleArrayRegion(bdsk, 0, 4, policy);
        if (env->ExceptionCheck()) return nullptr;
        decimal(u"bdsk_max_hold_seconds", policy[0]);
        boolean(u"bdsk_require_time", policy[1] != 0);
        boolean(u"bdsk_require_service_area", policy[2] != 0);
        boolean(u"bdsk_detailed_diagnostics", policy[3] != 0);
        text(u"bdsk_expiry_basis", u"ENGINEERING_POLICY");
    }
    bool_field(u"multi_model_research_enabled", "multiModelResearchEnabled");
    std::u16string selected;
    if (const auto ids_field = field("selectedModelIds", "[I")) {
        const auto ids = static_cast<jintArray>(env->GetObjectField(config, ids_field));
        if (env->ExceptionCheck()) return nullptr;
        if (ids) {
            std::vector<jint> values(env->GetArrayLength(ids));
            if (!values.empty()) env->GetIntArrayRegion(ids, 0, values.size(), values.data());
            if (env->ExceptionCheck()) return nullptr;
            for (const auto id : values) {
                if (!selected.empty()) selected += u',';
                selected += integer(id);
            }
        }
    }
    text(u"selected_model_ids", selected);
    bool_field(u"full_gnss_tracking_enabled", "fullGnssTrackingEnabled");
    string_field(u"realtime_gim_product", "realtimeGimProduct");
    string_field(u"navigation_source", "navigationSource");
    string_field(u"navigation_file", "navigationFile");
    string_field(u"cnav_file", "cnavFile");
    string_field(u"ionex_file", "ionexFile");
    array(u"gim_archived_products", products, false);
    text(u"realtime_external_bias_policy", u"DISABLED");
    text(u"realtime_receiver_calibration_policy", u"DISABLED");
    string_field(u"ntrip_endpoint", "ntripEndpoint");
    string_field(u"ntrip_credential_revision", "ntripCredentialRevision");
    bool_field(u"ntrip_credentials_verified", "ntripCredentialsVerified");
    long_field(u"ntrip_verified_at_utc_ms", "ntripVerifiedAtUtcMs");
    utc_text(u"ntrip_verified_at_utc", 2);
    double_field(u"snr_mask_db_hz", "snrMaskDbHz");
    double_field(u"elevation_mask_deg", "elevationMaskDeg");
    int_field(u"warmup_epochs", "warmupEpochs");
    long_field(u"minimum_interval_ms", "minimumIntervalMs");
    long_field(u"realtime_latency_budget_ms", "realtimeLatencyBudgetMs");
    const bool controlled = bool_field(u"controlled_comparison_enabled", "controlledComparisonEnabled");
    text(u"comparison_mode", controlled ? u"STRICT" : u"OPERATIONAL");
    text(u"common_seed_policy", controlled ? u"SF_INTEGRITY_MEDIAN" : u"PER_MODEL_NATIVE");
    boolean(u"cross_epoch_quarantine_enabled", !controlled);
    text(u"realtime_code_bias_policy", u"BROADCAST_OR_DEVICE_FULL_ISB_GPS_L1CA");
    bool_field(u"model_preflight_enabled", "modelPreflightEnabled");
    number(u"epoch_count", tally[0]);
    number(u"superseded_epoch_count", tally[1]);
    if (env->ExceptionCheck()) return nullptr;
    number(u"selected_model_count", env->GetArrayLength(models));
    number(u"primary_attempt_count", tally[0] - tally[1]);
    number(u"primary_success_count", tally[2]);
    number(u"primary_integrity_eligible_count", tally[3]);
    number(u"primary_failure_count", tally[4]);
    number(u"epochs_with_any_selected_model_success", tally[5]);
    number(u"epochs_with_all_selected_models_success", tally[6]);
    number(u"epochs_with_all_available_selected_models_success", tally[7]);
    array(u"model_statistics", models, true);
    number(u"close_timeout_count", tally[8]);
    key(u"write_error_count");
    output += integer(tally[9]) + u"\n}\n";
    return java_text(env, output);
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_ResearchText_tallyModelStatistics(JNIEnv *env, jclass, jlongArray output,
    jintArray statuses, jbooleanArray eligible, jboolean superseded_epoch)
{
    // Keep the ordinal values in sync with RealtimeSppEngine.ModelStatus.
    enum Status { success, solve_failed, unavailable, superseded, deadline, not_selected };
    constexpr int columns = 7;
    if (!output || !statuses || !eligible) return 0;
    const int size = env->GetArrayLength(statuses);
    if (size == 0 || env->GetArrayLength(output) / columns != size ||
        env->GetArrayLength(output) % columns || env->GetArrayLength(eligible) != size) return 0;
    std::vector<jint> states(size);
    std::vector<jboolean> integrity(size);
    std::vector<jlong> delta(static_cast<size_t>(size) * columns);
    env->GetIntArrayRegion(statuses, 0, size, states.data());
    env->GetBooleanArrayRegion(eligible, 0, size, integrity.data());
    if (env->ExceptionCheck()) return 0;
    bool any_success = false, all_success = true, any_available = false, all_available_success = true;
    for (int i = 0; i < size; ++i) {
        auto row = delta.data() + static_cast<size_t>(i) * columns;
        const auto state = states[i];
        row[6] = state == superseded;
        if (superseded_epoch) continue;
        row[0] = 1;
        row[1] = state == success;
        row[2] = state == success && integrity[i];
        row[3] = state == solve_failed || state == not_selected;
        row[4] = state == unavailable;
        row[5] = state == deadline;
        any_success |= state == success;
        all_success &= state == success;
        any_available |= state != unavailable;
        all_available_success &= state == success || state == unavailable;
    }
    env->SetLongArrayRegion(output, 0, delta.size(), delta.data());
    return superseded_epoch ? 0 : (any_success ? 1 : 0) | (all_success ? 2 : 0) |
                                 (any_available && all_available_success ? 4 : 0);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_postEpochRow(JNIEnv *env, jclass encoder, jstring run_id,
    jint epoch, jint model, jstring model_name, jboolean common, jobject result, jdoubleArray errors,
    jobjectArray provenance)
{
    if (!result || !provenance || env->GetArrayLength(provenance) != 6 ||
        (errors && env->GetArrayLength(errors) != 5)) return nullptr;
    const auto type = env->GetObjectClass(result);
    const auto format = env->GetStaticMethodID(encoder, "fixed", "(D)Ljava/lang/String;");
    const auto stage_name = env->GetMethodID(type, "failureStageName", "()Ljava/lang/String;");
    const auto code_name = env->GetMethodID(type, "failureCodeName", "()Ljava/lang/String;");
    if (env->ExceptionCheck()) return nullptr;
    const auto int_field = [&](const char *name) {
        if (env->ExceptionCheck()) return 0;
        const auto field = env->GetFieldID(type, name, "I");
        return field ? env->GetIntField(result, field) : 0;
    };
    const auto double_field = [&](const char *name) -> double {
        if (env->ExceptionCheck()) return NAN;
        const auto field = env->GetFieldID(type, name, "D");
        return field ? env->GetDoubleField(result, field) : NAN;
    };
    const auto take_text = [&](jstring value) {
        auto text = read_text(env, value);
        if (value) env->DeleteLocalRef(value);
        return text;
    };
    const auto string_field = [&](const char *name) {
        if (env->ExceptionCheck()) return std::u16string{};
        const auto field = env->GetFieldID(type, name, "Ljava/lang/String;");
        return take_text(field ? static_cast<jstring>(env->GetObjectField(result, field)) : nullptr);
    };
    const auto label = [&](jmethodID method) {
        if (env->ExceptionCheck()) return std::u16string{};
        return take_text(static_cast<jstring>(env->CallObjectMethod(result, method)));
    };
    const int status = int_field("status"), failure = int_field("failureCode");
    const auto error = string_field("errorMsg");
    const double x = double_field("x"), y = double_field("y"), z = double_field("z");
    const bool success = status > 0 && failure == 0 && error.empty() &&
                         std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
    auto failure_name = success ? std::u16string{} : label(code_name);
    if (!success && failure_name.empty() && !error.empty()) failure_name = u"UNCLASSIFIED_FAILURE";
    if (env->ExceptionCheck()) return nullptr;
    std::u16string output;
    append_csv_field(output, read_text(env, run_id));
    const auto add = [&](std::u16string_view value) {
        output += u',';
        append_csv_field(output, value);
    };
    const auto add_fixed = [&](double value) {
        if (!std::isfinite(value) || env->ExceptionCheck()) add({});
        else add(take_text(static_cast<jstring>(env->CallStaticObjectMethod(encoder, format, value))));
    };
    add(integer(epoch));
    add(integer(int_field("gpsWeek")));
    add_fixed(double_field("gpsTow"));
    add(string_field("timeStr"));
    add(integer(model));
    add(read_text(env, model_name));
    add(int_field("attempted") != 0 || success ? u"1" : u"0");
    add(success ? u"1" : u"0");
    add(common ? u"1" : u"0");
    add(integer(status));
    add(label(stage_name));
    add(integer(failure));
    add(failure_name);
    add(error);
    for (double value : {x, y, z, double_field("lat"), double_field("lon"), double_field("height")})
        add_fixed(success ? value : NAN);
    double residuals[] = {NAN, NAN, NAN, NAN, NAN};
    if (errors && !env->ExceptionCheck()) env->GetDoubleArrayRegion(errors, 0, 5, residuals);
    for (double value : residuals) add_fixed(value);
    add(integer(int_field("nsat")));
    for (const char *name : {"gdop", "pdop", "hdop", "vdop"}) add_fixed(double_field(name));
    for (const char *name : {"usedGps", "usedGlo", "usedGal", "usedBds", "usedQzs"})
        add(integer(int_field(name)));
    add(string_field("usedSatellites"));
    for (const char *name : {"diagNobs", "diagNoEph", "diagPrangeFail", "diagIonocorrFail",
                             "diagValsolFail", "iflcPostDcbFallback"}) add(integer(int_field(name)));
    for (int i = 0; i < 6 && !env->ExceptionCheck(); ++i) {
        if (i == 3) add(u"common-session_when_IONEX_is_loaded");
        add(take_text(static_cast<jstring>(env->GetObjectArrayElement(provenance, i))));
    }
    add(string_field("ionInputTrace"));
    add(integer(int_field("bdskQualityFlags")));
    add(string_field("bdskDiagnostics"));
    return java_text(env, output);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_postSummaryRow(JNIEnv *env, jclass encoder, jstring run_id,
    jboolean common, jstring name, jintArray counts, jstring reference, jboolean absolute,
    jdoubleArray metrics, jdoubleArray baselines)
{
    if (!counts || !metrics || !baselines || env->GetArrayLength(counts) != 6 ||
        env->GetArrayLength(metrics) != 40 || env->GetArrayLength(baselines) != 4) return nullptr;
    jint count[6];
    double metric[40], baseline[4];
    env->GetIntArrayRegion(counts, 0, 6, count);
    env->GetDoubleArrayRegion(metrics, 0, 40, metric);
    env->GetDoubleArrayRegion(baselines, 0, 4, baseline);
    if (env->ExceptionCheck()) return nullptr;
    const auto format = env->GetStaticMethodID(encoder, "fixed", "(D)Ljava/lang/String;");
    if (!format) return nullptr;
    std::u16string output;
    append_csv_field(output, read_text(env, run_id));
    const auto add = [&](std::u16string_view text) {
        output += u',';
        append_csv_field(output, text);
    };
    const auto add_fixed = [&](double value) {
        if (!std::isfinite(value) || env->ExceptionCheck()) {
            add({});
            return;
        }
        const auto text = static_cast<jstring>(env->CallStaticObjectMethod(encoder, format, value));
        if (env->ExceptionCheck()) return;
        add(read_text(env, text));
        if (text) env->DeleteLocalRef(text);
    };
    add(common ? u"common" : u"operational");
    add(integer(count[0]));
    if (env->ExceptionCheck()) return nullptr;
    add(read_text(env, name));
    for (int i = 1; i < 5; ++i) add(integer(count[i]));
    add_fixed(count[1] > 0 ? static_cast<double>(count[3]) / count[1] : NAN);
    add_fixed(count[5] > 0 ? static_cast<double>(count[4]) / count[5] : NAN);
    add(absolute ? u"1" : u"0");
    if (env->ExceptionCheck()) return nullptr;
    add(read_text(env, reference));
    for (int i = 0; i < 40; ++i) {
        if (i % 8 == 7) add(integer(static_cast<int>(metric[i])));
        else add_fixed(metric[i]);
    }
    for (int i = 0; i < 4; ++i) {
        const double rms = metric[(3 + i % 2) * 8 + 2];
        const double base = baseline[i];
        add_fixed(common && std::isfinite(base) && base > 0 && std::isfinite(rms)
            ? (base - rms) / base * 100.0 : NAN);
    }
    return java_text(env, output);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_realtimeSolutionRow(JNIEnv *env, jclass encoder,
    jobjectArray epoch_fields, jobject result, jboolean success, jobjectArray counters, jobjectArray tail)
{
    if (!epoch_fields || !counters || !tail || env->GetArrayLength(epoch_fields) != 18 ||
        env->GetArrayLength(counters) != 9 || env->GetArrayLength(tail) != 7) return nullptr;
    const auto type = result ? env->GetObjectClass(result) : nullptr;
    const auto number = env->GetStaticMethodID(encoder, "realtimeNumber", "(D)Ljava/lang/String;");
    if (!number) return nullptr;
    const auto doppler_status = type ? env->GetMethodID(type, "dopplerStatusName", "()Ljava/lang/String;") : nullptr;
    if (env->ExceptionCheck()) return nullptr;
    std::u16string output;
    bool first = true;
    const auto add = [&](std::u16string_view value, bool quote = false) {
        if (!first) output += u',';
        first = false;
        append_csv_field(output, value, quote);
    };
    const auto add_jstring = [&](jstring text, bool quote) {
        add(read_text(env, text), text && quote);
        if (text) env->DeleteLocalRef(text);
    };
    const auto add_array = [&](jobjectArray array, int i, bool quote = false) {
        if (!env->ExceptionCheck()) add_jstring(static_cast<jstring>(env->GetObjectArrayElement(array, i)), quote);
    };
    const auto add_int = [&](const char *name) {
        if (env->ExceptionCheck()) return;
        const auto id = type ? env->GetFieldID(type, name, "I") : nullptr;
        add(id ? integer(env->GetIntField(result, id)) : std::u16string{});
    };
    const auto add_double = [&](const char *name, bool visible) {
        if (env->ExceptionCheck()) return;
        const auto id = type && visible ? env->GetFieldID(type, name, "D") : nullptr;
        const double value = id ? env->GetDoubleField(result, id) : NAN;
        if (std::isfinite(value)) {
            add_jstring(static_cast<jstring>(env->CallStaticObjectMethod(encoder, number, value)), false);
        } else add({});
    };
    for (int i = 0; i < 18; ++i) add_array(epoch_fields, i, i == 1 || i == 8 || i == 12 || i == 13 || i == 17);
    add_int("status");
    add_int("nsat");
    for (const char *name : {"x", "y", "z", "lat", "lon", "height", "gdop", "pdop", "hdop", "vdop",
                             "clockBias", "vx", "vy", "vz", "speed", "clockDrift", "clockDriftMps"})
        add_double(name, success);
    add_array(counters, 0);
    if (env->ExceptionCheck()) return nullptr;
    if (type) add_jstring(static_cast<jstring>(env->CallObjectMethod(result, doppler_status)), true);
    else add({}, true);
    for (const char *name : {"dopplerAvail", "dopplerUsed", "dopplerMissing"}) add_int(name);
    add_double("dopplerRms", success);
    add_double("dopplerMaxResidual", success);
    for (const char *name : {"usedGps", "usedGlo", "usedGal", "usedBds", "usedQzs"}) add_int(name);
    for (int i = 1; i < 9; ++i) add_array(counters, i);
    for (const char *name : {"ifSfClassification", "ifSfSuspect", "ifSeedRetry"}) add_int(name);
    for (const char *name : {"ifSfDeltaM", "ifSfHorizontalM", "ifSfVerticalM", "ifSfDiagnosticLimitM"})
        add_double(name, true);
    for (const char *name : {"iflcBdsModern", "iflcBdsLegacy", "iflcBdsB1cB2a", "iflcBdsB1iB2a",
                             "iflcBdsB1iB3i", "iflcBdsB1iB2i"}) add_int(name);
    for (int i = 0; i < 7; ++i) add_array(tail, i, i != 5);
    return java_text(env, output);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_realtimeModelRow(JNIEnv *env, jclass encoder,
    jobjectArray fields, jobject result, jboolean success, jstring elapsed, jstring code,
    jstring satellite_hash, jstring error)
{
    if (!fields || env->GetArrayLength(fields) != 12) return nullptr;
    const auto type = result ? env->GetObjectClass(result) : nullptr;
    const auto number = env->GetStaticMethodID(encoder, "realtimeNumber", "(D)Ljava/lang/String;");
    if (!number) return nullptr;
    std::u16string output;
    bool first = true;
    const auto add = [&](std::u16string_view value, bool quote = false) {
        if (!first) output += u',';
        first = false;
        append_csv_field(output, value, quote);
    };
    const auto text = [&](jstring value, bool quote, bool local = false) {
        if (!env->ExceptionCheck()) add(read_text(env, value), value && quote);
        if (local && value) env->DeleteLocalRef(value);
    };
    const auto add_int = [&](const char *name) {
        if (env->ExceptionCheck()) return;
        const auto id = type ? env->GetFieldID(type, name, "I") : nullptr;
        add(id ? integer(env->GetIntField(result, id)) : std::u16string{});
    };
    const auto add_double = [&](const char *name, bool visible = true) {
        if (env->ExceptionCheck()) return;
        const auto id = type && visible ? env->GetFieldID(type, name, "D") : nullptr;
        const double value = id ? env->GetDoubleField(result, id) : NAN;
        if (std::isfinite(value))
            text(static_cast<jstring>(env->CallStaticObjectMethod(encoder, number, value)), false, true);
        else add({});
    };
    const auto add_string = [&](const char *name) {
        if (env->ExceptionCheck()) return;
        if (!type) {
            add({}, true);
            return;
        }
        const auto id = env->GetFieldID(type, name, "Ljava/lang/String;");
        if (id) text(static_cast<jstring>(env->GetObjectField(result, id)), true, true);
    };
    for (int i = 0; i < 12 && !env->ExceptionCheck(); ++i)
        text(static_cast<jstring>(env->GetObjectArrayElement(fields, i)),
             i == 1 || i == 2 || i == 5 || i == 7 || i == 10, true);
    for (const char *name : {"x", "y", "z", "lat", "lon", "height"}) add_double(name, success);
    add_int("nsat");
    for (const char *name : {"gdop", "pdop", "hdop", "vdop", "clockBias"}) add_double(name, success);
    text(elapsed, false);
    text(code, true);
    for (const char *name : {"failureStage", "integrityStatus", "navSnapshotSequence", "navSourceMask",
                             "robustIterations", "robustDownweighted", "robustExcluded"}) add_int(name);
    add_string("excludedSatellites");
    add_string("usedSatellites");
    text(satellite_hash, true);
    for (const char *name : {"sppIsbGloM", "sppIsbGalM", "sppIsbBdsM"}) add_double(name);
    add_int("worstSat");
    for (const char *name : {"worstStandardizedResidual", "globalTestStatistic", "globalTestThreshold"})
        add_double(name);
    for (const char *name : {"ifSfClassification", "ifSfSuspect", "ifSeedRetry"}) add_int(name);
    for (const char *name : {"ifSfDeltaM", "ifSfHorizontalM", "ifSfVerticalM", "ifSfDiagnosticLimitM"})
        add_double(name);
    for (const char *name : {"iflcBdsModern", "iflcBdsLegacy", "iflcBdsB1cB2a", "iflcBdsB1iB2a",
                             "iflcBdsB1iB3i", "iflcBdsB1iB2i", "iflcQzsPlanValid", "iflcQzsRejectNoPair",
                             "iflcQzsRejectNoEph", "iflcQzsRejectClockRef", "iflcQzsRejectMissingBias",
                             "iflcQzsRejectSignalHealth", "iflcQzsRejectVariance"}) add_int(name);
    text(error, true);
    add_string("diagMsg");
    return java_text(env, output);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_realtimeSignalDiagnosticRow(JNIEnv *env, jclass encoder,
    jint schema, jstring session, jstring epoch, jlong attempt, jint model, jstring satellite_hash,
    jobject result, jdouble horizontal, jdouble vertical)
{
    if (!result) return nullptr;
    const auto type = env->GetObjectClass(result);
    const auto format = env->GetStaticMethodID(encoder, "realtimeNumber", "(D)Ljava/lang/String;");
    if (!format) return nullptr;
    auto output = integer(schema);
    const auto add = [&](std::u16string_view value, bool quote = false) {
        output += u',';
        append_csv_field(output, value, quote);
    };
    const auto add_text = [&](jstring value, bool quote = true) {
        if (!env->ExceptionCheck()) add(read_text(env, value), value && quote);
    };
    const auto add_int = [&](const char *name) {
        if (env->ExceptionCheck()) return;
        if (const auto id = env->GetFieldID(type, name, "I")) add(integer(env->GetIntField(result, id)));
    };
    const auto add_string = [&](const char *name) {
        if (env->ExceptionCheck()) return;
        if (const auto id = env->GetFieldID(type, name, "Ljava/lang/String;")) {
            auto value = static_cast<jstring>(env->GetObjectField(result, id));
            add_text(value);
            if (value) env->DeleteLocalRef(value);
        }
    };
    add_text(session);
    add_text(epoch);
    add(integer(attempt));
    add(integer(model));
    add_int("nsat");
    add_text(satellite_hash);
    for (const char *name : {"degradationReasons", "residualDof", "healthUnknown"}) add_int(name);
    for (const char *name : {"ionInputTrace", "gimProductSha256", "gimTrace", "signalDiagnostics"}) add_string(name);
    add_int("bdskQualityFlags");
    add_string("bdskDiagnostics");
    add_string("solverDiagnostics");
    for (double value : {horizontal, vertical}) {
        if (env->ExceptionCheck()) return nullptr;
        if (std::isfinite(value)) {
            auto text = static_cast<jstring>(env->CallStaticObjectMethod(encoder, format, value));
            add_text(text, false);
            if (text) env->DeleteLocalRef(text);
        } else add({});
    }
    return java_text(env, output);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_iflcDiagnosticLine(JNIEnv *env, jclass encoder, jstring model, jobject row)
{
    if (!row) return nullptr;
    const auto type = env->GetObjectClass(row);
    if (!type) return nullptr;
    const auto field = [&](const char *name, const char *signature) {
        return env->ExceptionCheck() ? nullptr : env->GetFieldID(type, name, signature);
    };
    const auto string_field = [&](const char *name) {
        const auto id = field(name, "Ljava/lang/String;");
        const auto value = id ? static_cast<jstring>(env->GetObjectField(row, id)) : nullptr;
        auto result = env->ExceptionCheck() ? std::u16string{} : read_text(env, value);
        if (value) env->DeleteLocalRef(value);
        const auto nonspace = [](char16_t ch) { return ch > u' '; };
        const auto first = std::find_if(result.begin(), result.end(), nonspace);
        if (first == result.end()) return std::u16string{};
        return std::u16string(first, std::find_if(result.rbegin(), result.rend(), nonspace).base());
    };
    const auto diag = string_field("diagMsg");
    if (env->ExceptionCheck() || !diag.empty()) return java_text(env, diag);
    const auto format = env->GetStaticMethodID(encoder, "diagnosticNumber", "(DI)Ljava/lang/String;");
    if (!format) return nullptr;
    std::u16string output;
    const auto counter = [&](std::u16string_view label, const char *name) {
        if (const auto id = field(name, "I")) {
            output += label;
            output += integer(env->GetIntField(row, id));
        }
    };
    const auto decimal = [&](std::u16string_view label, const char *name) {
        if (const auto id = field(name, "D")) {
            const auto val = static_cast<jstring>(env->CallStaticObjectMethod(
                encoder, format, env->GetDoubleField(row, id), 3));
            if (!env->ExceptionCheck()) {
                output += label;
                output += read_text(env, val);
            }
            if (val) env->DeleteLocalRef(val);
        }
    };
    const auto error = string_field("errorMsg");
    if (env->ExceptionCheck()) return nullptr;
    output += u"diag model=";
    output += model ? read_text(env, model) : u"null";
    output += u" time=";
    output += string_field("timeStr");
    counter(u" nobs=", "diagNobs");
    counter(u" no_eph=", "diagNoEph");
    counter(u" prange_fail=", "diagPrangeFail");
    counter(u" no_iflc_pair=", "diagNoIflcPair");
    counter(u" ionocorr_fail=", "diagIonocorrFail");
    counter(u" valsol_fail=", "diagValsolFail");
    counter(u" nv=", "diagNv");
    counter(u" nx=", "diagNx");
    counter(u" iter=", "diagIter");
    counter(u" stat=", "diagStat");
    counter(u" candidate GPS=", "candidateGps");
    counter(u" GLO=", "candidateGlo");
    counter(u" GAL=", "candidateGal");
    counter(u" BDS=", "candidateBds");
    counter(u" QZS=", "candidateQzs");
    counter(u" no_iflc_pair GPS=", "noIflcPairGps");
    counter(u" GLO=", "noIflcPairGlo");
    counter(u" GAL=", "noIflcPairGal");
    counter(u" BDS=", "noIflcPairBds");
    counter(u" QZS=", "noIflcPairQzs");
    counter(u" no_eph GPS=", "noEphGps");
    counter(u" GLO=", "noEphGlo");
    counter(u" GAL=", "noEphGal");
    counter(u" BDS=", "noEphBds");
    counter(u" QZS=", "noEphQzs");
    counter(u" used GPS=", "usedGps");
    counter(u" GLO=", "usedGlo");
    counter(u" GAL=", "usedGal");
    counter(u" BDS=", "usedBds");
    counter(u" QZS=", "usedQzs");
    counter(u" bds obs=", "bdsObs");
    counter(u" slot0P=", "bdsSlot0P");
    counter(u" slot1P=", "bdsSlot1P");
    counter(u" slot2P=", "bdsSlot2P");
    counter(u" C2=", "bdsCodeC2");
    counter(u" C6=", "bdsCodeC6");
    counter(u" C7=", "bdsCodeC7");
    counter(u" pair26=", "bdsPair26");
    counter(u" pair27=", "bdsPair27");
    counter(u" iflc plan=", "iflcPlanValid");
    counter(u" reject[np=", "iflcRejectNoPair");
    counter(u" eph=", "iflcRejectNoEph");
    counter(u" clk=", "iflcRejectClockRef");
    counter(u" bias=", "iflcRejectMissingBias");
    counter(u" health=", "iflcRejectSignalHealth");
    counter(u" var=", "iflcRejectVariance");
    counter(u"] gal[fnav=", "iflcGalFnav");
    counter(u" inav=", "iflcGalInav");
    counter(u"] bds[modern=", "iflcBdsModern");
    counter(u" legacy=", "iflcBdsLegacy");
    counter(u" b1c_b2a=", "iflcBdsB1cB2a");
    counter(u" b1i_b2a=", "iflcBdsB1iB2a");
    counter(u" b1i_b3i=", "iflcBdsB1iB3i");
    counter(u" b1i_b2i=", "iflcBdsB1iB2i");
    counter(u" fallback=", "iflcBdsLegacyFallback");
    counter(u"] doppler status=", "dopplerStatus");
    counter(u" avail=", "dopplerAvail");
    counter(u" used=", "dopplerUsed");
    counter(u" missing=", "dopplerMissing");
    counter(u" lsq_fail=", "dopplerLsqFail");
    decimal(u" rms=", "dopplerRms");
    decimal(u" max=", "dopplerMaxResidual");
    output += u" msg=";
    output += error.empty() ? u"ok" : error;
    return java_text(env, output);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_ResearchText_iflcStateLine(JNIEnv *env, jclass encoder, jstring model, jobject row)
{
    if (!row) return nullptr;
    const auto type = env->GetObjectClass(row);
    const auto decimal = env->GetStaticMethodID(encoder, "diagnosticNumber", "(DI)Ljava/lang/String;");
    if (env->ExceptionCheck()) return nullptr;
    const auto field = [&](const char *name, const char *sig) {
        return env->ExceptionCheck() ? nullptr : env->GetFieldID(type, name, sig);
    };
    const auto text = [&](const char *name) {
        const auto id = field(name, "Ljava/lang/String;");
        const auto value = id ? static_cast<jstring>(env->GetObjectField(row, id)) : nullptr;
        const auto result = read_text(env, value);
        if (value) env->DeleteLocalRef(value);
        return result;
    };
    const auto num = [&](const char *name) {
        const auto id = field(name, "D");
        return id ? env->GetDoubleField(row, id) : std::numeric_limits<double>::quiet_NaN();
    };
    const auto int_field = [&](const char *name) {
        const auto id = field(name, "I");
        return id ? env->GetIntField(row, id) : 0;
    };
    std::u16string output;
    bool first = true;
    const auto add = [&](std::u16string_view value) {
        if (!first) output += u',';
        first = false;
        const bool quote = value.find_first_of(u",\"\r\n") != value.npos;
        if (quote) output += u'"';
        for (const auto ch : value) {
            if (ch == u'"') output += ch;
            output += ch;
        }
        if (quote) output += u'"';
    };
    const auto number = [&](const char *name, jint precision) {
        const double value = num(name);
        auto encoded = std::isfinite(value) && !env->ExceptionCheck() ? static_cast<jstring>(
            env->CallStaticObjectMethod(encoder, decimal, value, precision)) : nullptr;
        if (!env->ExceptionCheck()) add(read_text(env, encoded));
        if (encoded) env->DeleteLocalRef(encoded);
    };
    const auto trim = [](std::u16string_view value) {
        while (!value.empty() && value.front() <= u' ') value.remove_prefix(1);
        while (!value.empty() && value.back() <= u' ') value.remove_suffix(1);
        return value;
    };
    add(trim(text("timeStr")));
    add(read_text(env, model));
    const int status = int_field("status");
    const auto error = text("errorMsg");
    const bool usable = status > 0 && !int_field("failureCode") && error.empty() &&
        std::isfinite(num("x")) && std::isfinite(num("y")) && std::isfinite(num("z"));
    add(usable ? u"1" : u"0");
    add(integer(status));
    add(integer(int_field("nsat")));
    number("pdop", 3);
    const char *diagnostics[] = {
        "diagNobs", "diagNoEph", "diagPrangeFail", "diagNoIflcPair", "diagIonocorrFail",
        "diagValsolFail", "diagNv", "diagNx", "diagIter", "diagStat",
        "candidateGps", "candidateGlo", "candidateGal", "candidateBds", "candidateQzs",
        "noIflcPairGps", "noIflcPairGlo", "noIflcPairGal", "noIflcPairBds", "noIflcPairQzs",
        "noEphGps", "noEphGlo", "noEphGal", "noEphBds", "noEphQzs",
        "usedGps", "usedGlo", "usedGal", "usedBds", "usedQzs",
        "bdsObs", "bdsSlot0P", "bdsSlot1P", "bdsSlot2P", "bdsCodeC2",
        "bdsCodeC6", "bdsCodeC7", "bdsPair26", "bdsPair27", "iflcPlanValid",
        "iflcRejectNoPair", "iflcRejectNoEph", "iflcRejectClockRef", "iflcRejectMissingBias", "iflcRejectSignalHealth",
        "iflcRejectVariance", "iflcGalFnav", "iflcGalInav", "iflcBdsModern", "iflcBdsLegacy",
        "iflcBdsB1cB2a", "iflcBdsB1iB2a", "iflcBdsB1iB3i", "iflcBdsB1iB2i", "iflcBdsLegacyFallback",
        "dopplerFileCapability", "dopplerStatus", "dopplerRaw", "dopplerAvail", "dopplerUsed",
        "dopplerMissing", "dopplerLsqFail"
    };
    for (const auto name : diagnostics) add(integer(int_field(name)));
    number("speed", 4);
    number("clockDriftMps", 6);
    number("dopplerWlsClockDriftMps", 6);
    number("dopplerRms", 4);
    number("dopplerMaxResidual", 4);
    add(trim(error));
    add(trim(text("diagMsg")));
    return java_text(env, output);
}
