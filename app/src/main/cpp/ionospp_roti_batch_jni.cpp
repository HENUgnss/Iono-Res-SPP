#include <jni.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>
#include <cstdio>
#include <cerrno>
#include <fstream>
#include <iterator>
#include <dirent.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include "ionospp_gnss.h"
#include "ionospp_external_dcb.h"
#include "ionospp_roti.h"
#include "ionospp_sha256.h"

namespace {
std::string value(JNIEnv *env, jstring text)
{
    if (!text) return {};
    const char *utf = env->GetStringUTFChars(text, nullptr);
    if (!utf) return {};
    std::string result(utf);
    env->ReleaseStringUTFChars(text, utf);
    return result;
}

void invalid(JNIEnv *env, const char *reason)
{
    if (!env->ExceptionCheck())
        if (auto type = env->FindClass("java/lang/IllegalArgumentException")) env->ThrowNew(type, reason);
}

template<size_t N>
bool finite_values(JNIEnv *env, jdoubleArray array, std::array<double, N> &values)
{
    if (!array || env->GetArrayLength(array) != N) {
        invalid(env, "ROTI vector size mismatch");
        return false;
    }
    env->GetDoubleArrayRegion(array, 0, N, values.data());
    if (env->ExceptionCheck()) return false;
    if (!std::all_of(values.begin(), values.end(), [](double n) { return std::isfinite(n); })) {
        invalid(env, "ROTI non-finite parameter");
        return false;
    }
    return true;
}

void io_failure(JNIEnv *env, const std::string &reason)
{
    if (!env->ExceptionCheck())
        if (auto type = env->FindClass("java/io/IOException")) env->ThrowNew(type, reason.c_str());
}

std::string file_path(JNIEnv *env, jbyteArray bytes)
{
    if (!bytes) return {};
    std::string path(env->GetArrayLength(bytes), '\0');
    if (!path.empty())
        env->GetByteArrayRegion(bytes, 0, path.size(), reinterpret_cast<jbyte *>(path.data()));
    return path;
}

// Android handles JSON parsing, Unicode and pretty-printing. The selected
// fields, product identity and completed-run checks are owned by the native driver.
class Json {
public:
    explicit Json(JNIEnv *e) : env(e), type(env->FindClass("org/json/JSONObject"))
    {
        if (!type) return;
        create = method("<init>", "()V");
        put_object = method("put", "(Ljava/lang/String;Ljava/lang/Object;)Lorg/json/JSONObject;");
        put_bool = method("put", "(Ljava/lang/String;Z)Lorg/json/JSONObject;");
        put_int = method("put", "(Ljava/lang/String;I)Lorg/json/JSONObject;");
        put_double = method("put", "(Ljava/lang/String;D)Lorg/json/JSONObject;");
        get_object = method("getJSONObject", "(Ljava/lang/String;)Lorg/json/JSONObject;");
        get_string = method("getString", "(Ljava/lang/String;)Ljava/lang/String;");
        get_array = method("getJSONArray", "(Ljava/lang/String;)Lorg/json/JSONArray;");
        get_int = method("getInt", "(Ljava/lang/String;)I");
        opt_int = method("optInt", "(Ljava/lang/String;I)I");
        get_bool = method("getBoolean", "(Ljava/lang/String;)Z");
        get_double = method("getDouble", "(Ljava/lang/String;)D");
        opt_string = method("optString", "(Ljava/lang/String;)Ljava/lang/String;");
        is_null = method("isNull", "(Ljava/lang/String;)Z");
        opt_bool = method("optBoolean", "(Ljava/lang/String;Z)Z");
        keys = method("keys", "()Ljava/util/Iterator;");
        if (!env->ExceptionCheck()) {
            const auto null_field = env->GetStaticFieldID(type, "NULL", "Ljava/lang/Object;");
            if (null_field) null_value = env->GetStaticObjectField(type, null_field);
        }
    }
    jobject object() const { return usable() ? env->NewObject(type, create) : nullptr; }
    void put(jobject dst, const char *key, jobject val) const
    {
        invoke_put(dst, key, put_object, val ? val : null_value);
    }
    void put(jobject dst, const char *key, const char *val) const
    {
        put(dst, key, std::string(val));
    }
    void put(jobject dst, const char *key, const std::string &val) const
    {
        if (!usable()) return;
        const auto str = env->NewStringUTF(val.c_str());
        put(dst, key, static_cast<jobject>(str));
        if (str) env->DeleteLocalRef(str);
    }
    void put(jobject dst, const char *key, bool val) const
    {
        invoke_put(dst, key, put_bool, static_cast<jboolean>(val));
    }
    void put(jobject dst, const char *key, jint val) const
    {
        invoke_put(dst, key, put_int, val);
    }
    void put(jobject dst, const char *key, jdouble val) const
    {
        invoke_put(dst, key, put_double, val);
    }
    void put(jobject dst, jstring key, const std::string &val) const
    {
        if (!usable() || !key || !dst) return;
        const auto str = env->NewStringUTF(val.c_str());
        if (str) {
            const auto ignored = env->CallObjectMethod(dst, put_object, key, str);
            if (ignored) env->DeleteLocalRef(ignored);
            env->DeleteLocalRef(str);
        }
    }
    jobject get(jobject src, const char *key) const { return property(src, key, get_object); }
    jobject array(jobject src, const char *key) const { return property(src, key, get_array); }
    jstring string(jobject src, const char *key) const {
        return static_cast<jstring>(property(src, key, get_string));
    }
    std::string string(jobject src, jstring key) const
    {
        if (!usable() || !key || !src) return {};
        const auto str = static_cast<jstring>(env->CallObjectMethod(src, get_string, key));
        auto result = env->ExceptionCheck() ? std::string{} : value(env, str);
        if (str) env->DeleteLocalRef(str);
        return result;
    }
    bool has_value(jobject src, const char *key) const { return !boolean(src, key, is_null); }
    bool flag(jobject src, const char *key) const { return boolean(src, key, opt_bool, JNI_FALSE); }
    bool required_flag(jobject src, const char *key) const { return boolean(src, key, get_bool); }
    jstring optional_string(jobject src, const char *key) const {
        return static_cast<jstring>(property(src, key, opt_string));
    }
    jint integer(jobject src, const char *key) const { return integer_property(src, key, get_int); }
    jint optional_int(jobject src, const char *key, jint fallback) const {
        return integer_property(src, key, opt_int, fallback);
    }
    jdouble number(jobject src, const char *key) const {
        if (!usable() || !src) return 0;
        const auto name = env->NewStringUTF(key);
        if (!name) return 0;
        const auto result = env->CallDoubleMethod(src, get_double, name);
        env->DeleteLocalRef(name);
        return result;
    }
    jobject entries(jobject src) const {
        return usable() && src ? env->CallObjectMethod(src, keys) : nullptr;
    }
private:
    JNIEnv *env;
    jclass type;
    jmethodID create{}, put_object{}, put_bool{}, put_int{}, put_double{};
    jmethodID get_object{}, get_string{}, get_array{}, is_null{}, opt_bool{}, keys{};
    jmethodID get_int{}, opt_int{}, get_bool{}, get_double{}, opt_string{};
    jobject null_value{};

    bool usable() const { return type && !env->ExceptionCheck(); }
    jmethodID method(const char *name, const char *signature) const {
        return usable() ? env->GetMethodID(type, name, signature) : nullptr;
    }
    jobject property(jobject src, const char *key, jmethodID getter) const
    {
        if (!usable() || !src) return nullptr;
        const auto name = env->NewStringUTF(key);
        if (!name) return nullptr;
        const auto result = env->CallObjectMethod(src, getter, name);
        env->DeleteLocalRef(name);
        return result;
    }
    template<class... Defaults>
    jint integer_property(jobject src, const char *key, jmethodID getter, Defaults... defaults) const
    {
        if (!usable() || !src) return 0;
        const auto name = env->NewStringUTF(key);
        if (!name) return 0;
        const auto result = env->CallIntMethod(src, getter, name, defaults...);
        env->DeleteLocalRef(name);
        return result;
    }
    template<class... Defaults>
    bool boolean(jobject src, const char *key, jmethodID getter, Defaults... defaults) const
    {
        if (!usable() || !src) return false;
        const auto name = env->NewStringUTF(key);
        if (!name) return false;
        const auto result = env->CallBooleanMethod(src, getter, name, defaults...);
        env->DeleteLocalRef(name);
        return result;
    }
    template<class T>
    void invoke_put(jobject dst, const char *key, jmethodID setter, T val) const
    {
        if (!usable() || !dst) return;
        const auto name = env->NewStringUTF(key);
        if (!name) return;
        const auto ignored = env->CallObjectMethod(dst, setter, name, val);
        if (ignored) env->DeleteLocalRef(ignored);
        env->DeleteLocalRef(name);
    }
};

class AndroidPaths {
public:
    AndroidPaths(JNIEnv *e, jclass c) : env(e), type(c) {
        encode = env->GetStaticMethodID(type, "utf8", "(Ljava/lang/String;)[B");
        if (encode) decode = env->GetStaticMethodID(type, "pathString", "([B)Ljava/lang/String;");
    }
    std::string get(jstring str) const {
        if (!str || env->ExceptionCheck()) return {};
        const auto bytes = static_cast<jbyteArray>(env->CallStaticObjectMethod(type, encode, str));
        auto result = env->ExceptionCheck() ? std::string{} : file_path(env, bytes);
        if (bytes) env->DeleteLocalRef(bytes);
        return result;
    }
    jstring string(const std::string &str) const {
        if (env->ExceptionCheck()) return nullptr;
        const auto bytes = env->NewByteArray(str.size());
        if (!bytes) return nullptr;
        env->SetByteArrayRegion(bytes, 0, str.size(), reinterpret_cast<const jbyte *>(str.data()));
        const auto result = env->ExceptionCheck() ? nullptr :
            static_cast<jstring>(env->CallStaticObjectMethod(type, decode, bytes));
        env->DeleteLocalRef(bytes);
        return result;
    }
private:
    JNIEnv *env;
    jclass type;
    jmethodID encode{}, decode{};
};

bool regular_file(const std::string &path)
{
    struct stat info;
    return !stat(path.c_str(), &info) && S_ISREG(info.st_mode);
}

std::string required_hash(JNIEnv *env, const std::string &path)
{
    std::string result;
    if (!env->ExceptionCheck() && !ionospp::sha256_file(path, result))
        io_failure(env, "Cannot hash ROTI input or sidecar");
    return result;
}

jobject window_parameters(const Json &json)
{
    const auto window = json.object();
    json.put(window, "window_contract", IONOSPP_ROTI_WINDOW_CONTRACT);
    json.put(window, "minimum_valid_delta_count", IONOSPP_ROTI_WINDOW_MIN_COUNT);
    json.put(window, "maximum_delta_count", IONOSPP_ROTI_WINDOW_CAPACITY);
    json.put(window, "interval", "(t-300s,t]");
    json.put(window, "current_delta_required", false);
    json.put(window, "gap_policy", "retain_only_valid_within_arc_differences; no_interpolation");
    return window;
}
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_IonoSppNative_postSingleInputAction(JNIEnv *, jclass, jint model,
    jboolean sbas_selected, jboolean sbas_exists, jboolean ionex_selected, jboolean ionex_exists,
    jboolean preparing)
{
    if (preparing && model == IONOOPT_SBAS) {
        if (!sbas_selected) return 1;
        if (!sbas_exists) return 2;
    }
    if (preparing && model == IONOOPT_RT_GIM) return 3;
    if (!preparing && model == IONOOPT_TEC) {
        if (!ionex_selected) return 4;
        if (!ionex_exists) return 5;
    }
    return 0;
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_IonoSppNative_postBatchInputIssueNative(JNIEnv *, jclass, jint models,
    jint outputs, jint systems, jint mode, jint weight, jdouble elevation,
    jboolean ionex, jboolean cnav, jboolean sbas, jboolean background)
{
    if (!models) return 1;
    if ((models & (1 << 4)) && !ionex) return 2;
    if ((models & (1 << 6)) && !cnav) return 3;
    if ((models & (1 << 9)) && !sbas) return 4;
    if (mode == ROTI_OFF) return 0;
    if (models != (1 << 2) || outputs != 1) return 5;
    if (systems != SYS_GPS) return 6;
    if (ionospp_roti_is_weighting_profile(weight) && (mode == ROTI_GATE_ONLY || std::abs(elevation - 15) > 1e-9))
        return 7;
    if (mode == ROTI_AUGMENT && ionospp_roti_is_weighting_profile(weight)) return background ? 9 : 8;
    return 0;
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_IonoSppNative_validateRotiBatch(JNIEnv *env, jclass, jint dcb, jdouble elevation,
    jint models, jint systems, jint outputs, jint mode, jint qc, jint weight, jint monitor,
    jboolean background)
{
    const bool weighted = weight >= ROTI_WEIGHT_DISTURBANCE_WLS && weight <= ROTI_WEIGHT_EQUAL_ROWS;
    if (!weighted && weight != ROTI_WEIGHT_NONE) {
        invalid(env, ("Removed or unknown ROTI weight profile: " + std::to_string(weight)).c_str());
        return;
    }
    if (mode == ROTI_OFF) return;
    if (monitor != ROTI_MONITOR_DELTA_TEC_5S_300S || (!weighted && mode != ROTI_MONITOR))
        invalid(env, "Unsupported ROTI monitor/weight combination");
    else if (mode < 1 || mode > 3 || models != (1 << 2) || outputs != 1)
        invalid(env, "ROTI requires IF12-only and SPP-only");
    else if (systems != SYS_GPS)
        invalid(env, "ROTI IF weighting requires GPS-only");
    else if ((mode != ROTI_MONITOR && mode != ROTI_AUGMENT) ||
             !std::isfinite(elevation) || std::abs(elevation - 15) > 1e-9 || !ionospp_roti_qc_supported(qc))
        invalid(env, "ROTI requires GPS IF12 SPP, 15deg, QC2--5, 5s/300s monitor; use MONITOR or AUGMENT");
    else if (weighted && mode == ROTI_AUGMENT && !background)
        invalid(env, "ROTI weighting requires precise configuration; import SP3/CLK/ANTEX, station and meteorology JSON");
    else if (background && !ionospp_precise_roti_dcb_mode_supported(dcb))
        invalid(env, "Precise ROTI requires Disabled or Selected file set only for external DCB");
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_RotiPreciseConfiguration_validateBaseNative(JNIEnv *env, jclass, jstring schema,
    jdoubleArray marker, jdoubleArray antenna, jdoubleArray from, jdoubleArray until,
    jdoubleArray met, jstring receiver, jstring station, jint sp3, jint clock)
{
    if (value(env, schema) != "ionospp-roti-precise-v1") {
        invalid(env, "precise ROTI configuration schema mismatch");
        return;
    }
    std::array<double, 3> xyz, enu, meteorology;
    std::array<double, 2> first, last;
    if (!finite_values(env, marker, xyz) || !finite_values(env, antenna, enu) ||
        !finite_values(env, from, first) || !finite_values(env, until, last) ||
        !finite_values(env, met, meteorology)) return;
    const auto [pressure, temperature, humidity] = meteorology;
    if (pressure < 100 || pressure > 1100 || temperature < 200 || temperature > 330 ||
        humidity < 0 || humidity > 1) invalid(env, "ROTI meteorology outside supported domain");
    else if (value(env, receiver).empty()) invalid(env, "ROTI receiver type missing");
    else if (value(env, station).empty()) invalid(env, "ROTI station missing");
    else if (sp3 < 1 || clock < 1) invalid(env, "Precise orbit and clock products missing");
}

static void validate_context(JNIEnv *env, jint expected,
    jint declared, jboolean additive)
{
    if (expected != declared) invalid(env, "ROTI QC identity mismatch");
    else if (additive) invalid(env, "Standalone additive ROTI strategy has been removed");
}

static void validate_fit(JNIEnv *env, jstring schema,
    jboolean complete, jint expected_qc, jint actual_qc, jint step, jint window, jint ddof,
    jstring window_contract, jint minimum, jstring receiver, jstring fitted_receiver,
    jstring observation, jobjectArray training)
{
    const auto model_schema = value(env, schema);
    if ((model_schema != "ionospp-roti-fitted-v1" && model_schema != "ionospp-weighted-fitted-v1") ||
        !complete || expected_qc != actual_qc ||
        step != 5 || window != 300 || ddof != 0) {
        invalid(env, "ROTI fitted model contract mismatch");
        return;
    }
    const auto contract = value(env, window_contract);
    if ((contract != IONOSPP_ROTI_WINDOW_CONTRACT && contract != "WENG_VALID_PAIRS_300S_MIN24_V1") || minimum != 24) {
        invalid(env, "ROTI calibration window differs: recalibrate for ROTI_VALID_PAIRS_300S_MIN24_V1");
        return;
    }
    if (value(env, receiver) != value(env, fitted_receiver)) {
        invalid(env, "ROTI receiver type differs from calibration");
        return;
    }
    const auto evaluation = value(env, observation);
    if (env->ExceptionCheck()) return;
    const jsize count = env->GetArrayLength(training);
    for (jsize i = 0; i < count; ++i) {
        auto hash = static_cast<jstring>(env->GetObjectArrayElement(training, i));
        if (env->ExceptionCheck()) return;
        const bool overlaps = evaluation == value(env, hash);
        if (hash) env->DeleteLocalRef(hash);
        if (env->ExceptionCheck()) return;
        if (overlaps) {
            invalid(env, "ROTI training/evaluation observation overlap");
            return;
        }
    }
}

static void validate_parameters(JNIEnv *env, jdouble first_week,
    jdouble last_week, jobjectArray names, jdoubleArray values, jint sp3, jint clock)
{
    const auto valid_week = [](double week) {
        return week >= 0 && week <= std::numeric_limits<int>::max() && std::floor(week) == week;
    };
    if (!valid_week(first_week) || !valid_week(last_week)) {
        invalid(env, "ROTI GPS week must be a nonnegative integer");
        return;
    }
    if (env->GetArrayLength(names) != 4) {
        invalid(env, "ROTI needs all four disturbance classes");
        return;
    }
    std::array<double, 12> coefficients;
    if (!finite_values(env, values, coefficients)) return;
    constexpr const char *classes[] = {"Quiet", "Moderate I", "Moderate II", "Severe"};
    for (int i = 0; i < 4; ++i) {
        auto name = static_cast<jstring>(env->GetObjectArrayElement(names, i));
        if (env->ExceptionCheck()) return;
        const auto actual = value(env, name);
        if (name) env->DeleteLocalRef(name);
        if (env->ExceptionCheck()) return;
        if (actual != classes[i]) {
            invalid(env, "ROTI class order mismatch");
            return;
        }
        if (coefficients[i*3] <= 0 || coefficients[i*3+1] < 0 || coefficients[i*3+2] <= 0) {
            invalid(env, "ROTI invalid coefficients");
            return;
        }
    }
    if (sp3 > 16 || clock > 16) invalid(env, "Too many precise product files");
}

static jstring build_configuration(JNIEnv *env, jclass type, jboolean broadcast,
    jboolean fitted, jdoubleArray marker, jdoubleArray antenna, jdoubleArray from,
    jdoubleArray until, jdoubleArray met, jdoubleArray coefficients, jobjectArray orbit,
    jobjectArray clock, jstring atx)
{
    std::array<double, 3> xyz, enu, meteorology;
    std::array<double, 2> first, last;
    std::array<double, 12> parameters;
    if (!finite_values(env, marker, xyz) || !finite_values(env, antenna, enu) ||
        !finite_values(env, from, first) || !finite_values(env, until, last) ||
        !finite_values(env, met, meteorology) || !finite_values(env, coefficients, parameters))
        return nullptr;
    const auto decimal = env->GetStaticMethodID(type, "configNumber", "(D)Ljava/lang/String;");
    if (!decimal) return nullptr;
    const auto number = [&](double input) {
        if (env->ExceptionCheck()) return std::string{};
        auto text = static_cast<jstring>(env->CallStaticObjectMethod(type, decimal, input));
        if (env->ExceptionCheck()) return std::string{};
        auto result = value(env, text);
        if (text) env->DeleteLocalRef(text);
        return result;
    };
    std::string result = broadcast ? "IONOSPP_ROTI_PRECISE_V2\n" : "IONOSPP_ROTI_PRECISE_V1\n";
    const auto triple = [&](const double *p) {
        result += number(p[0]) + " " + number(p[1]) + " " + number(p[2]) + "\n";
    };
    triple(xyz.data());
    triple(enu.data());
    result += std::to_string(static_cast<int>(first[0])) + " " + number(first[1]) + " " +
              std::to_string(static_cast<int>(last[0])) + " " + number(last[1]) + "\n";
    triple(meteorology.data());
    result += fitted ? "1\n" : "0\n";
    for (size_t i = 0; i < parameters.size(); i += 3) triple(parameters.data() + i);
    for (auto files : {orbit, clock}) {
        if (env->ExceptionCheck() || !files) return nullptr;
        const auto count = env->GetArrayLength(files);
        result += std::to_string(count) + "\n";
        for (jsize i = 0; i < count; ++i) {
            auto path = static_cast<jstring>(env->GetObjectArrayElement(files, i));
            if (env->ExceptionCheck() || !path) return nullptr;
            result += value(env, path) + "\n";
            env->DeleteLocalRef(path);
        }
    }
    result += value(env, atx) + "\n";
    if (broadcast)
        result += "1 0 0 " + number((last[0] - first[0]) * 604800 + last[1] - first[1]) + "\n";
    return env->ExceptionCheck() ? nullptr : env->NewStringUTF(result.c_str());
}

namespace {
std::string product_source(const std::string &base, const std::string &entry)
{
    const auto slash = base.find_last_of('/');
    if (!entry.empty() && entry.front() == '/') return entry;
    return slash == base.npos ? entry : base.substr(0, slash + 1) + entry;
}

bool freeze_product(JNIEnv *env, const std::string &base, const std::string &target_dir,
                    const std::string &entry, const std::string &filename, std::string &frozen)
{
    if (env->ExceptionCheck()) return false;
    const auto source = product_source(base, entry);
    const auto target = target_dir + "/" + filename;
    if (filename.empty() || filename.find('/') != filename.npos ||
        target.find_first_of("\r\n") != target.npos) {
        invalid(env, "Invalid ROTI frozen product path");
        return false;
    }
    struct stat info;
    if (stat(source.c_str(), &info) || !S_ISREG(info.st_mode)) {
        io_failure(env, "ROTI product missing");
        return false;
    }
    FILE *input = fopen(source.c_str(), "rb");
    if (!input) {
        io_failure(env, "Cannot open ROTI product");
        return false;
    }
    const int descriptor = open(target.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0666);
    if (descriptor < 0) {
        const int error = errno;
        fclose(input);
        io_failure(env, error == EEXIST ? "Destination already exists: " + filename :
                                         "Cannot create ROTI frozen product: " + filename);
        return false;
    }
    FILE *output = fdopen(descriptor, "wb");
    bool ok = output != nullptr;
    if (output) {
        unsigned char buffer[16384];
        size_t count;
        while ((count = fread(buffer, 1, sizeof(buffer), input)) > 0) {
            if (fwrite(buffer, 1, count, output) != count) {
                ok = false;
                break;
            }
        }
        if (ferror(input)) ok = false;
        if (fclose(output)) ok = false;
    } else close(descriptor);
    fclose(input);
    std::string original;
    if (!ok || !ionospp::sha256_file(target, frozen) ||
        !ionospp::sha256_file(source, original) || frozen != original) {
        unlink(target.c_str());
        io_failure(env, ok ? "ROTI product changed during freezing" : "Cannot write ROTI frozen product");
        return false;
    }
    return true;
}
}

static jobjectArray freeze_products(JNIEnv *env,
    jbyteArray configuration, jbyteArray folder, jobjectArray orbits,
    jobjectArray clocks, jstring antennas, jobject hashes)
{
    const auto base = file_path(env, configuration);
    if (env->ExceptionCheck()) return nullptr;
    const auto directory = file_path(env, folder);
    if (env->ExceptionCheck()) return nullptr;
    const auto runner = env->FindClass("com/ionores/spp/RotiBatchRunner");
    if (!runner) return nullptr;
    const AndroidPaths paths(env, runner);
    if (env->ExceptionCheck()) return nullptr;
    const auto string_type = env->FindClass("java/lang/String");
    const auto array_type = string_type ? env->FindClass("[Ljava/lang/String;") : nullptr;
    if (!array_type) return nullptr;
    const auto result = env->NewObjectArray(3, array_type, nullptr);
    if (!result) return nullptr;
    const Json json(env);
    const auto freeze = [&](jstring path, const std::string &name) -> jstring {
        const auto source = paths.get(path);
        std::string digest;
        if (!freeze_product(env, base, directory, source, name, digest)) return nullptr;
        json.put(hashes, name.c_str(), digest);
        return paths.string(directory + "/" + name);
    };
    for (jint group = 0; group < 3; ++group) {
        const auto files = group == 0 ? orbits : clocks;
        const auto count = group == 2 ? 1 : env->GetArrayLength(files);
        const auto output = env->NewObjectArray(count, string_type, nullptr);
        if (!output) return nullptr;
        for (jsize i = 0; i < count; ++i) {
            const auto path = group == 2 ? antennas :
                static_cast<jstring>(env->GetObjectArrayElement(files, i));
            const auto index = std::to_string(i);
            const auto name = group == 0 ? "precise_sp3_" + index + ".sp3" :
                group == 1 ? "precise_clock_" + index + ".clk" : "precise_antenna.atx";
            const auto copied = freeze(path, name);
            if (path && group != 2) env->DeleteLocalRef(path);
            if (!copied) return nullptr;
            env->SetObjectArrayElement(output, i, copied);
            env->DeleteLocalRef(copied);
            if (env->ExceptionCheck()) return nullptr;
        }
        env->SetObjectArrayElement(result, group, output);
        env->DeleteLocalRef(output);
        if (env->ExceptionCheck()) return nullptr;
    }
    return result;
}

static void complete_configuration(JNIEnv *env,
    jobject config, jobject hashes, jobject model, jstring observation)
{
    const Json json(env);
    json.put(config, "window_parameters", window_parameters(json));
    json.put(config, "frozen_product_sha256", hashes);
    json.put(config, "fitted_model", model);
    json.put(config, "observation_sha256", static_cast<jobject>(observation));
    json.put(config, "coordinate_use", "noise extraction and initial seed; never fixed as position solution");
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_RotiPreciseConfiguration_prepareNative(JNIEnv *env, jclass type,
    jobject config, jbyteArray config_path, jbyteArray directory, jstring printed_path,
    jstring observation, jint qc)
{
    if (env->EnsureLocalCapacity(96) != 0) return nullptr;
    const Json json(env);
    const auto declared = json.integer(config, "qc_profile");
    const bool additive = json.has_value(config, "additive_model_file");
    if (env->ExceptionCheck()) return nullptr;
    validate_context(env, qc, declared, additive);
    if (env->ExceptionCheck()) return nullptr;
    const auto read_json = env->GetStaticMethodID(type, "readJson", "(Ljava/lang/String;)Lorg/json/JSONObject;");
    const auto parse_json = env->GetStaticMethodID(type, "parseJson", "([B)Lorg/json/JSONObject;");
    const auto read = [&](jstring path) {
        return env->ExceptionCheck() ? nullptr : env->CallStaticObjectMethod(type, read_json, path);
    };
    const auto array_type = env->FindClass("org/json/JSONArray");
    const auto string_type = env->FindClass("java/lang/String");
    const auto length = env->GetMethodID(array_type, "length", "()I");
    const auto item_string = env->GetMethodID(array_type, "getString", "(I)Ljava/lang/String;");
    const auto item_number = env->GetMethodID(array_type, "getDouble", "(I)D");
    const auto item_object = env->GetMethodID(array_type, "getJSONObject", "(I)Lorg/json/JSONObject;");
    if (env->ExceptionCheck()) return nullptr;
    const auto strings = [&](jobject array) -> jobjectArray {
        if (!array || env->ExceptionCheck()) return nullptr;
        const auto count = env->CallIntMethod(array, length);
        if (env->ExceptionCheck()) return nullptr;
        const auto output = env->NewObjectArray(count, string_type, nullptr);
        for (jsize i = 0; output && i < count; ++i) {
            const auto str = env->CallObjectMethod(array, item_string, i);
            if (env->ExceptionCheck()) return nullptr;
            env->SetObjectArrayElement(output, i, str);
            env->DeleteLocalRef(str);
        }
        return output;
    };
    const auto numbers = [&](jobject array, jsize expected) -> jdoubleArray {
        if (!array || env->ExceptionCheck()) return nullptr;
        const auto count = env->CallIntMethod(array, length);
        if (env->ExceptionCheck()) return nullptr;
        if (count != expected) {
            invalid(env, "ROTI vector size mismatch");
            return nullptr;
        }
        double data[3];
        for (jsize i = 0; i < count; ++i) {
            data[i] = env->CallDoubleMethod(array, item_number, i);
            if (env->ExceptionCheck()) return nullptr;
        }
        const auto output = env->NewDoubleArray(count);
        if (output) env->SetDoubleArrayRegion(output, 0, count, data);
        return output;
    };
    const auto model = json.has_value(config, "model_file") ? json.string(config, "model_file") : nullptr;
    const auto orbits = strings(json.array(config, "sp3_files"));
    const auto clocks = strings(json.array(config, "clock_files"));
    const auto antennas = json.string(config, "antex_file");
    if (env->ExceptionCheck()) return nullptr;
    if (env->GetArrayLength(orbits) > 16 || env->GetArrayLength(clocks) > 16) {
        invalid(env, "Too many precise product files");
        return nullptr;
    }
    const auto hashes = json.object();
    jobject fitted = nullptr;
    std::string model_source, model_hash, base, folder;
    if (model) {
        const auto runner = env->FindClass("com/ionores/spp/RotiBatchRunner");
        if (!runner) return nullptr;
        const AndroidPaths paths(env, runner);
        model_source = paths.get(model);
        base = file_path(env, config_path);
        folder = file_path(env, directory);
        if (env->ExceptionCheck()) return nullptr;
        std::ifstream stream(product_source(base, model_source), std::ios::binary);
        if (!stream) {
            io_failure(env, "Cannot read ROTI fitted model");
            return nullptr;
        }
        const std::string contents{std::istreambuf_iterator<char>(stream), std::istreambuf_iterator<char>()};
        if (stream.bad() || contents.size() > std::numeric_limits<jsize>::max()) {
            io_failure(env, "Cannot read ROTI fitted model");
            return nullptr;
        }
        model_hash = ionospp::sha256_bytes(contents);
        const auto bytes = env->NewByteArray(contents.size());
        if (!bytes) return nullptr;
        env->SetByteArrayRegion(bytes, 0, contents.size(), reinterpret_cast<const jbyte *>(contents.data()));
        if (env->ExceptionCheck()) return nullptr;
        fitted = env->CallStaticObjectMethod(type, parse_json, bytes);
    }
    if (env->ExceptionCheck()) return nullptr;
    if (fitted) {
        const auto schema = json.string(fitted, "schema");
        const auto complete = json.required_flag(fitted, "fit_complete");
        const auto fitted_qc = json.integer(fitted, "qc_profile");
        const auto step = json.integer(fitted, "dt_seconds");
        const auto window = json.integer(fitted, "window_seconds");
        const auto ddof = json.integer(fitted, "ddof");
        const auto contract = json.optional_string(fitted, "window_contract");
        const auto minimum = json.optional_int(fitted, "minimum_valid_delta_count", -1);
        const auto receiver = json.string(config, "receiver_type");
        const auto fitted_receiver = json.string(fitted, "receiver_type");
        const auto training = strings(json.array(fitted, "training_observation_sha256"));
        if (env->ExceptionCheck()) return nullptr;
        validate_fit(env, schema, complete,
            qc, fitted_qc, step, window, ddof, contract, minimum, receiver, fitted_receiver,
            observation, training);
        if (env->ExceptionCheck()) return nullptr;
    }
    const auto parameters = fitted ? fitted : read(printed_path);
    const auto coefficients = json.array(parameters, "coefficients");
    if (env->ExceptionCheck()) return nullptr;
    const auto count = env->CallIntMethod(coefficients, length);
    if (env->ExceptionCheck()) return nullptr;
    if (count != 4) {
        invalid(env, "ROTI needs all four disturbance classes");
        return nullptr;
    }
    const auto classes = env->NewObjectArray(count, string_type, nullptr);
    double data[12];
    for (jsize i = 0; i < count; ++i) {
        const auto coefficient = env->CallObjectMethod(coefficients, item_object, i);
        if (env->ExceptionCheck()) return nullptr;
        const auto name = json.string(coefficient, "class");
        data[i * 3] = json.number(coefficient, "a0_m");
        data[i * 3 + 1] = json.number(coefficient, "a1_m");
        data[i * 3 + 2] = json.number(coefficient, "theta_c_deg");
        if (env->ExceptionCheck()) return nullptr;
        env->SetObjectArrayElement(classes, i, name);
    }
    const auto flattened = env->NewDoubleArray(12);
    if (!flattened) return nullptr;
    env->SetDoubleArrayRegion(flattened, 0, 12, data);
    const auto from = numbers(json.array(config, "valid_from_gpst"), 2);
    const auto until = numbers(json.array(config, "valid_until_gpst"), 2);
    if (env->ExceptionCheck()) return nullptr;
    double first_week, last_week;
    env->GetDoubleArrayRegion(from, 0, 1, &first_week);
    env->GetDoubleArrayRegion(until, 0, 1, &last_week);
    validate_parameters(env,
        first_week, last_week, classes, flattened, env->GetArrayLength(orbits), env->GetArrayLength(clocks));
    if (env->ExceptionCheck()) return nullptr;
    const auto marker = numbers(json.array(config, "marker_xyz_m"), 3);
    const auto antenna = numbers(json.array(config, "antenna_enu_m"), 3);
    const auto met = json.get(config, "meteorology");
    const double weather[] = {json.number(met, "pressure_hpa"), json.number(met, "temperature_k"),
                              json.number(met, "relative_humidity")};
    if (env->ExceptionCheck()) return nullptr;
    const auto meteorology = env->NewDoubleArray(3);
    if (!meteorology) return nullptr;
    env->SetDoubleArrayRegion(meteorology, 0, 3, weather);
    if (model) {
        constexpr char name[] = "roti_fitted_model_copy.json";
        std::string digest;
        if (!freeze_product(env, base, folder, model_source, name, digest)) return nullptr;
        if (digest != model_hash) {
            unlink((folder + "/" + name).c_str());
            io_failure(env, "ROTI fitted model changed after validation");
            return nullptr;
        }
        json.put(hashes, name, digest);
    }
    const auto paths = freeze_products(env, config_path, directory, orbits, clocks, antennas, hashes);
    if (!paths || env->ExceptionCheck()) return nullptr;
    const auto orbit_paths = static_cast<jobjectArray>(env->GetObjectArrayElement(paths, 0));
    const auto clock_paths = static_cast<jobjectArray>(env->GetObjectArrayElement(paths, 1));
    const auto antenna_paths = static_cast<jobjectArray>(env->GetObjectArrayElement(paths, 2));
    const auto atx = static_cast<jstring>(env->GetObjectArrayElement(antenna_paths, 0));
    if (env->ExceptionCheck()) return nullptr;
    const auto content = build_configuration(env, type,
        json.flag(config, "solver_broadcast_corrections"), fitted != nullptr, marker, antenna,
        from, until, meteorology, flattened, orbit_paths, clock_paths, atx);
    if (!content || env->ExceptionCheck()) return nullptr;
    complete_configuration(env, config, hashes, fitted, observation);
    return env->ExceptionCheck() ? nullptr : content;
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_RotiBatchRunner_hashFileNative(JNIEnv *env, jclass, jbyteArray file)
{
    const auto path = file_path(env, file);
    if (env->ExceptionCheck()) return nullptr;
    std::string digest;
    if (!ionospp::sha256_file(path, digest)) {
        io_failure(env, "Cannot hash ROTI input or sidecar");
        return nullptr;
    }
    return env->NewStringUTF(digest.c_str());
}

extern "C" JNIEXPORT jobject JNICALL
Java_com_ionores_spp_RotiBatchRunner_nativeRunManifest(JNIEnv *env, jclass type,
    jobjectArray inputs, jint dcb, jdouble elevation, jint models, jint systems, jint outputs,
    jint mode, jint qc, jint weight, jint monitor, jobjectArray platform, jbyteArray qc_bytes,
    jobject qc_parameters, jbyteArray weight_bytes, jobject weight_parameters, jobject configuration,
    jbyteArray configuration_file)
{
    const Json json(env);
    const AndroidPaths paths(env, type);
    auto manifest = json.object();
    const bool delta_tec_monitor = monitor == ROTI_MONITOR_DELTA_TEC_5S_300S;
    constexpr const char *qc_names[] = {"ORI_MW_GF", "MW_GF", "ADAPTIVE_GF_DI", "ADAPTIVE_GF_ROTI"};
    const char *weight_name;
    switch (weight) {
    case ROTI_WEIGHT_NONE: weight_name = "MONITOR_ONLY_NO_WEIGHT_MODEL"; break;
    case ROTI_WEIGHT_DISTURBANCE_WLS: weight_name = "DISTURBANCE_IF_CODE_PLUS_OTHER_V1"; break;
    case ROTI_WEIGHT_QUIET_WLS: weight_name = "QUIET_IF_CODE_PLUS_OTHER_V1"; break;
    case ROTI_WEIGHT_EQUAL_ROWS: weight_name = "EQUAL_ROW_WEIGHT_CONTROL"; break;
    default: invalid(env, "Unknown ROTI weight"); return nullptr;
    }
    if (!manifest || !inputs || !platform || env->GetArrayLength(inputs) != 6 ||
        env->GetArrayLength(platform) != 3 || !ionospp_roti_qc_supported(qc)) {
        invalid(env, "Invalid ROTI manifest arguments");
        return nullptr;
    }
    json.put(manifest, "schema", "ionospp-roti-run-v3");
    json.put(manifest, "mode", mode);
    json.put(manifest, "qc_profile", qc);
    json.put(manifest, "qc_contract", "ROTI_CYCLE_SLIP_FOUR_METHODS_V3");
    json.put(manifest, "lli_bit0_policy", "diagnostic_only_reference_calc_ROTI");
    json.put(manifest, "qc_profile_name", qc_names[qc - ROTI_QC_ORI_MW_GF]);
    json.put(manifest, "cycle_slip_action", "DETECT_AND_REPAIR_integer_only_auxiliary_phase");
    json.put(manifest, "weight_profile", weight_name);
    json.put(manifest, "weight_profile_id", weight);
    json.put(manifest, "monitor_profile", "DELTA_TEC_5S_300S");
    const auto monitor_parameters = json.object();
    json.put(monitor_parameters, "dt_seconds", 5);
    json.put(monitor_parameters, "rot_count", IONOSPP_ROTI_WINDOW_CAPACITY);
    json.put(monitor_parameters, "window_seconds", IONOSPP_ROTI_WINDOW_SECONDS);
    json.put(monitor_parameters, "window_std_ddof", 0);
    json.put(manifest, "monitor_parameters", monitor_parameters);
    if (delta_tec_monitor) json.put(manifest, "window_parameters", window_parameters(json));
    json.put(manifest, "monitor_elevation_cutoff_deg", 15);
    json.put(manifest, "roti_unit", delta_tec_monitor ? "TECU_DELTA_5S" : "TECU/min");
    json.put(manifest, "algorithm_parameters_scope", "QC detector contract; effective sampling is monitor_parameters");
    json.put(manifest, "variance_domain", "IF_CODE_DIRECT");
    json.put(manifest, "fallback", "legacy_on_missing_or_unsupported_roti_or_unready_geometry");
    if (env->ExceptionCheck()) return nullptr;
    json.put(manifest, "source_fingerprint", env->GetObjectArrayElement(platform, 0));
    json.put(manifest, "solver_trace_schema", "last_rescode_qr_v1; raw_H_v_variance_all_clock_constraints; read_only");
    if (env->ExceptionCheck()) return nullptr;
    json.put(manifest, "build_utc", env->GetObjectArrayElement(platform, 1));
    if (env->ExceptionCheck()) return nullptr;
    json.put(manifest, "runtime", env->GetObjectArrayElement(platform, 2));

    const auto hashes = json.object();
    std::string observation;
    for (jsize i = 0; i < 6 && !env->ExceptionCheck(); ++i) {
        const auto name = std::to_string(i);
        const auto path = i == 5 && dcb == 0 ? std::string{} :
            paths.get(static_cast<jstring>(env->GetObjectArrayElement(inputs, i)));
        if (i == 0) observation = path;
        if (path.empty()) {
            json.put(hashes, name.c_str(), static_cast<jobject>(nullptr));
            continue;
        }
        const auto files = json.object();
        size_t first = 0;
        while (first < path.size() && !env->ExceptionCheck()) {
            const auto split = i == 5 ? path.find('|', first) : path.npos;
            auto part = path.substr(first, split - first);
            if (i == 5) {
                const auto start = part.find_first_not_of(" \t\r\n\v\f");
                part = start == part.npos ? std::string{} :
                    part.substr(start, part.find_last_not_of(" \t\r\n\v\f") - start + 1);
            }
            if (regular_file(part)) {
                const auto key = paths.string(part);
                json.put(files, key, required_hash(env, part));
                if (key) env->DeleteLocalRef(key);
            }
            if (split == path.npos) break;
            first = split + 1;
        }
        json.put(hashes, name.c_str(), files);
        if (files) env->DeleteLocalRef(files);
    }
    json.put(manifest, "input_hashes", hashes);
    json.put(manifest, "dataset_id", required_hash(env, observation));
    json.put(manifest, "model_mask", models);
    json.put(manifest, "navsys_mask", systems);
    json.put(manifest, "output_mask", outputs);
    json.put(manifest, "elevation_mask_deg", elevation);
    json.put(manifest, "external_dcb_mode", dcb);
    json.put(manifest, "truth_used_by_solver", false);
    json.put(manifest, "initialization", "legacy_previous_success_else_header");
    json.put(manifest, "base_random_model", "Disturbance-dependent IF code noise; MONITOR retains original E/CN0");
    json.put(manifest, "robust_fault_identification",
        "global_test_failure_with_real_dof_below_2_returns_DETECTED_NOT_IDENTIFIABLE; artificial_clock_rows_not_counted");
    json.put(manifest, "algorithm_parameters", qc_parameters);
    if (env->ExceptionCheck()) return nullptr;
    json.put(manifest, "algorithm_parameters_sha256", ionospp::sha256_bytes(file_path(env, qc_bytes)));

    if (delta_tec_monitor && !env->ExceptionCheck()) {
        json.put(manifest, "effective_weight_parameters", weight_parameters);
        if (env->ExceptionCheck()) return nullptr;
        json.put(manifest, "weight_parameters_sha256", ionospp::sha256_bytes(file_path(env, weight_bytes)));
        const bool applied = ionospp_roti_is_weighting_profile(weight) && mode == ROTI_AUGMENT;
        const bool equal = weight == ROTI_WEIGHT_EQUAL_ROWS;
        json.put(manifest, "variance_domain", applied ? (equal ? "EQUAL_ROW_WEIGHT_CONTROL" :
            "ROTI_IF_CODE_PLUS_OTHER_VARIANCE_V1") : "LEGACY_TOTAL_VARIANCE");
        json.put(manifest, "fallback", applied ?
            "exclude_invalid_ROTI_or_pair; temporary_legacy_only_before_geometry_ready" : "legacy_monitor_only");
        json.put(manifest, "base_random_model", applied ? (equal ? "strict_real_row_variance_1m2_literature_control" :
            "ROTI_IF_code_noise_once_plus_ephemeris_bias_iono_trop_once; no_CN0_floor_Pstd_or_IGG3") :
            "original_elevation_CN0_total_variance");
        json.put(manifest, "algorithm_parameters_scope",
            "QC detector contract only; effective_weight_parameters defines literal delta-TEC monitoring and published weighting");
        json.put(manifest, "paper_experiment_reproduced", false);
        json.put(manifest, "observation_corrections",
            "IonoRes-Spp broadcast orbit/clock and Saastamoinen; paper uses precise products, calibration used Hopfield and antenna information");
        json.put(manifest, "solver_trace_schema", "last_rescode_qr_v1_with_roti_weight_terms_v1; read_only");
    }
    if (configuration && !env->ExceptionCheck()) {
        json.put(manifest, "effective_precise_configuration", configuration);
        if (json.has_value(configuration, "fitted_model")) {
            const auto fit = json.get(configuration, "fitted_model");
            json.put(weight_parameters, "coefficients", json.array(fit, "coefficients"));
            json.put(weight_parameters, "parameter_source", "independently_fitted_training_model");
        }
        if (env->ExceptionCheck()) return nullptr;
        json.put(manifest, "precise_configuration_sha256",
                 required_hash(env, file_path(env, configuration_file)));
        json.put(manifest, "observation_corrections", json.flag(configuration, "solver_broadcast_corrections") ?
            "original broadcast orbit/clock and Saastamoinen; precise products only used in frozen noise extraction" :
            "IGS precise SP3/CLK, satellite IF PCO, spherical-ray Hopfield with explicit surface meteorology");
        json.put(manifest, "initialization",
            "previous_success_else_configured_antenna_position; coordinates also used only for noise extraction");
        json.put(manifest, "noise_extraction",
            "Eq4; arithmetic mean receiver clock per epoch; independent known reference, not postfit positioning residual");
        json.put(manifest, "parameter_source", static_cast<jobject>(json.string(weight_parameters, "parameter_source")));
    }
    json.put(manifest, "completed", false);
    return env->ExceptionCheck() ? nullptr : manifest;
}

extern "C" int ionospp_record_dcb_input(JNIEnv *env, jobject files, const char *path,
                                        const char *hash, const char *origin)
{
    if (env->PushLocalFrame(20) < 0) return 0;
    bool written = false;
    const Json json(env);
    const auto runner = env->FindClass("com/ionores/spp/RotiBatchRunner");
    if (runner && !env->ExceptionCheck()) {
        const AndroidPaths paths(env, runner);
        const auto entry = json.object();
        if (entry) {
            json.put(entry, "path", static_cast<jobject>(paths.string(path)));
            json.put(entry, "sha256", hash);
            json.put(entry, "origin", origin);
            if (!env->ExceptionCheck()) {
                const auto type = env->GetObjectClass(files);
                const auto put = type ? env->GetMethodID(type, "put",
                    "(Ljava/lang/Object;)Lorg/json/JSONArray;") : nullptr;
                if (put) written = env->CallObjectMethod(files, put, entry) != nullptr;
            }
        }
    }
    env->PopLocalFrame(nullptr);
    return written && !env->ExceptionCheck();
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_RotiBatchRunner_finishNativeRunManifest(JNIEnv *env, jclass type, jobject manifest,
    jbyteArray folder, jbyteArray configuration_file, jint success, jobject dcb_load_order)
{
    const auto directory = file_path(env, folder) + "/";
    if (env->ExceptionCheck()) return false;
    const Json json(env);
    const AndroidPaths paths(env, type);
    auto sidecars = json.object();
    std::vector<std::string> names;
    std::unique_ptr<DIR, int(*)(DIR*)> listing(opendir(directory.c_str()), closedir);
    if (listing) {
        while (auto entry = readdir(listing.get())) {
            const std::string name = entry->d_name;
            if (name != "roti_run_manifest.json" && regular_file(directory + name)) names.push_back(name);
        }
    }
    std::sort(names.begin(), names.end());
    for (const auto &name : names) {
        if (env->ExceptionCheck()) return false;
        const auto key = paths.string(name);
        json.put(sidecars, key, required_hash(env, directory + name));
        if (key) env->DeleteLocalRef(key);
    }
    json.put(manifest, "sidecar_sha256", sidecars);
    json.put(manifest, "external_dcb_load_order", dcb_load_order);
    json.put(manifest, "completed", success == 1);
    if (!configuration_file) return !env->ExceptionCheck();
    if (env->ExceptionCheck()) return false;
    const auto expected = json.get(json.get(manifest, "effective_precise_configuration"), "frozen_product_sha256");
    const auto expected_config = json.string(manifest, "precise_configuration_sha256");
    if (env->ExceptionCheck()) return false;
    std::string digest;
    bool intact = ionospp::sha256_file(file_path(env, configuration_file), digest) &&
                  digest == value(env, expected_config);
    const auto entries = json.entries(expected);
    if (!entries || env->ExceptionCheck()) return false;
    const auto iterator = env->GetObjectClass(entries);
    const auto has_next = iterator ? env->GetMethodID(iterator, "hasNext", "()Z") : nullptr;
    const auto next = has_next ? env->GetMethodID(iterator, "next", "()Ljava/lang/Object;") : nullptr;
    if (!next) return false;
    while (!env->ExceptionCheck() && env->CallBooleanMethod(entries, has_next)) {
        const auto key = static_cast<jstring>(env->CallObjectMethod(entries, next));
        if (env->ExceptionCheck()) return false;
        const auto path = directory + paths.get(key);
        const auto expected_hash = json.string(expected, key);
        const bool matches = ionospp::sha256_file(path, digest) && digest == expected_hash;
        intact = intact && matches;
        env->DeleteLocalRef(key);
    }
    json.put(manifest, "frozen_inputs_intact", intact);
    if (!intact) json.put(manifest, "completed", false);
    return intact && !env->ExceptionCheck();
}
