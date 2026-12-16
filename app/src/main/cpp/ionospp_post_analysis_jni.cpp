#include <jni.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <zlib.h>
#include <sys/stat.h>
#include <unistd.h>

#include "ionospp_gnss.h"
#include "ionospp_post_statistics.h"

namespace {
constexpr int base_models = 10;
using ionospp::post::radians;
using ionospp::post::Errors;
using ionospp::post::Reference;
using ionospp::post::ErrorSeries;
using ionospp::post::position_errors;
using ionospp::post::append_stats;

std::u16string trimmed_text(JNIEnv *env, jstring label, jsize limit = -1, bool trim = true)
{
    if (!label) return {};
    const auto *chars = env->GetStringChars(label, nullptr);
    if (!chars) return {};
    const jsize length = env->GetStringLength(label);
    jsize begin = 0, end = limit < 0 ? length : std::min(length, limit);
    if (trim) {
        while (begin < end && chars[begin] <= ' ') ++begin;
        while (end > begin && chars[end - 1] <= ' ') --end;
    }
    std::u16string result(chars + begin, chars + end);
    env->ReleaseStringChars(label, chars);
    return result;
}

bool is_sinex_filename(std::u16string_view name)
{
    if (name.size() < 4) return false;
    name.remove_prefix(name.size() - 4);
    return name[0] == u'.' && (name[1] == u's' || name[1] == u'S') &&
           (name[2] == u'n' || name[2] == u'N') && (name[3] == u'x' || name[3] == u'X');
}

jobjectArray station_candidates(JNIEnv *env, jobject reader, jstring filename,
                                std::u16string_view file_marker = {})
{
    const auto string_type = env->FindClass("java/lang/String");
    if (!string_type) return nullptr;
    const auto locale_type = env->FindClass("java/util/Locale");
    if (!locale_type) return nullptr;
    const auto lowercase = env->GetMethodID(string_type, "toLowerCase", "(Ljava/util/Locale;)Ljava/lang/String;");
    const auto root_id = env->GetStaticFieldID(locale_type, "ROOT", "Ljava/util/Locale;");
    if (!lowercase || !root_id) return nullptr;
    const auto root = env->GetStaticObjectField(locale_type, root_id);
    std::vector<std::u16string> names;
    const auto add = [&](std::u16string_view name) {
        while (!name.empty() && name.front() <= u' ') name.remove_prefix(1);
        while (!name.empty() && name.back() <= u' ') name.remove_suffix(1);
        const auto source = env->NewString(reinterpret_cast<const jchar *>(name.data()), name.size());
        if (!source) return;
        auto lowered = static_cast<jstring>(env->CallObjectMethod(source, lowercase, root));
        env->DeleteLocalRef(source);
        if (env->ExceptionCheck()) return;
        auto key = trimmed_text(env, lowered);
        if (lowered) env->DeleteLocalRef(lowered);
        if (std::find(names.begin(), names.end(), key) == names.end()) names.push_back(std::move(key));
    };
    const auto add_name = [&](std::u16string_view name) {
        if (name.empty()) return;
        add(name);
        if (name.size() >= 4 && !env->ExceptionCheck()) add(name.substr(0, 4));
    };
    add_name(file_marker);
    if (reader) {
        const auto read_line = env->GetMethodID(env->GetObjectClass(reader), "readLine", "()Ljava/lang/String;");
        if (!read_line) return nullptr;
        while (!env->ExceptionCheck()) {
            auto line = static_cast<jstring>(env->CallObjectMethod(reader, read_line));
            if (!line || env->ExceptionCheck()) break;
            const auto contents = trimmed_text(env, line);
            auto marker = contents.find(u"MARKER NAME") == std::u16string::npos ?
                std::u16string{} : trimmed_text(env, line, env->GetStringLength(line) >= 60 ? 60 : -1);
            env->DeleteLocalRef(line);
            if (!marker.empty()) {
                add_name(marker);
                break;
            }
            if (contents.find(u"END OF HEADER") != std::u16string::npos) break;
        }
        if (env->ExceptionCheck()) return nullptr;
    }
    std::u16string base;
    if (filename) {
        const auto chars = env->GetStringChars(filename, nullptr);
        if (!chars) return nullptr;
        base.assign(chars, chars + env->GetStringLength(filename));
        env->ReleaseStringChars(filename, chars);
    }
    const auto dot = base.find(u'.');
    if (dot > 0 && dot < base.size()) base.resize(dot);
    add_name(base);
    if (env->ExceptionCheck()) return nullptr;
    auto result = env->NewObjectArray(names.size(), string_type, nullptr);
    if (!result) return nullptr;
    for (size_t i = 0; i < names.size(); ++i) {
        const auto &name = names[i];
        const auto value = env->NewString(reinterpret_cast<const jchar *>(name.data()), name.size());
        if (!value) return nullptr;
        env->SetObjectArrayElement(result, i, value);
        env->DeleteLocalRef(value);
        if (env->ExceptionCheck()) return nullptr;
    }
    return result;
}

jdoubleArray doubles(JNIEnv *env, const double *values, jsize size)
{
    auto result = env->NewDoubleArray(size);
    if (result) env->SetDoubleArrayRegion(result, 0, size, values);
    return result;
}

std::array<double, 3> ecef_to_geodetic(double x, double y, double z)
{
    constexpr double a = 6378137.0, e2 = 6.69437999014e-3;
    const double b = a * std::sqrt(1.0 - e2);
    const double ep2 = (a * a - b * b) / (b * b);
    const double p = std::sqrt(x * x + y * y);
    const double th = std::atan2(a * z, b * p);
    const double sin_th = std::sin(th), cos_th = std::cos(th);
    const double lat = std::atan2(z + ep2 * b * sin_th * sin_th * sin_th,
                                  p - e2 * a * cos_th * cos_th * cos_th);
    const double sin_lat = std::sin(lat);
    const double n = a / std::sqrt(1.0 - e2 * sin_lat * sin_lat);
    return {lat / radians, std::atan2(y, x) / radians, p / std::cos(lat) - n};
}

struct PositionFields {
    PositionFields(JNIEnv *env, jclass cls) :
        status(env->GetFieldID(cls, "status", "I")),
        failure(env->GetFieldID(cls, "failureCode", "I")),
        message(env->GetFieldID(cls, "errorMsg", "Ljava/lang/String;")),
        x(env->GetFieldID(cls, "x", "D")), y(env->GetFieldID(cls, "y", "D")),
        z(env->GetFieldID(cls, "z", "D")) {}

    bool usable(JNIEnv *env, jobject row, std::array<double, 3> &position) const
    {
        if (env->GetIntField(row, status) <= 0 || env->GetIntField(row, failure) != 0) return false;
        auto error = static_cast<jstring>(env->GetObjectField(row, message));
        const bool empty = !error || env->GetStringLength(error) == 0;
        if (error) env->DeleteLocalRef(error);
        if (!empty) return false;
        position = {env->GetDoubleField(row, x), env->GetDoubleField(row, y), env->GetDoubleField(row, z)};
        return std::all_of(position.begin(), position.end(), [](double value) { return std::isfinite(value); });
    }
    const jfieldID status, failure, message, x, y, z;
};

jdoubleArray invalid(JNIEnv *env, const std::string &message)
{
    if (!env->ExceptionCheck()) {
        if (auto type = env->FindClass("java/lang/IllegalArgumentException"))
            env->ThrowNew(type, message.c_str());
    }
    return nullptr;
}

struct Model {
    int id;
    jobjectArray series;
    int attempted = 0;
    int success = 0;
    ErrorSeries operational;
    ErrorSeries common;
};

void append_errors(ErrorSeries &series, const Errors &errors)
{
    for (size_t i = 0; i < errors.size(); ++i) series[i].push_back(errors[i]);
}

bool text_reference_number(std::u16string_view token, double &value)
{
    // Double.parseDouble also trims ASCII control characters around a token.
    while (!token.empty() && token.front() <= u' ') token.remove_prefix(1);
    while (!token.empty() && token.back() <= u' ') token.remove_suffix(1);
    auto unsigned_token = token;
    if (!unsigned_token.empty() && (unsigned_token.front() == u'+' || unsigned_token.front() == u'-'))
        unsigned_token.remove_prefix(1);
    if (unsigned_token == u"NaN") {
        value = std::numeric_limits<double>::quiet_NaN();
        return true;
    }
    if (unsigned_token == u"Infinity") {
        const double infinity = std::numeric_limits<double>::infinity();
        value = token.front() == u'-' ? -infinity : infinity;
        return true;
    }
    if (unsigned_token.empty()) return false;
    if (std::u16string_view(u"fFdD").find(token.back()) != std::u16string_view::npos)
        token.remove_suffix(1);
    if (token.empty() || token.find_first_not_of(u"0123456789abcdefABCDEFxXpP+-.") != std::u16string_view::npos)
        return false;
    // Java accepts hexadecimal doubles only with a binary exponent.
    if (token.find_first_of(u"xX") != std::u16string_view::npos &&
        token.find_first_of(u"pP") == std::u16string_view::npos) return false;
    const std::string ascii(token.begin(), token.end());
    char *end = nullptr;
    value = std::strtod(ascii.c_str(), &end);
    return end == ascii.c_str() + ascii.size();
}

std::array<std::u16string_view, 4> text_reference_fields(std::u16string_view row)
{
    constexpr std::u16string_view whitespace = u" \t\n\r\f\v";
    std::array<std::u16string_view, 4> fields{};
    for (auto &field : fields) {
        const auto start = row.find_first_not_of(whitespace);
        if (start == std::u16string_view::npos) break;
        row.remove_prefix(start);
        const auto end = row.find_first_of(whitespace);
        field = row.substr(0, end);
        if (end == std::u16string_view::npos) break;
        row.remove_prefix(end);
    }
    return fields;
}
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_com_ionores_spp_IonoSppNative_analyzePostSpp(JNIEnv *env, jclass, jobjectArray series,
                                               jint requested_mask, jdoubleArray reference)
{
    if (!series) return invalid(env, "resultArrays is null");
    const int mask = requested_mask & ((1 << base_models) - 1);
    if (!mask) return invalid(env, "No base SPP model selected");
    std::vector<Model> models;
    jsize epochs = -1;
    for (int id = 0; id < base_models; ++id) {
        if (!(mask & (1 << id))) continue;
        auto rows = id < env->GetArrayLength(series)
            ? static_cast<jobjectArray>(env->GetObjectArrayElement(series, id)) : nullptr;
        if (!rows) return invalid(env, "Missing result series for model " + std::to_string(id));
        const jsize count = env->GetArrayLength(rows);
        if (epochs < 0) epochs = count;
        if (count != epochs) return invalid(env, "Epoch count mismatch for model " + std::to_string(id));
        models.push_back({id, rows, 0, 0, {}, {}});
    }
    if (epochs <= 0) return invalid(env, "No post-processed epochs");
    Reference origin{};
    if (reference) {
        if (env->GetArrayLength(reference) != origin.size()) return invalid(env, "Invalid SPP reference");
        env->GetDoubleArrayRegion(reference, 0, origin.size(), origin.data());
        if (env->ExceptionCheck()) return nullptr;
    }
    auto cls = env->FindClass("com/ionores/spp/SppResult");
    if (!cls) return nullptr;
    const auto index = env->GetFieldID(cls, "epochIndex", "I");
    const auto week = env->GetFieldID(cls, "gpsWeek", "I");
    const auto tow = env->GetFieldID(cls, "gpsTow", "D");
    const auto label = env->GetFieldID(cls, "timeStr", "Ljava/lang/String;");
    const auto attempted = env->GetFieldID(cls, "attempted", "I");
    const PositionFields position_fields(env, cls);
    if (env->ExceptionCheck()) return nullptr;

    std::vector<double> output(1, 0.0);
    for (jsize epoch = 0; epoch < epochs; ++epoch) {
        int canonical_week = 0;
        double canonical_tow = 0.0;
        jstring canonical_label = nullptr;
        bool common = true;
        std::array<Errors, base_models> errors{};
        for (auto &model : models) {
            auto row = env->GetObjectArrayElement(model.series, epoch);
            const auto location = " at model=" + std::to_string(model.id);
            const auto suffix = location + ", epoch=" + std::to_string(epoch);
            if (!row) return invalid(env, "Null result" + suffix);
            const int actual = env->GetIntField(row, index);
            if (actual != epoch) return invalid(env, "Epoch index mismatch" + location +
                ", expected=" + std::to_string(epoch) + ", actual=" + std::to_string(actual));
            const int row_week = env->GetIntField(row, week);
            const double row_tow = env->GetDoubleField(row, tow);
            if (&model == &models.front()) {
                canonical_week = row_week;
                canonical_tow = row_tow;
                canonical_label = static_cast<jstring>(env->GetObjectField(row, label));
            } else if (canonical_week > 0 && row_week > 0 &&
                       std::isfinite(canonical_tow) && std::isfinite(row_tow)) {
                if (row_week != canonical_week || std::abs(row_tow - canonical_tow) > 0.005)
                    return invalid(env, "Epoch time mismatch" + suffix);
            } else {
                auto row_label = static_cast<jstring>(env->GetObjectField(row, label));
                const bool same = trimmed_text(env, canonical_label) == trimmed_text(env, row_label);
                if (row_label) env->DeleteLocalRef(row_label);
                if (!same || env->ExceptionCheck()) return invalid(env, "Epoch time mismatch" + suffix);
            }
            std::array<double, 3> position;
            const bool success = position_fields.usable(env, row, position);
            if (env->GetIntField(row, attempted) != 0) ++model.attempted;
            env->DeleteLocalRef(row);
            if (!success) common = false;
            else {
                ++model.success;
                if (reference) {
                    errors[model.id] = position_errors(position[0], position[1], position[2], origin);
                    append_errors(model.operational, errors[model.id]);
                }
            }
        }
        if (canonical_label) env->DeleteLocalRef(canonical_label);
        output.push_back(common ? 1.0 : 0.0);
        if (common) {
            ++output[0];
            if (reference) for (auto &model : models) append_errors(model.common, errors[model.id]);
        }
    }
    for (const auto &model : models) {
        output.push_back(model.attempted);
        output.push_back(model.success);
        for (const auto &values : model.operational) append_stats(output, values);
        for (const auto &values : model.common) append_stats(output, values);
    }
    return doubles(env, output.data(), output.size());
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_com_ionores_spp_IonoSppNative_postSppPositionErrors(JNIEnv *env, jclass,
    jdouble x, jdouble y, jdouble z, jdouble ref_x, jdouble ref_y, jdouble ref_z, jdouble lat, jdouble lon)
{
    const auto errors = position_errors(x, y, z, {ref_x, ref_y, ref_z, lat, lon});
    return doubles(env, errors.data(), errors.size());
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_com_ionores_spp_IonoSppNative_postEcefToGeodetic(JNIEnv *env, jclass, jdouble x, jdouble y, jdouble z)
{
    const auto position = ecef_to_geodetic(x, y, z);
    return doubles(env, position.data(), position.size());
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_IonoSppNative_realtimeLocalEn(JNIEnv *env, jclass,
    jdouble lat, jdouble lon, jdouble height, jdouble ref_lat, jdouble ref_lon,
    jdouble ref_height, jdoubleArray destination)
{
    if (!destination || env->GetArrayLength(destination) < 2) return;
    const double p[] = {lat * radians, lon * radians, height};
    const double base[] = {ref_lat * radians, ref_lon * radians, ref_height};
    double ecef[3], reference[3], enu[3];
    pos2ecef(p, ecef);
    pos2ecef(base, reference);
    const double delta[] = {ecef[0] - reference[0], ecef[1] - reference[1], ecef[2] - reference[2]};
    ecef2enu(base, delta, enu);
    env->SetDoubleArrayRegion(destination, 0, 2, enu);
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_com_ionores_spp_IonoSppNative_postChartSamples(JNIEnv *env, jclass, jobjectArray series,
                                                  jdoubleArray raw_reference)
{
    std::vector<double> output;
    if (!series) return doubles(env, nullptr, 0);
    const auto type = env->FindClass("com/ionores/spp/SppResult");
    if (!type) return nullptr;
    const PositionFields position(env, type);
    const auto pdop = env->GetFieldID(type, "pdop", "D");
    const auto nsat = env->GetFieldID(type, "nsat", "I");
    if (env->ExceptionCheck()) return nullptr;
    Reference reference{};
    if (raw_reference) {
        if (env->GetArrayLength(raw_reference) != reference.size()) return nullptr;
        env->GetDoubleArrayRegion(raw_reference, 0, reference.size(), reference.data());
        if (env->ExceptionCheck()) return nullptr;
    }
    const double missing = std::numeric_limits<double>::quiet_NaN();
    const auto count = env->GetArrayLength(series);
    for (jsize i = 0; i < count; ++i) {
        const auto result = env->GetObjectArrayElement(series, i);
        if (env->ExceptionCheck()) return nullptr;
        if (!result) continue;
        std::array<double, 3> ecef;
        if (position.usable(env, result, ecef)) {
            const double d = env->GetDoubleField(result, pdop);
            const int n = env->GetIntField(result, nsat);
            output.insert(output.end(), {static_cast<double>(i),
                std::isfinite(d) && d > 0 ? d : missing, n > 0 ? static_cast<double>(n) : missing});
            auto error = raw_reference ? position_errors(ecef[0], ecef[1], ecef[2], reference)
                                       : Errors{missing, missing, missing, missing, missing};
            if (!std::isfinite(error[0]) || !std::isfinite(error[1]) ||
                !std::isfinite(error[2]) || !std::isfinite(error[4])) error.fill(missing);
            output.insert(output.end(), {error[0], error[1], error[2], error[4]});
        }
        env->DeleteLocalRef(result);
        if (env->ExceptionCheck()) return nullptr;
    }
    return doubles(env, output.data(), output.size());
}

extern "C" JNIEXPORT jobjectArray JNICALL
Java_com_ionores_spp_IonoSppNative_postStationCandidates(JNIEnv *env, jclass, jobject reader, jstring filename)
{
    return station_candidates(env, reader, filename);
}

extern "C" JNIEXPORT jobjectArray JNICALL
Java_com_ionores_spp_IonoSppNative_postFilenameCandidates(JNIEnv *env, jclass, jstring filename)
{
    return station_candidates(env, nullptr, filename);
}

extern "C" JNIEXPORT jobjectArray JNICALL
Java_com_ionores_spp_IonoSppNative_postStationCandidatesFromFile(JNIEnv *env, jclass, jbyteArray path,
                                                               jstring filename)
{
    std::u16string marker;
    if (path) {
        std::string file(env->GetArrayLength(path), '\0');
        if (!file.empty()) env->GetByteArrayRegion(path, 0, file.size(),
                                                   reinterpret_cast<jbyte *>(file.data()));
        if (env->ExceptionCheck()) return nullptr;
        // gzgets also accepts plain files. A Compact RINEX header includes
        // the original observation header, before the compressed body.
        if (gzFile input = gzopen(file.c_str(), "rb")) {
            char row[1024];
            while (gzgets(input, row, sizeof(row))) {
                std::string_view line(row);
                if (line.find("MARKER NAME") != line.npos) {
                    line = line.substr(0, std::min<size_t>(60, line.size()));
                    while (!line.empty() && static_cast<unsigned char>(line.front()) <= ' ') line.remove_prefix(1);
                    while (!line.empty() && static_cast<unsigned char>(line.back()) <= ' ') line.remove_suffix(1);
                    if (!line.empty()) {
                        const auto text = env->NewStringUTF(std::string(line).c_str());
                        if (text) {
                            marker = trimmed_text(env, text);
                            env->DeleteLocalRef(text);
                        }
                        break;
                    }
                }
                if (line.find("END OF HEADER") != line.npos) break;
            }
            gzclose(input);
        }
    }
    if (env->ExceptionCheck()) return nullptr;
    return station_candidates(env, nullptr, filename, marker);
}

extern "C" JNIEXPORT jobject JNICALL
Java_com_ionores_spp_ChartActivity_selectReferenceNative(JNIEnv *env, jobject activity, jobject names)
{
    const auto try_source = env->GetMethodID(env->GetObjectClass(activity), "tryReferenceSource",
        "(ILjava/util/Set;)Lcom/ionores/spp/ChartActivity$StationTruth;");
    if (!try_source) return nullptr;
    for (jint source : {0, 1, 2, 3, 4}) {
        auto truth = env->CallObjectMethod(activity, try_source, source, names);
        if (env->ExceptionCheck()) return nullptr;
        if (truth) return truth;
    }
    return nullptr;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_LegacyDcbFileSet_readableNative(JNIEnv *env, jclass, jbyteArray encoded)
{
    if (!encoded) return JNI_FALSE;
    std::string paths(env->GetArrayLength(encoded), '\0');
    if (paths.empty()) return JNI_FALSE;
    env->GetByteArrayRegion(encoded, 0, paths.size(), reinterpret_cast<jbyte *>(paths.data()));
    if (env->ExceptionCheck() || paths.find('\0') != paths.npos) return JNI_FALSE;
    std::string_view remaining(paths);
    bool found = false;
    while (!remaining.empty()) {
        const auto end = remaining.find('|');
        auto entry = remaining.substr(0, end);
        while (!entry.empty() && static_cast<unsigned char>(entry.front()) <= ' ') entry.remove_prefix(1);
        while (!entry.empty() && static_cast<unsigned char>(entry.back()) <= ' ') entry.remove_suffix(1);
        if (!entry.empty()) {
            const std::string path(entry);
            struct stat info;
            if (stat(path.c_str(), &info) != 0 || !S_ISREG(info.st_mode) ||
                info.st_size <= 0 || access(path.c_str(), R_OK) != 0) return JNI_FALSE;
            found = true;
        }
        if (end == remaining.npos) break;
        remaining.remove_prefix(end + 1);
    }
    return found;
}

extern "C" JNIEXPORT jobject JNICALL
Java_com_ionores_spp_ChartActivity_readExplicitReferenceNative(JNIEnv *env, jobject activity,
    jobject file, jstring name, jobject candidates)
{
    const auto type = env->GetObjectClass(activity);
    constexpr const char *signature = "(Ljava/io/File;Ljava/util/Set;)Lcom/ionores/spp/ChartActivity$StationTruth;";
    const auto filename = trimmed_text(env, name, -1, false);
    if (env->ExceptionCheck()) return nullptr;
    if (!is_sinex_filename(filename)) {
        const auto read_text = env->GetMethodID(type, "parseStationTruthFromFile", signature);
        if (!read_text) return nullptr;
        auto truth = env->CallObjectMethod(activity, read_text, file, candidates);
        if (truth || env->ExceptionCheck()) return truth;
    }
    const auto read_sinex = env->GetMethodID(type, "parseStationTruthFromSinexFile", signature);
    return read_sinex ? env->CallObjectMethod(activity, read_sinex, file, candidates) : nullptr;
}

extern "C" JNIEXPORT jobject JNICALL
Java_com_ionores_spp_ChartActivity_selectSinexNative(JNIEnv *env, jobject activity,
    jobject observation_dir, jobject external_dir, jobject input_dir, jobject candidates)
{
    const auto file_type = env->FindClass("java/io/File");
    if (!file_type) return nullptr;
    const auto constructor = env->GetMethodID(file_type, "<init>", "(Ljava/io/File;Ljava/lang/String;)V");
    const auto is_file = env->GetMethodID(file_type, "isFile", "()Z");
    const auto list_files = env->GetMethodID(file_type, "listFiles", "()[Ljava/io/File;");
    const auto absolute_path = env->GetMethodID(file_type, "getAbsolutePath", "()Ljava/lang/String;");
    const auto read = env->GetMethodID(env->GetObjectClass(activity), "parseStationTruthFromSinexFile",
        "(Ljava/io/File;Ljava/util/Set;)Lcom/ionores/spp/ChartActivity$StationTruth;");
    if (env->ExceptionCheck()) return nullptr;
    const auto preferred = env->NewStringUTF("igs2194.snx");
    if (!preferred) return nullptr;
    std::unordered_set<std::u16string> seen;
    const auto try_file = [&](jobject file) -> jobject {
        if (!file || !env->CallBooleanMethod(file, is_file) || env->ExceptionCheck()) return nullptr;
        auto path = static_cast<jstring>(env->CallObjectMethod(file, absolute_path));
        if (!path || env->ExceptionCheck()) return nullptr;
        const auto key = trimmed_text(env, path, -1, false);
        env->DeleteLocalRef(path);
        if (env->ExceptionCheck() || !is_sinex_filename(key) || !seen.insert(key).second) return nullptr;
        return env->CallObjectMethod(activity, read, file, candidates);
    };
    for (auto dir : {observation_dir, external_dir, input_dir}) {
        if (!dir) continue;
        auto first = env->NewObject(file_type, constructor, dir, preferred);
        if (!first || env->ExceptionCheck()) return nullptr;
        auto truth = try_file(first);
        env->DeleteLocalRef(first);
        if (truth || env->ExceptionCheck()) return truth;
        auto files = static_cast<jobjectArray>(env->CallObjectMethod(dir, list_files));
        if (env->ExceptionCheck()) return nullptr;
        if (!files) continue;
        const auto count = env->GetArrayLength(files);
        for (jsize i = 0; i < count; ++i) {
            auto file = env->GetObjectArrayElement(files, i);
            if (env->ExceptionCheck()) return nullptr;
            truth = try_file(file);
            if (file) env->DeleteLocalRef(file);
            if (truth || env->ExceptionCheck()) return truth;
        }
        env->DeleteLocalRef(files);
    }
    return nullptr;
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_com_ionores_spp_IonoSppNative_postChartStats(JNIEnv *env, jclass, jfloatArray series)
{
    if (!series) return nullptr;
    const int count = env->GetArrayLength(series);
    double stats[5]{};
    if (count) {
        std::vector<float> rows(count);
        env->GetFloatArrayRegion(series, 0, count, rows.data());
        if (env->ExceptionCheck()) return nullptr;
        std::vector<double> input(rows.begin(), rows.end()), output;
        append_stats(output, input);
        // ChartActivity.Stats takes mean, RMS, sample STD, P95 and max.
        stats[0] = output[1];
        stats[1] = output[3];
        stats[2] = output[2];
        stats[3] = output[6];
        stats[4] = output[7];
    }
    return doubles(env, stats, 5);
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_com_ionores_spp_IonoSppNative_postDailyReference(JNIEnv *env, jclass, jobjectArray rows)
{
    if (!rows) return nullptr;
    const auto cls = env->FindClass("com/ionores/spp/SppResult");
    if (!cls) return nullptr;
    const PositionFields fields(env, cls);
    if (env->ExceptionCheck()) return nullptr;
    const jsize models = env->GetArrayLength(rows);
    for (jsize model = 0; model < models; ++model) {
        const auto series = static_cast<jobjectArray>(env->GetObjectArrayElement(rows, model));
        if (!series) continue;
        const jsize count = env->GetArrayLength(series);
        std::array<std::vector<double>, 3> axes;
        for (jsize epoch = 0; epoch < count; ++epoch) {
            const auto row = env->GetObjectArrayElement(series, epoch);
            if (!row) continue;
            std::array<double, 3> position;
            if (fields.usable(env, row, position))
                for (int axis = 0; axis < 3; ++axis) axes[axis].push_back(position[axis]);
            env->DeleteLocalRef(row);
            if (env->ExceptionCheck()) return nullptr;
        }
        env->DeleteLocalRef(series);
        if (axes[0].size() < 4) continue;
        std::array<double, 3> position;
        for (int axis = 0; axis < 3; ++axis) {
            auto &values = axes[axis];
            std::sort(values.begin(), values.end());
            const size_t middle = values.size() / 2;
            position[axis] = values.size() % 2 ? values[middle] : 0.5 * (values[middle-1] + values[middle]);
        }
        const auto llh = ecef_to_geodetic(position[0], position[1], position[2]);
        const double result[] = {static_cast<double>(model), position[0], position[1], position[2],
                                 llh[0], llh[1], llh[2]};
        return doubles(env, result, 7);
    }
    return nullptr;
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_com_ionores_spp_IonoSppNative_postSinexReference(JNIEnv *env, jclass, jbyteArray source,
    jobjectArray candidates, jobjectArray station_name)
{
    if (!source || !candidates || !station_name || env->GetArrayLength(station_name) != 1) return nullptr;
    std::string path(env->GetArrayLength(source), '\0');
    if (!path.empty()) env->GetByteArrayRegion(source, 0, path.size(), reinterpret_cast<jbyte *>(path.data()));
    if (env->ExceptionCheck()) return nullptr;
    std::ifstream input(path);
    if (!input) return nullptr;
    struct Coordinates {
        std::array<double, 3> position{};
        unsigned mask = 0;
    };
    std::unordered_map<std::string, Coordinates> stations;
    std::string line;
    bool estimates = false;
    while (std::getline(input, line)) {
        if (line.rfind("+SOLUTION/ESTIMATE", 0) == 0) estimates = true;
        else if (line.rfind("-SOLUTION/ESTIMATE", 0) == 0) estimates = false;
        else if (estimates && !line.empty() && line.front() != '*') {
            std::istringstream fields(line);
            std::string index, parameter, station, token;
            if (!(fields >> index >> parameter >> station >> token)) continue;
            for (char &ch : parameter) if (ch >= 'a' && ch <= 'z') ch -= 'a' - 'A';
            if (parameter != "STAX" && parameter != "STAY" && parameter != "STAZ") continue;
            for (char &ch : station) if (ch >= 'A' && ch <= 'Z') ch += 'a' - 'A';
            double value = 0.0;
            do {
                try {
                    size_t used = 0;
                    const double candidate = std::stod(token, &used);
                    if (used == token.size() && std::isfinite(candidate) && std::abs(candidate) > 1000.0)
                        value = candidate;
                } catch (const std::exception &) {
                    // Ignore non-coordinate fields.
                }
            } while (fields >> token);
            if (value == 0.0) continue;
            const int axis = parameter.back() - 'X';
            auto &coordinates = stations[station];
            coordinates.position[axis] = value;
            coordinates.mask |= 1U << axis;
        }
    }
    if (input.bad()) return nullptr;
    auto selected = stations.end();
    for (jsize i = 0; i < env->GetArrayLength(candidates); ++i) {
        auto name = static_cast<jstring>(env->GetObjectArrayElement(candidates, i));
        if (env->ExceptionCheck()) return nullptr;
        if (!name) continue;
        const char *chars = env->GetStringUTFChars(name, nullptr);
        if (!chars) return nullptr;
        const auto match = stations.find(chars);
        env->ReleaseStringUTFChars(name, chars);
        env->DeleteLocalRef(name);
        if (match != stations.end() && match->second.mask == 7) {
            selected = match;
            break;
        }
    }
    if (selected == stations.end()) {
        for (auto i = stations.begin(); i != stations.end(); ++i) {
            if (i->second.mask != 7) continue;
            if (selected != stations.end()) return nullptr;
            selected = i;
        }
    }
    if (selected == stations.end()) return nullptr;
    auto name = env->NewStringUTF(selected->first.c_str());
    if (!name) return nullptr;
    env->SetObjectArrayElement(station_name, 0, name);
    if (env->ExceptionCheck()) return nullptr;
    return doubles(env, selected->second.position.data(), 3);
}

extern "C" JNIEXPORT jdoubleArray JNICALL
Java_com_ionores_spp_IonoSppNative_postTextReference(JNIEnv *env, jclass, jobject reader,
    jobjectArray candidates, jobjectArray station_name)
{
    if (!reader || !candidates || !station_name || env->GetArrayLength(station_name) != 1) return nullptr;
    const auto reader_type = env->GetObjectClass(reader);
    const auto string_type = env->FindClass("java/lang/String");
    const auto locale_type = env->FindClass("java/util/Locale");
    if (!reader_type || !string_type || !locale_type) return nullptr;
    const auto read_line = env->GetMethodID(reader_type, "readLine", "()Ljava/lang/String;");
    const auto lower_case = env->GetMethodID(string_type, "toLowerCase", "(Ljava/util/Locale;)Ljava/lang/String;");
    const auto root_field = env->GetStaticFieldID(locale_type, "ROOT", "Ljava/util/Locale;");
    if (!read_line || !lower_case || !root_field) return nullptr;
    const auto root = env->GetStaticObjectField(locale_type, root_field);
    if (!root) return nullptr;

    std::vector<std::u16string> station_candidates;
    const jsize candidate_count = env->GetArrayLength(candidates);
    station_candidates.reserve(candidate_count);
    for (jsize i = 0; i < candidate_count; ++i) {
        auto name = static_cast<jstring>(env->GetObjectArrayElement(candidates, i));
        if (env->ExceptionCheck()) return nullptr;
        if (!name) continue;
        station_candidates.push_back(trimmed_text(env, name));
        env->DeleteLocalRef(name);
        if (env->ExceptionCheck()) return nullptr;
    }

    std::u16string selected_name;
    std::array<double, 3> selected_position{};
    size_t valid_rows = 0;
    bool matched = false;
    while (true) {
        auto java_line = static_cast<jstring>(env->CallObjectMethod(reader, read_line));
        if (env->ExceptionCheck()) return nullptr;
        if (!java_line) break;
        const auto line = trimmed_text(env, java_line);
        env->DeleteLocalRef(java_line);
        if (env->ExceptionCheck()) return nullptr;
        // Match the existing "Sta" header convention, including mixed case.
        if (line.size() >= 3 && (line[0] == u's' || line[0] == u'S') &&
            (line[1] == u't' || line[1] == u'T') && (line[2] == u'a' || line[2] == u'A')) continue;
        const auto fields = text_reference_fields(line);
        std::array<double, 3> position;
        if (!text_reference_number(fields[1], position[0]) ||
            !text_reference_number(fields[2], position[1]) ||
            !text_reference_number(fields[3], position[2])) continue;
        auto station_field = fields[0];
        while (!station_field.empty() && station_field.back() <= u' ') station_field.remove_suffix(1);
        const auto station = env->NewString(reinterpret_cast<const jchar *>(station_field.data()), station_field.size());
        if (!station) return nullptr;
        // Use Android's Unicode case mapping for the same station keys as the app UI.
        auto normalized = static_cast<jstring>(env->CallObjectMethod(station, lower_case, root));
        env->DeleteLocalRef(station);
        if (!normalized || env->ExceptionCheck()) return nullptr;
        const auto name = trimmed_text(env, normalized);
        env->DeleteLocalRef(normalized);
        if (env->ExceptionCheck()) return nullptr;
        ++valid_rows;
        matched = std::find(station_candidates.begin(), station_candidates.end(), name) != station_candidates.end();
        if (valid_rows == 1 || matched) {
            selected_name = name;
            selected_position = position;
        }
        if (matched) break;
    }
    if (!matched && valid_rows != 1) return nullptr;
    const auto name = env->NewString(reinterpret_cast<const jchar *>(selected_name.data()), selected_name.size());
    if (!name) return nullptr;
    env->SetObjectArrayElement(station_name, 0, name);
    if (env->ExceptionCheck()) return nullptr;
    return doubles(env, selected_position.data(), selected_position.size());
}
