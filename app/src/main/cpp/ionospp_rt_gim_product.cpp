#include <jni.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <map>
#include <memory>
#include <mutex>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include "ionospp_gnss.h"
#include "ionospp_sha256.h"

namespace {
constexpr int64_t soft_age = 90 * 60 * 1000;
constexpr int64_t hard_age = 3 * 60 * 60 * 1000;
constexpr int64_t future_skew = 10 * 60 * 1000;
constexpr int soft_stale = 1, active = 2, pending = 4, storable = 8;

using ProductIdentity = std::array<int64_t, 7>;
std::mutex identity_mutex;
std::map<ProductIdentity, std::string> product_identities;

bool product_identity(const std::string &path, ProductIdentity &identity)
{
    struct stat state;
    if (stat(path.c_str(), &state) != 0 || !S_ISREG(state.st_mode)) return false;
    identity = {static_cast<int64_t>(state.st_dev), static_cast<int64_t>(state.st_ino),
                static_cast<int64_t>(state.st_size),
                static_cast<int64_t>(state.st_mtim.tv_sec), state.st_mtim.tv_nsec,
                static_cast<int64_t>(state.st_ctim.tv_sec), state.st_ctim.tv_nsec};
    return true;
}

std::string stable_product_hash(const std::string &path)
{
    ProductIdentity before, after;
    if (!product_identity(path, before)) return {};
    {
        const std::lock_guard<std::mutex> lock(identity_mutex);
        const auto cached = product_identities.find(before);
        if (cached != product_identities.end() && product_identity(path, after) && before == after)
            return cached->second;
    }
    std::string hash;
    if (!ionospp::sha256_file(path, hash) || !product_identity(path, after) || before != after)
        return {};
    const std::lock_guard<std::mutex> lock(identity_mutex);
    if (product_identities.size() > 8) product_identities.clear();
    product_identities.emplace(before, hash);
    return hash;
}

std::string trim(const std::string &text)
{
    const auto begin = text.find_first_not_of(" \t\r\n\f\v");
    if (begin == std::string::npos) return {};
    return text.substr(begin, text.find_last_not_of(" \t\r\n\f\v") - begin + 1);
}

std::string text(JNIEnv *env, jstring value)
{
    if (!value) return {};
    const char *chars = env->GetStringUTFChars(value, nullptr);
    if (!chars) return {};
    std::string result(chars);
    env->ReleaseStringUTFChars(value, chars);
    return result;
}

std::string path_bytes(JNIEnv *env, jbyteArray data)
{
    if (!data || env->ExceptionCheck()) return {};
    std::string path(env->GetArrayLength(data), '\0');
    if (!path.empty())
        env->GetByteArrayRegion(data, 0, path.size(), reinterpret_cast<jbyte *>(path.data()));
    return path;
}

void archive_failure(JNIEnv *env, const char *reason)
{
    if (!env->ExceptionCheck())
        if (const auto type = env->FindClass("java/io/IOException")) env->ThrowNew(type, reason);
}

std::string field(const std::string &line, size_t start, size_t width)
{
    return start < line.size() ? trim(line.substr(start, width)) : std::string{};
}

int integer(const std::string &token)
{
    size_t consumed = 0;
    const int result = std::stoi(token, &consumed, 10);
    if (consumed != token.size()) throw std::runtime_error("invalid IONEX integer");
    return result;
}

int leading_integer(const std::string &line)
{
    std::istringstream row(line);
    std::string token;
    row >> token;
    return integer(token);
}

double number(const std::string &line, size_t start, size_t width)
{
    if (line.size() < start + width) throw std::runtime_error("short IONEX numeric field");
    const auto token = field(line, start, width);
    size_t consumed = 0;
    const double result = std::stod(token, &consumed);
    if (consumed != token.size()) throw std::runtime_error("invalid IONEX numeric field");
    return result;
}

int64_t epoch_millis(const std::string &line)
{
    std::istringstream input(line.substr(0, 60));
    std::array<int, 6> epoch{};
    for (int &part : epoch) {
        std::string token;
        input >> token;
        part = integer(token);
    }
    const auto [year, month, day, hour, minute, second] = epoch;
    constexpr int days_per_month[] = {31,28,31,30,31,30,31,31,30,31,30,31};
    const auto leap_year = [](int y) { return y % 4 == 0 && (y % 100 != 0 || y % 400 == 0); };
    // Products must have a positive Unix epoch. Validate the calendar date before conversion.
    if (year < 1970 || month < 1 || month > 12 || day < 1 ||
        day > days_per_month[month - 1] + (month == 2 && leap_year(year)) ||
        hour < 0 || hour > 23 || minute < 0 || minute > 59 || second < 0 || second > 59)
        throw std::runtime_error("invalid IONEX epoch");
    const auto leap_days_before = [](int y) { return (y-1)/4 - (y-1)/100 + (y-1)/400; };
    int64_t days = (int64_t(year) - 1970) * 365 + leap_days_before(year) - leap_days_before(1970);
    for (int m = 1; m < month; ++m) days += days_per_month[m-1] + (m == 2 && leap_year(year));
    days += day - 1;
    return (((days * 24 + hour) * 60 + minute) * 60 + second) * 1000;
}

bool nearly(double actual, double expected)
{
    return std::abs(actual - expected) <= 0.01;
}

struct Axis {
    double first = NAN, last = NAN, step = NAN;
    int count() const {
        const double segments = std::abs((last - first) / step);
        if (!std::isfinite(segments) || segments < 0.5 || segments >= std::numeric_limits<int>::max() - 1)
            throw std::runtime_error("invalid IONEX grid range");
        return static_cast<int>(std::floor(segments + 0.5)) + 1;
    }
    bool matches(double a, double b, double d) const {
        return nearly(first, a) && nearly(last, b) && nearly(step, d);
    }
};

Axis axis(const std::string &line)
{
    return {number(line, 2, 6), number(line, 8, 6), number(line, 14, 6)};
}

struct Product {
    double version = 0;
    int maps = 0, interval = 0, latitudes = 0, longitudes = 0;
    int64_t first = 0, last = 0, max_gap = 0;
    std::string generator, run_by;
    std::vector<int64_t> tec, rms;
};

Product validate(const std::string &path, int expected_interval)
{
    std::ifstream input(path);
    if (!input) throw std::runtime_error("unable to open IONEX product");
    Product product;
    Axis lat, lon, height;
    int dimension = 0;
    bool ionex_type = false, header_ended = false, eof = false;
    int type = 0, index = 0, rows = 0, remaining = 0;
    int64_t points = 0, epoch = 0;
    std::string line;
    while (std::getline(input, line)) {
        if (eof) {
            if (!trim(line).empty()) throw std::runtime_error("content found after IONEX END OF FILE");
            continue;
        }
        if (remaining > 0) {
            int parsed = 0;
            for (size_t pos = 0; pos < line.size(); pos += 5) {
                const auto value = field(line, pos, 5);
                if (value.empty()) continue;
                if (++parsed > remaining) throw std::runtime_error("invalid/truncated IONEX grid row");
                integer(value);
            }
            if (!parsed) throw std::runtime_error("invalid/truncated IONEX grid row");
            remaining -= parsed;
            points += parsed;
            continue;
        }
        const auto label = field(line, 60, std::string::npos);
        if (!header_ended) {
            if (label == "IONEX VERSION / TYPE") {
                product.version = number(line, 0, 8);
                ionex_type = line.size() > 20 && line[20] == 'I';
            } else if (label == "PGM / RUN BY / DATE") {
                product.generator = field(line, 0, 20);
                product.run_by = field(line, 20, 20);
            } else if (label == "EPOCH OF FIRST MAP") product.first = epoch_millis(line);
            else if (label == "EPOCH OF LAST MAP") product.last = epoch_millis(line);
            else if (label == "INTERVAL") product.interval = leading_integer(line);
            else if (label == "# OF MAPS IN FILE") product.maps = leading_integer(line);
            else if (label == "MAP DIMENSION") dimension = leading_integer(line);
            else if (label == "HGT1 / HGT2 / DHGT") height = axis(line);
            else if (label == "LAT1 / LAT2 / DLAT") lat = axis(line);
            else if (label == "LON1 / LON2 / DLON") lon = axis(line);
            else if (label == "END OF HEADER") {
                product.latitudes = lat.count();
                product.longitudes = lon.count();
                header_ended = true;
            }
            continue;
        }
        if (label == "START OF TEC MAP" || label == "START OF RMS MAP") {
            if (type) throw std::runtime_error("nested IONEX map");
            type = label == "START OF TEC MAP" ? 1 : 2;
            index = leading_integer(line);
            if (index < 1 || static_cast<size_t>(index) != (type == 1 ? product.tec : product.rms).size() + 1)
                throw std::runtime_error("unexpected IONEX map index");
            rows = 0;
            points = 0;
            epoch = 0;
        } else if (type && label == "EPOCH OF CURRENT MAP") {
            if (epoch) throw std::runtime_error("duplicate map epoch");
            epoch = epoch_millis(line);
        } else if (type && label == "LAT/LON1/LON2/DLON/H") {
            const double row_lat = number(line, 2, 6);
            const Axis row{number(line, 8, 6), number(line, 14, 6), number(line, 20, 6)};
            const double row_height = number(line, 26, 6);
            remaining = row.count();
            if (remaining != product.longitudes || !nearly(row_lat, lat.first + rows * lat.step) ||
                !row.matches(lon.first, lon.last, lon.step) || !nearly(row_height, height.first))
                throw std::runtime_error("unexpected IONEX grid row");
            if (++rows > product.latitudes) throw std::runtime_error("incomplete IONEX map");
        } else if (label == "END OF TEC MAP" || label == "END OF RMS MAP") {
            if (type != (label == "END OF TEC MAP" ? 1 : 2))
                throw std::runtime_error("mismatched/truncated IONEX map");
            if (leading_integer(line) != index) throw std::runtime_error("IONEX START/END map index mismatch");
            if (rows != product.latitudes || points != int64_t(product.latitudes) * product.longitudes)
                throw std::runtime_error("incomplete IONEX map");
            if (epoch <= 0) throw std::runtime_error(type == 1 ? "TEC map missing epoch" : "RMS map missing epoch");
            (type == 1 ? product.tec : product.rms).push_back(epoch);
            type = 0;
        } else if (label == "END OF FILE") {
            if (type) throw std::runtime_error("END OF FILE inside IONEX map");
            eof = true;
        }
    }
    if (input.bad()) throw std::runtime_error("unable to read IONEX product");
    if (!ionex_type || !header_ended || product.first <= 0 || product.last <= 0 ||
        product.maps <= 0 || product.interval <= 0) throw std::runtime_error("invalid IONEX structure");
    if (!nearly(product.version, 1.0)) throw std::runtime_error("unsupported IONEX version");
    if (dimension != 2 || product.latitudes != 71 || product.longitudes != 73 ||
        !lat.matches(87.5, -87.5, -2.5) || !lon.matches(-180.0, 180.0, 5.0) ||
        !height.matches(450.0, 450.0, 0.0)) throw std::runtime_error("unsupported IONEX grid/layer");
    if (product.interval != expected_interval) throw std::runtime_error("unexpected IONEX interval");
    if (type || remaining || product.tec.size() != static_cast<size_t>(product.maps))
        throw std::runtime_error("IONEX TEC map count/body mismatch");
    if (!product.rms.empty() && product.rms.size() != product.tec.size())
        throw std::runtime_error("partial RMS map set");
    if (!product.rms.empty() && product.rms != product.tec)
        throw std::runtime_error("RMS map epochs do not match TEC map epochs");
    if (product.tec.front() != product.first || product.tec.back() != product.last)
        throw std::runtime_error("IONEX header/body epoch mismatch");
    const int64_t interval = int64_t(product.interval) * 1000;
    for (size_t i = 1; i < product.tec.size(); ++i) {
        const int64_t gap = product.tec[i] - product.tec[i-1];
        if (gap <= 0) throw std::runtime_error("IONEX epochs are not strictly increasing");
        if (gap % interval != 0 || gap > interval * 2)
            throw std::runtime_error("IONEX contains an unreasonable map gap");
        product.max_gap = std::max(product.max_gap, gap);
    }
    return product;
}

int availability(int64_t first, int64_t last, int64_t now, bool file)
{
    const auto outside = [](int64_t newer, int64_t older, uint64_t limit) {
        return newer > older && (static_cast<uint64_t>(newer) - static_cast<uint64_t>(older)) > limit;
    };
    int flags = last <= 0 || outside(now, last, soft_age) ? soft_stale : 0;
    if (first <= 0 || last <= 0 || outside(now, last, hard_age)) return flags;
    if (file && first <= now) flags |= active;
    if (!outside(first, now, future_skew) && !outside(last, now, future_skew)) {
        flags |= storable;
        if (file) flags |= pending;
    }
    return flags;
}

struct Candidate {
    int64_t last, modified;
    int flags;
    bool temporary;
    std::string hash, path;
};

bool same_content(const Candidate &a, const Candidate &b)
{
    if (!a.hash.empty() && !b.hash.empty()) return a.hash == b.hash;
    return !a.path.empty() && a.path == b.path;
}

bool preferred(const Candidate &a, const Candidate &b)
{
    if (a.last != b.last) return a.last > b.last;
    if (same_content(a, b)) return !a.temporary && b.temporary;
    if (a.modified != b.modified) return a.modified > b.modified;
    return a.temporary && !b.temporary;
}

std::string product_hash(std::string hash)
{
    for (char &letter : hash) if (letter >= 'A' && letter <= 'F') letter += 'a' - 'A';
    return hash;
}
}

extern "C" JNIEXPORT jdouble JNICALL
Java_com_ionores_spp_IonoSppNative_validateRtGim(JNIEnv *env, jclass, jstring path, jint interval,
    jlongArray metadata, jobjectArray labels)
{
    try {
        const auto file = text(env, path);
        if (env->ExceptionCheck()) return 0;
        const auto product = validate(file, interval);
        const jlong values[] = {product.first, product.last, product.max_gap, product.maps, product.interval,
            static_cast<jlong>(product.tec.size()), static_cast<jlong>(product.rms.size()),
            product.latitudes, product.longitudes};
        env->SetLongArrayRegion(metadata, 0, std::size(values), values);
        if (env->ExceptionCheck()) return 0;
        const std::string *strings[] = {&product.generator, &product.run_by};
        for (int i = 0; i < 2; ++i) {
            std::vector<jchar> ascii;
            ascii.reserve(strings[i]->size());
            for (unsigned char ch : *strings[i]) ascii.push_back(ch < 128 ? ch : 0xfffd);
            auto value = ascii.empty() ? env->NewStringUTF("") : env->NewString(ascii.data(), ascii.size());
            if (!value) return 0;
            env->SetObjectArrayElement(labels, i, value);
            env->DeleteLocalRef(value);
            if (env->ExceptionCheck()) return 0;
        }
        return product.version;
    } catch (const std::exception &error) {
        if (!env->ExceptionCheck()) {
            if (auto type = env->FindClass("java/io/IOException")) env->ThrowNew(type, error.what());
        }
        return 0;
    }
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_IonoSppNative_rtGimAvailability(JNIEnv *, jclass, jlong first, jlong last,
                                                    jlong now, jboolean file)
{
    return availability(first, last, now, file);
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_IonoSppNative_rtGimDownloadRequired(JNIEnv *, jclass, jboolean force, jint active_flags)
{
    return force || !(active_flags & active) || (active_flags & soft_stale);
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_IonoSppNative_rtGimStopAtToday(JNIEnv *, jclass, jint candidate_flags,
                                                   jboolean fallback_active)
{
    return !(candidate_flags & soft_stale) && ((candidate_flags & active) || fallback_active);
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_IonoSppNative_rtGimTryPreviousDay(JNIEnv *env, jclass, jboolean fallback_active,
                                                      jintArray candidate_flags)
{
    if (fallback_active) return false;
    const jsize count = env->GetArrayLength(candidate_flags);
    if (count == 0) return true;
    const auto flags = env->GetIntArrayElements(candidate_flags, nullptr);
    if (!flags) return false;
    const bool covered = std::any_of(flags, flags + count,
        [](jint candidate) { return (candidate & active) != 0; });
    env->ReleaseIntArrayElements(candidate_flags, flags, JNI_ABORT);
    return !covered;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_IonoSppNative_rtGimMatchesRemote(JNIEnv *env, jclass, jstring url, jlong modified,
    jlong length, jstring cached_url, jlong cached_modified, jlong cached_length,
    jint cached_flags, jboolean pending_only)
{
    const int eligible = pending_only ? pending : (active | pending);
    return (modified > 0 || length > 0) && (cached_flags & eligible) &&
           modified == cached_modified && length == cached_length &&
           url && cached_url && text(env, url) == text(env, cached_url);
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_IonoSppNative_rtGimInstallAction(JNIEnv *, jclass, jint revision,
    jint candidate_flags, jlong candidate_last, jboolean has_pending, jlong pending_last)
{
    if (revision < 0) return 0; // Discard a late older revision.
    if (!(candidate_flags & active)) return 3; // Retain as pending.
    return has_pending && pending_last <= candidate_last ? 2 : 1; // Activate.
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_IonoSppNative_rtGimInstallResult(JNIEnv *, jclass, jint action,
    jboolean active_usable)
{
    if (action == 0) return active_usable ? 1 : 2;
    if (action == 1 || action == 2) return 3;
    return active_usable ? 4 : 5;
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_IonoSppNative_rtGimNewestKnown(JNIEnv *, jclass, jboolean has_active,
    jboolean has_pending, jint pending_revision)
{
    if (has_pending && (!has_active || pending_revision > 0)) return 2;
    return has_active ? 1 : 0;
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_IonoSppNative_selectRtGimCandidate(JNIEnv *env, jclass, jlongArray metadata,
    jobjectArray hashes, jobjectArray paths, jboolean prefer_active)
{
    const jsize count = env->GetArrayLength(hashes);
    if (count <= 0 || env->GetArrayLength(paths) != count ||
        env->GetArrayLength(metadata) != int64_t(count) * 4) return -1;
    std::vector<Candidate> candidates;
    candidates.reserve(count);
    for (jsize i = 0; i < count; ++i) {
        jlong values[4];
        env->GetLongArrayRegion(metadata, i * 4, 4, values);
        auto hash = static_cast<jstring>(env->GetObjectArrayElement(hashes, i));
        auto path = static_cast<jstring>(env->GetObjectArrayElement(paths, i));
        if (env->ExceptionCheck()) return -1;
        candidates.push_back({values[0], values[1], static_cast<int>(values[2]), values[3] != 0,
                              product_hash(text(env, hash)), text(env, path)});
        if (hash) env->DeleteLocalRef(hash);
        if (path) env->DeleteLocalRef(path);
        if (env->ExceptionCheck()) return -1;
    }
    const bool active_only = prefer_active && std::any_of(candidates.begin(), candidates.end(),
        [](const Candidate &candidate) { return candidate.flags & active; });
    int best = -1;
    for (int i = 0; i < count; ++i) {
        if (active_only && !(candidates[i].flags & active)) continue;
        if (best < 0 || preferred(candidates[i], candidates[best])) best = i;
    }
    return best;
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_IonoSppNative_compareRtGimRevision(JNIEnv *env, jclass,
    jlong candidate_last, jstring candidate_hash, jstring candidate_path,
    jlong known_last, jstring known_hash, jstring known_path)
{
    if (candidate_last != known_last) return candidate_last < known_last ? -1 : 1;
    const Candidate candidate{candidate_last, 0, 0, false,
        product_hash(text(env, candidate_hash)), text(env, candidate_path)};
    const Candidate known{known_last, 0, 0, false, product_hash(text(env, known_hash)), text(env, known_path)};
    return same_content(candidate, known) ? 0 : 1;
}

extern "C" JNIEXPORT jintArray JNICALL
Java_com_ionores_spp_IonoSppNative_rtGimCacheEvictions(JNIEnv *env, jclass, jlongArray modified,
                                                      jbooleanArray protected_paths, jint limit)
{
    if (!modified || !protected_paths || limit < 0) return nullptr;
    const int count = env->GetArrayLength(modified);
    if (env->GetArrayLength(protected_paths) != count) return nullptr;
    std::vector<jlong> dates(count);
    std::vector<jboolean> protected_flags(count);
    std::vector<jint> order(count), remove;
    if (count > limit) {
        env->GetLongArrayRegion(modified, 0, count, dates.data());
        env->GetBooleanArrayRegion(protected_paths, 0, count, protected_flags.data());
        if (env->ExceptionCheck()) return nullptr;
        for (int i = 0; i < count; ++i) order[i] = i;
        std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return dates[a] > dates[b]; });
        int kept = 0;
        for (int i : order) {
            if (protected_flags[i] || kept < limit) ++kept;
            else remove.push_back(i);
        }
    }
    auto result = env->NewIntArray(remove.size());
    if (result && !remove.empty()) env->SetIntArrayRegion(result, 0, remove.size(), remove.data());
    return result;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_IonoSppNative_realtimeUsesGim(JNIEnv *env, jclass, jintArray models)
{
    if (!models) return false;
    const auto count = env->GetArrayLength(models);
    if (count == 0) return false;
    const auto ids = env->GetIntArrayElements(models, nullptr);
    if (!ids) return false;
    const bool uses_gim = std::any_of(ids, ids + count, [](jint model) {
        return model == IONOOPT_TEC || model == IONOOPT_RT_GIM;
    });
    env->ReleaseIntArrayElements(models, ids, JNI_ABORT);
    return uses_gim;
}

extern "C" JNIEXPORT jobjectArray JNICALL
Java_com_ionores_spp_IonoSppNative_rtGimDownloadNames(JNIEnv *env, jclass, jstring today,
                                                    jstring alias, jstring previous)
{
    std::vector<jstring> names;
    std::vector<std::string> keys;
    for (auto name : {today, alias, previous}) {
        const auto key = text(env, name);
        if (env->ExceptionCheck()) return nullptr;
        if (std::find(keys.begin(), keys.end(), key) != keys.end()) continue;
        names.push_back(name);
        keys.push_back(key);
    }
    auto type = env->FindClass("java/lang/String");
    if (!type) return nullptr;
    auto result = env->NewObjectArray(names.size(), type, nullptr);
    if (!result) return nullptr;
    for (size_t i = 0; i < names.size(); ++i) env->SetObjectArrayElement(result, i, names[i]);
    return result;
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_IonoSppNative_rtGimDatedName(JNIEnv *env, jclass, jstring prefix, jlong epoch_ms)
{
    gtime_t utc{};
    utc.time = static_cast<time_t>(epoch_ms / 1000);
    utc.sec = (epoch_ms % 1000) * 0.001;
    double date[6]{};
    time2epoch(utc, date);
    char suffix[32];
    std::snprintf(suffix, sizeof(suffix), "%03d0.%02di",
        static_cast<int>(std::floor(time2doy(utc))), static_cast<int>(date[0]) % 100);
    const auto name = text(env, prefix) + suffix;
    return env->ExceptionCheck() ? nullptr : env->NewStringUTF(name.c_str());
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_SessionProductArchive_commitProductNative(JNIEnv *env, jclass,
    jbyteArray source_bytes, jbyteArray target_bytes, jbyteArray staging_bytes, jstring expected)
{
    const auto source = path_bytes(env, source_bytes);
    const auto target = path_bytes(env, target_bytes);
    const auto staging = path_bytes(env, staging_bytes);
    if (env->ExceptionCheck()) return;
    const auto expected_hash = text(env, expected);
    if (env->ExceptionCheck()) return;
    std::unique_ptr<FILE, decltype(&fclose)> input(fopen(source.c_str(), "rb"), fclose);
    if (!input) {
        archive_failure(env, "Cannot read product archive source");
        return;
    }
    const int staged_file = open(staging.c_str(), O_WRONLY | O_TRUNC | O_NOFOLLOW | O_CLOEXEC);
    if (staged_file < 0) {
        archive_failure(env, "Cannot open product staging file");
        return;
    }
    FILE *output = fdopen(staged_file, "wb");
    if (!output) {
        close(staged_file);
        archive_failure(env, "Cannot open product staging stream");
        return;
    }
    bool copied = true;
    unsigned char buffer[16384];
    for (size_t n; (n = fread(buffer, 1, sizeof(buffer), input.get())) > 0;) {
        if (fwrite(buffer, 1, n, output) != n) {
            copied = false;
            break;
        }
    }
    if (ferror(input.get()) || fflush(output) || fsync(staged_file)) copied = false;
    if (fclose(output)) copied = false;
    if (!copied) {
        archive_failure(env, "Cannot write product staging file");
        return;
    }
    std::string hash;
    if (!ionospp::sha256_file(staging, hash) || hash != expected_hash) {
        archive_failure(env, "Product changed while archiving");
        return;
    }
    struct stat state{};
    if (stat(target.c_str(), &state) == 0 && S_ISREG(state.st_mode) &&
        ionospp::sha256_file(target, hash) && hash == expected_hash) {
        if (unlink(staging.c_str())) archive_failure(env, "Cannot remove product staging file");
    } else if (rename(staging.c_str(), target.c_str())) {
        // Legacy File.delete could replace an empty directory at this location.
        if (!S_ISDIR(state.st_mode) || rmdir(target.c_str()) || rename(staging.c_str(), target.c_str()))
            archive_failure(env, "Cannot commit product archive");
    }
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_IonoSppNative_rtGimValidArchiveHash(JNIEnv *env, jclass, jstring hash)
{
    const auto key = text(env, hash);
    return key.size() == 64 && std::all_of(key.begin(), key.end(), [](char ch) {
        return (ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'f');
    });
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_IonoSppNative_rtGimReuseArchive(JNIEnv *, jclass, jboolean regular_file,
    jlong bytes, jlong modified, jlong expected_bytes, jlong expected_modified)
{
    return regular_file && bytes == expected_bytes && modified == expected_modified;
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_IonoSppNative_rtGimPendingAction(JNIEnv *, jclass, jint flags, jboolean has_active,
                                                    jint revision)
{
    if (!(flags & active)) return 0; // Keep waiting.
    return !has_active || revision > 0 ? 2 : 1; // Promote or discard the covered pending entry.
}

extern "C" JNIEXPORT jintArray JNICALL
Java_com_ionores_spp_IonoSppNative_selectRtGimCache(JNIEnv *env, jclass, jlongArray metadata,
                                                  jlong now)
{
    const jsize size = env->GetArrayLength(metadata);
    if (size % 4) return nullptr;
    std::vector<jlong> rows(size);
    if (size) env->GetLongArrayRegion(metadata, 0, size, rows.data());
    if (env->ExceptionCheck()) return nullptr;
    std::vector<jint> order;
    for (jsize i = 0; i < size / 4; ++i) order.push_back(i);
    std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
        if (rows[4*a + 1] != rows[4*b + 1]) return rows[4*a + 1] > rows[4*b + 1];
        return rows[4*a + 2] > rows[4*b + 2];
    });
    jint selected[] = {-1, -1};
    for (int i : order) {
        const auto first = rows[4*i];
        const auto last = rows[4*i + 1];
        const auto flags = availability(first, last, now, rows[4*i + 3] != 0);
        if (selected[0] < 0 && (flags & active)) selected[0] = i;
        else if (selected[1] < 0 && (flags & pending) && first > now &&
                 (selected[0] < 0 || last >= rows[4*selected[0] + 1])) selected[1] = i;
        if (selected[0] >= 0 && selected[1] >= 0) break;
    }
    auto result = env->NewIntArray(2);
    if (result) env->SetIntArrayRegion(result, 0, 2, selected);
    return result;
}

extern "C" JNIEXPORT void JNICALL
Java_com_ionores_spp_IonoSppNative_applyRtGimIdentity(JNIEnv *env, jclass, jobjectArray results,
    jstring before, jstring after)
{
    const auto frozen = text(env, before);
    const bool changed = frozen != text(env, after);
    const bool unverified = changed || frozen == "UNAVAILABLE";
    if (env->ExceptionCheck()) return;
    auto cls = env->FindClass("com/ionores/spp/SppResult");
    if (!cls) return;
    const auto trace_field = env->GetFieldID(cls, "gimTrace", "Ljava/lang/String;");
    const auto hash_field = env->GetFieldID(cls, "gimProductSha256", "Ljava/lang/String;");
    const auto reason_field = env->GetFieldID(cls, "degradationReasons", "I");
    const auto integrity_field = env->GetFieldID(cls, "integrityStatus", "I");
    if (env->ExceptionCheck()) return;
    const auto identity = changed ? env->NewStringUTF("UNAVAILABLE_INPUT_CHANGED") : before;
    if (env->ExceptionCheck()) return;
    constexpr jint degraded_ionosphere_input = 64;
    const jsize count = env->GetArrayLength(results);
    for (jsize i = 0; i < count; ++i) {
        auto row = env->GetObjectArrayElement(results, i);
        if (!row) continue;
        auto trace = static_cast<jstring>(env->GetObjectField(row, trace_field));
        if (trace && env->GetStringLength(trace) > 0) {
            env->SetObjectField(row, hash_field, identity);
            if (unverified) {
                const std::string updated = text(env, trace) + " input_identity_unverified=1";
                if (env->ExceptionCheck()) return;
                auto replacement = env->NewStringUTF(updated.c_str());
                if (!replacement) return;
                env->SetObjectField(row, trace_field, replacement);
                env->DeleteLocalRef(replacement);
                env->SetIntField(row, reason_field,
                    env->GetIntField(row, reason_field) | degraded_ionosphere_input);
                env->SetIntField(row, integrity_field, SPP_INTEGRITY_UNMONITORED);
            }
        }
        if (trace) env->DeleteLocalRef(trace);
        env->DeleteLocalRef(row);
        if (env->ExceptionCheck()) return;
    }
}

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_IonoSppNative_rtGimBeforeInstall(JNIEnv *, jclass, jint revision,
    jboolean downloaded, jboolean usable)
{
    if (revision < 0) return usable ? 1 : 2;
    if (revision == 0) return usable ? 3 : 4;
    if (!downloaded) return usable ? 5 : 6;
    return 0;
}

extern "C" JNIEXPORT jlong JNICALL
Java_com_ionores_spp_IonoSppNative_rtGimRefreshInterval(JNIEnv *, jclass, jlong requested)
{
    return std::max<jlong>(60000, requested);
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_IonoSppNative_rtGimNotifyRefresh(JNIEnv *, jclass, jboolean updated,
    jboolean success, jboolean fallback)
{
    return updated || !success || fallback;
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_IonoSppNative_rtGimCacheFilename(JNIEnv *env, jclass, jstring prefix, jstring file)
{
    const auto start = text(env, prefix);
    const auto name = text(env, file);
    return name.rfind(start, 0) == 0 && name.find(".download") == std::string::npos &&
        name.find(".tmp") == std::string::npos &&
        !(name.size() >= 2 && name.compare(name.size() - 2, 2, ".Z") == 0);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_RealtimeSppEngine_productHashNative(JNIEnv *env, jclass, jbyteArray source)
{
    const auto path = path_bytes(env, source);
    if (env->ExceptionCheck()) return nullptr;
    if (path.empty()) return env->NewStringUTF("");
    const auto hash = stable_product_hash(path);
    return env->NewStringUTF(hash.empty() ? "UNAVAILABLE" : hash.c_str());
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_RealtimeGimManager_productHashNative(JNIEnv *env, jclass, jbyteArray source)
{
    const auto path = path_bytes(env, source);
    if (env->ExceptionCheck()) return nullptr;
    const auto hash = stable_product_hash(path);
    if (hash.empty()) {
        if (auto type = env->FindClass("java/io/IOException"))
            env->ThrowNew(type, "Cannot verify RT-GIM product identity");
        return nullptr;
    }
    return env->NewStringUTF(hash.c_str());
}
