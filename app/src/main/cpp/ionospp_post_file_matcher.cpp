#include <jni.h>

#include <algorithm>
#include <cstring>
#include <regex>
#include <string>
#include <vector>

#include "ionospp_gnss.h"
#include "ionospp_post_state.h"
#include "ionospp_rinex_preprocess.h"

extern "C" JNIEXPORT jint JNICALL
Java_com_ionores_spp_PostProcessFileMatcher_dcbImportActionNative(JNIEnv *, jclass, jint mode,
                                                                 jint candidates)
{
    // Skip, use the ordinary matcher, or import all complementary DCB families.
    if (mode != EXTERNAL_DCB_AUTO) return 0;
    return candidates > 0 ? 2 : 1;
}

namespace {
const std::regex short_rinex(R"(^.{4}([0-9]{3})[0-9a-z]\.([0-9]{2})([a-z])(?:\.(?:gz|z))?$)");
const std::regex long_date(R"(_(20[0-9]{2})([0-9]{3})[0-9]{4}_)");
const std::regex dcb_month(R"(^(?:p1p2|p1c1|p2c2)([0-9]{2})([0-9]{2}).*\.dcb$)");
const std::regex sinex_week(R"(^[a-z]{3}([0-9]{4})\.snx$)");
const std::regex constellation_nav(R"(.*_[grcej]n\.rnx$)");
enum Product { nav, cnav, sbas, tec, dcb, truth };

std::string lower_name(JNIEnv *env, jstring name)
{
    if (!name) return {};
    const char *chars = env->GetStringUTFChars(name, nullptr);
    if (!chars) return {};
    std::string text(chars);
    env->ReleaseStringUTFChars(name, chars);
    for (char &ch : text) if (ch >= 'A' && ch <= 'Z') ch += 'a' - 'A';
    return text;
}

bool ends(const std::string &name, const std::string &suffix)
{
    return name.size() >= suffix.size() && name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0;
}

}

extern "C" JNIEXPORT jstring JNICALL
Java_com_ionores_spp_SbasFilePreprocessor_preparedNameNative(JNIEnv *env, jclass, jstring name,
                                                            jint compression)
{
    const auto lower = lower_name(env, name);
    if (env->ExceptionCheck() || !name) return nullptr;
    const int suffix = ends(lower, ".gz") ? 3 : ends(lower, ".z") ? 2 : 0;
    if (compression == IONOSPP_COMPRESSION_PLAIN) {
        if (suffix) {
            if (const auto type = env->FindClass("java/io/IOException"))
                env->ThrowNew(type, "The compressed SBAS file format does not match its extension");
        }
        return nullptr;
    }
    const auto chars = env->GetStringChars(name, nullptr);
    if (!chars) return nullptr;
    std::u16string prepared = u"prepared_";
    prepared.append(chars, chars + env->GetStringLength(name) - suffix);
    env->ReleaseStringChars(name, chars);
    if (!suffix) prepared += u".rinexb";
    return env->NewString(reinterpret_cast<const jchar *>(prepared.data()), prepared.size());
}

namespace {

bool leap(int year)
{
    return year % 4 == 0 && (year % 100 != 0 || year % 400 == 0);
}

struct Date {
    int year = 0, day = 0;
    int month() const
    {
        constexpr int lengths[] = {31,28,31,30,31,30,31,31,30,31,30,31};
        int remaining = day;
        for (int i = 0; i < 12; ++i) {
            remaining -= lengths[i] + (i == 1 && leap(year));
            if (remaining <= 0) return i+1;
        }
        return 0;
    }
    int gps_week() const
    {
        int days = day - 6;
        for (int y = 1980; y < year; ++y) days += 365 + leap(y);
        return days / 7;
    }
};

bool same_day(Date left, Date right)
{
    return left.year && left.year == right.year && left.day == right.day;
}

Date date(const std::string &name)
{
    std::smatch match;
    Date value;
    if (std::regex_match(name, match, short_rinex))
        value = {2000 + std::stoi(match[2]), std::stoi(match[1])};
    else if (std::regex_search(name, match, long_date))
        value = {std::stoi(match[1]), std::stoi(match[2])};
    if (value.day < 1 || value.day > 365 + leap(value.year)) return {};
    return value;
}

char short_type(const std::string &name)
{
    std::smatch match;
    return std::regex_match(name, match, short_rinex) ? *match[3].first : '\0';
}

bool observation(const std::string &name)
{
    if (const char type = short_type(name)) return type == 'o' || type == 'd';
    return (ends(name, ".rnx") || ends(name, ".rnx.gz") || ends(name, ".crx") || ends(name, ".crx.gz")) &&
        name.find("_mo.") != std::string::npos;
}

int score(Product type, Date reference, const std::string &name)
{
    const bool same = same_day(reference, date(name));
    const char short_name = short_type(name);
    const bool has_cnav = name.find("cnav") != std::string::npos;
    std::smatch match;
    switch (type) {
    case nav:
        if (!same) return 0;
        if (short_name == 'p' || name.find("_mn.rnx") != std::string::npos) return 150;
        if (short_name == 'n' || name.rfind("brdm", 0) == 0 || name.rfind("brdc", 0) == 0) return 140;
        if (short_name == 'g' || short_name == 'l' || short_name == 'j' ||
            std::regex_match(name, constellation_nav)) return 120;
        return 0;
    case cnav:
        return has_cnav && same_day(reference, date(name.substr(0, name.find("_cnav")))) ? 150 : 0;
    case sbas:
        return same && !has_cnav && (short_name == 'b' || ends(name, ".sbs") || ends(name, ".ems") ||
            ends(name, ".sbs.gz") || ends(name, ".ems.gz")) ? 150 : 0;
    case tec:
        return same && (short_name == 'i' || ends(name, ".ionex") ||
            ends(name, ".ionex.gz") || ends(name, ".inx")) ? 150 : 0;
    case dcb:
        return reference.year && std::regex_match(name, match, dcb_month) &&
            2000 + std::stoi(match[1]) == reference.year && std::stoi(match[2]) == reference.month() ? 150 : 0;
    case truth:
        if (ends(name, "stacoor_ecef.txt")) return 80;
        if (!reference.year || !ends(name, ".snx")) return 0;
        if (same) return 150;
        return std::regex_match(name, match, sinex_week) && std::stoi(match[1]) == reference.gps_week() ? 140 : 0;
    }
    return 0;
}
}

extern "C" JNIEXPORT jboolean JNICALL
Java_com_ionores_spp_IonoSppNative_isPostObservationName(JNIEnv *env, jclass, jstring name)
{
    return observation(lower_name(env, name));
}

extern "C" JNIEXPORT jintArray JNICALL
Java_com_ionores_spp_IonoSppNative_matchPostFileNames(JNIEnv *env, jclass, jint kind,
    jstring observation_name, jobjectArray names)
{
    if (!names || kind < nav || kind > truth) return nullptr;
    const auto input = lower_name(env, observation_name);
    const auto reference = observation(input) ? date(input) : Date{};
    const jsize size = env->GetArrayLength(names);
    std::vector<std::pair<int, jint>> scores;
    for (jsize i = 0; i < size; ++i) {
        auto name = static_cast<jstring>(env->GetObjectArrayElement(names, i));
        if (env->ExceptionCheck()) return nullptr;
        const int rank = score(static_cast<Product>(kind), reference, lower_name(env, name));
        if (name) env->DeleteLocalRef(name);
        if (env->ExceptionCheck()) return nullptr;
        if (rank > 0) scores.emplace_back(rank, i);
    }
    std::stable_sort(scores.begin(), scores.end(), [](const auto &left, const auto &right) {
        return left.first > right.first;
    });
    std::vector<jint> output(1, 0);
    for (const auto &[rank, index] : scores) {
        output.push_back(index);
        if (rank == scores.front().first) ++output[0];
    }
    auto result = env->NewIntArray(output.size());
    if (result) env->SetIntArrayRegion(result, 0, output.size(), output.data());
    return result;
}
