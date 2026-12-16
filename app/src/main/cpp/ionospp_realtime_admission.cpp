#include "ionospp_realtime_admission.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <string_view>
#include <unordered_set>

#include "ionospp_gnss.h"

namespace ionospp {
namespace {
constexpr double week_seconds = 604800.0;
constexpr int64_t nanos_per_second = 1000000000;
constexpr int64_t nanos_per_millisecond = 1000000;

int64_t floor_divide(int64_t numerator, int64_t denominator)
{
    return numerator / denominator - (numerator % denominator < 0);
}

bool valid_ecef(const std::array<double, 3> &p)
{
    const double norm = std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
    return norm > 6e6 && norm < 7e6;
}

uint64_t satellite_key(int system, int svid)
{
    return (static_cast<uint64_t>(system) << 32) | static_cast<uint32_t>(svid);
}

std::unordered_set<uint64_t> excluded_satellites(std::string_view text)
{
    constexpr std::string_view delimiters = ",; \t\n\r\f\v";
    std::unordered_set<uint64_t> result;
    for (auto start = text.find_first_not_of(delimiters); start != text.npos;
         start = text.find_first_not_of(delimiters)) {
        const auto end = text.find_first_of(delimiters, start);
        const auto token = text.substr(start, end - start);
        text.remove_prefix(end == text.npos ? text.size() : end);
        const char lead = token.front();
        const bool numeric = lead >= '0' && lead <= '9';
        const char *begin = token.data() + (numeric ? 0 : 1);
        if (begin == token.data() + token.size() || *begin < '0' || *begin > '9') continue;
        int id;
        const auto parsed = std::from_chars(begin, token.data() + token.size(), id);
        if (parsed.ec != std::errc()) continue;
        if (numeric) {
            if (parsed.ptr != token.data() + token.size()) continue;
            if (id >= 1 && id <= 32) result.insert(satellite_key(1, id));
            else if (id <= 59) result.insert(satellite_key(3, id - 32));
            else if (id <= 95) result.insert(satellite_key(6, id - 59));
            else if (id <= 102) result.insert(satellite_key(4, 192 + id - 95));
            else if (id <= 165) result.insert(satellite_key(5, id - 102));
            continue;
        }
        const char prefix = lead >= 'a' && lead <= 'z' ? lead - 'a' + 'A' : lead;
        switch (prefix) {
            case 'G': result.insert(satellite_key(1, id)); break;
            case 'R': result.insert(satellite_key(3, id)); break;
            case 'J': result.insert(satellite_key(4, id)); break;
            case 'C': result.insert(satellite_key(5, id)); break;
            case 'E': result.insert(satellite_key(6, id)); break;
        }
    }
    return result;
}

double median(std::vector<double> &values)
{
    std::sort(values.begin(), values.end());
    const auto center = values.size() / 2;
    return values.size() % 2 ? values[center] : 0.5 * (values[center - 1] + values[center]);
}

int summary_int(std::string_view summary, const char *key, int fallback = 0)
{
    const std::string marker = std::string(key) + "=";
    const size_t pos = summary.find(marker);
    if (pos == summary.npos) return fallback;
    summary.remove_prefix(pos + marker.size());
    const size_t length = summary.find_first_not_of("0123456789-");
    const auto number = summary.substr(0, length);
    int value;
    if (number.empty()) return fallback;
    const auto parsed = std::from_chars(number.data(), number.data() + number.size(), value);
    return parsed.ec == std::errc() && parsed.ptr == number.data() + number.size() ? value : fallback;
}
}

bool realtime_navigation_ready(std::string_view summary)
{
    int64_t rtcm = 0;
    for (const char *type : {"1019", "1020", "1041", "1042", "1044", "1045", "1046"})
        rtcm += summary_int(summary, type);
    return rtcm > 0 || summary_int(summary, "native_ok") > 0 ||
        summary_int(summary, "android_gps") > 0 || summary_int(summary, "android_gal_inav") > 0 ||
        summary_int(summary, "android_glo") > 0;
}

std::vector<int> realtime_model_selection(int primary, const std::vector<int> &requested, bool multi)
{
    constexpr std::array<int, 11> models{IONOOPT_OFF, IONOOPT_KLOBUCHAR, IONOOPT_IF12,
        IONOOPT_IFLC_AUTO, IONOOPT_TEC, IONOOPT_BDS_B1I, IONOOPT_BDGIM, IONOOPT_NEQUICK,
        IONOOPT_NTCMG, IONOOPT_SBAS, IONOOPT_RT_GIM};
    if (std::find(models.begin(), models.end(), primary) == models.end()) primary = IONOOPT_OFF;
    std::vector<int> result;
    for (int model : models) {
        if (model == primary || (multi && model != IONOOPT_TEC &&
            std::find(requested.begin(), requested.end(), model) != requested.end())) {
            result.push_back(model);
        }
    }
    return result;
}

const char *realtime_model_preflight(int model, bool rinex, bool cnav, bool ionex,
                                     std::string_view summary)
{
    switch (model) {
    case IONOOPT_KLOBUCHAR:
        if (!rinex && !cnav && summary_int(summary, "gps_iono", -1) == 0 &&
            summary_int(summary, "qzs_iono", -1) == 0)
            return "GPS broadcast ionosphere parameters unavailable (preflight): state=MISSING";
        break;
    case IONOOPT_TEC: case IONOOPT_RT_GIM:
        if (!ionex) return "IONEX product unavailable (preflight)";
        break;
    case IONOOPT_SBAS:
        if (summary_int(summary, "fresh_igp") < 3) return "SBAS fresh IGP set unavailable (preflight)";
        break;
    case IONOOPT_BDGIM:
        if (!rinex && !cnav && !summary_int(summary, "cnav1_valid") && !summary_int(summary, "cnav2_valid"))
            return "BDGIM parameters unavailable (preflight)";
        break;
    case IONOOPT_BDS_B1I:
        if (!rinex && !summary_int(summary, "bds_iono"))
            return "BDS broadcast ionosphere parameters unavailable (preflight)";
        break;
    case IONOOPT_NEQUICK: case IONOOPT_NTCMG:
        if (!rinex && !summary_int(summary, "gal_iono"))
            return "Galileo broadcast ionosphere parameters unavailable (preflight)";
        break;
    }
    return "";
}

bool realtime_gps_time(int64_t time_ns, int64_t full_bias_ns, double bias_ns,
                       RealtimeGpsTime &time)
{
    if (!std::isfinite(bias_ns) ||
        (full_bias_ns > 0 && time_ns < INT64_MIN + full_bias_ns) ||
        (full_bias_ns < 0 && time_ns > INT64_MAX + full_bias_ns)) return false;
    const int64_t delta = time_ns - full_bias_ns;
    const int64_t remainder = delta % nanos_per_second;
    const int64_t fraction = remainder < 0 ? remainder + nanos_per_second : remainder;
    const double gps_seconds = floor_divide(delta, nanos_per_second) +
        (fraction - bias_ns) / nanos_per_second;
    if (!std::isfinite(gps_seconds) || gps_seconds < 0) return false;
    const double week = std::floor(gps_seconds / week_seconds);
    if (week >= std::numeric_limits<int>::max()) return false;
    time.week = static_cast<int>(week);
    time.tow = gps_seconds - week * week_seconds;
    if (time.tow >= week_seconds) {
        ++time.week;
        time.tow -= week_seconds;
    } else if (time.tow < 0) {
        --time.week;
        time.tow += week_seconds;
    }
    return true;
}

bool RealtimeAdmission::first_in_bucket(int64_t time_ns, int64_t full_bias_ns,
                                        double bias_ns, int64_t interval_ms)
{
    interval_ms = std::max<int64_t>(1, interval_ms);
    RealtimeGpsTime time;
    int64_t bucket;
    if (realtime_gps_time(time_ns, full_bias_ns, bias_ns, time)) {
        const double ms = (time.week * week_seconds + time.tow) * 1000.0;
        const double index = std::floor(ms / interval_ms);
        bucket = index >= static_cast<double>(INT64_MAX) ? INT64_MAX : static_cast<int64_t>(index);
    } else {
        const int64_t interval_ns = interval_ms > INT64_MAX / nanos_per_millisecond ?
            INT64_MAX : interval_ms * nanos_per_millisecond;
        bucket = floor_divide(time_ns, interval_ns);
    }
    if (bucket == last_bucket) return false;
    last_bucket = bucket;
    return true;
}

int RealtimeAdmission::observe_satellites(int count)
{
    if (count < 4) consecutive = 0;
    else if (consecutive < std::numeric_limits<int>::max()) ++consecutive;
    return consecutive;
}

RealtimeAdmission::Offer RealtimeAdmission::offer()
{
    if (!solving) {
        solving = true;
        return start_solve;
    }
    const auto decision = pending ? replace_pending : keep_pending;
    pending = true;
    return decision;
}

bool RealtimeAdmission::finish_solve()
{
    solving = pending;
    pending = false;
    return solving;
}

RealtimeSeed RealtimeAdmission::begin_solve(int segment, const std::array<double, 3> &coarse)
{
    const bool reset = !clock_segment || *clock_segment != segment;
    if (reset) {
        last_seed.reset();
        scores.clear();
        quarantine_until.clear();
        completed_epochs = 0;
    }
    clock_segment = segment;
    return {last_seed.value_or(coarse), reset};
}

void RealtimeAdmission::record_results(bool strict, int primary,
                                       const std::vector<RealtimeOutcome> &outcomes)
{
    if (strict) {
        std::array<std::vector<double>, 3> coordinates;
        for (const auto &outcome : outcomes) {
            if (outcome.seed_eligible && outcome.model != IONOOPT_IF12 && outcome.model != IONOOPT_IFLC_AUTO &&
                valid_ecef(outcome.position)) {
                for (size_t i = 0; i < coordinates.size(); ++i)
                    coordinates[i].push_back(outcome.position[i]);
            }
        }
        if (coordinates[0].size() >= 3)
            last_seed = std::array<double, 3>{median(coordinates[0]), median(coordinates[1]),
                                             median(coordinates[2])};
        return;
    }
    ++completed_epochs;
    std::unordered_map<uint64_t, unsigned> votes;
    for (const auto &outcome : outcomes) {
        if (outcome.model == primary && outcome.seed_eligible && valid_ecef(outcome.position))
            last_seed = outcome.position;
        for (uint64_t sat : excluded_satellites(outcome.excluded)) ++votes[sat];
    }
    for (auto entry = scores.begin(); entry != scores.end();) {
        if (--entry->second == 0) entry = scores.erase(entry);
        else ++entry;
    }
    for (const auto &[sat, count] : votes) {
        if (count < 3) continue;
        auto &score = scores[sat];
        score += 3;
        if (score >= 6) quarantine_until[sat] = completed_epochs + 10;
    }
    for (auto entry = quarantine_until.begin(); entry != quarantine_until.end();) {
        if (entry->second < completed_epochs) entry = quarantine_until.erase(entry);
        else ++entry;
    }
}

std::vector<uint64_t> RealtimeAdmission::quarantined() const
{
    std::vector<uint64_t> keys;
    keys.reserve(quarantine_until.size());
    for (const auto &[sat, until] : quarantine_until) {
        if (until >= completed_epochs) keys.push_back(sat);
    }
    return keys;
}

}
