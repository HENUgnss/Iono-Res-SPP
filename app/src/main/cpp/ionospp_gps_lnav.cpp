#include "ionospp_gps_lnav.h"

#include <algorithm>
#include <cmath>
#include <locale>
#include <sstream>

namespace ionospp {
namespace {
using Words = std::array<uint32_t, 10>;
constexpr double pi = 3.14159265358979323846;

uint32_t bits(const Words &words, int start, int length)
{
    uint32_t value = 0;
    for (int i = start; i < start + length; ++i)
        value = (value << 1) | ((words[i / 30] >> (29 - i % 30)) & 1);
    return value;
}

bool structure(const Words &words)
{
    if (std::any_of(words.begin(), words.end(), [](uint32_t word) { return word >> 30; }))
        return false;
    const int subframe = bits(words, 49, 3);
    return bits(words, 0, 8) == 0x8B && subframe >= 1 && subframe <= 5;
}

bool parity(const Words &words)
{
    constexpr uint32_t masks[] = {0xBB1F3480, 0x5D8F9A40, 0xAEC7CD00,
                                  0x5763E680, 0x6BB1F340, 0x8B7A89C0};
    for (int invert = 0; invert < 2; ++invert) {
        for (uint32_t initial = 0; initial < 4; ++initial) {
            uint32_t carry = initial;
            bool good = true;
            for (uint32_t word : words) {
                uint32_t full = (carry << 30) | word;
                if (invert && (full & 0x40000000)) full ^= 0x3fffffc0;
                uint32_t value = 0;
                for (uint32_t mask : masks)
                    value = (value << 1) | (__builtin_popcount(full & mask) & 1);
                if (value != (word & 63)) { good = false; break; }
                carry = word & 3;
            }
            if (good) return true;
        }
    }
    return false;
}

int64_t signed_bits(uint32_t value, int length)
{
    const int64_t sign = INT64_C(1) << (length - 1);
    return static_cast<int64_t>(value ^ sign) - sign;
}
}

LnavFrame decode_gps_lnav(const uint8_t *data, size_t length, bool parity_first_only, bool qzss)
{
    LnavFrame frame;
    if (!data || length != 40) return frame;
    Words words;
    for (size_t i = 0; i < words.size(); ++i) {
        uint32_t value = 0;
        for (int byte = 0; byte < 4; ++byte) value = (value << 8) | data[i * 4 + byte];
        words[i] = value;
    }
    frame.parity_first_structure = ((words[0] >> 16) & 255) == 0x8B;
    if (!parity_first_only && structure(words)) {
        frame.layout = LnavLayout::standard;
    } else {
        for (auto &word : words) word = ((word & 0xffffff) << 6) | ((word >> 24) & 63);
        if (!structure(words) || !parity(words)) return frame;
        frame.layout = LnavLayout::parity_first;
    }
    // Match Java Arrays.hashCode on the normalized, signed bytes.
    frame.frame_hash = 1;
    for (uint32_t word : words)
        for (int shift : {24, 16, 8, 0})
            frame.frame_hash = frame.frame_hash * 31 + signed_bits((word >> shift) & 255, 8);
    const auto u = [&](int start, int length) { return bits(words, start, length); };
    const auto s = [&](int start, int length) { return signed_bits(u(start, length), length); };
    const auto word32 = [&](int high, int low) { return (u(high, 8) << 24) | u(low, 24); };
    frame.subframe = u(49, 3);
    frame.sow = u(30, 17) * 6;
    frame.alert = u(47, 1) != 0;
    auto &p = frame.eph;
    switch (frame.subframe) {
    case 1:
        frame.issue = (u(82, 2) << 8) | u(210, 8);
        frame.week10 = u(60, 10);
        frame.code = u(70, qzss ? 1 : 2);
        frame.ura = u(72, 4);
        frame.health = u(76, 6);
        frame.flag = u(qzss ? 84 : 90, 1);
        p[1] = u(218, 16) * 16.0;
        p[17] = std::ldexp(s(270, 22), -31);
        p[18] = std::ldexp(s(248, 16), -43);
        p[19] = std::ldexp(s(240, 8), -55);
        p[20] = qzss && s(196, 8) == -128 ? NAN : std::ldexp(s(196, 8), -31);
        p[21] = qzss ? 2.0 : 4.0;
        p[22] = (frame.sow + 604794) % 604800;
        break;
    case 2: {
        frame.issue = u(60, 8);
        p[0] = u(270, 16) * 16.0;
        const double sqrt_a = std::ldexp(word32(226, 240), -19);
        p[2] = sqrt_a * sqrt_a;
        p[3] = std::ldexp(word32(166, 180), -33);
        p[7] = std::ldexp(signed_bits(word32(106, 120), 32), -31) * pi;
        p[8] = std::ldexp(s(90, 16), -43) * pi;
        p[12] = std::ldexp(s(68, 16), -5);
        p[13] = std::ldexp(s(150, 16), -29);
        p[14] = std::ldexp(s(210, 16), -29);
        break;
    }
    case 3:
        frame.issue = u(270, 8);
        p[4] = std::ldexp(signed_bits(word32(136, 150), 32), -31) * pi;
        p[5] = std::ldexp(signed_bits(word32(76, 90), 32), -31) * pi;
        p[6] = std::ldexp(signed_bits(word32(196, 210), 32), -31) * pi;
        p[9] = std::ldexp(s(240, 24), -43) * pi;
        p[10] = std::ldexp(s(278, 14), -43) * pi;
        p[11] = std::ldexp(s(180, 16), -5);
        p[15] = std::ldexp(s(60, 16), -29);
        p[16] = std::ldexp(s(120, 16), -29);
        break;
    case 4: case 5:
        frame.page18 = !qzss && frame.subframe == 4 && u(62, 6) == 56;
        frame.qzss_wide = qzss && u(60, 2) == 3 && u(62, 6) == 56;
        if (frame.page18 || frame.qzss_wide) {
            const int positions[] = {68, 76, 90, 98, 106, 120, 128, 136, 240, 248, 256, 270};
            const int exponents[] = {-30, -27, -24, -24, 11, 14, 16, 16};
            for (size_t i = 0; i < frame.ion.size(); ++i)
                frame.ion[i] = std::ldexp(s(positions[i], 8), exponents[i]);
            frame.page_hash = 1;
            for (int position : positions) frame.page_hash = frame.page_hash * 31 + u(position, 8);
            frame.leap = {static_cast<int>(s(240, 8)), static_cast<int>(u(248, 8)),
                          static_cast<int>(u(256, 8)), static_cast<int>(s(270, 8))};
        }
        break;
    }
    return frame;
}

void GpsLnavDecoder::set_clock(int week, double tow)
{
    week_anchor = week;
    tow_anchor = tow;
}

int GpsLnavDecoder::feed(int prn, int status, const uint8_t *data, size_t length,
                         const EphemerisSink &ephemeris, const IonosphereSink &ionosphere,
                         int metadata_subframe, std::array<int, 4> *leap)
{
    ++received;
    last_result = 0;
    if (status == 1) ++passed;
    else if (status == 2) ++rebuilt;
    else ++unknown;
    const bool good_status = status == 1 || status == 2;
    const int first_prn = qzss ? 193 : 1;
    if (qzss && prn >= 203 && prn <= 206) {
        constexpr int physical_prn[] = {196, 197, 200, 201};
        prn = physical_prn[prn - 203];
    }
    const int sat_index = prn >= first_prn && prn <= (qzss ? 202 : 32) ? prn - first_prn : -1;
    if (sat_index < 0 || !data || length != 40 || (qzss && !good_status)) {
        ++rejected;
        return last_result;
    }
    const LnavFrame frame = decode_gps_lnav(data, length, !qzss && parity_first, qzss);
    if (frame.layout == LnavLayout::parity_first) parity_first = true;
    if (frame.layout == LnavLayout::invalid || !good_status) {
        if (frame.layout == LnavLayout::invalid && frame.parity_first_structure) ++parity_reject;
        ++rejected;
        ++layout_reject;
        return last_result;
    }
    ++accepted;
    if (frame.layout == LnavLayout::standard) { ++standard; last_result = 0x09; }
    else { ++mtk; last_result = 0x11; }
    if (metadata_subframe >= 1 && metadata_subframe <= 5 && metadata_subframe != frame.subframe)
        ++mismatch;
    ++frames[frame.subframe];
    if (qzss && frame.alert) { ++alerts; return last_result; }

    if (frame.subframe > 3) {
        if (frame.page18 || frame.qzss_wide) {
            if (frame.page18 && leap) *leap = frame.leap;
            const uint32_t hash = qzss ? frame.frame_hash : frame.page_hash;
            if (have_iono && hash == last_iono_hash) {
                ++duplicate_iono;
                if (qzss) return last_result;
            }
            ++iono_decoded;
            const double tow = (frame.sow + 604794) % 604800;
            const double delta = tow - tow_anchor;
            const int week = week_anchor + (delta > 302400 ? -1 : delta < -302400 ? 1 : 0);
            if (week_anchor >= 0 && week >= 0 && ionosphere(prn, week, tow, frame.ion)) {
                ++iono_ok;
                have_iono = true;
                last_iono_hash = hash;
                last_result |= 0x04;
            } else ++iono_fail;
        }
        return last_result;
    }

    auto &issues = pending[sat_index];
    const int iode = frame.issue & 255;
    auto issue = std::find_if(issues.begin(), issues.end(),
        [=](const Issue &candidate) { return candidate.iode == iode; });
    if (issue == issues.end()) {
        if (issues[0].iode >= 0 || issues[1].iode >= 0) ++transitions;
        issue = std::min_element(issues.begin(), issues.end(), [](const Issue &a, const Issue &b) {
            return a.sequence == b.sequence ? a.iode < b.iode : a.sequence < b.sequence;
        });
        if (issue->iode >= 0) ++evictions;
        *issue = {};
        issue->iode = iode;
    }
    const double distance = std::abs(std::remainder(frame.sow - issue->last_sow, 604800.0));
    if (!qzss && issue->mask && distance > 21600.0) {
        *issue = {};
        issue->iode = iode;
    }
    const int index = frame.subframe - 1;
    LnavFrame &stored = issue->frames[index];
    const int week = week_anchor < 0 ? -1 : frame.week10 + 1024 * static_cast<int>(
        std::floor((week_anchor - frame.week10 + 512.0) / 1024.0));
    bool conflict = false;
    if (!qzss && stored.subframe) {
        if (index == 0) {
            const auto &a = stored.eph;
            const auto &b = frame.eph;
            conflict = stored.issue == frame.issue && (issue->week != week || a[1] != b[1] ||
                a[17] != b[17] || a[18] != b[18] || a[19] != b[19] || a[20] != b[20]);
            if (conflict) {
                stored.health |= frame.health;
                stored.ura = std::max(stored.ura, frame.ura);
            }
        } else {
            conflict = stored.eph != frame.eph;
        }
    }
    if (conflict) {
        ++conflicts;
        ++sanity;
    } else {
        if (!qzss && issue->mask && distance > 120.0) issue->mask = 0;
        issue->last_sow = frame.sow;
        issue->sequence = ++sequence;
        issue->mask |= 1 << index;
        if (issue->hashes[index] == frame.frame_hash) ++duplicate_frames;
        issue->hashes[index] = frame.frame_hash;
        stored = frame;
        if (index == 0) issue->week = week;
    }
    if (issue->mask != 7 || issue->week <= 0 || issue->frames[1].eph[2] <= 0)
        return last_result;
    const auto &clock = issue->frames[0];
    LnavEphemeris candidate{prn, issue->week, iode, clock.issue,
                            clock.ura, clock.health, clock.code, clock.flag};
    candidate.fields = clock.eph;
    constexpr int second[] = {0, 2, 3, 7, 8, 12, 13, 14};
    constexpr int third[] = {4, 5, 6, 9, 10, 11, 15, 16};
    for (int i : second) candidate.fields[i] = issue->frames[1].eph[i];
    for (int i : third) candidate.fields[i] = issue->frames[2].eph[i];
    const auto &p = candidate.fields;
    const bool sane = p[0] >= 0 && p[0] < 604800 && p[1] >= 0 && p[1] < 604800 &&
        p[2] >= (qzss ? 3.5e7 : 2.4e7) && p[2] <= (qzss ? 4.5e7 : 2.9e7) &&
        p[3] >= 0 && p[3] < (qzss ? 0.2 : 0.1) && (!qzss || candidate.ura < 15);
    if (!sane) { ++sanity; return last_result; }

    auto &previous = published[sat_index];
    const auto &q = previous.fields;
    if (candidate.week == previous.week && candidate.iode == previous.iode &&
        candidate.iodc == previous.iodc && candidate.health == previous.health &&
        candidate.ura == previous.ura && candidate.code == previous.code && candidate.flag == previous.flag &&
        p[0] == q[0] && p[1] == q[1] && p[17] == q[17] && p[18] == q[18] &&
        p[19] == q[19] && (p[20] == q[20] || (std::isnan(p[20]) && std::isnan(q[20])))) {
        ++duplicate_ephemeris;
        return last_result;
    }
    ++decoded;
    if (ephemeris(candidate)) {
        ++native_ok;
        previous = candidate;
        last_result |= 0x02;
    } else ++native_fail;
    return last_result;
}

bool GpsLnavDecoder::has_ephemeris() const
{
    return native_ok != 0;
}

std::string GpsLnavDecoder::summary() const
{
    int complete = 0, partial = 0, groups = 0;
    for (size_t sat = 0; sat < pending.size(); ++sat) {
        bool has_partial = false;
        for (const auto &issue : pending[sat]) {
            if (issue.iode < 0) continue;
            ++groups;
            if (issue.mask && (issue.mask != 7 || issue.week <= 0 || issue.frames[1].eph[2] <= 0))
                has_partial = true;
        }
        if (published[sat].week > 0) ++complete;
        else if (has_partial) ++partial;
    }
    std::ostringstream out;
    out.imbue(std::locale::classic());
    if (qzss) out << "android_qzss_nav=total=" << received << ",accepted=" << accepted;
    else out << "gps_l1ca=" << received;
    out << ",rejected=" << rejected << ",status_unknown=" << unknown
        << ",status_passed=" << passed << ",status_rebuilt=" << rebuilt
        << ",layout_standard=" << standard << ",layout_mtk_parity_first=" << mtk;
    if (!qzss) out << ",layout_reject=" << layout_reject << ",preamble_reject=" << layout_reject;
    out << ",metadata_mismatch=" << mismatch;
    if (qzss) out << ",alert_reject=" << alerts;
    for (int i = 1; i <= 5; ++i) out << ",sf" << i << "=" << frames[i];
    out << ",issue_transitions=" << transitions;
    if (!qzss) out << ",pending_groups=" << groups;
    out << ",pending_evictions=" << evictions;
    if (qzss) {
        out << ",complete_satellites=" << complete << ",partial_satellites=" << partial
            << ",complete=" << decoded << ",duplicates=" << duplicate_ephemeris
            << ",sanity_reject=" << sanity << ",native_ok=" << native_ok << ",native_fail=" << native_fail
            << ",iono_updates=" << iono_ok << ",iono_duplicates=" << duplicate_iono
            << ",last_result=" << last_result;
    } else {
        out << ",duplicate_subframes=" << duplicate_frames << ",duplicate_eph=" << duplicate_ephemeris
            << ",sanity_reject=" << sanity << ",complete=" << complete << ",partial=" << partial
            << ",decoded=" << decoded << ",native_ok=" << native_ok << ",native_fail=" << native_fail
            << ",iono=" << iono_decoded << ",iono_duplicate=" << duplicate_iono
            << ",iono_native_ok=" << iono_ok << ",iono_native_fail=" << iono_fail
            << ",parity_reject=" << parity_reject << ",issue_conflict_reject=" << conflicts;
    }
    return out.str();
}

}
