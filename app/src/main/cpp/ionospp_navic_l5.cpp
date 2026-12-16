#include <array>
#include <cmath>
#include <mutex>

#include "ionospp_navic_l5.h"
#include "ionospp_android_nav.h"

namespace {
constexpr int week_seconds = 604800, week_epoch_offset = 1024;
constexpr long long maximum_pair_age_ns = 30'000'000'000LL;
using Page = std::array<unsigned char, 38>;
struct Partial {
    Page page{};
    long long elapsed_ns = -1;
};
std::mutex pair_mutex;
std::array<std::array<Partial, 2>, MAXPRNIRN> pending;

bool unpack(const unsigned char *words, Page &page)
{
    // Android delivers right-aligned 30-bit words. The ICD CRC covers
    // the 262 bits before the parity field, excluding the six zero tail bits.
    for (int word = 0; word < 10; ++word) {
        if (words[word * 4] & 0xc0) return false;
        setbitu(page.data(), word * 30, 30, getbitu(words, word * 32 + 2, 30));
    }
    if (getbitu(page.data(), 286, 6) != 0) return false;
    unsigned crc = 0;
    for (int bit = 0; bit < 262; ++bit) {
        const unsigned next = getbitu(page.data(), bit, 1) ^ (crc >> 23);
        crc = ((crc << 1) & 0xffffff) ^ (next ? 0x864cfb : 0);
    }
    return crc == getbitu(page.data(), 262, 24);
}

int tow_count(const Page &page)
{
    return getbitu(page.data(), 8, 17);
}

bool decode(const Page &first, const Page &second, int sat, gtime_t reference, eph_t &eph)
{
    // Field offsets and scales come from ISRO SPS ICD v1.1 Tables 11 and 12.
    const auto a = first.data(), b = second.data();
    const auto scaled = [](const unsigned char *bits, int offset, int length, int exponent) {
        return std::ldexp(static_cast<double>(getbits(bits, offset, length)), exponent);
    };
    const int toc = getbitu(a, 90, 16) * 16, toe = getbitu(b, 62, 16) * 16;
    const double root = std::ldexp(static_cast<double>(getbitu(b, 110, 32)), -19);
    if (toc != toe || toe >= week_seconds || root < 4000 || root > 7000) return false;
    int anchor_week = 0;
    time2gpst(reference, &anchor_week);
    if (anchor_week < week_epoch_offset) return false;
    int week = static_cast<int>(getbitu(a, 30, 10)) + week_epoch_offset;
    while (week - anchor_week > 512) week -= 1024;
    while (anchor_week - week > 512) week += 1024;
    const double tow = (tow_count(first) - 1) * 12.0;
    if (std::abs(timediff(gpst2time(week, tow), reference)) > 180.0) return false;
    const int toe_week = week + (toe - tow < -302400 ? 1 : toe - tow > 302400 ? -1 : 0);
    eph.sat = sat;
    eph.week = toe_week;
    eph.toes = toe;
    eph.toe = gpst2time(toe_week, toe);
    eph.toc = gpst2time(toe_week, toc);
    eph.ttr = gpst2time(week, tow + 12.0);
    eph.iode = eph.iodc = getbitu(a, 136, 8);
    eph.sva = getbitu(a, 86, 4);
    eph.svh = getbitu(a, 154, 2);
    if (getbitu(a, 25, 1) || getbitu(b, 25, 1)) eph.svh |= 2;
    eph.f0 = scaled(a, 40, 22, -31);
    eph.f1 = scaled(a, 62, 16, -43);
    eph.f2 = scaled(a, 78, 8, -55);
    eph.tgd[0] = scaled(a, 106, 8, -31);
    eph.deln = scaled(a, 114, 22, -41) * SC2RAD;
    eph.cuc = scaled(a, 156, 15, -28);
    eph.cus = scaled(a, 171, 15, -28);
    eph.cic = scaled(a, 186, 15, -28);
    eph.cis = scaled(a, 201, 15, -28);
    eph.crc = scaled(a, 216, 15, -4);
    eph.crs = scaled(a, 231, 15, -4);
    eph.idot = scaled(a, 246, 14, -43) * SC2RAD;
    eph.M0 = scaled(b, 30, 32, -31) * SC2RAD;
    eph.e = std::ldexp(static_cast<double>(getbitu(b, 78, 32)), -33);
    eph.A = root * root;
    eph.OMG0 = scaled(b, 142, 32, -31) * SC2RAD;
    eph.omg = scaled(b, 174, 32, -31) * SC2RAD;
    eph.OMGd = scaled(b, 206, 22, -41) * SC2RAD;
    eph.i0 = scaled(b, 228, 32, -31) * SC2RAD;
    return true;
}
}

int ionospp::feed_navic_l5(int svid, int status, int subframe, const unsigned char *words,
                           int length, long long elapsed_ns, gtime_t reference)
{
    const int sat = satno(SYS_IRN, svid);
    if (!sat || (status != 1 && status != 2) || subframe < 1 || subframe > 2 ||
        !words || length != 40 || elapsed_ns < 0 || !reference.time) return 0;
    Page page{};
    if (!unpack(words, page) || static_cast<int>(getbitu(page.data(), 27, 2)) + 1 != subframe ||
        tow_count(page) < 1 || tow_count(page) > 50400) return 0;
    std::lock_guard<std::mutex> lock(pair_mutex);
    auto &pair = pending[svid - MINPRNIRN];
    auto &current = pair[subframe - 1];
    if (elapsed_ns < current.elapsed_ns) return 0;
    current = {page, elapsed_ns};
    const auto &other = pair[2 - subframe];
    if (other.elapsed_ns < 0 || std::abs(elapsed_ns - other.elapsed_ns) > maximum_pair_age_ns ||
        (tow_count(pair[0].page) % 50400) + 1 != tow_count(pair[1].page)) return 1;
    eph_t eph{};
    if (!decode(pair[0].page, pair[1].page, sat, reference, eph)) return 1;
    pair = {};
    return ionospp_android_nav_add_irn_eph(&eph) ? 2 : 1;
}
