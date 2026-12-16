#ifndef IONOSPP_GPS_LNAV_H
#define IONOSPP_GPS_LNAV_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>

namespace ionospp {

enum class LnavLayout { invalid, standard, parity_first };

struct LnavFrame {
    LnavLayout layout = LnavLayout::invalid;
    int subframe = 0;
    int issue = 0;
    int sow = 0;
    int week10 = 0;
    int ura = 0, health = 0, code = 0, flag = 0;
    uint32_t frame_hash = 0, page_hash = 0;
    bool parity_first_structure = false;
    bool page18 = false, alert = false, qzss_wide = false;
    std::array<int, 4> leap{};
    std::array<double, 8> ion{};
    // Same order as the native GPS ephemeris feed. Each subframe fills its fields.
    std::array<double, 23> eph{};
};

LnavFrame decode_gps_lnav(const uint8_t *data, size_t length, bool parity_first_only,
                         bool qzss = false);

struct LnavEphemeris {
    int prn = 0, week = -1, iode = 0, iodc = 0;
    int ura = 0, health = 0, code = 0, flag = 0;
    std::array<double, 23> fields{};
};

class GpsLnavDecoder {
public:
    using EphemerisSink = std::function<bool(const LnavEphemeris &)>;
    using IonosphereSink = std::function<bool(int, int, double, const std::array<double, 8> &)>;
    explicit GpsLnavDecoder(bool qzss = false) : qzss(qzss) {}
    void set_clock(int week, double tow);
    int feed(int prn, int status, const uint8_t *data, size_t length,
             const EphemerisSink &ephemeris, const IonosphereSink &ionosphere,
             int metadata_subframe = 0, std::array<int, 4> *leap = nullptr);
    std::string summary() const;
    bool has_ephemeris() const;

private:
    struct Issue {
        int iode = -1, mask = 0, last_sow = 0;
        uint64_t sequence = 0;
        std::array<LnavFrame, 3> frames{};
        std::array<uint32_t, 3> hashes{};
        int week = -1;
    };
    std::array<std::array<Issue, 2>, 33> pending{};
    std::array<LnavEphemeris, 33> published{};
    uint64_t sequence = 0;
    const bool qzss;
    bool parity_first = false;
    int week_anchor = -1;
    double tow_anchor = 0.0;
    bool have_iono = false;
    uint32_t last_iono_hash = 0;
    int last_result = 0;
    uint64_t frames[6]{}, received = 0, rejected = 0, accepted = 0;
    uint64_t unknown = 0, passed = 0, rebuilt = 0;
    uint64_t standard = 0, mtk = 0, layout_reject = 0, parity_reject = 0, mismatch = 0, alerts = 0;
    uint64_t transitions = 0, evictions = 0, conflicts = 0, duplicate_frames = 0;
    uint64_t duplicate_ephemeris = 0, sanity = 0, decoded = 0, native_ok = 0, native_fail = 0;
    uint64_t iono_decoded = 0, duplicate_iono = 0, iono_ok = 0, iono_fail = 0;
};

}
#endif
