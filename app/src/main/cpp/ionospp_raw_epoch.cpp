#include "ionospp_raw_epoch.h"
#include "ionospp_raw_range.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <tuple>
#include <unordered_set>
#include <vector>

#include "ionospp_gnss.h"

namespace ionospp {
int android_code_attribute(std::u16string_view code_type)
{
    while (!code_type.empty() && code_type.front() <= u' ') code_type.remove_prefix(1);
    while (!code_type.empty() && code_type.back() <= u' ') code_type.remove_suffix(1);
    if (code_type.empty()) return 0;
    if (code_type.size() != 1) return -1;
    const auto code = code_type.front();
    if (code >= u'a' && code <= u'z') return code - (u'a' - u'A');
    // These single non-ASCII characters uppercase to an ASCII letter in Locale.US.
    if (code == u'\u0131') return 'I';
    if (code == u'\u017f') return 'S';
    return code <= 127 ? code : -1;
}

namespace {
constexpr double light_speed = 299792458.0;
constexpr double invalid = std::numeric_limits<double>::quiet_NaN();
constexpr int64_t max_offset_ns = 1000000;

struct Signal {
    int slot = 0;
    int code = 0;
};

bool near(double hz, double mhz)
{
    return std::abs(hz - mhz * 1e6) <= 10000.0;
}

bool fdma(double hz, double base, double step)
{
    const double channel = std::nearbyint((hz - base) / step);
    return channel >= -7 && channel <= 6 && std::abs(hz - base - channel * step) <= 10000.0;
}

Signal entry(int slot, char band, const char *allowed, int attribute)
{
    if (attribute <= 0 || attribute > 127 || !strchr(allowed, attribute)) return {};
    const char name[] = {band, static_cast<char>(attribute), '\0'};
    return {slot, obs2code(name, nullptr)};
}

Signal signal(int system, double hz, int attr, int device)
{
    if (!std::isfinite(hz) || hz <= 0) return {};
    switch (system) {
    case 1: case 4:
        if (near(hz, 1575.42)) return entry(0, '1', system == 1 ? "CSLXPWY" : "CESLX", attr);
        if (near(hz, 1227.60)) return entry(1, '2', system == 1 ? "SLXCPWY" : "SLX", attr);
        if (near(hz, 1176.45)) return entry(2, '5', "IQX", attr);
        break;
    case 6:
        if (near(hz, 1575.42)) return entry(0, '1', "BCX", attr);
        if (near(hz, 1176.45)) return entry(2, '5', "IQX", attr);
        if (near(hz, 1207.14)) return entry(4, '7', "IQX", attr);
        break;
    case 5:
        if (near(hz, 1561.098)) {
            if (device == mi8 && std::abs(hz - 1561.098e6) < 10000 &&
                (attr == 'C' || attr == 0)) attr = 'I';
            return entry(1, '2', "IQX", attr);
        }
        if (near(hz, 1575.42)) return entry(0, '1', "DPX", attr);
        if (near(hz, 1176.45)) {
            if (device == k60_ultra && std::abs(hz - 1176.45e6) < 10000 && attr == 'Q') attr = 'P';
            return entry(2, '5', "DPX", attr);
        }
        if (near(hz, 1268.52)) return entry(3, '6', "IQX", attr);
        if (near(hz, 1207.14)) return entry(4, '7', "IQX", attr);
        break;
    case 3:
        if (fdma(hz, 1602e6, 0.5625e6)) return entry(0, '1', "CP", attr);
        if (fdma(hz, 1246e6, 0.4375e6)) return entry(1, '2', "CP", attr);
        break;
    }
    return {};
}

bool locked_time(int system, int state)
{
    constexpr int code_lock = 1, gal_code_lock = 1024 | 2048;
    constexpr int tow = 8 | 16384, glo_tod = 128 | 32768;
    return (state & (code_lock | (system == 6 ? gal_code_lock : 0))) &&
           (state & (system == 3 ? glo_tod : tow));
}

bool usable_phase(int state)
{
    constexpr int valid = 1, reset_or_slip = 2 | 4, resolved = 8, reported = 16;
    return (state & valid) && !(state & reset_or_slip) &&
           (!(state & reported) || (state & resolved));
}

int qzss_svid(int svid)
{
    constexpr int map[] = {196, 197, 200, 201};
    return svid >= 203 && svid <= 206 ? map[svid - 203] : svid;
}

bool known_bds_carrier(double hz)
{
    for (double known : {1.575420032e9, 1.561097984e9, 1.17645005e9, 1.26852e9, 1.20714e9})
        if (std::abs(hz - known) <= 1e6) return true;
    return false;
}

struct Candidate {
    EpochMeasurement observation;
    int64_t relative_rx_ns;
    int attribute;
};

// Java Math.round uses floor and a half-up tie, including for negative values.
int64_t rounded_offset(double value)
{
    const double base = std::floor(value);
    if (base >= static_cast<double>(INT64_MAX)) return INT64_MAX;
    if (base <= static_cast<double>(INT64_MIN)) return INT64_MIN;
    return static_cast<int64_t>(base) + (value - base >= 0.5);
}

}

void align_epoch_measurement(EpochMeasurement &row, double common)
{
    const double delta = common - row.offset_ns;
    if (delta == 0.0) return;
    if (!std::isfinite(delta) || std::abs(delta) > max_offset_ns || !std::isfinite(row.rate_mps)) {
        row.pr_m = invalid;
        row.alignment = 2;
        return;
    }
    const double dt = delta * 1e-9;
    row.pr_m += row.rate_mps * dt;
    if (row.phase_cycles != 0.0)
        row.phase_cycles = std::isfinite(row.doppler_hz) ? row.phase_cycles - row.doppler_hz * dt : 0.0;
    const double sigma = row.rate_sigma_mps > 0 && std::isfinite(row.rate_sigma_mps) ?
        row.rate_sigma_mps : 5.0;
    row.alignment_sigma_m = static_cast<float>(std::hypot(sigma * dt, 50 * dt * dt));
    row.alignment = 1;
}

int recorded_signal_code(int system, double hz, int attr, int device, int &level)
{
    level = 0;
    if (!std::isfinite(hz) || hz <= 0) return 0;
    if (const auto standard = signal(system, hz, attr, 0); standard.code) {
        level = 1;
        return standard.code;
    }
    if (const auto adapted = signal(system, hz, attr, device); adapted.code) {
        level = 2;
        return adapted.code;
    }
    Signal extension;
    if (system == 6) {
        if (near(hz, 1278.75)) extension = entry(3, '6', "BCX", attr);
        else if (near(hz, 1191.795)) extension = entry(3, '8', "IQX", attr);
    } else if (system == 5) {
        if (near(hz, 1207.14)) extension = entry(4, '7', "DPZ", attr);
        else if (near(hz, 1191.795)) extension = entry(3, '8', "DPX", attr);
    } else if (system == 3) {
        if (near(hz, 1600.995)) extension = entry(0, '4', "ABX", attr);
        else if (near(hz, 1248.06)) extension = entry(1, '6', "ABX", attr);
        else if (near(hz, 1202.025)) extension = entry(2, '3', "IQX", attr);
    } else if (system == 7 && near(hz, 1176.45)) {
        extension = entry(2, '5', "A", attr);
    }
    level = extension.code ? 3 : 0;
    return extension.code;
}

bool normalize_raw_epoch(const RawClock &clock, const RawMeasurement *input,
                         EpochHeader &epoch, EpochMeasurement *output)
{
    epoch = {};
    if (clock.version != raw_epoch_version || clock.count < 0 ||
        (clock.count > 0 && (!input || !output))) return false;
    epoch.reference_code = signal(clock.reference_system, clock.reference_hz,
                                  clock.reference_attribute, generic_device).code;
    const bool gps_reference = clock.reference_system == 1 && epoch.reference_code == CODE_L1C &&
        std::abs(clock.reference_hz - 1.57542e9) <= 1e6;
    std::vector<Candidate> candidates;
    std::vector<int64_t> times;
    candidates.reserve(clock.count);
    times.reserve(clock.count);
    for (int i = 0; i < clock.count; ++i) {
        const auto &m = input[i];
        if (!(m.fields & transmitter_present) || !locked_time(m.system, m.state) ||
            (m.system == 3 && (m.svid < 1 || m.svid > 24))) continue;
        const double pr = ionospp_raw_code_range(m.system, clock.time_ns, clock.full_bias_ns,
            clock.bias_ns, m.offset_ns, m.transmitter_ns, clock.leap_seconds);
        if (!std::isfinite(pr) || pr < 1e7 || pr > 6e7) continue;
        const Signal band = signal(m.system, m.carrier_hz, m.attribute, clock.device);
        if (!band.code) {
            if (m.system == 5 && known_bds_carrier(m.carrier_hz)) ++epoch.unsupported_bds;
            continue;
        }
        EpochMeasurement row{};
        row.system = m.system;
        row.svid = m.system == 4 && band.code == CODE_L1E ? qzss_svid(m.svid) : m.svid;
        row.slot = band.slot;
        row.code = band.code;
        row.pr_m = pr;
        row.carrier_hz = m.carrier_hz;
        row.offset_ns = m.offset_ns;
        row.cn0_dbhz = static_cast<float>(m.cn0_dbhz);
        const double wavelength = light_speed / m.carrier_hz;
        if (usable_phase(m.adr_state)) row.phase_cycles = m.adr_m / wavelength;
        row.rate_mps = invalid;
        if (m.fields & rate_present) {
            row.rate_mps = m.rate_mps;
            row.doppler_hz = static_cast<float>(-m.rate_mps / wavelength);
            if (m.rate_sigma_mps > 0 && std::isfinite(m.rate_sigma_mps))
                row.rate_sigma_mps = static_cast<float>(m.rate_sigma_mps);
        }
        row.pr_sigma_state = 1;
        if (m.fields & transmitter_sigma_present) {
            row.pr_sigma_m = m.transmitter_sigma_ns < 0 ? invalid :
                static_cast<float>(m.transmitter_sigma_ns * (light_speed * 1e-9));
            row.pr_sigma_state = std::isfinite(row.pr_sigma_m) ? 2 : 3;
        }
        row.present = (m.fields >> 3) & 15;
        row.full_s = m.full_ns * 1e-9;
        row.full_sigma_s = m.full_sigma_ns * 1e-9;
        row.satellite_s = m.satellite_ns * 1e-9;
        row.satellite_sigma_s = m.satellite_sigma_ns * 1e-9;
        row.isb_s = row.isb_sigma_s = invalid;
        if ((row.present & 1) && std::isfinite(m.full_ns)) {
            row.isb_s = row.full_s;
            row.isb_sigma_s = (row.present & 2) && std::isfinite(m.full_sigma_ns) &&
                m.full_sigma_ns >= 0 ? std::max(row.full_sigma_s, 1e-12) : 20e-9;
            row.isb_valid = gps_reference;
        }
        const int64_t rx = rounded_offset(m.offset_ns - clock.bias_ns);
        times.push_back(rx);
        candidates.push_back({row, rx, m.attribute});
    }
    if (times.empty()) return true;
    std::sort(times.begin(), times.end());
    const auto middle = times.size() / 2;
    double median = times[middle];
    if (times.size() % 2 == 0)
        median = std::floor((static_cast<long double>(times[middle - 1]) + times[middle]) / 2);
    std::vector<double> offsets;
    offsets.reserve(times.size());
    for (const auto &candidate : candidates) {
        if (std::abs(candidate.relative_rx_ns - median) > max_offset_ns) continue;
        const auto &row = candidate.observation;
        output[epoch.count++] = row;
        offsets.push_back(row.offset_ns);
        if (row.system == 5) {
            if (std::abs(row.carrier_hz - 1.561097984e9) <= 1e6 &&
                (candidate.attribute == 'C' || candidate.attribute == 0)) ++epoch.b1i_fallback;
            else if (std::abs(row.carrier_hz - 1.17645005e9) <= 1e6 &&
                     candidate.attribute == 'Q') ++epoch.b2a_fallback;
        }
    }
    if (offsets.empty()) return true;
    std::sort(offsets.begin(), offsets.end());
    epoch.common_offset_ns = offsets[offsets.size() / 2];
    bool any_valid = false;
    for (int i = 0; i < epoch.count; ++i) {
        align_epoch_measurement(output[i], epoch.common_offset_ns);
        any_valid |= std::isfinite(output[i].pr_m);
    }
    if (!any_valid) epoch.count = 0;
    return true;
}

RealtimeSignalSelection select_realtime_signal_indices(const EpochMeasurement *rows, int count,
    double cn0_mask, const uint64_t *quarantine, size_t quarantine_count)
{
    RealtimeSignalSelection result;
    if (count <= 0) return result;
    const auto key = [](const EpochMeasurement &r) {
        return std::tie(r.system, r.svid, r.slot, r.code);
    };
    const auto satellite = [](const EpochMeasurement &r) {
        return (static_cast<uint64_t>(static_cast<uint32_t>(r.system)) << 32) |
               static_cast<uint32_t>(r.svid);
    };
    const auto ordered = [](double value) {
        return std::make_tuple(std::isnan(value), std::isnan(value) ? 0.0 : value,
                               value == 0.0 && !std::signbit(value));
    };
    const auto score = [&](const EpochMeasurement &r) {
        const double sigma = r.pr_sigma_m > 0 && std::isfinite(r.pr_sigma_m)
            ? r.pr_sigma_m : std::numeric_limits<double>::infinity();
        return std::make_tuple(sigma, -r.cn0_dbhz, !r.isb_valid, r.pr_m,
                               ordered(r.phase_cycles), ordered(r.doppler_hz));
    };
    std::unordered_set<uint64_t> input, kept, excluded;
    if (quarantine_count) excluded.insert(quarantine, quarantine + quarantine_count);
    auto &indices = result.indices;
    indices.reserve(count);
    if (cn0_mask < 0) cn0_mask = 0;
    for (int i = 0; i < count; ++i) {
        const auto &row = rows[i];
        const uint64_t sat = satellite(row);
        input.insert(sat);
        if (excluded.count(sat)) ++result.quarantined;
        else if (!std::isfinite(row.pr_m) || row.pr_m < 1e7 || row.pr_m > 6e7) ++result.bad_range;
        else if (!std::isfinite(row.cn0_dbhz) || row.cn0_dbhz <= 0 ||
                 !(row.cn0_dbhz >= cn0_mask)) ++result.low_cn0;
        else indices.push_back(i);
    }
    std::stable_sort(indices.begin(), indices.end(), [&](int i, int j) {
        const auto &a = rows[i];
        const auto &b = rows[j];
        return key(a) == key(b) ? score(a) < score(b) : key(a) < key(b);
    });
    const auto end = std::unique(indices.begin(), indices.end(), [&](int i, int j) {
        return key(rows[i]) == key(rows[j]);
    });
    result.duplicates = indices.end() - end;
    indices.erase(end, indices.end());
    for (int i : indices) {
        const auto &row = rows[i];
        kept.insert(satellite(row));
        if (row.system >= 1 && row.system <= 6) ++result.by_system[row.system];
    }
    result.unique_input = input.size();
    result.unique_selected = kept.size();
    return result;
}

void select_realtime_signals(EpochHeader &epoch, EpochMeasurement *rows, double cn0_mask)
{
    const auto selection = select_realtime_signal_indices(rows, epoch.count, cn0_mask);
    std::vector<EpochMeasurement> selected;
    selected.reserve(selection.indices.size());
    for (int i : selection.indices) selected.push_back(rows[i]);
    std::copy(selected.begin(), selected.end(), rows);
    epoch.count = selected.size();
}
}
