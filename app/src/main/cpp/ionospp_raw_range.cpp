#include "ionospp_raw_range.h"

#include <cmath>
#include <limits>

namespace {
constexpr int64_t week_ns = 604800000000000;
constexpr double day_ns = 86400.0e9;
constexpr double light_speed = 299792458.0;

double positive_mod(double value, double period)
{
    const double remainder = std::fmod(value, period);
    return remainder < 0 ? remainder + period : remainder;
}

double travel_time(double receive, double transmit, double period)
{
    const double delta = receive - transmit;
    if (delta < -period / 2.0) return delta + period;
    if (delta > period / 2.0) return delta - period;
    return delta;
}
}

double ionospp_raw_code_range(int constellation, int64_t time_ns,
    int64_t full_bias_ns, double bias_ns, double offset_ns,
    int64_t transmitter_ns, int leap_seconds)
{
    constexpr auto invalid = std::numeric_limits<double>::quiet_NaN();
    constexpr auto min_clock = std::numeric_limits<int64_t>::min();
    constexpr auto max_clock = std::numeric_limits<int64_t>::max();
    if (full_bias_ns == min_clock || !std::isfinite(bias_ns) || !std::isfinite(offset_ns) ||
        (full_bias_ns > 0 && time_ns < min_clock + full_bias_ns) ||
        (full_bias_ns < 0 && time_ns > max_clock + full_bias_ns)) return invalid;

    // Keep the integer precision until the clock is reduced to a GNSS week.
    int64_t base_ns = (time_ns - full_bias_ns) % week_ns;
    if (base_ns < 0) base_ns += week_ns;
    double receive = positive_mod(static_cast<double>(base_ns) + offset_ns - bias_ns, week_ns);
    const double transmit = static_cast<double>(transmitter_ns);
    if (!std::isfinite(receive)) return invalid;

    switch (constellation) {
        case 1: // GPS
        case 4: // QZSS
        case 6: // Galileo
        case 7: // NavIC L5: a complete satellite time of week.
            break;
        case 5: // BeiDou time is 14 s behind GPS time.
            receive = positive_mod(receive - 14.0e9, week_ns);
            break;
        case 3: { // GLONASS broadcasts UTC(SU) + 3 hours, modulo one day.
            if (leap_seconds < 0 || leap_seconds > 100) return invalid;
            const double tod = positive_mod(receive - leap_seconds * 1.0e9 + 10800.0e9, day_ns);
            const double range = travel_time(tod, positive_mod(transmit, day_ns), day_ns)
                * 1e-9 * light_speed;
            return range > 1.0e6 && range < 1.0e8 ? range : invalid;
        }
        default:
            return invalid;
    }
    if (transmit < 0 || transmit >= week_ns) return invalid;
    const double range = travel_time(receive, transmit, week_ns) * 1e-9 * light_speed;
    return range >= 1.0e7 && range <= 6.0e7 ? range : invalid;
}
