#ifndef IONOSPP_POST_STATISTICS_H
#define IONOSPP_POST_STATISTICS_H

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace ionospp::post {

constexpr double radians = 3.14159265358979323846 / 180.0;
using Errors = std::array<double, 5>;
using Reference = std::array<double, 5>;
using ErrorSeries = std::array<std::vector<double>, 5>;

inline Errors position_errors(double x, double y, double z, const Reference &reference)
{
    const double dx = x - reference[0], dy = y - reference[1], dz = z - reference[2];
    const double sin_lat = std::sin(reference[3] * radians);
    const double cos_lat = std::cos(reference[3] * radians);
    const double sin_lon = std::sin(reference[4] * radians);
    const double cos_lon = std::cos(reference[4] * radians);
    const double east = -sin_lon * dx + cos_lon * dy;
    const double north = -sin_lat * cos_lon * dx - sin_lat * sin_lon * dy + cos_lat * dz;
    const double up = cos_lat * cos_lon * dx + cos_lat * sin_lon * dy + sin_lat * dz;
    return {east, north, up, std::hypot(east, north),
            std::sqrt(east * east + north * north + up * up)};
}

// Linear interpolation at rank (n - 1) * p, matching the manuscript tables.
inline double linear_quantile(const std::vector<double> &sorted, double probability)
{
    if (sorted.empty() || !std::isfinite(probability) || probability < 0 || probability > 1)
        return std::numeric_limits<double>::quiet_NaN();
    const double rank = (sorted.size() - 1) * probability;
    const size_t lower = static_cast<size_t>(std::floor(rank));
    const size_t upper = static_cast<size_t>(std::ceil(rank));
    return sorted[lower] + (sorted[upper] - sorted[lower]) * (rank - lower);
}

inline void append_stats(std::vector<double> &output, const std::vector<double> &values)
{
    const size_t count = values.size();
    output.push_back(static_cast<double>(count));
    if (count == 0) {
        output.insert(output.end(), 7, std::numeric_limits<double>::quiet_NaN());
        return;
    }
    double sum = 0.0, squares = 0.0;
    std::vector<double> sorted = values, absolute;
    absolute.reserve(count);
    for (double value : values) {
        sum += value;
        squares += value * value;
        absolute.push_back(std::abs(value));
    }
    const double mean = sum / count;
    double variance = 0.0;
    if (count > 1) {
        for (double value : values) {
            const double delta = value - mean;
            variance += delta * delta;
        }
        variance /= count - 1;
    }
    const auto ordered = [](double a, double b) {
        if (std::isnan(b)) return !std::isnan(a);
        if (a == 0.0 && b == 0.0) return std::signbit(a) && !std::signbit(b);
        return a < b;
    };
    std::sort(sorted.begin(), sorted.end(), ordered);
    std::sort(absolute.begin(), absolute.end(), ordered);
    const size_t half = count / 2;
    const double median = count % 2 ? sorted[half] : 0.5 * (sorted[half - 1] + sorted[half]);
    const auto rank = [&](double p) { return absolute[static_cast<size_t>(std::ceil(p * count)) - 1]; };
    output.insert(output.end(), {mean, std::sqrt(variance), std::sqrt(squares / count),
                                 median, rank(0.68), linear_quantile(absolute, 0.95), absolute.back()});
}

}  // namespace ionospp::post

#endif
