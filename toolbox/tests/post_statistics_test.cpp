#include "ionospp_post_statistics.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>

static void require(bool condition, const char *message) {
    if (!condition) { std::fprintf(stderr, "%s\n", message); std::exit(1); }
}
int main() {
    using namespace ionospp::post;
    std::vector<double> stats;
    append_stats(stats, {});
    require(stats.size() == 8 && stats[0] == 0 && std::isnan(stats[6]), "empty errors");
    stats.clear(); append_stats(stats, {-3});
    require(stats[6] == 3 && stats[2] == 0, "singleton absolute error");
    stats.clear(); append_stats(stats, {-100, 0});
    require(std::abs(stats[6] - 95) < 1e-12, "P95 must interpolate absolute errors");
    require(stats[4] == -50 && stats[5] == 100, "median and P68 policy remain unchanged");
    require(std::abs(linear_quantile({0, 10, 20, 100}, .95) - 88) < 1e-12,
            "interior percentile interpolation");
    std::puts("post_statistics: passed");
}
