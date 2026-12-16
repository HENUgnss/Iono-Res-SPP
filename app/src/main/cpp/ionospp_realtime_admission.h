#ifndef IONOSPP_REALTIME_ADMISSION_H
#define IONOSPP_REALTIME_ADMISSION_H

#include <cstdint>
#include <array>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace ionospp {

struct RealtimeGpsTime {
    int week;
    double tow;
};

bool realtime_gps_time(int64_t time_ns, int64_t full_bias_ns, double bias_ns,
                       RealtimeGpsTime &time);
bool realtime_navigation_ready(std::string_view summary);
std::vector<int> realtime_model_selection(int primary, const std::vector<int> &requested, bool multi);
const char *realtime_model_preflight(int model, bool rinex, bool cnav, bool ionex,
                                     std::string_view summary);

struct RealtimeOutcome {
    int model;
    bool seed_eligible;
    std::array<double, 3> position;
    std::string excluded;
};

struct RealtimeSeed {
    std::array<double, 3> position;
    bool reset_solver;
};

class RealtimeAdmission {
public:
    enum Offer { start_solve, keep_pending, replace_pending };

    bool first_in_bucket(int64_t time_ns, int64_t full_bias_ns, double bias_ns, int64_t interval_ms);
    int observe_satellites(int count);
    Offer offer();
    bool finish_solve();
    bool busy() const { return solving; }
    RealtimeSeed begin_solve(int clock_segment, const std::array<double, 3> &coarse);
    void record_results(bool strict, int primary, const std::vector<RealtimeOutcome> &outcomes);
    std::vector<uint64_t> quarantined() const;

private:
    int64_t last_bucket = std::numeric_limits<int64_t>::min();
    int consecutive = 0;
    bool solving = false;
    bool pending = false;
    std::optional<int> clock_segment;
    std::optional<std::array<double, 3>> last_seed;
    std::unordered_map<uint64_t, unsigned> scores;
    std::unordered_map<uint64_t, uint64_t> quarantine_until;
    uint64_t completed_epochs = 0;
};

}
#endif
