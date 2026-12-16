// Four cycle-slip detection methods for dual-frequency observations.
// See third_party/roti_cycle_slip/provenance.json. Fixed arrays are replaced by vectors;
// detector equations, confirmation order and singleton-arc semantics are retained.
#include "ionospp_roti_qc.h"
#include "third_party/roti_cycle_slip/roti_preclean.h"
#include "third_party/roti_cycle_slip/roti_cycle_slip_repair.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <iomanip>
#include <map>
#include <ostream>
#include <set>
#include <sstream>
#include <string>
#include <vector>
#include <new>
enum class IonoSppSlipModel { ORI_MW_GF, MW_GF, ADAPTIVE_GF_DI, ADAPTIVE_GF_ROTI };
static constexpr double c=299792458.0, IONO_COEFF=40.3;
struct IonoSppQcObs {
    std::vector<double> C1[1], C2[1], L1[1], L2[1], D1[1], D2[1];
    explicit IonoSppQcObs(int n) {
        C1[0].resize(n+1); C2[0].resize(n+1); L1[0].resize(n+1);
        L2[0].resize(n+1); D1[0].resize(n+1); D2[0].resize(n+1);
    }
};
struct IonoSppSlipOptions {
    IonoSppSlipModel slip_model;
    double f1=1575420000.0, f2=1227600000.0, sample_interval=30.0;
    int di_window=300;
    double ori_mw_sigma_factor=4.0, ori_mw_confirm_threshold=1.0, ori_gf_threshold=0.5;
    const double *elevation_deg=nullptr, *d1=nullptr, *d2=nullptr, *epoch_seconds=nullptr;
    const volatile int *cancel=nullptr;
    roti_qc_point_t *trace=nullptr;
};
namespace {
using RotiPrecleaner = gnut::t_roti_precleaner;
using CycleSlipRepairer = ionomoni::RotiCycleSlipRepairer;

/*
 * Cycle-slip method index (four selectable methods; ranges refer to this file):
 *   ORI_MW_GF        : original MW+GF with next-epoch MW confirmation; shared branch, lines 519-592.
 *   MW_GF            : interval/elevation-adaptive MW+GF branch, lines 498-517.
 *   ADAPTIVE_GF_DI   : Doppler-index adaptive GF branch, lines 539-546.
 *   ADAPTIVE_GF_ROTI : ROTI-adaptive GF plus pre-clean handling, lines 547-591.
 *
 * All four selectable methods are dispatched through detect_cycle_slip_ppp_style().
 * DEF_DETECT_MODEL/SLIPMODEL_UNDEF use the legacy detector as an internal fallback.
 */


double epoch_to_ut_hour(int epoch) {
    return (epoch - 1) * 30.0 / 3600.0;
}

void log_cycle_slip(
    std::ostream* slip_log,
    const std::string& station_name,
    int sat_index,
    int epoch,
    const std::string& reason,
    int arc_start,
    int arc_end,
    double metric1,
    double metric2,
    double metric3,
    double metric4, double epoch_seconds=NAN
) {
    if (!slip_log || epoch <= 0) return;
    (*slip_log)
        << station_name << '\t'
        << 'G' << std::setw(2) << std::setfill('0') << sat_index << std::setfill(' ') << '\t'
        << epoch << '\t'
        << std::fixed << std::setprecision(6) << (std::isfinite(epoch_seconds)?epoch_seconds/3600.0:epoch_to_ut_hour(epoch)) << '\t'
        << reason << '\t'
        << arc_start << '\t'
        << arc_end << '\t'
        << std::setprecision(9)
        << metric1 << '\t'
        << metric2 << '\t'
        << metric3 << '\t'
        << metric4 << '\n';
}

bool is_valid_obs(const IonoSppQcObs& OBS, int sat, int epoch) {
    return epoch >= 1 && epoch < static_cast<int>(OBS.L1[sat].size()) &&
        OBS.C1[sat][epoch] != 0.0 && OBS.C2[sat][epoch] != 0.0 &&
        OBS.L1[sat][epoch] != 0.0 && OBS.L2[sat][epoch] != 0.0;
}

double lambda_wl(const IonoSppSlipOptions& opt) {
    if (opt.f1 <= 0.0 || opt.f2 <= 0.0 || std::fabs(opt.f1 - opt.f2) <= 0.0) {
        return 0.0;
    }
    return c / std::fabs(opt.f1 - opt.f2);
}

double phase_gf_m(const IonoSppQcObs& OBS, int sat, int epoch, const IonoSppSlipOptions& opt) {
    return (c / opt.f1) * OBS.L1[sat][epoch] - (c / opt.f2) * OBS.L2[sat][epoch];
}

double mw_cycles_from_wlamb(const double wlAmb[], int epoch, const IonoSppSlipOptions& opt) {
    double lam = lambda_wl(opt);
    if (lam <= 0.0) return 0.0;
    return -wlAmb[epoch] / lam;
}

double mw_m_from_wlamb(const double wlAmb[], int epoch) {
    return -wlAmb[epoch];
}

double elevation_deg(const IonoSppSlipOptions& opt, int epoch) {
    if (!opt.elevation_deg) return 90.0;
    double ele = opt.elevation_deg[epoch];
    if (!std::isfinite(ele)) return 90.0;
    if (ele < 0.0) return 0.0;
    if (ele > 90.0) return 90.0;
    return ele;
}

double mw_gf_gf_threshold(double interval, double ele_deg) {
    double bGF = 0.35;
    if (interval > 0.0 && interval <= 1.0)
        bGF = 0.05;
    else if (interval <= 20.0)
        bGF = 0.1 / 20.0 * interval + 0.05;
    else if (interval <= 60.0)
        bGF = 0.15;
    else if (interval <= 100.0)
        bGF = 0.25;

    if (ele_deg >= 0.0 && ele_deg <= 15.0)
        return (-1.0 / 15.0 * ele_deg + 2.0) * bGF;
    return bGF;
}

double mw_gf_mw_threshold(double interval, double ele_deg) {
    double bMW = 7.5;
    if (interval > 0.0 && interval <= 1.0)
        bMW = 2.5;
    else if (interval <= 20.0)
        bMW = 2.5 / 20.0 * interval + 2.5;
    else if (interval <= 60.0)
        bMW = 5.0;

    if (ele_deg >= 0.0 && ele_deg <= 20.0)
        return (-0.1 * ele_deg + 3.0) * bMW;
    return bMW;
}

double adaptive_gf_threshold(double di) {
    if (di <= 1.0) return 0.180;
    if (di <= 7.0) return -0.002 * di * di + 0.083 * di + 0.099;
    return 0.582;
}

double roti_gf_threshold(double roti) {
    if (roti <= 0.5) return 0.104;
    if (roti <= 3.0) return -0.018 * roti * roti + 0.260 * roti - 0.021;
    return 0.594;
}

struct RunningMwStats {
    int count = 0;
    double mean = 0.0;
    double var = 0.0;

    void update(double value, bool reset) {
        if (reset || count == 0) {
            count = 1;
            mean = value;
            var = 0.0;
            return;
        }
        int n = count + 1;
        double old_mean = mean;
        double old_var = var;
        double delta = value - old_mean;
        mean = old_mean + delta / static_cast<double>(n);
        var = old_var + (delta * delta - old_var) / static_cast<double>(n);
        count = n;
    }

    bool test(double value, double sigma_factor, double& residual, double& threshold) const {
        residual = 0.0;
        threshold = 0.0;
        if (count < 2) return false;
        residual = value - mean;
        threshold = sigma_factor * std::sqrt((std::max)(0.0, var));
        return threshold > 0.0 && std::fabs(residual) >= threshold;
    }
};

struct PendingMwCandidate {
    bool active = false;
    int epoch = 0;
    double mw_cycles = 0.0;
    double residual = 0.0;
    double threshold = 0.0;
    double threshold_index = 0.0;
    std::string reason;
};

bool doppler_index(const IonoSppQcObs& OBS, int sat, int epoch, const IonoSppSlipOptions& opt,
                   std::deque<std::pair<int, double>>& samples, double& di) {
    di = 0.0;
    if (!opt.d1 || !opt.d2) return false;
    double d1 = opt.d1[epoch];
    double d2 = opt.d2[epoch];
    if (d1 == 0.0 || d2 == 0.0 || !std::isfinite(d1) || !std::isfinite(d2)) return false;

    // Literal Doppler-index policy: missing Doppler skips this epoch without
    // clearing earlier samples. Source arcs are on a uniform selected grid.
    samples.push_back(std::make_pair(epoch, d1 - d2));
    const double sample_interval = opt.sample_interval > 0.0 ? opt.sample_interval : 30.0;
    const int max_span_epochs = (std::max)(1, static_cast<int>(std::ceil((opt.di_window + 1.0) / sample_interval)));
    while (!samples.empty() && (epoch - samples.front().first) > max_span_epochs) {
        samples.pop_front();
    }

    const double span_sec = samples.empty() ? 0.0 : (epoch - samples.front().first) * sample_interval;
    if (samples.size() < 2 || span_sec < opt.di_window - 1.0) return false;

    double mean = 0.0;
    double mean2 = 0.0;
    for (const auto& s : samples) {
        mean += s.second;
        mean2 += s.second * s.second;
    }
    mean /= static_cast<double>(samples.size());
    mean2 /= static_cast<double>(samples.size());
    double variance = (std::max)(0.0, mean2 - mean * mean);

    const double denom = opt.f1 * opt.f1 - opt.f2 * opt.f2;
    if (opt.f1 <= 0.0 || opt.f2 <= 0.0 || std::fabs(denom) <= 0.0) return false;
    di = (opt.f1 * opt.f1 * opt.f2 * opt.f2) / (IONO_COEFF * denom) *
        std::sqrt(variance) * 60.0 / 1.0e16;
    return true;
}

void zero_epoch(IonoSppQcObs& OBS, int sat, int epoch) {
    OBS.C1[sat][epoch] = OBS.C2[sat][epoch] = OBS.L1[sat][epoch] = OBS.L2[sat][epoch] = 0.0;
    OBS.D1[sat][epoch] = OBS.D2[sat][epoch] = 0.0;
}

void rebuild_arcs_from_slips(IonoSppQcObs& OBS, int sat, std::vector<std::array<int, 2>> ARCS[], int arc_min_len,
                             std::vector<double> cs_epoch[], const std::set<int>& slip_epochs,
                             std::ostream* slip_log, const std::string& station_name,const IonoSppSlipOptions& opt) {
    std::vector<std::pair<int, int>> source;
    for (int j = 1; j <= ARCS[sat][0][0]; ++j) {
        source.push_back(std::make_pair(ARCS[sat][j][0], ARCS[sat][j][1]));
    }

    std::vector<std::pair<int, int>> rebuilt;
    for (const auto& arc : source) {
        int seg_start = arc.first;
        for (int slip_epoch : slip_epochs) {
            if (slip_epoch <= arc.first || slip_epoch > arc.second) continue;
            if (seg_start <= slip_epoch - 1) {
                rebuilt.push_back(std::make_pair(seg_start, slip_epoch - 1));
            }
            cs_epoch[sat][slip_epoch] = 1.0;
            seg_start = slip_epoch;
        }
        if (seg_start <= arc.second) {
            rebuilt.push_back(std::make_pair(seg_start, arc.second));
        }
    }

    std::vector<std::pair<int, int>> kept;
    for (const auto& arc : rebuilt) {
        if (arc.second - arc.first <= arc_min_len) {
            log_cycle_slip(slip_log, station_name, sat, arc.first, "short_arc_removed_after_model",
                           arc.first, arc.second, 0.0, 0.0, 0.0, 0.0,opt.epoch_seconds?opt.epoch_seconds[arc.first]:NAN);
            for (int e = arc.first; e <= arc.second; ++e) {
                cs_epoch[sat][e] = 1.0;
                zero_epoch(OBS, sat, e);
            }
        }
        else {
            kept.push_back(arc);
        }
    }

    ARCS[sat][0][0] = static_cast<int>(kept.size());
    for (int j = 1; j < static_cast<int>(ARCS[sat].size()); ++j) {
        ARCS[sat][j][0] = 0;
        ARCS[sat][j][1] = 0;
    }
    for (size_t j = 0; j < kept.size() && j + 1 < ARCS[sat].size(); ++j) {
        ARCS[sat][j + 1][0] = kept[j].first;
        ARCS[sat][j + 1][1] = kept[j].second;
    }
}

void detect_cycle_slip_ppp_style(double wlAmb[], IonoSppQcObs& OBS, int sat,
    std::vector<std::array<int, 2>> ARCS[], int arc_min_len, std::vector<double> cs_epoch[],
    std::ostream* slip_log, const std::string& station_name,
    const IonoSppSlipOptions& opt) {

    std::set<int> slip_epochs;
    const double sample_interval = opt.sample_interval > 0.0 ? opt.sample_interval : 30.0;
    const double lam = lambda_wl(opt);
    if (lam <= 0.0 || opt.f1 <= 0.0 || opt.f2 <= 0.0) return;
    const bool use_ori_thresholds = opt.slip_model == IonoSppSlipModel::ORI_MW_GF;
    const double mw_sigma_factor = use_ori_thresholds && opt.ori_mw_sigma_factor > 0.0
        ? opt.ori_mw_sigma_factor : 4.0;
    const double mw_confirm_threshold = use_ori_thresholds && opt.ori_mw_confirm_threshold > 0.0
        ? opt.ori_mw_confirm_threshold : 1.0;
    const double ori_gf_threshold = use_ori_thresholds && opt.ori_gf_threshold > 0.0
        ? opt.ori_gf_threshold : 0.05;

    for (int j = 1; j <= ARCS[sat][0][0]; ++j) {
        if (opt.cancel && *opt.cancel) return;
        int start = ARCS[sat][j][0];
        int end = ARCS[sat][j][1];
        if (end <= start) continue;

        RunningMwStats mw_stats;
        PendingMwCandidate pending;
        std::deque<std::pair<int, double>> di_samples;
        RotiPrecleaner roti_precleaner;
        roti_precleaner.configure(300.0, 1);

        if (is_valid_obs(OBS, sat, start)) {
            const double start_mw_cycles = mw_cycles_from_wlamb(wlAmb, start, opt);
            mw_stats.update(start_mw_cycles, true);
            if (opt.slip_model == IonoSppSlipModel::ADAPTIVE_GF_ROTI) {
                roti_precleaner.push(opt.epoch_seconds?opt.epoch_seconds[start]:(start - 1) * sample_interval,
                    phase_gf_m(OBS, sat, start, opt), start_mw_cycles,
                    c / opt.f1, c / opt.f2, false);
            }
        }

        for (int e = start + 1; e <= end; ++e) {
            if (opt.cancel && *opt.cancel) return;
            if (!is_valid_obs(OBS, sat, e - 1) || !is_valid_obs(OBS, sat, e)) {
                continue;
            }

            double interval = opt.epoch_seconds?opt.epoch_seconds[e]-opt.epoch_seconds[e-1]:sample_interval;
            double ele = elevation_deg(opt, e);
            double gf1 = phase_gf_m(OBS, sat, e - 1, opt);
            double gf2 = phase_gf_m(OBS, sat, e, opt);
            double dgf = gf2 - gf1;
            double mw_cycles = mw_cycles_from_wlamb(wlAmb, e, opt);
            bool slip_detected_at_e = false;
            bool mw_stats_updated = false;
            bool mw_candidate_created = false;
            double threshold_index = 0.0;
            const double roti_epoch_seconds = opt.epoch_seconds?opt.epoch_seconds[e]:(e - 1) * sample_interval;
            RotiPrecleaner::t_result roti_preclean_result;
            if (opt.slip_model == IonoSppSlipModel::ADAPTIVE_GF_ROTI) {
                roti_preclean_result = roti_precleaner.push(
                    roti_epoch_seconds, gf2, mw_cycles,
                    c / opt.f1, c / opt.f2, false);
            }
            // [MW_GF] MW/GF dual-combination detector; thresholds use interval and elevation.

            if (opt.slip_model == IonoSppSlipModel::MW_GF) {
                double mw_threshold = mw_gf_mw_threshold(interval, ele);
                double gf_threshold = mw_gf_gf_threshold(interval, ele);
                opt.trace[e-1].gf_enabled = 1;
                opt.trace[e-1].gf_threshold = gf_threshold;
                opt.trace[e-1].mw_threshold = mw_threshold;
                double dmw = (mw_m_from_wlamb(wlAmb, e) - mw_m_from_wlamb(wlAmb, e - 1)) / lam;
                if (std::fabs(dmw) > mw_threshold) {
                    slip_epochs.insert(e);
                    slip_detected_at_e = true;
                    log_cycle_slip(slip_log, station_name, sat, e, "mw_gf_mw",
                                   start, end, dmw, mw_threshold, 0.0, ele,roti_epoch_seconds);
                }
                if (std::fabs(dgf) > gf_threshold) {
                    slip_epochs.insert(e);
                    slip_detected_at_e = true;
                    log_cycle_slip(slip_log, station_name, sat, e, "mw_gf_gf",
                                   start, end, dgf, gf_threshold, 0.0, ele,roti_epoch_seconds);
                }
                continue;
            }

            if (pending.active) {
                bool confirm = (e == pending.epoch + 1) &&
                    std::fabs(pending.mw_cycles - mw_cycles) <= mw_confirm_threshold;
                if (confirm) {
                    slip_epochs.insert(pending.epoch);
                    log_cycle_slip(slip_log, station_name, sat, pending.epoch, pending.reason,
                                   start, end, pending.residual, pending.threshold,
                                   pending.threshold_index, std::fabs(pending.mw_cycles - mw_cycles),opt.epoch_seconds?opt.epoch_seconds[pending.epoch]:(pending.epoch-1)*sample_interval);
                    mw_stats.update(pending.mw_cycles, true);
                    mw_stats.update(mw_cycles, false);
                    mw_stats_updated = true;
                }
                pending.active = false;
            }
            // [ORI_MW_GF] Original MW+GF: MW outliers require next-epoch confirmation; GF uses a fixed threshold.

            std::string mw_reason = "ori_mw_gf_mw";
            std::string gf_reason = "ori_mw_gf_gf";
            double gf_threshold = ori_gf_threshold;
            bool use_gf = true;
            // [ADAPTIVE_GF_DI] Doppler-index DI controls the adaptive GF threshold.

            if (opt.slip_model == IonoSppSlipModel::ADAPTIVE_GF_DI) {
                mw_reason = "adaptive_gf_di_mw";
                gf_reason = "adaptive_gf_di_gf";
                use_gf = doppler_index(OBS, sat, e, opt, di_samples, threshold_index);
                if (use_gf) gf_threshold = adaptive_gf_threshold(threshold_index);
            }
            // [ADAPTIVE_GF_ROTI] ROTI controls the adaptive GF threshold and pre-clean state.
            else if (opt.slip_model == IonoSppSlipModel::ADAPTIVE_GF_ROTI) {
                mw_reason = "adaptive_gf_roti_mw";
                gf_reason = "adaptive_gf_roti_gf";
                if (roti_precleaner.roti(roti_epoch_seconds, opt.f1, opt.f2, threshold_index))
                    gf_threshold = roti_gf_threshold(threshold_index);
                else
                    gf_threshold = roti_gf_threshold(0.0);
            }

            opt.trace[e-1].gf_enabled = use_gf;
            opt.trace[e-1].gf_threshold = use_gf ? gf_threshold : NAN;
            opt.trace[e-1].threshold_index = threshold_index;
            if (use_gf && std::fabs(dgf) >= gf_threshold) {
                slip_epochs.insert(e);
                slip_detected_at_e = true;
                pending.active = false;
                log_cycle_slip(slip_log, station_name, sat, e, gf_reason,
                               start, end, dgf, gf_threshold, threshold_index, ele,roti_epoch_seconds);
            }

            double mw_residual = 0.0;
            double mw_threshold = 0.0;
            double diagnostic_residual = 0.0, diagnostic_threshold = 0.0;
            mw_stats.test(mw_cycles, mw_sigma_factor, diagnostic_residual, diagnostic_threshold);
            opt.trace[e-1].mw_threshold = diagnostic_threshold;
            if (!slip_detected_at_e && !mw_stats_updated &&
                mw_stats.test(mw_cycles, mw_sigma_factor, mw_residual, mw_threshold)) {
                pending.active = true;
                pending.epoch = e;
                pending.mw_cycles = mw_cycles;
                pending.residual = mw_residual;
                pending.threshold = mw_threshold;
                pending.threshold_index = threshold_index;
                pending.reason = mw_reason;
                mw_candidate_created = true;
            }

            if (!mw_stats_updated && !mw_candidate_created) {
                mw_stats.update(mw_cycles, slip_detected_at_e);
            }

            if (opt.slip_model == IonoSppSlipModel::ADAPTIVE_GF_ROTI &&
                slip_detected_at_e) {
                const bool preclean_handled_current =
                    (roti_preclean_result.repaired || roti_preclean_result.reset) &&
                    std::isfinite(roti_preclean_result.event_epoch) &&
                    std::fabs(roti_preclean_result.event_epoch - roti_epoch_seconds) < 1.0e-3;
                if (!preclean_handled_current)
                    roti_precleaner.break_at(roti_epoch_seconds, gf2, mw_cycles);
            }
        }
    }

    rebuild_arcs_from_slips(OBS, sat, ARCS, arc_min_len, cs_epoch, slip_epochs,
                            slip_log, station_name,opt);
}

} // namespace

extern "C" int roti_qc_detect_and_repair(roti_qc_point_t *p, int n, int profile,
                                      const volatile int *cancel) {
    if (!p || n<0 || !ionospp_roti_qc_supported(profile)) return 0;
    if (!n) return 1;
    try {
        IonoSppQcObs data(n);
        std::vector<double> wl(n+1), elev(n+1), times(n+1), intervals, slips[1]; slips[0].resize(n+1);
        std::vector<std::array<int,2>> arcs[1]; arcs[0].resize(n+2);
        IonoSppSlipOptions opt;
        for(int i=0;i<n;i++) {
            if(!std::isfinite(p[i].t)||(i&&p[i].t<=p[i-1].t))return 0;
            times[i+1]=p[i].t;
            if(i)intervals.push_back(p[i].t-p[i-1].t);
        }
        if(!intervals.empty()) {
            std::sort(intervals.begin(),intervals.end());opt.sample_interval=intervals[intervals.size()/2];
        }
        opt.epoch_seconds=times.data();
        opt.slip_model=static_cast<IonoSppSlipModel>(profile-ROTI_QC_ORI_MW_GF);
        opt.elevation_deg=elev.data(); opt.d1=data.D1[0].data(); opt.d2=data.D2[0].data();
        opt.cancel=cancel; opt.trace=p;
        const double lam1=c/opt.f1, lam2=c/opt.f2, lamwl=c/(opt.f1-opt.f2);
        int start=0, count=0;
        for (int i=0;i<n;++i) {
            if (cancel && *cancel) return 0;
            const int e=i+1;
            auto &q=p[i];
            q.candidate=q.repaired=q.invalid=q.break_before=q.detect_reason=q.gf_enabled=0;
            q.j1=q.j2=0; q.q=q.residual=q.gf_threshold=q.mw_threshold=q.threshold_index=NAN;
            const bool valid=std::isfinite(q.l1)&&std::isfinite(q.l2)&&
                std::isfinite(q.p1)&&std::isfinite(q.p2)&&q.l1!=0&&q.l2!=0&&q.p1>0&&q.p2>0;
            data.C1[0][e]=valid?q.p1:0; data.C2[0][e]=valid?q.p2:0;
            data.L1[0][e]=valid?q.l1:0; data.L2[0][e]=valid?q.l2:0;
            data.D1[0][e]=q.d1; data.D2[0][e]=q.d2; elev[e]=q.elevation_deg;
            const double mw_m=lamwl*(q.l1-q.l2)-(opt.f1*q.p1+opt.f2*q.p2)/(opt.f1+opt.f2);
            wl[e]=valid?-mw_m:0;
            q.mw=valid?mw_m/lamwl:NAN; q.li=lam2*q.l2-lam1*q.l1;
            // Reference calc_ROTI detects on contiguous nonzero MW arcs.
            // LLI is retained as evidence; the four reference methods do not
            // use it as an extra detector or erase repair history because of it.
            if (wl[e]!=0 && !start) start=e;
            if (start && (wl[e]==0 || e==n)) {
                arcs[0][++count]={start, wl[e]==0?e-1:e}; start=0;
            }
        }
        arcs[0][0][0]=count;
        std::ostringstream log;
        detect_cycle_slip_ppp_style(wl.data(),data,0,arcs,0,slips,&log,"IonoSpp",opt);
        if (cancel && *cancel) return 0;
        std::istringstream lines(log.str()); std::string line;
        while(std::getline(lines,line)) {
            std::istringstream row(line); std::string station,sat,reason; int epoch,as,ae; double t,a,b,d,f;
            if (!(row>>station>>sat>>epoch>>t>>reason>>as>>ae>>a>>b>>d>>f)) continue;
            if (epoch<1 || epoch>n) continue;
            const int bit=reason=="short_arc_removed_after_model"?4:
                reason.size()>=3 && reason.substr(reason.size()-3)=="_mw"?2:1;
            p[epoch-1].detect_reason|=bit;
        }
        CycleSlipRepairer repair(opt.sample_interval);
        int arc=0, j1=0, j2=0;
        for(int i=0;i<n;++i) {
            if (cancel && *cancel) return 0;
            auto &q=p[i];
            const double gf=lam1*q.l1-lam2*q.l2;
            q.candidate=slips[0][i+1]!=0;
            // Missing observations cannot connect phase arcs, even if finite zeros.
            if (data.C1[0][i+1]==0 && q.detect_reason!=4 &&
                (!std::isfinite(q.mw)||!q.l1||!q.l2||q.p1<=0||q.p2<=0)) {
                repair.clear(); q.invalid=1; q.break_before=1; q.arc=++arc;
                q.gf_clean=NAN; continue;
            }
            auto result=repair.process(q.t,gf,q.mw,lam1,lam2,q.candidate!=0);
            q.invalid=!result.valid; q.break_before=result.break_before;
            q.repaired=result.repaired; q.gf_clean=result.valid?result.clean_gf_m:NAN;
            if (result.break_before) {++arc; j1=j2=0;}
            if (result.repaired) {j1+=result.delta_n1; j2+=result.delta_n2;}
            q.j1=j1; q.j2=j2; q.arc=arc;
        }
        return 1;
    } catch (const std::bad_alloc&) { return 0; }
}
