#ifndef ROTI_PRECLEAN_H
#define ROTI_PRECLEAN_H

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>
#include <utility>

namespace gnut
{

    /**
     * Auxiliary phase stream used only to form ROTI for the adaptive-GF
     * detector.  It follows the loose TurboEdit pre-cleaning described by
     * Luo et al. (2022): MW 4-sigma plus a fixed 0.5 m GF threshold.  A
     * repair is accepted only when the Blewitt integer residual tests pass;
     * otherwise a new ROTI arc is started.
     */
    class t_roti_precleaner
    {
    public:
        struct t_result
        {
            bool repaired;
            bool reset;
            double event_epoch;

            t_result()
                : repaired(false), reset(false),
                  event_epoch(std::numeric_limits<double>::quiet_NaN())
            {
            }
        };

        t_roti_precleaner()
            : _window_seconds(300.0), _mw_phase_sign(-1),
              _mw_count(0), _mw_mean(0.0), _mw_var(0.0),
              _corr_n1(0), _corr_n2(0)
        {
        }

        void configure(double window_seconds, int mw_phase_sign)
        {
            _window_seconds = window_seconds > 0.0 ? window_seconds : 300.0;
            _mw_phase_sign = mw_phase_sign >= 0 ? 1 : -1;
        }

        t_result push(double epoch_seconds, double raw_gf_m, double raw_mw_cycles,
                      double lambda1, double lambda2, bool force_break = false)
        {
            t_result result;
            if (!finite_inputs(epoch_seconds, raw_gf_m, raw_mw_cycles, lambda1, lambda2))
            {
                clear();
                result.reset = true;
                result.event_epoch = epoch_seconds;
                return result;
            }

            prune(epoch_seconds);
            if (force_break || has_time_gap(epoch_seconds))
            {
                start_new_arc(epoch_seconds, raw_gf_m, raw_mw_cycles);
                result.reset = true;
                result.event_epoch = epoch_seconds;
                return result;
            }

            if (_mw_count == 0)
            {
                mw_update(raw_mw_cycles, true);
                append(epoch_seconds, raw_gf_m);
                return result;
            }

            if (_pending.active)
            {
                const bool next_epoch = is_next_epoch(_pending.epoch, epoch_seconds);
                const bool confirmed = next_epoch &&
                    std::fabs(_pending.raw_mw_cycles - raw_mw_cycles) <= 1.0;

                if (confirmed)
                {
                    int dn1 = 0;
                    int dn2 = 0;
                    if (resolve_slip(_pending.epoch, _pending.raw_gf_m,
                                     _pending.raw_mw_cycles, lambda1, lambda2,
                                     true, dn1, dn2))
                    {
                        _corr_n1 += dn1;
                        _corr_n2 += dn2;
                        const double repaired_gf = corrected_gf(
                            _pending.raw_gf_m, lambda1, lambda2);
                        const double repaired_mw = corrected_mw(
                            _pending.raw_mw_cycles);
                        append(_pending.epoch, repaired_gf);
                        mw_update(repaired_mw, false);
                        result.repaired = true;
                        result.event_epoch = _pending.epoch;
                    }
                    else
                    {
                        start_new_arc(_pending.epoch, _pending.raw_gf_m,
                                      _pending.raw_mw_cycles);
                        result.reset = true;
                        result.event_epoch = _pending.epoch;
                    }
                }
                // An unconfirmed 4-sigma sample is an isolated outlier and is
                // deliberately excluded from the ROTI stream.
                _pending.active = false;
            }

            double clean_gf = corrected_gf(raw_gf_m, lambda1, lambda2);
            double clean_mw = corrected_mw(raw_mw_cycles);

            if (!_history.empty() && std::fabs(clean_gf - _history.back().second) >= 0.5)
            {
                int dn1 = 0;
                int dn2 = 0;
                if (resolve_slip(epoch_seconds, raw_gf_m, raw_mw_cycles,
                                 lambda1, lambda2, false, dn1, dn2))
                {
                    _corr_n1 += dn1;
                    _corr_n2 += dn2;
                    clean_gf = corrected_gf(raw_gf_m, lambda1, lambda2);
                    clean_mw = corrected_mw(raw_mw_cycles);
                    append(epoch_seconds, clean_gf);
                    mw_update(clean_mw, false);
                    result.repaired = true;
                    result.event_epoch = epoch_seconds;
                    return result;
                }

                start_new_arc(epoch_seconds, raw_gf_m, raw_mw_cycles);
                result.reset = true;
                result.event_epoch = epoch_seconds;
                return result;
            }

            double mw_residual = 0.0;
            double mw_threshold = 0.0;
            if (mw_test(clean_mw, mw_residual, mw_threshold))
            {
                _pending.active = true;
                _pending.epoch = epoch_seconds;
                _pending.raw_gf_m = raw_gf_m;
                _pending.raw_mw_cycles = raw_mw_cycles;
                _pending.mw_residual = mw_residual;
                _pending.mw_threshold = mw_threshold;
                return result;
            }

            append(epoch_seconds, clean_gf);
            mw_update(clean_mw, false);
            return result;
        }

        void break_at(double epoch_seconds, double raw_gf_m, double raw_mw_cycles)
        {
            if (!std::isfinite(epoch_seconds) || !std::isfinite(raw_gf_m) ||
                !std::isfinite(raw_mw_cycles))
            {
                clear();
                return;
            }
            start_new_arc(epoch_seconds, raw_gf_m, raw_mw_cycles);
        }

        bool roti(double epoch_seconds, double f1, double f2, double& value)
        {
            value = 0.0;
            prune(epoch_seconds);
            if (_samples.size() < 3 ||
                std::fabs(epoch_seconds - _samples.front().first) < _window_seconds - 1.0)
                return false;

            const double denom = f1 * f1 - f2 * f2;
            if (f1 <= 0.0 || f2 <= 0.0 || std::fabs(denom) <= 0.0)
                return false;

            double mean = 0.0;
            double mean2 = 0.0;
            std::size_t count = 0;
            for (std::size_t i = 1; i < _samples.size(); ++i)
            {
                const double dt = _samples[i].first - _samples[i - 1].first;
                if (std::fabs(dt) <= 0.0)
                    continue;
                const double rate_m_per_s =
                    (_samples[i].second - _samples[i - 1].second) / dt;
                const double rot = (f1 * f1 * f2 * f2) /
                    (40.3 * denom) * rate_m_per_s * 60.0 / 1.0e16;
                mean += rot;
                mean2 += rot * rot;
                ++count;
            }

            if (count < 2)
                return false;
            mean /= static_cast<double>(count);
            mean2 /= static_cast<double>(count);
            value = std::sqrt((std::max)(0.0, mean2 - mean * mean));
            return true;
        }

        std::size_t sample_count() const { return _samples.size(); }

        void clear()
        {
            _samples.clear();
            _history.clear();
            _pending.active = false;
            _mw_count = 0;
            _mw_mean = 0.0;
            _mw_var = 0.0;
            _corr_n1 = 0;
            _corr_n2 = 0;
        }

    private:
        struct t_pending
        {
            bool active;
            double epoch;
            double raw_gf_m;
            double raw_mw_cycles;
            double mw_residual;
            double mw_threshold;

            t_pending()
                : active(false), epoch(0.0), raw_gf_m(0.0),
                  raw_mw_cycles(0.0), mw_residual(0.0), mw_threshold(0.0)
            {
            }
        };

        double _window_seconds;
        int _mw_phase_sign;
        int _mw_count;
        double _mw_mean;
        double _mw_var;
        int _corr_n1;
        int _corr_n2;
        t_pending _pending;
        std::deque<std::pair<double, double>> _samples;
        std::deque<std::pair<double, double>> _history;

        static bool finite_inputs(double epoch_seconds, double gf_m, double mw_cycles,
                                  double lambda1, double lambda2)
        {
            return std::isfinite(epoch_seconds) && std::isfinite(gf_m) &&
                std::isfinite(mw_cycles) && std::isfinite(lambda1) &&
                std::isfinite(lambda2) && lambda1 > 0.0 && lambda2 > 0.0 &&
                std::fabs(lambda1 - lambda2) > 0.0;
        }

        bool has_time_gap(double epoch_seconds) const
        {
            if (_history.empty())
                return false;
            const double dt = std::fabs(epoch_seconds - _history.back().first);
            return dt > 61.0;
        }

        bool is_next_epoch(double first, double second) const
        {
            const double dt = std::fabs(second - first);
            return dt > 0.0 && dt <= 61.0;
        }

        double corrected_gf(double raw_gf_m, double lambda1, double lambda2) const
        {
            return raw_gf_m - lambda1 * static_cast<double>(_corr_n1) +
                lambda2 * static_cast<double>(_corr_n2);
        }

        double corrected_mw(double raw_mw_cycles) const
        {
            return raw_mw_cycles - _mw_phase_sign *
                static_cast<double>(_corr_n1 - _corr_n2);
        }

        void mw_update(double value, bool reset)
        {
            if (reset || _mw_count == 0)
            {
                _mw_count = 1;
                _mw_mean = value;
                _mw_var = 0.0;
                return;
            }

            const int n = _mw_count + 1;
            const double delta = value - _mw_mean;
            _mw_mean += delta / static_cast<double>(n);
            _mw_var += (delta * delta - _mw_var) / static_cast<double>(n);
            _mw_count = n;
        }

        bool mw_test(double value, double& residual, double& threshold) const
        {
            residual = 0.0;
            threshold = 0.0;
            if (_mw_count < 2)
                return false;
            residual = value - _mw_mean;
            threshold = 4.0 * std::sqrt((std::max)(0.0, _mw_var));
            return threshold > 0.0 && std::fabs(residual) >= threshold;
        }

        void append(double epoch_seconds, double clean_gf_m)
        {
            _samples.push_back(std::make_pair(epoch_seconds, clean_gf_m));
            _history.push_back(std::make_pair(epoch_seconds, clean_gf_m));
            while (_history.size() > 40)
                _history.pop_front();
            prune(epoch_seconds);
        }

        void prune(double epoch_seconds)
        {
            while (!_samples.empty() &&
                   std::fabs(epoch_seconds - _samples.front().first) > _window_seconds + 1.0)
                _samples.pop_front();
        }

        void start_new_arc(double epoch_seconds, double raw_gf_m, double raw_mw_cycles)
        {
            clear();
            mw_update(raw_mw_cycles, true);
            append(epoch_seconds, raw_gf_m);
        }

        static bool solve3(double a[3][4], double x[3])
        {
            for (int col = 0; col < 3; ++col)
            {
                int pivot = col;
                for (int row = col + 1; row < 3; ++row)
                    if (std::fabs(a[row][col]) > std::fabs(a[pivot][col]))
                        pivot = row;
                if (std::fabs(a[pivot][col]) < 1.0e-12)
                    return false;
                if (pivot != col)
                    for (int k = col; k < 4; ++k)
                        std::swap(a[col][k], a[pivot][k]);

                const double div = a[col][col];
                for (int k = col; k < 4; ++k)
                    a[col][k] /= div;
                for (int row = 0; row < 3; ++row)
                {
                    if (row == col)
                        continue;
                    const double factor = a[row][col];
                    for (int k = col; k < 4; ++k)
                        a[row][k] -= factor * a[col][k];
                }
            }
            for (int i = 0; i < 3; ++i)
                x[i] = a[i][3];
            return true;
        }

        bool predict_gf(double epoch_seconds, double& predicted) const
        {
            // Blewitt requires at least 20 clean samples before attempting
            // ionospheric phase connection.
            if (_history.size() < 20)
                return false;

            const std::size_t first = _history.size() > 30 ? _history.size() - 30 : 0;
            const double origin = _history.back().first;
            double sx[5] = {0.0, 0.0, 0.0, 0.0, 0.0};
            double sy[3] = {0.0, 0.0, 0.0};
            int n = 0;
            for (std::size_t i = first; i < _history.size(); ++i)
            {
                const double x = (_history[i].first - origin) / 300.0;
                const double y = _history[i].second;
                double power = 1.0;
                for (int p = 0; p <= 4; ++p)
                {
                    sx[p] += power;
                    power *= x;
                }
                sy[0] += y;
                sy[1] += x * y;
                sy[2] += x * x * y;
                ++n;
            }

            double a[3][4] = {
                {static_cast<double>(n), sx[1], sx[2], sy[0]},
                {sx[1], sx[2], sx[3], sy[1]},
                {sx[2], sx[3], sx[4], sy[2]}
            };
            double coeff[3] = {0.0, 0.0, 0.0};
            if (!solve3(a, coeff))
                return false;
            const double x = (epoch_seconds - origin) / 300.0;
            predicted = coeff[0] + coeff[1] * x + coeff[2] * x * x;
            return std::isfinite(predicted);
        }

        bool resolve_slip(double epoch_seconds, double raw_gf_m,
                          double raw_mw_cycles, double lambda1, double lambda2,
                          bool mw_confirmed, int& best_n1, int& best_n2) const
        {
            best_n1 = 0;
            best_n2 = 0;
            if (_mw_count < 2)
                return false;

            double predicted = 0.0;
            if (!predict_gf(epoch_seconds, predicted))
                return false;

            const double gf_before_repair = corrected_gf(raw_gf_m, lambda1, lambda2);
            const double mw_before_repair = corrected_mw(raw_mw_cycles);
            const double mw_residual = mw_before_repair - _mw_mean;
            const int center_nw = static_cast<int>(std::lround(
                mw_residual / static_cast<double>(_mw_phase_sign)));

            double best_score = (std::numeric_limits<double>::max)();
            double best_fraction = (std::numeric_limits<double>::max)();
            double best_mw_residual = (std::numeric_limits<double>::max)();
            const int radius = mw_confirmed ? 0 : 1;
            for (int nw = center_nw - radius; nw <= center_nw + radius; ++nw)
            {
                const double n2_float =
                    (gf_before_repair - predicted - lambda1 * static_cast<double>(nw)) /
                    (lambda1 - lambda2);
                const int n2 = static_cast<int>(std::lround(n2_float));
                const int n1 = n2 + nw;
                if (n1 == 0 && n2 == 0)
                    continue;

                const double fraction = std::fabs(n2_float - static_cast<double>(n2));
                const double mw_after = std::fabs(
                    mw_residual - _mw_phase_sign * static_cast<double>(nw));
                const double gf_after = std::fabs(
                    gf_before_repair - lambda1 * static_cast<double>(n1) +
                    lambda2 * static_cast<double>(n2) - predicted);
                const double score = mw_after / 0.30 +
                    gf_after / (0.215 * std::fabs(lambda1 - lambda2));
                if (score < best_score)
                {
                    best_score = score;
                    best_fraction = fraction;
                    best_mw_residual = mw_after;
                    best_n1 = n1;
                    best_n2 = n2;
                }
            }

            // Blewitt's phase-connection acceptance limits: 0.30 wide-lane
            // cycle and 0.215 cycle from the nearest ionospheric integer.
            return best_score < (std::numeric_limits<double>::max)() &&
                best_mw_residual <= 0.30 && best_fraction <= 0.215;
        }
    };

} // namespace gnut

#endif
