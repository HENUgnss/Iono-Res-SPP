#ifndef ROTI_CYCLE_SLIP_REPAIR_H
#define ROTI_CYCLE_SLIP_REPAIR_H

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>
#include <utility>

namespace ionomoni
{

class RotiCycleSlipRepairer
{
public:
    struct Result
    {
        bool valid = false;
        bool break_before = false;
        bool repaired = false;
        double clean_gf_m = 0.0;
        int delta_n1 = 0;
        int delta_n2 = 0;
    };

    explicit RotiCycleSlipRepairer(double sample_interval = 30.0)
        : _sample_interval(sample_interval > 0.0 ? sample_interval : 30.0)
    {
    }

    Result process(double epoch_seconds, double raw_gf_m, double raw_mw_cycles,
                   double lambda1, double lambda2, bool slip_detected)
    {
        Result result;
        if (!finite_inputs(epoch_seconds, raw_gf_m, raw_mw_cycles, lambda1, lambda2))
        {
            clear();
            result.break_before = true;
            return result;
        }

        if (!_has_last_epoch ||
            std::fabs(epoch_seconds - _last_epoch) > 1.5 * _sample_interval)
        {
            start_new_arc(epoch_seconds, raw_gf_m, raw_mw_cycles);
            result.valid = true;
            result.break_before = true;
            result.clean_gf_m = raw_gf_m;
            return result;
        }

        if (slip_detected)
        {
            int dn1 = 0;
            int dn2 = 0;
            if (resolve_slip(epoch_seconds, raw_gf_m, raw_mw_cycles,
                             lambda1, lambda2, dn1, dn2))
            {
                _corr_n1 += dn1;
                _corr_n2 += dn2;
                const double clean_gf = corrected_gf(raw_gf_m, lambda1, lambda2);
                const double clean_mw = corrected_mw(raw_mw_cycles);
                append(epoch_seconds, clean_gf);
                mw_update(clean_mw, false);

                result.valid = true;
                result.repaired = true;
                result.clean_gf_m = clean_gf;
                result.delta_n1 = dn1;
                result.delta_n2 = dn2;
                return result;
            }

            start_new_arc(epoch_seconds, raw_gf_m, raw_mw_cycles);
            result.valid = true;
            result.break_before = true;
            result.clean_gf_m = raw_gf_m;
            return result;
        }

        const double clean_gf = corrected_gf(raw_gf_m, lambda1, lambda2);
        const double clean_mw = corrected_mw(raw_mw_cycles);
        append(epoch_seconds, clean_gf);
        mw_update(clean_mw, false);
        result.valid = true;
        result.clean_gf_m = clean_gf;
        return result;
    }

    void clear()
    {
        _history.clear();
        _has_last_epoch = false;
        _last_epoch = 0.0;
        _mw_count = 0;
        _mw_mean = 0.0;
        _mw_var = 0.0;
        _corr_n1 = 0;
        _corr_n2 = 0;
    }

private:
    double _sample_interval = 30.0;
    bool _has_last_epoch = false;
    double _last_epoch = 0.0;
    int _mw_count = 0;
    double _mw_mean = 0.0;
    double _mw_var = 0.0;
    int _corr_n1 = 0;
    int _corr_n2 = 0;
    std::deque<std::pair<double, double>> _history;

    static bool finite_inputs(double epoch_seconds, double gf_m, double mw_cycles,
                              double lambda1, double lambda2)
    {
        return std::isfinite(epoch_seconds) && std::isfinite(gf_m) &&
            std::isfinite(mw_cycles) && std::isfinite(lambda1) &&
            std::isfinite(lambda2) && lambda1 > 0.0 && lambda2 > 0.0 &&
            std::fabs(lambda1 - lambda2) > 0.0;
    }

    double corrected_gf(double raw_gf_m, double lambda1, double lambda2) const
    {
        return raw_gf_m - lambda1 * static_cast<double>(_corr_n1) +
            lambda2 * static_cast<double>(_corr_n2);
    }

    double corrected_mw(double raw_mw_cycles) const
    {
        return raw_mw_cycles - static_cast<double>(_corr_n1 - _corr_n2);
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

    void append(double epoch_seconds, double clean_gf_m)
    {
        _last_epoch = epoch_seconds;
        _has_last_epoch = true;
        _history.push_back(std::make_pair(epoch_seconds, clean_gf_m));
        while (_history.size() > 40)
            _history.pop_front();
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

            const double divisor = a[col][col];
            for (int k = col; k < 4; ++k)
                a[col][k] /= divisor;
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
                      int& best_n1, int& best_n2) const
    {
        best_n1 = 0;
        best_n2 = 0;
        if (_mw_count < 2)
            return false;

        double predicted = 0.0;
        if (!predict_gf(epoch_seconds, predicted))
            return false;

        const double gf_before = corrected_gf(raw_gf_m, lambda1, lambda2);
        const double mw_residual = corrected_mw(raw_mw_cycles) - _mw_mean;
        const int center_nw = static_cast<int>(std::lround(mw_residual));

        double best_score = (std::numeric_limits<double>::max)();
        double best_fraction = (std::numeric_limits<double>::max)();
        double best_mw_residual = (std::numeric_limits<double>::max)();
        for (int nw = center_nw - 1; nw <= center_nw + 1; ++nw)
        {
            const double n2_float =
                (gf_before - predicted - lambda1 * static_cast<double>(nw)) /
                (lambda1 - lambda2);
            const int n2 = static_cast<int>(std::lround(n2_float));
            const int n1 = n2 + nw;
            if (n1 == 0 && n2 == 0)
                continue;

            const double fraction = std::fabs(n2_float - static_cast<double>(n2));
            const double mw_after = std::fabs(mw_residual - static_cast<double>(nw));
            const double gf_after = std::fabs(
                gf_before - lambda1 * static_cast<double>(n1) +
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

        return best_score < (std::numeric_limits<double>::max)() &&
            best_mw_residual <= 0.30 && best_fraction <= 0.215;
    }
};

} // namespace ionomoni

#endif
