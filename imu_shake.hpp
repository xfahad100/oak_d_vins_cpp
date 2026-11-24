#pragma once
// How hard the camera's IMU is being shaken, for the once-a-second TRACK line.
//
// Over each window (one second) it keeps, per sensor, the spread of the samples
// around their own mean: sqrt(var_x + var_y + var_z). Gravity and a steady turn
// are a constant offset and do not count; motor vibration does. The largest
// single deviation from the mean is kept too, to show knocks and clipping.
// It is rotation-independent, so the raw sensor axes can be fed in directly.
// Real manoeuvres also raise it, so compare like with like (motors off / on).
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

class ShakeMeter {
    std::vector<double> x_, y_, z_; // one window of samples (a few hundred)

  public:
    void add(double x, double y, double z) {
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || x_.size() >= 4096)
            return;
        x_.push_back(x);
        y_.push_back(y);
        z_.push_back(z);
    }
    size_t samples() const { return x_.size(); }
    struct Result {
        double rms = 0;  // spread around the mean, all three axes combined
        double peak = 0; // largest single deviation from the mean
        uint32_t samples = 0;
    };
    // Result for the window collected so far; starts a new window.
    Result take() {
        Result r;
        r.samples = uint32_t(x_.size());
        if (x_.size() >= 2) {
            double mx = 0, my = 0, mz = 0;
            for (size_t i = 0; i < x_.size(); ++i) {
                mx += x_[i];
                my += y_[i];
                mz += z_[i];
            }
            mx /= double(x_.size());
            my /= double(x_.size());
            mz /= double(x_.size());
            double sum = 0;
            for (size_t i = 0; i < x_.size(); ++i) {
                const double dx = x_[i] - mx, dy = y_[i] - my, dz = z_[i] - mz, d2 = dx * dx + dy * dy + dz * dz;
                sum += d2;
                r.peak = std::max(r.peak, std::sqrt(d2));
            }
            r.rms = std::sqrt(sum / double(x_.size()));
        }
        x_.clear();
        y_.clear();
        z_.clear();
        return r;
    }
};
