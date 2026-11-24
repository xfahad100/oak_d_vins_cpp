// The vibration figure in the TRACK line.
#include "../imu_shake.hpp"
#include <cassert>
#include <iostream>
#include <limits>
static bool near(double a, double b, double tol) { return std::abs(a - b) <= tol; }
int main() {
    const double pi = 3.14159265358979323846;
    ShakeMeter m;
    // empty and single-sample windows report nothing
    assert(m.take().rms == 0 && m.take().samples == 0);
    m.add(1, 2, 3);
    auto r = m.take();
    assert(r.rms == 0 && r.peak == 0 && r.samples == 1);
    // a camera at rest: gravity only, however it is tilted -> 0
    for (int i = 0; i < 250; ++i)
        m.add(1.7, -0.4, 9.65);
    r = m.take();
    assert(near(r.rms, 0, 1e-9) && near(r.peak, 0, 1e-9) && r.samples == 250 && m.samples() == 0);
    // vibration of amplitude 3 m/s^2 at 80 Hz on one axis, on top of gravity, sampled at 250 Hz
    for (int i = 0; i < 250; ++i)
        m.add(0.2, 0.1, 9.8 + 3.0 * std::sin(2 * pi * 80.0 * i / 250.0));
    r = m.take();
    assert(near(r.rms, 3.0 / std::sqrt(2.0), 0.02) && near(r.peak, 3.0, 0.05));
    // the same vibration on all three axes: sqrt(3) times larger
    for (int i = 0; i < 250; ++i) {
        const double s = 3.0 * std::sin(2 * pi * 80.0 * i / 250.0);
        m.add(s, s + 5, s + 9.8);
    }
    r = m.take();
    assert(near(r.rms, 3.0 * std::sqrt(1.5), 0.03));
    // rotation-independent: feeding the same signal on another axis gives the same figure
    ShakeMeter a, b;
    for (int i = 0; i < 300; ++i) {
        const double s = 2.0 * std::sin(0.7 * i) + 0.5 * std::cos(2.3 * i);
        a.add(s, 0, 9.8);
        b.add(-9.8, s, 0);
    }
    assert(near(a.take().rms, b.take().rms, 1e-9));
    // a single knock shows in the peak far more than in the rms
    for (int i = 0; i < 250; ++i)
        m.add(0, 0, i == 100 ? 9.8 + 40 : 9.8);
    r = m.take();
    assert(r.peak > 39 && r.rms < 3);
    // a large constant offset does not hide small vibration (no loss of precision)
    for (int i = 0; i < 250; ++i)
        m.add(1000.0 + 0.01 * ((i % 2) ? 1 : -1), 0, 0);
    r = m.take();
    assert(near(r.rms, 0.01, 1e-6));
    // non-finite samples are ignored; the window cannot grow without bound
    m.add(std::numeric_limits<double>::quiet_NaN(), 0, 0);
    m.add(std::numeric_limits<double>::infinity(), 0, 0);
    assert(m.samples() == 0);
    for (int i = 0; i < 10000; ++i)
        m.add(i % 3, 0, 0);
    assert(m.samples() == 4096);
    r = m.take();
    assert(r.samples == 4096 && r.rms > 0.5 && m.samples() == 0);
    std::cout << "PASS: imu shake: rest = 0, known vibration amplitude, three axes, rotation-independent, knock peak, "
                 "offset precision, bad samples, bounded window\n";
}
