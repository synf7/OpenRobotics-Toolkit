#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include "ort/control/pid.hpp"
#include "ort/filters/moving_average.hpp"
#include "ort/motion/differential_drive_odometry.hpp"

namespace {
int failures = 0;
void check(bool ok, const char* message) {
    if (!ok) { ++failures; std::cerr << "FAIL: " << message << '\n'; }
}
bool near(double a, double b, double eps = 1e-6) { return std::abs(a-b) <= eps; }

void test_pid() {
    ort::PID pid({2.0, 0.0, 0.0, -1.0, 1.0});
    check(near(pid.update(10, 0, .1), 1), "PID clamps high");
    check(near(pid.update(0, 10, .1), -1), "PID clamps low");
    const double previous = pid.last_output();
    check(near(pid.update(100, 0, 0), previous), "PID ignores invalid dt");
    check(near(pid.update(std::numeric_limits<double>::quiet_NaN(), 0, .1), previous),
          "PID ignores non-finite setpoint");
    bool threw = false;
    try { ort::PID bad({1, 0, 0, 2, -2}); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "PID rejects reversed limits");
    threw = false;
    try { ort::PID bad({std::numeric_limits<double>::infinity(), 0, 0, -1, 1}); }
    catch (const std::invalid_argument&) { threw = true; }
    check(threw, "PID rejects non-finite gains");
}
void test_average() {
    ort::MovingAverage f(3);
    check(near(f.update(3), 3), "average first");
    f.update(6); check(near(f.update(9), 6), "average full");
    check(near(f.update(12), 9), "average rolling");
    f.reset(); check(near(f.value(), 0), "average reset");
}
void test_odometry() {
    ort::DifferentialDriveOdometry straight(.30);
    auto p = straight.update(1, 1);
    check(near(p.x_m, 1) && near(p.y_m, 0) && near(p.heading_rad, 0), "straight odometry");
    ort::DifferentialDriveOdometry turn(.40);
    p = turn.update(-.10, .10);
    check(near(p.x_m, 0) && near(p.y_m, 0) && near(p.heading_rad, .5), "rotation odometry");
}
void test_invalid_config() {
    bool threw = false;
    try { ort::MovingAverage bad(0); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "average rejects zero window");
    threw = false;
    try { ort::DifferentialDriveOdometry bad(0); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "odometry rejects zero track width");
}
}
int main() {
    test_pid(); test_average(); test_odometry(); test_invalid_config();
    if (failures) { std::cerr << failures << " test(s) failed\n"; return EXIT_FAILURE; }
    std::cout << "All tests passed\n";
    return EXIT_SUCCESS;
}
