#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include "ort/control/pid.hpp"
#include "ort/core/counter_extender.hpp"
#include "ort/filters/moving_average.hpp"
#include "ort/filters/static_moving_average.hpp"
#include "ort/motion/differential_drive_odometry.hpp"
#include "ort/motion/differential_drive_encoder_odometry.hpp"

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
void test_static_average() {
    ort::StaticMovingAverage<3> f;
    check(f.capacity() == 3 && f.size() == 0, "static average reports capacity and empty size");
    check(near(f.value(), 0), "static average empty value");
    check(near(f.update(3), 3), "static average first sample");
    f.update(6);
    check(near(f.update(9), 6), "static average startup mean");
    check(near(f.update(12), 9), "static average wraps and drops oldest");
    check(f.size() == 3, "static average size remains bounded");
    f.reset();
    check(f.size() == 0 && near(f.value(), 0), "static average reset");
    ort::StaticMovingAverage<1> single;
    check(near(single.update(4), 4) && near(single.update(7), 7),
          "static average capacity one");
}
void test_counter_extender() {
    ort::CounterExtender<16> counter;
    check(!counter.initialized(), "counter extender starts uninitialized");
    check(counter.update(65530) == 0, "counter extender seeds on first sample");
    check(counter.update(5) == 11, "counter extender handles forward wrap");
    check(counter.update(2) == 8, "counter extender handles reverse motion");
    counter.reset(5, 100);
    check(counter.update(65530) == 89, "counter extender handles reverse wrap with offset");
    ort::CounterExtender<32> wide;
    wide.reset(0xFFFFFFFEu);
    check(wide.update(1u) == 3, "32-bit counter extender handles wrap");
}
void test_odometry() {
    ort::DifferentialDriveOdometry straight(.30);
    auto p = straight.update(1, 1);
    check(near(p.x_m, 1) && near(p.y_m, 0) && near(p.heading_rad, 0), "straight odometry");
    ort::DifferentialDriveOdometry turn(.40);
    p = turn.update(-.10, .10);
    check(near(p.x_m, 0) && near(p.y_m, 0) && near(p.heading_rad, .5), "rotation odometry");
    const auto before = straight.pose();
    straight.update(std::numeric_limits<double>::infinity(), 1.0);
    check(near(straight.pose().x_m, before.x_m), "odometry ignores non-finite wheel delta");
}
void test_encoder_odometry_straight_line() {
    constexpr double pi = 3.14159265358979323846;
    const ort::EncoderGeometry wheel{0.10, 360, false};
    ort::DifferentialDriveEncoderOdometry odom(.30, wheel, wheel);
    odom.reset(0, 0);
    const auto pose = odom.update(360, 360);
    check(near(pose.x_m, pi * .10), "one wheel revolution converts to circumference");
    check(near(pose.y_m, 0) && near(pose.heading_rad, 0), "equal encoder counts drive straight");
}
void test_encoder_reversal_and_seed() {
    const ort::EncoderGeometry normal{0.10, 100, false};
    const ort::EncoderGeometry reversed{0.10, 100, true};
    ort::DifferentialDriveEncoderOdometry odom(.30, normal, reversed);
    auto pose = odom.update(500, 500);
    check(near(pose.x_m, 0), "first encoder update seeds absolute counts");
    pose = odom.update(600, 600);
    check(near(pose.x_m, 0) && pose.heading_rad < 0,
          "reversed encoder direction produces expected turn");
    odom.reset(1000, 1000, {2.0, 3.0, 0.0});
    pose = odom.update(1000, 1000);
    check(near(pose.x_m, 2.0) && near(pose.y_m, 3.0), "encoder reset preserves supplied pose");
}
void test_invalid_config() {
    bool threw = false;
    try { ort::MovingAverage bad(0); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "average rejects zero window");
    threw = false;
    try { ort::DifferentialDriveOdometry bad(0); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "odometry rejects zero track width");
    threw = false;
    try { ort::DifferentialDriveOdometry bad(std::numeric_limits<double>::infinity()); }
    catch (const std::invalid_argument&) { threw = true; }
    check(threw, "odometry rejects non-finite track width");
    threw = false;
    try { ort::DifferentialDriveEncoderOdometry bad(.3, {0.1, 0, false}, {0.1, 100, false}); }
    catch (const std::invalid_argument&) { threw = true; }
    check(threw, "encoder odometry rejects zero ticks per revolution");
    threw = false;
    try { ort::DifferentialDriveEncoderOdometry bad(.3, {0.0, 100, false}, {0.1, 100, false}); }
    catch (const std::invalid_argument&) { threw = true; }
    check(threw, "encoder odometry rejects zero wheel diameter");
}
}
int main() {
    test_pid(); test_average(); test_static_average(); test_counter_extender(); test_odometry();
    test_encoder_odometry_straight_line(); test_encoder_reversal_and_seed();
    test_invalid_config();
    if (failures) { std::cerr << failures << " test(s) failed\n"; return EXIT_FAILURE; }
    std::cout << "All tests passed\n";
    return EXIT_SUCCESS;
}
