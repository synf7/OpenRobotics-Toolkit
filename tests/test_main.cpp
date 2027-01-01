#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

#include "ort/control/pid.hpp"
#include "ort/filters/moving_average.hpp"
#include "ort/motion/differential_drive_odometry.hpp"

namespace {
int failures = 0;

void check(bool condition, const char* message) {
    if (!condition) {
        ++failures;
        std::cerr << "FAIL: " << message << '\n';
    }
}

bool near(double a, double b, double eps = 1e-6) {
    return std::abs(a - b) <= eps;
}

void test_pid_limits_and_invalid_dt() {
    ort::PID pid({2.0, 0.0, 0.0, -1.0, 1.0});
    check(near(pid.update(10.0, 0.0, 0.1), 1.0), "PID clamps upper output");
    check(near(pid.update(0.0, 10.0, 0.1), -1.0), "PID clamps lower output");
    const double previous = pid.last_output();
    check(near(pid.update(100.0, 0.0, 0.0), previous), "PID ignores non-positive dt");
}

void test_moving_average() {
    ort::MovingAverage filter(3);
    check(near(filter.update(3.0), 3.0), "average first sample");
    filter.update(6.0);
    check(near(filter.update(9.0), 6.0), "average full window");
    check(near(filter.update(12.0), 9.0), "average drops oldest sample");
    filter.reset();
    check(near(filter.value(), 0.0), "average reset");
}

void test_odometry_straight_line() {
    ort::DifferentialDriveOdometry odom(0.30);
    const auto pose = odom.update(1.0, 1.0);
    check(near(pose.x_m, 1.0), "straight drive x");
    check(near(pose.y_m, 0.0), "straight drive y");
    check(near(pose.heading_rad, 0.0), "straight drive heading");
}

void test_odometry_rotation() {
    ort::DifferentialDriveOdometry odom(0.40);
    const auto pose = odom.update(-0.10, 0.10);
    check(near(pose.x_m, 0.0), "in-place turn x");
    check(near(pose.y_m, 0.0), "in-place turn y");
    check(near(pose.heading_rad, 0.5), "in-place turn heading");
}

void test_invalid_configurations() {
    bool threw = false;
    try { ort::MovingAverage bad(0); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "moving average rejects zero window");

    threw = false;
    try { ort::DifferentialDriveOdometry bad(0.0); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "odometry rejects zero track width");
}
}  // namespace

int main() {
    test_pid_limits_and_invalid_dt();
    test_moving_average();
    test_odometry_straight_line();
    test_odometry_rotation();
    test_invalid_configurations();

    if (failures != 0) {
        std::cerr << failures << " test(s) failed\n";
        return EXIT_FAILURE;
    }
    std::cout << "All tests passed\n";
    return EXIT_SUCCESS;
}
