#include <iostream>
#include "ort/motion/differential_drive_encoder_odometry.hpp"

int main() {
    // Example geometry only: 100 mm wheels, 360 decoded counts/revolution.
    const ort::EncoderGeometry wheel{0.10, 360, false};
    ort::DifferentialDriveEncoderOdometry odometry(0.30, wheel, wheel);
    odometry.reset(0, 0);

    // Replace these sample values with counts read from your encoder drivers.
    for (int i = 1; i <= 5; ++i) {
        const auto& pose = odometry.update(i * 72, i * 72);
        std::cout << "x=" << pose.x_m << " m, y=" << pose.y_m
                  << " m, heading=" << pose.heading_rad << " rad\n";
    }
}
