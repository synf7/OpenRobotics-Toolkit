#include <iostream>
#include "ort/control/pid.hpp"

int main() {
    ort::PID controller({1.2, 0.1, 0.02, -1.0, 1.0});
    double position = 0.0;
    constexpr double target = 10.0;

    for (int step = 0; step < 20; ++step) {
        const double command = controller.update(target, position, 0.1);
        position += command * 0.5;  // Simple illustrative plant, not a motor model.
        std::cout << "step=" << step
                  << " position=" << position
                  << " command=" << command << '\n';
    }
}
