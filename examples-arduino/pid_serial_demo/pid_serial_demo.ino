#include <ort/control/pid.hpp>

ort::PID controller({1.0, 0.0, 0.0, -255.0, 255.0});

void setup() {
  Serial.begin(115200);
}

void loop() {
  const double target = 100.0;
  const double measured = analogRead(A0);
  const double output = controller.update(target, measured, 0.02);

  // Demonstration only: output is printed, not connected to a motor.
  Serial.print("measurement=");
  Serial.print(measured);
  Serial.print(", output=");
  Serial.println(output);

  delay(20);
}
