#include <AccelStepper.h>

// Initialize 4 motors
AccelStepper FL(1, 2, 3); // Front Left (Type, Step, Dir)
AccelStepper BL(1, 4, 5); // Back Left
AccelStepper FR(1, 6, 7); // Front Right
AccelStepper BR(1, 8, 9); // Back Right

void setup() {
  Serial.begin(115200);
  
  // High max speed for performance
  float max_s = 4000.0;
  FL.setMaxSpeed(max_s); BL.setMaxSpeed(max_s);
  FR.setMaxSpeed(max_s); BR.setMaxSpeed(max_s);
}

void loop() {
  if (Serial.available() > 0) {
    // Parse the string "LeftSpeed,RightSpeed\n"
    long leftSpeed = Serial.parseInt();
    long rightSpeed = Serial.parseInt();
    
    // Consume the newline character
    if (Serial.read() == '\n') {
      FL.setSpeed(leftSpeed);
      BL.setSpeed(leftSpeed);
      FR.setSpeed(rightSpeed);
      BR.setSpeed(rightSpeed);
    }
  }

  // runSpeed() provides constant velocity with no blocking
  FL.runSpeed();
  BL.runSpeed();
  FR.runSpeed();
  BR.runSpeed();
}