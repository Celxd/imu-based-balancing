#include <iostream>
#include <cmath>
#include <vector>
#include <webots/Robot.hpp>
#include <webots/InertialUnit.hpp>
#include <webots/Motor.hpp>

using namespace webots;

double clampWithMotorLimits(double value, Motor *motor)
{
  double min = motor->getMinPosition();
  double max = motor->getMaxPosition();
  if (value < min)
    return min;
  if (value > max)
    return max;
  return value;
}

int main()
{
  Robot *robot = new Robot();
  int timeStep = (int)robot->getBasicTimeStep();

  // === Initialize Motors ===
  Motor *legUpperR = robot->getMotor("LegUpperR");
  Motor *legUpperL = robot->getMotor("LegUpperL");
  Motor *legLowerR = robot->getMotor("LegLowerR");
  Motor *legLowerL = robot->getMotor("LegLowerL");
  Motor *ankleR = robot->getMotor("AnkleR");
  Motor *ankleL = robot->getMotor("AnkleL");
  Motor *footR = robot->getMotor("FootR");
  Motor *footL = robot->getMotor("FootL");
  Motor *pelvR = robot->getMotor("PelvR");
  Motor *pelvL = robot->getMotor("PelvL");
  Motor *pelvYR = robot->getMotor("PelvYR");
  Motor *pelvYL = robot->getMotor("PelvYL");

  double fast = 11;
  legUpperR->setVelocity(fast);
  legUpperL->setVelocity(fast);
  legLowerR->setVelocity(fast);
  legLowerL->setVelocity(fast);
  ankleR->setVelocity(fast);
  ankleL->setVelocity(fast);
  footR->setVelocity(fast);
  footL->setVelocity(fast);
  pelvR->setVelocity(fast);
  pelvL->setVelocity(fast);
  pelvYR->setVelocity(fast);
  pelvYL->setVelocity(fast);

  // === IMU ===
  InertialUnit *imu = robot->getInertialUnit("IMU");
  imu->enable(timeStep);

  // === Automatic IMU Calibration ===
  std::cout << "Calibrating IMU... Stand still." << std::endl;

  double rollSum = 0, pitchSum = 0;
  int sampleCount = 0;

  int calibrationSteps = (int)(2000.0 / timeStep); // ~2 seconds

  for (int i = 0; i < calibrationSteps; i++)
  {
    robot->step(timeStep);
    const double *vals = imu->getRollPitchYaw();
    rollSum += vals[0];
    pitchSum += vals[1];
    sampleCount++;
  }

  double rollTarget = rollSum / sampleCount;
  double pitchTarget = pitchSum / sampleCount;

  std::cout << "Calibration complete!" << std::endl;
  std::cout << "Roll target = " << rollTarget << std::endl;
  std::cout << "Pitch target = " << pitchTarget << std::endl;

  std::cout << "TARGET ORIENTATION SET (Yaw Ignored) -> "
            << "Roll: " << rollTarget
            << " | Pitch: " << pitchTarget << std::endl;

  // === PID Values ===
  double kp = 0.25, ki = 0.0001, kd = 0.05;

  double pitch_integral = 0;
  double roll_integral = 0;
  double last_pitch_error = 0;
  double last_roll_error = 0;

  // === Main Loop ===
  while (robot->step(timeStep) != -1)
  {
    static double pidScale = 0.0;
    if (pidScale < 1.0)
      pidScale += 0.01; // gradually activate PID

    const double *imuVals = imu->getRollPitchYaw();

    double roll = imuVals[0];
    double pitch = imuVals[1];

    // Print IMU values (yaw removed)
    std::cout << "Roll: " << roll
              << " | Pitch: " << pitch << std::endl;

    // === Errors relative to TARGET orientation ===
    double pitch_error = pitch - pitchTarget;
    double roll_error = rollTarget - roll;

    // === PID ===
    pitch_integral += pitch_error;
    roll_integral += roll_error;

    double pitch_der = pitch_error - last_pitch_error;
    double roll_der = roll_error - last_roll_error;

    double pitch_output = kp * pitch_error + ki * pitch_integral + kd * pitch_der;
    double roll_output = kp * roll_error + ki * roll_integral + kd * roll_der;

    last_pitch_error = pitch_error;
    last_roll_error = roll_error;

    // pitch_output *= pidScale;
    // roll_output *= pidScale;

    // === Motor Goals (FIXED SIGN DIRECTIONS) ===
    double hipPitch = -0.3 * pitch_output;  // Robot leans forward when pitch_output > 0
    double anklePitch = 0.2 * pitch_output; // Supporting lean

    double hipRoll = 0.6 * roll_output;
    double ankleRoll = -0.8 * roll_output;

    double kneePitch = 0.4 * pitch_output;

    // === Apply Motors ===
    legUpperR->setPosition(clampWithMotorLimits(hipPitch - hipRoll, legUpperR));
    legUpperL->setPosition(clampWithMotorLimits(hipPitch + hipRoll, legUpperL));

    ankleR->setPosition(clampWithMotorLimits(anklePitch - ankleRoll, ankleR));
    ankleL->setPosition(clampWithMotorLimits(anklePitch + ankleRoll, ankleL));

    footR->setPosition(clampWithMotorLimits(-roll_output * 0.2, footR));
    footL->setPosition(clampWithMotorLimits(roll_output * 0.2, footL));

    legLowerR->setPosition(clampWithMotorLimits(kneePitch, legLowerR));
    legLowerL->setPosition(clampWithMotorLimits(kneePitch, legLowerL));

    // === Pelvis control ===
    double pelvisPitch = -0.15 * pitch_output; // help forward/back lean
    double pelvisRoll = 0.20 * roll_output;    // help side lean

    // Pelvis Pitch
    pelvYR->setPosition(clampWithMotorLimits(pelvisPitch, pelvYR));
    pelvYL->setPosition(clampWithMotorLimits(pelvisPitch, pelvYL));

    // Pelvis Roll
    pelvR->setPosition(clampWithMotorLimits(-pelvisRoll, pelvR));
    pelvL->setPosition(clampWithMotorLimits(pelvisRoll, pelvL));
  }

  delete robot;
  return 0;
}
