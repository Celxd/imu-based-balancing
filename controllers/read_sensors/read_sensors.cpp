#include <iostream>
#include <cmath>
#include <vector>
#include <webots/Robot.hpp>
#include <webots/InertialUnit.hpp>
#include <webots/Motor.hpp>

using namespace webots;

double clampWithMotorLimits(double value, Motor *motor) {
  double min = motor->getMinPosition();
  double max = motor->getMaxPosition();
  if (value < min) return min;
  if (value > max) return max;
  return value;
}

int main() {
  Robot *robot = new Robot();
  int timeStep = (int)robot->getBasicTimeStep();

  int deviceCount = robot->getNumberOfDevices();
  std::vector<Motor*> motorList;

  std::cout << "=== Detected Motors ===" << std::endl;
  for (int i = 0; i < deviceCount; i++) {
    std::string name = robot->getDeviceByIndex(i)->getName();
    Device *dev = robot->getDevice(name);
    Motor *m = dynamic_cast<Motor *>(dev);
    if (m) {
      std::cout << "Motor: " << name << std::endl;
      motorList.push_back(m);
    }
  }
  std::cout << "=======================" << std::endl << std::endl;

  InertialUnit *imu = robot->getInertialUnit("IMU");
  imu->enable(timeStep);

  std::cout << "Calibrating IMU zero offset..." << std::endl;
  double rollOffset = 0.0, pitchOffset = 0.0, yawOffset = 0.0;

  int calibrationSamples = 30;
  for (int i = 0; i < calibrationSamples; i++) {
    robot->step(timeStep);
    const double *imuValues = imu->getRollPitchYaw();
    rollOffset += imuValues[0];
    pitchOffset += imuValues[1];
    yawOffset += imuValues[2];
  }
  rollOffset /= calibrationSamples;
  pitchOffset /= calibrationSamples;
  yawOffset /= calibrationSamples;

  std::cout << "IMU zero offsets set to:" << std::endl;
  std::cout << "  Roll offset  = " << rollOffset << std::endl;
  std::cout << "  Pitch offset = " << pitchOffset << std::endl;
  std::cout << "  Yaw offset   = " << yawOffset << std::endl;
  std::cout << "----------------------------------" << std::endl;

  std::cout << "Monitoring IMU (Relative to Zero)" << std::endl;
  std::cout << "----------------------------------" << std::endl;

  while (robot->step(timeStep) != -1) {
    const double *imuValues = imu->getRollPitchYaw();
    double roll = imuValues[0] - rollOffset;
    double pitch = imuValues[1] - pitchOffset;
    double yaw = imuValues[2] - yawOffset;

    std::cout << std::fixed;
    std::cout.precision(4);
    std::cout << "Roll: " << roll
              << " | Pitch: " << pitch
              << " | Yaw: " << yaw << std::endl;
  }

  Motor *legUpperR = robot->getMotor("LegUpperR");
  Motor *legUpperL = robot->getMotor("LegUpperL");
  Motor *legLowerR = robot->getMotor("LegLowerR");
  Motor *legLowerL = robot->getMotor("LegLowerL");
  Motor *ankleR = robot->getMotor("AnkleR");
  Motor *ankleL = robot->getMotor("AnkleL");
  Motor *footR = robot->getMotor("FootR");
  Motor *footL = robot->getMotor("FootL");

  double kp = 0.38, ki = 0.0006, kd = 0.20;
  double pitch_integral = 0.0, roll_integral = 0.0;
  double last_pitch_error = 0.0, last_roll_error = 0.0;

  double kneeBendR = legLowerR->getTargetPosition();
  double kneeBendL = legLowerL->getTargetPosition();

  while (robot->step(timeStep) != -1) {
    const double *imuValues = imu->getRollPitchYaw();
    double roll = imuValues[0];
    double pitch = imuValues[1];

    double pitch_error = -pitch;
    double roll_error = -roll;

    pitch_integral += pitch_error;
    roll_integral += roll_error;

    double pitch_derivative = pitch_error - last_pitch_error;
    double roll_derivative = roll_error - last_roll_error;

    double pitch_output = kp * pitch_error + ki * pitch_integral + kd * pitch_derivative;
    double roll_output = kp * roll_error + ki * roll_integral + kd * roll_derivative;

    last_pitch_error = pitch_error;
    last_roll_error = roll_error;

    double hipPitch = 0.6 * pitch_output;
    double anklePitch = -0.6 * pitch_output;
    double hipRoll = 0.6 * roll_output;
    double ankleRoll = -0.8 * roll_output;

    // legUpperR->setPosition(clampWithMotorLimits(hipPitch - hipRoll, legUpperR));
    // legUpperL->setPosition(clampWithMotorLimits(hipPitch + hipRoll, legUpperL));

    // legLowerR->setPosition(clampWithMotorLimits(kneeBendR, legLowerR));
    // legLowerL->setPosition(clampWithMotorLimits(kneeBendL, legLowerL));

    // ankleR->setPosition(clampWithMotorLimits(anklePitch - ankleRoll, ankleR));
    // ankleL->setPosition(clampWithMotorLimits(anklePitch + ankleRoll, ankleL));

    // footR->setPosition(clampWithMotorLimits(-roll_output * 0.2, footR));
    // footL->setPosition(clampWithMotorLimits(roll_output * 0.2, footL));

    legUpperR->setPosition(hipPitch - hipRoll);
    legUpperL->setPosition(hipPitch + hipRoll);

    legLowerR->setPosition(kneeBendR);
    legLowerL->setPosition(kneeBendL);

    ankleR->setPosition(anklePitch - ankleRoll);
    ankleL->setPosition(anklePitch + ankleRoll);

    footR->setPosition(-roll_output * 2);
    footL->setPosition(roll_output * 2);
  }

  delete robot;
  return 0;
}
