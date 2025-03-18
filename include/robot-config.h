#define _PROS_MAIN_H_
#define PROS_USE_SIMPLE_NAMES

#define PROS_USE_LITERALS

#include "api.h"

extern pros::Controller controller;
extern pros::MotorGroup left_motors;
extern pros::MotorGroup right_motors;
extern pros::MotorGroup ladyBrownMotors;
extern pros::Motor intake;
extern pros::Rotation ladyBrownRotation;
extern pros::adi::DigitalOut mogo;
extern pros::adi::DigitalOut doink;
extern pros::adi::DigitalOut pistake;
extern pros::adi::DigitalOut doinkRight;
extern pros::Optical colorSensor;
extern pros::Distance distanceSensor;
extern pros::Distance mogoSensor;
extern pros::Imu imu;
extern pros::Rotation parallelSensorOne;
extern pros::Rotation parallelSensorTwo;
extern pros::Rotation perpendicularSensor;