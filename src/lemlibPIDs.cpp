#include "robot-config.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
lemlib::Drivetrain drivetrain(&left_motors, &right_motors, 10.0f+(29.0f/32.0f), lemlib::Omniwheel::NEW_275, 600, 2);
lemlib::OdomSensors sensors(nullptr, nullptr, nullptr, nullptr, &imu);
lemlib::ControllerSettings lateral_controller(
10,  // proportional gain (kP)
0,   // integral gain (kI)
3,   // derivative gain (kD)
3,   // anti windup
1,   // small error range, in inches
100, // small error range timeout, in milliseconds
3,   // large error range, in inches
500, // large error range timeout, in milliseconds
20   // maximum acceleration (slew)
);
lemlib::ControllerSettings angular_controller(
2,   // proportional gain (kP)
0,   // integral gain (kI)
10,  // derivative gain (kD)
3,   // anti windup
1,   // small error range, in degrees
100, // small error range timeout, in milliseconds
3,   // large error range, in degrees
500, // large error range timeout, in milliseconds
0    // maximum acceleration (slew)
);
lemlib::Chassis chassis(drivetrain, lateral_controller, angular_controller, sensors);