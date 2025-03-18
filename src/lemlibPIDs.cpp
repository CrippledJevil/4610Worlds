#include "robot-config.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
lemlib::TrackingWheel vertical_tracking_wheel(&parallelSensorOne, lemlib::Omniwheel::NEW_275, -2.5 /*SET THIS WHEN KNOWN*/);
lemlib::TrackingWheel vertical_tracking_wheel_two(&parallelSensorTwo, lemlib::Omniwheel::NEW_275, -2.5 /*SET THIS WHEN KNOWN*/);
lemlib::TrackingWheel horizontal_tracking_wheel(&perpendicularSensor, lemlib::Omniwheel::NEW_275, -5.75 /*SET THIS WHEN KNOWN*/);
lemlib::Drivetrain drivetrain(&left_motors, &right_motors, 10, /*SET THIS WHEN KNOWN*/ lemlib::Omniwheel::NEW_275, 600, 2 );
lemlib::OdomSensors sensors(&vertical_tracking_wheel, &vertical_tracking_wheel_two, &horizontal_tracking_wheel, nullptr, &imu);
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