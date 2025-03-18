#include "robot-config.h"

pros::Controller controller(pros::E_CONTROLLER_MASTER); // controller
pros::MotorGroup
    left_motors({1, 2, 3},
                pros::MotorGearset::blue); // left motors on ports 1, 2, 3
pros::MotorGroup
    right_motors({4, 5, 6},
                 pros::MotorGearset::blue); // right motors on ports 4, 5, 6
pros::Motor intake(7, pros::MotorGearset::blue); // intake motor on port 7
pros::MotorGroup ladyBrownMotors({-19, 2}, pros::MotorGearset::green);
pros::Rotation ladyBrownRotation(16);
pros::adi::DigitalOut mogo('B', false);
pros::adi::DigitalOut doink('D', false);
pros::adi::DigitalOut pistake('C', true);
pros::adi::DigitalOut doinkRight('G', false);
pros::Optical colorSensor(10);
pros::Distance distanceSensor(3);
pros::Distance mogoSensor(6);
pros::Imu imu(10);
pros::Rotation parallelSensorOne(7);
pros::Rotation parallelSensorTwo(8);
pros::Rotation perpendicularSensor(9);