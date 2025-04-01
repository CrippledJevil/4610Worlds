#include "robot-config.h"
#include "pros/abstract_motor.hpp"

pros::Controller controller(pros::E_CONTROLLER_MASTER); // controller
pros::Motor left_motor_front(13, pros::MotorGearset::blue);
pros::Motor left_motor_mid(14, pros::MotorGearset::blue);
pros::Motor left_motor_back(-16, pros::MotorGearset::blue);   
pros::MotorGroup
    left_motors({13, 14, -16},
                pros::MotorGearset::blue); // left motors on ports 1, 2, 3
pros::Motor right_motor_front(-2, pros::MotorGearset::blue);
pros::Motor right_motor_mid(11, pros::MotorGearset::blue);
pros::Motor right_motor_back(-15, pros::MotorGearset::blue);   
                pros::MotorGroup
    right_motors({-2, 11, -15},
                 pros::MotorGearset::blue); // right motors on ports 4, 5, 6
pros::Motor intake(-5, pros::MotorGearset::blue); // intake motor on port 7
pros::Motor ladyBrownMotor(-1, pros::MotorGearset::green); 
pros::Motor ladyBrownMotorTwo(17, pros::MotorGearset::green);     
pros::MotorGroup ladyBrownMotors({-1, 17}, pros::MotorGearset::green);
pros::Rotation ladyBrownRotation(16);
pros::adi::DigitalOut mogo('B', false);
pros::adi::DigitalOut doink('D', false);
pros::adi::DigitalOut pistake('C', true);
pros::adi::DigitalOut doinkRight('G', false);
pros::Optical colorSensor(10);
pros::Distance distanceSensor(7);
pros::Distance mogoSensor(19);
pros::Imu imu(3);