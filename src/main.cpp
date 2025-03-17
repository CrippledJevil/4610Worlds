#include "../include/main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "pros/abstract_motor.hpp"
#include "pros/misc.h"
#include "pros/motors.h"
#include "pros/rtos.hpp"
#include "pros/screen.h"
#include "pros/screen.hpp"
#include <cstdint>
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
lemlib::TrackingWheel vertical_tracking_wheel(&parallelSensorOne,
                                              lemlib::Omniwheel::NEW_275,
                                              -2.5 /*SET THIS WHEN KNOWN*/);
lemlib::TrackingWheel vertical_tracking_wheel_two(&parallelSensorTwo,
                                                  lemlib::Omniwheel::NEW_275,
                                                  -2.5 /*SET THIS WHEN KNOWN*/);
lemlib::TrackingWheel horizontal_tracking_wheel(&perpendicularSensor,
                                                lemlib::Omniwheel::NEW_275,
                                                -5.75 /*SET THIS WHEN KNOWN*/);
lemlib::Drivetrain
    drivetrain(&left_motors,               // left motor group
               &right_motors,              // right motor group
               10,                         // SET THIS WHEN KNOWN
               lemlib::Omniwheel::NEW_275, // using new 2.75" omnis
               600,                        // drivetrain rpm is 600
               2                           // horizontal drift is 2 (for now)
    );
lemlib::OdomSensors
    sensors(&vertical_tracking_wheel, // vertical tracking wheel 1, set to null
            &vertical_tracking_wheel_two, // vertical tracking wheel 2
            &horizontal_tracking_wheel,   // horizontal tracking wheel 1
            nullptr, // horizontal tracking wheel 2, set to nullptr as we don't
                     // have a second one
            &imu     // inertial sensor
    );
lemlib::ControllerSettings
    lateral_controller(10,  // proportional gain (kP)
                       0,   // integral gain (kI)
                       3,   // derivative gain (kD)
                       3,   // anti windup
                       1,   // small error range, in inches
                       100, // small error range timeout, in milliseconds
                       3,   // large error range, in inches
                       500, // large error range timeout, in milliseconds
                       20   // maximum acceleration (slew)
    );
lemlib::ControllerSettings
    angular_controller(2,   // proportional gain (kP)
                       0,   // integral gain (kI)
                       10,  // derivative gain (kD)
                       3,   // anti windup
                       1,   // small error range, in degrees
                       100, // small error range timeout, in milliseconds
                       3,   // large error range, in degrees
                       500, // large error range timeout, in milliseconds
                       0    // maximum acceleration (slew)
    );
lemlib::Chassis chassis(drivetrain,         // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors             // odometry sensors
);
/**
 * A callback function for LLEMU's center button.
 *
 * When this callback is fired, it will toggle line 2 of the LCD text between
 * "I was pressed!" and nothing.
 */
void on_center_button() {
  static bool pressed = false;
  pressed = !pressed;
  if (pressed) {
    pros::lcd::set_text(2, "I was pressed!");
  } else {
    pros::lcd::clear_line(2);
  }
}
int current_auton_selection = 4;
bool auto_started = false;
void incrementor() { 
    current_auton_selection++; 
    if (current_auton_selection == 15){
        current_auton_selection = 0;
    }
}
void initialize() {
  pros::lcd::initialize(); 
  chassis.calibrate();     
  colorSensor.set_led_pwm(100);
left_motors.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
right_motors.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
intake.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
ladyBrownMotors.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
}


/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {
    while (true) {
        pros::lcd::print(0, "X: %f", chassis.getPose().x);
        pros::lcd::print(1, "Y: %f", chassis.getPose().y);
        pros::lcd::print(2, "Theta: %f", chassis.getPose().theta);
        switch(current_auton_selection){
          case 0:
          pros::lcd::print(5,  "red ring side 5 ring");
            break;
          case 1:
          pros::lcd::print(5,  "blue ring side 5 ring");
            break;
          case 2:
          pros::lcd::print(5,  "red goal side no mogo rush");
            break;
          case 3:
          pros::lcd::print(5,  "blue goal side no mogo rush");
            break;
          case 4:
          pros::lcd::print(5,  "red ring side 6 ring");
            break;
          case 5:
          pros::lcd::print(5,  "blue ring side 6 ring");
            break;
          case 6:
          pros::lcd::print(5,  "red ring side ring rush");
            break;
          case 7:
          pros::lcd::print(5,  "blue ring side ring rush");
            break;
          case 8:
          pros::lcd::print(5,  "red ring side 4 ring");
            break;
          case 9:
          pros::lcd::print(5,  "blue ring side 4 ring");
            break;
          case 10:
          pros::lcd::print(5,  "red ring side solo AWP");
            break;
          case 11:
          pros::lcd::print(5,  "skills");
            break;
          case 12:
          pros::lcd::print(5,  "turn PID tuning");
            break;
          case 13:
          pros::lcd::print(5,  "drive PID tuning");
            break;
          case 14:
          pros::lcd::print(5,  "auton intake tester");
            break;
        }
        pros::screen::touch_callback(incrementor, pros::E_TOUCH_PRESSED);
        pros::Task::delay(5);
      }
}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {
  while (true) {
    pros::lcd::print(0, "X: %f", chassis.getPose().x);
    pros::lcd::print(1, "Y: %f", chassis.getPose().y);
    pros::lcd::print(2, "Theta: %f", chassis.getPose().theta);
    switch(current_auton_selection){
      case 0:
      pros::lcd::print(5,  "red ring side 5 ring");
        break;
      case 1:
      pros::lcd::print(5,  "blue ring side 5 ring");
        break;
      case 2:
      pros::lcd::print(5,  "red goal side no mogo rush");
        break;
      case 3:
      pros::lcd::print(5,  "blue goal side no mogo rush");
        break;
      case 4:
      pros::lcd::print(5,  "red ring side 6 ring");
        break;
      case 5:
      pros::lcd::print(5,  "blue ring side 6 ring");
        break;
      case 6:
      pros::lcd::print(5,  "red ring side ring rush");
        break;
      case 7:
      pros::lcd::print(5,  "blue ring side ring rush");
        break;
      case 8:
      pros::lcd::print(5,  "red ring side 4 ring");
        break;
      case 9:
      pros::lcd::print(5,  "blue ring side 4 ring");
        break;
      case 10:
      pros::lcd::print(5,  "red ring side solo AWP");
        break;
      case 11:
      pros::lcd::print(5,  "skills");
        break;
      case 12:
      pros::lcd::print(5,  "turn PID tuning");
        break;
      case 13:
      pros::lcd::print(5,  "drive PID tuning");
        break;
      case 14:
      pros::lcd::print(5,  "auton intake tester");
        break;
    }
    pros::screen::touch_callback(incrementor, pros::E_TOUCH_PRESSED);
    pros::Task::delay(5);
  }
}
void autonomous() {}

/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */
bool Team = true;
float intakeSpeed = 0;
int intakingSpeed = 106;
int outtakeSpeed = -127;
bool intakeNotSpinning = false;
bool autonIntakeStopper = false;
int autonIntake = 0;
int ladyState = 0;
void autonIntakeStopperSetter(bool a) { autonIntakeStopper = a; }
void autonSetter(int a) { autonIntake = a; }
void intakeSetter(int a) { intakingSpeed = a; }
void outtakeSetter(int a) { outtakeSpeed = -a; }
void intakeSpinner() {
  while (true) {
    intake.move(intakeSpeed);
    pros::Task::delay(5);
  }
}
void intakePID() {
  double P = 0, I = 0, D = 0, prevError = 0;
  std::uint32_t timeElapsed = 0;
  intake.set_zero_position(intake.get_position());
  const double kP = 0.7724f, kI = 0.06748f, kD = 0.3374f, precision = 0.9925f, target = 30.25f;
  const double I_max = 3 / kI;
  const int timeout = 300;
  while (true) {
    P = target - (-1 * intake.get_position());
    D = P - prevError;
    I += P;
    if (I > I_max)
      I = I_max;
    if (I < -I_max)
      I = -I_max;
    intakeSpeed = P * kP + D * kD + I * kI;
    if (std::fabs(P) < precision || timeElapsed >= timeout) {
      intakeSpeed = -127;
      pros::Task::delay(200);
      return;
    }
    prevError = P;
    pros::Task::delay_until(&timeElapsed, pros::millis() + 5);
  }
}
void intakeIsSpinning() {
  double lastIntakePos;
  while (true) {
    if ((controller.get_digital(DIGITAL_R1) || autonIntake == 1) && !ladyState) {
      if ((round(intake.get_position()) == round(lastIntakePos))) {
        pros::Task::delay(200);
        if ((round(intake.get_position()) == round(lastIntakePos)))
          intakeNotSpinning = true;
      }
    }
    lastIntakePos = intake.get_position();
    pros::Task::delay(5);
  }
}
void intakeCode() {
  intake.set_encoder_units(pros::E_MOTOR_ENCODER_DEGREES);
  pros::Task unJammer(intakeIsSpinning);
  pros::Task spinner(intakeSpinner);
  while (true) {
    pros::Task::delay(5);
    if ((controller.get_digital(DIGITAL_R1) || autonIntake == 1)) {
      if (intakeNotSpinning) {
        intakeSpeed = -12;
        pros::Task::delay(100);
        intakeNotSpinning = false;
        continue;
      }
      if ((Team) ? (colorSensor.get_hue() > 80 &&
                    distanceSensor.get() < 5/*TUNE THIS VALUE 5MM IS NOT ENOUGH*/)
                 : (colorSensor.get_hue() < 30 &&
                    distanceSensor.get() < 5/*THIS TOO*/)) {
        intakePID();
        continue;
      }
      if (distanceSensor.get() < 5/*DONT FORGET THIS ONE*/ && autonIntakeStopper) {
        intakeSpeed = 0;
        while (autonIntakeStopper) pros::Task::delay(5);
        continue;
      }
      intakeSpeed = intakeSpeed;
      continue;
    }
    if (controller.get_digital(DIGITAL_R2) || autonIntake == 2) {
      intakeSpeed = outtakeSpeed;
      continue;
    }
    intakeSpeed = 0;
  }
}
void doinkerCode() {
  bool doinkState = true;
  while (true) {
    if (controller.get_digital(DIGITAL_B)) {
      doinkState = !doinkState;
      doink.set_value(doinkState);
      while (controller.get_digital(DIGITAL_B)) pros::Task::delay(5);
    }
    pros::Task::delay(5);
  }
}
void doinkerRightCode() {
  bool doinkRightState = true;
  while (true) {
    if (controller.get_digital(DIGITAL_LEFT)) {
      doinkRightState = !doinkRightState;
      doink.set_value(doinkRightState);
      while (controller.get_digital(DIGITAL_LEFT)) pros::Task::delay(5);
    }
    pros::Task::delay(5);
  }
}
void mogoCode(){
    while(true){
      if(controller.get_digital(DIGITAL_X)){
        mogo.set_value(true);
      }
      else if(controller.get_digital(DIGITAL_Y)){
        mogo.set_value(false);
        while (mogoSensor.get()<50){ 
          if(controller.get_digital(DIGITAL_X))break;
          pros::Task::delay(5);
        }
      }
      else if(mogoSensor.get()<16)mogo.set_value(true);
      pros::Task::delay(5);
    }
  }
  void colorSortingSwap(){
    while(true){
      if(controller.get_digital(DIGITAL_A)){
        Team = !Team;
        while(controller.get_digital(DIGITAL_A))pros::Task::delay(5);
      }
      pros::Task::delay(5);
    }
  }
void driveCode() {
  float throttle, turn, axis1Value, axis3Value;
  while (true) {
    axis1Value = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    axis3Value = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
    turn = std::fabs(axis1Value) < 1 ? 0 : (axis1Value * 0.65);
    throttle = std::fabs(axis3Value) < 2 ? 0 : (axis3Value);
    left_motors.move((throttle + turn) * 1.27);
    right_motors.move((throttle - turn) * 1.27);
    pros::Task::delay(5);
  }
}
const int ladyStates[4] = {-2, -77, -775, -250};
float ladyBrownPos=0;
void rotationUnwrapper(){
  float deltaLadyBrownPos=0;
  float lastLadyBrownPos=0;
  float ladyBrownSensorPos=0;
  ladyBrownRotation.reset_position();
  while(true){
    ladyBrownSensorPos = ladyBrownRotation.get_position()/100.0f;
    deltaLadyBrownPos = ladyBrownSensorPos-lastLadyBrownPos;
    if(deltaLadyBrownPos>180)deltaLadyBrownPos-=360;
    if(deltaLadyBrownPos<-180)deltaLadyBrownPos+=360;
    ladyBrownPos+=deltaLadyBrownPos;
    lastLadyBrownPos = ladyBrownSensorPos;
    pros::Task::delay(5);
  }
}
void ladyBrownSpinner(){
  float ladyBrownkP = 0.67f;
  float ladyBrownkD = 1.25f;
  float P=0.0f;
  float D = 0.0f;
  float prevError = 0.0f;
  while(true){
    P=(ladyStates[ladyState]-ladyBrownPos);
    D=P-prevError;
    prevError=P;
    ladyBrownMotors.move((P*ladyBrownkP)+(D*ladyBrownkD)*1.27f);
    pros::Task::delay(5);
  }
}
void ladyBrown(){
  pros::Task rotationUnwrapperThread(rotationUnwrapper);
  pros::Task ladyBrownSpinnerThread(ladyBrownSpinner);
  while(true){
    pros::Task::delay(5);
    if(controller.get_digital(DIGITAL_L1)){
      ladyState = (ladyState==3) ? 2 : ladyState+1;
      while(controller.get_digital(DIGITAL_L1))pros::Task::delay(5);
      if(ladyState==2){
        ladyState=1;
      }
      continue;
    }
    if(controller.get_digital(DIGITAL_L2)){
      ladyState = ladyState!=1;
      while(controller.get_digital(DIGITAL_L2))pros::Task::delay(5);
      continue;
    }
    if(controller.get_digital(DIGITAL_DOWN)){
      ladyState = 3;
      while(controller.get_digital(DIGITAL_DOWN))pros::Task::delay(5);
      continue;
    }
    if(controller.get_digital(DIGITAL_UP)){
      ladyState=2;
      while(ladyBrownRotation.get_position()/100.0f<ladyStates[ladyState]-5)pros::Task::delay(5);
      ladyState=1;
      while(controller.get_digital(DIGITAL_UP))pros::Task::delay(5);
      continue;
    }
  }
}
float timeLeftInMatch = 0;
void rumbleController(){
    while(timeLeftInMatch>31) pros::Task::delay(250);
    controller.rumble("--");
    while(timeLeftInMatch>11) pros::Task::delay(250);
    controller.rumble(".");
    while(timeLeftInMatch>10) pros::Task::delay(250);
    controller.rumble(".");
    while(timeLeftInMatch>9) pros::Task::delay(250);
    controller.rumble(".");
    while(timeLeftInMatch>8) pros::Task::delay(250);
    controller.rumble(".");
    while(timeLeftInMatch>7) pros::Task::delay(250);
    controller.rumble(".");
    while(timeLeftInMatch>6) pros::Task::delay(250);
    controller.rumble("-");
    while(timeLeftInMatch>5) pros::Task::delay(250);
    controller.rumble("-");
    while(timeLeftInMatch>4) pros::Task::delay(250);
    controller.rumble("-");
    while(timeLeftInMatch>3) pros::Task::delay(250);
    controller.rumble("-");
    while(timeLeftInMatch>2) pros::Task::delay(250);
    controller.rumble("-");
  }
void matchTimer(){
  std::uint32_t startTime = pros::millis();
    std::uint32_t currentTime = startTime;
  int defaultTime = 105000;
  if(current_auton_selection==11)defaultTime=60000;
  while(true){
    timeLeftInMatch = defaultTime-(currentTime - startTime)/1000.0f;
    pros::Task::delay_until(&currentTime, pros::millis() + 250);
  }
}
void opcontrol() {
  if(!auto_started)pros::Task intakeControl(intakeCode); 
  pros::Task timerThread(matchTimer);
  intakingSpeed = 10;
  outtakeSpeed = -12;
  autonIntake=0;
  autonIntakeStopper=false;
  if (current_auton_selection==4) Team=true;
  pros::Task doinker(doinkerCode); 
  pros::Task drivetrain(driveCode);
  pros::Task lady(ladyBrown);
  pros::Task mogoCodeThread(mogoCode); 
  pros::Task colorSortSwapper(colorSortingSwap); 
  while (true) {
    controller.clear();
    controller.set_text(0, 0, "Temps: " + std::to_string(intake.get_temperature()) + 
                        ", " + std::to_string((left_motors.get_temperature(0)+left_motors.get_temperature(1)+left_motors.get_temperature(2))/3) + 
                        ", " + std::to_string((right_motors.get_temperature(0)+right_motors.get_temperature(1)+right_motors.get_temperature(2))/3));
    controller.set_text(1, 0, "Time: " + std::to_string((int)timeLeftInMatch/60) + ":" + std::to_string((int)fmod(timeLeftInMatch,60)));
    controller.set_text(2, 0, "Battery: " + std::to_string(pros::c::battery_get_capacity()) + "%");
    pros::Task::delay(200);
  }
}