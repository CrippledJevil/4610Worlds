#include "../include/main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "pros/misc.h"
#include "pros/motors.h"
#include "pros/rtos.hpp"
#include "lemlibPIDs.h"
#include <cstdint>

rd::Selector autonSelector({
  {"Red Ring Rush", redRingRush},
  {"Blue Ring Rush", blueRingRush},
  {"Red Mogo Rush", redMogoRush},
  {"Blue Mogo Rush", blueMogoRush},
});

rd::Console console;
int vivJustUseAFuckingCompSwitch = 3;
bool auto_started = false;

bool isMotorInstalled(pros::Motor& motor) {
  return motor.get_temperature() > 0; // Returns true if the motor reports a valid temperature
}

void initialize() {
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
 while(true){
  console.clear();
  console.printf("X: %f\n", chassis.getPose().x);
  console.printf("Y: %f\n", chassis.getPose().y);
  console.printf("Theta: %f\n", chassis.getPose().theta);
  console.printf("Color Sensor: %f\n", colorSensor.get_hue());
  console.printf("Distance Sensor: %d\n", distanceSensor.get());
  pros::Task::delay(1000);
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
  for(int i = 0; i < vivJustUseAFuckingCompSwitch+1; i++){
    autonSelector.next_auton();
  }
  while (true) {
    if(!isMotorInstalled(left_motor_front)){
      controller.print(6, 0, "Left front motor not installed");
      while(!isMotorInstalled(left_motor_front)){
      controller.rumble("-");
      pros::Task::delay(3000);
      }
    }
    if(!isMotorInstalled(left_motor_mid)){
      controller.print(6, 0, "Left middle motor not installed");
      while(!isMotorInstalled(left_motor_mid)){
      controller.rumble("-");
      pros::Task::delay(3000);
      }
    }
    if(!isMotorInstalled(left_motor_back)){
      controller.print(6, 0, "Left back motor not installed");
      while(!isMotorInstalled(left_motor_back)){
      controller.rumble("-");
      pros::Task::delay(3000);
      }
    }
    if(!isMotorInstalled(right_motor_front)){
      controller.print(6, 0, "Right front motor not installed");
      while(!isMotorInstalled(right_motor_front)){
      controller.rumble("-");
      pros::Task::delay(3000);
      }
    }
    if(!isMotorInstalled(right_motor_mid)){
      controller.print(6, 0, "Right middle motor not installed");
      while(!isMotorInstalled(right_motor_mid)){
      controller.rumble("-");
      pros::Task::delay(3000);
      }
    }
    if(!isMotorInstalled(right_motor_back)){
      controller.print(6, 0,"Right back motor not installed");
      while(!isMotorInstalled(right_motor_back)){
      controller.rumble("-");
      pros::Task::delay(3000);
      }
    }
    if(!isMotorInstalled(intake)){
      controller.print(6, 0,"Intake motor not installed");
      while(!isMotorInstalled(intake)){
      controller.rumble("-");
      pros::Task::delay(3000);
      }
    }
    if(!isMotorInstalled(ladyBrownMotor)){
      controller.print(6, 0,"Lady brown motor 1 not installed");
      while(!isMotorInstalled(ladyBrownMotor)){
      controller.rumble("-");
      pros::Task::delay(3000);
      }
    }
    if(!isMotorInstalled(ladyBrownMotorTwo)){
      controller.print(6, 0, "LadyBrownMotorTwo not installed");
      while(!isMotorInstalled(ladyBrownMotorTwo)){
      controller.rumble("-");
      pros::Task::delay(3000);
      }
    }
    console.clear();
    console.printf("X: %f\n", chassis.getPose().x);
    console.printf("Y: %f\n", chassis.getPose().y);
    console.printf("Theta: %f\n", chassis.getPose().theta);
    console.printf("Color Sensor: %f\n", colorSensor.get_hue());
    console.printf("Distance Sensor: %d\n", distanceSensor.get());
    pros::Task::delay(1000);
  }
}
void autonomous() {	
  auto_started = true;
  autonSelector.run_auton();
}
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
int intakeSpeed = 0;
int intakingSpeed = 106;
int outtakeSpeed = -127;
bool intakeNotSpinning = false;
bool autonIntakeStopper = false;
int autonIntake = 0;
int ladyState = 0;
int timeElapsed = 1;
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
  float P = 0, I = 0, D = 0, prevError = 0;
  float intakePos=round(intake.get_position()*10)/10;
  const float kP = 0.375f, kI = 0.4f, kD = 0.05f, precision = 2.0f, target = 100.0f;
  const float I_max = 5 / kI;
  const int timeout = 3000;
  while (true) {
    P = (target+intakePos) - round(intake.get_position()*10)/10;
    D = P - prevError;
    I += P;
    if (I > I_max) I = I_max;
    if (I < -I_max) I = -I_max;
    intakeSpeed = P * kP + D * kD + I * kI;
    if ((std::fabs((target+intakePos) - round(intake.get_position()*10)/10) < precision)||timeElapsed>timeout)break;
    prevError = P;
    timeElapsed+=5;
    pros::Task::delay(5);
  }
  timeElapsed=1;
  intakeSpeed = -127;
  pros::Task::delay(200);
  return;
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
        intakeSpeed = -127;
        pros::Task::delay(100);
        intakeNotSpinning = false;
        continue;
      }
      if ((Team) ? (colorSensor.get_hue() > 70 &&
                    distanceSensor.get() < 10)
                 : (colorSensor.get_hue() < 40 &&
                    distanceSensor.get() < 10)) {
        intakePID();
        continue;
      }
      if (distanceSensor.get() < 5 && autonIntakeStopper) {
        intakeSpeed = 0;
        while (autonIntakeStopper) pros::Task::delay(5);
        continue;
      }
      intakeSpeed = intakingSpeed;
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
        while (mogoSensor.get()<45){ 
          if(controller.get_digital(DIGITAL_X))break;
          pros::Task::delay(5);
        }
      }
      else if(mogoSensor.get()<45)mogo.set_value(true);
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
    left_motors.move((throttle + turn)*1.27f);
    right_motors.move((throttle - turn)*-1.27f);
    pros::Task::delay(5);
  }
}
const int ladyStates[4] = {2, 84, 450, 250};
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
  //TUNE THESE TOO
  const float ladyBrownkP = 0.67f;
  const float ladyBrownkD = 1.25f;
  float P=0.0f;
  float D = 0.0f;
  float prevError = 0.0f;
  float ladySpeed;
  while(true){
    P=(ladyStates[ladyState]-ladyBrownPos);
    D=P-prevError;
    prevError=P;
    ladySpeed=P*ladyBrownkP+D*ladyBrownkD;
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
  if(vivJustUseAFuckingCompSwitch==11)defaultTime=60000;
  while(true){
    timeLeftInMatch = defaultTime-(currentTime - startTime)/1000.0f;
    pros::Task::delay_until(&currentTime, pros::millis() + 250);
  }
}
void opcontrol() {
  if(!auto_started)pros::Task intakeControl(intakeCode); 
  intakingSpeed = 106;
  outtakeSpeed = -127;
  autonIntake=0;
  autonIntakeStopper=false;
  if (vivJustUseAFuckingCompSwitch==4) Team=true;
  // pros::Task doinker(doinkerCode); 
  // pros::Task doinker(doinkerRightCode); 
  // pros::Task drivetrain(driveCode);
  pros::Task lady(ladyBrown);
  pros::Task mogoCodeThread(mogoCode); 
  pros::Task colorSortSwapper(colorSortingSwap); 
  // pros::Distance distanceSensor(9);
  float avgLeftMotorTemp = 0;
  float avgRightMotorTemp = 0;
  while (true) {
    console.clear();
    console.printf("X: %f\n", chassis.getPose().x);
    console.printf("Y: %f\n", chassis.getPose().y);
    console.printf("Theta: %f\n", chassis.getPose().theta);
    console.printf("Intake Speed: %d\n", intakeSpeed);
    console.printf("Color Sensor: %f\n", colorSensor.get_hue());
    console.printf("Distance Sensor: %d\n", distanceSensor.get());
    console.printf("Temps: %.1f, %.1f, %.1f\n", 
                    intake.get_temperature(), 
                    avgLeftMotorTemp,
                    avgRightMotorTemp);
    console.printf("Time: %d:%02d\n", 
                      (int)timeLeftInMatch / 60, 
                      (int)fmod(timeLeftInMatch, 60));
    console.printf("Battery: %d%%\n", pros::c::battery_get_capacity());
    pros::Task::delay(200);
  }
}