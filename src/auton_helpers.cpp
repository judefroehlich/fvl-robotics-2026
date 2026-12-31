#include "auton_helpers.hpp"
#include <cmath>

using namespace pros;

void drive_chassis_to_goal(int side) {
  chassis.moveToPose(48 * side, 24, 90 * side, 3000,
                     {.lead = 0.8, .maxSpeed = 90});
}
void drive_chassis_back(int side) {
  chassis.moveToPose(0, 0, 0, 3000,
                     {.forwards = false, .lead = 0.6, .maxSpeed = 80});
  chassis.waitUntilDone();

  // push into the wall
  chassis.moveToPoint(0, -10, 1000, {.forwards = false, .maxSpeed = 80});
  chassis.waitUntilDone();

  // squared up on the wall, so fix the odom
  chassis.setPose(chassis.getPose().x, WALL_Y, 0);
}

void move_motor_and_wait(Motor &motor, double target, float vel) {
  motor.move_absolute(target, vel);
  int waited = 0;
  while (std::abs(motor.get_position() - target) > 10 && waited < 10000) {
    pros::delay(10);
    waited += 10;
  }
}

void move_motors_and_wait_s(Motor &motor1, Motor &motor2, float seconds,
                            float vel1, float vel2) {
  int waited = 0;
  while (waited <= seconds) {
    motor1.move(vel1);
    motor2.move(vel2);
    pros::delay(seconds * 1000);
    waited += 10;
  }
  motor1.brake();
  motor2.brake();
}

void move_lift_to_simple(float deg) {
  lift_l.move_absolute(deg, 100);
  lift_r.move_absolute(deg, 100);
  lift_m.move_absolute(deg, 100);
}