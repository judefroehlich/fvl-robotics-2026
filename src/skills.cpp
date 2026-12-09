#include "main.h"
#include "robot.hpp"

void skillsAuton() {
  chassis.setPose(0, 0, 0);
  chassis.tank(15, 15, true);   // forward (left, right speed out of 127)
  pros::delay(1000);            // for 1 second
  chassis.tank(-15, -15, true); // backward
  pros::delay(1000);
  chassis.tank(0, 0, true); // stop
}