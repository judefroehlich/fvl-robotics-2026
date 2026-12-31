#pragma once
#include "lemlib/api.hpp"
#include "main.h"

extern lemlib::Chassis chassis;
extern pros::MotorGroup lift;
extern pros::Motor rollers;
extern pros::Motor eoat;

const double LIFT_BOTTOM = 10;
const double LIFT_TOP = 2150;
const double EOAT_START = 0;
const double EOAT_END = 90 * 5.1;

void skillsAuton();