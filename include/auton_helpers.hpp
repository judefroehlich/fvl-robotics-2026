#pragma once
#include "lemlib/api.hpp"
#include "main.h"
#include "pros/motors.hpp"

extern lemlib::Chassis chassis; // lives in main.cpp
extern pros::Motor lift_l;
extern pros::Motor lift_r;
extern pros::Motor lift_m;
constexpr double WALL_Y = -2.5; // Y when backed flat against the wall

void drive_chassis_to_goal(int side);
void drive_chassis_back(int side);
void move_motor_and_wait(pros::Motor &motor, double target, float vel);
void move_motors_and_wait_s(pros::Motor &motor1, pros::Motor &motor2,
                            float seconds, float vel1, float vel2);
void move_lift_to_simple(float deg);