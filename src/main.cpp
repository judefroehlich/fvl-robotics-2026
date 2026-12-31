#include "main.h"
#include "auton_helpers.hpp"
#include "lemlib/api.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/rtos.h"
#include "pros/rtos.hpp"
#include "robot.hpp"
#include <cmath>
#include <cstdio>
#include <numeric>
#include <string>

// extern "C" void display_initialize(void);
// auto keep_display = &display_initialize;

using namespace pros;

bool eoat_rotated = false; // eoat down

// Prints to the brain screen like printf, but with a line number first.
// Example: bprint(0, "X: %8.2f", x);
template <typename... Args>
void bprint(int line, const char *fmt, Args... args) {
  screen::print(E_TEXT_MEDIUM, line, fmt, args...);
}

// MotorGroup lift({15, -1}, MotorGears::green, MotorUnits::degrees);

Motor lift_l(2, MotorGears::green, MotorUnits::degrees);
Motor lift_r(-10, MotorGears::green, MotorUnits::degrees);
Motor lift_m(-17, MotorGears::green, MotorUnits::degrees);

Motor rollers(6, MotorGears::green, MotorUnits::degrees);
Motor eoat(7, MotorGears::green, MotorUnits::degrees);
Motor intake(-3, MotorGears::green, MotorUnits::degrees);
// main gears 36 teeth, large is 48, small is 12.

// left motor group
MotorGroup right_motor_group({-9, -8}, MotorGears::blue);
// right motor group
MotorGroup left_motor_group({5, 4}, MotorGears::blue);

MotorGroup right_odom_motors({-9, -8}, MotorGears::blue);
MotorGroup left_odom_motors({4, 5}, MotorGears::blue);

// controller
Controller controller(E_CONTROLLER_MASTER);

struct NamedMotor {
  const char *name;
  AbstractMotor *motor;
};

std::vector<NamedMotor> motors = {
    {"LftL", &lift_l},
    {"LftM", &lift_m},
    {"LftR", &lift_r},
    {"Rlrs", &rollers},
    {"EOAT", &eoat},
    {"INTK", &intake},
    {"R DT", &right_motor_group},
    {"L DT", &left_motor_group},
};
// drivetrain settings
lemlib::Drivetrain
    drivetrain(&left_motor_group,          // left motor group
               &right_motor_group,         // right motor group
               10,                         // 10 inch track width
               lemlib::Omniwheel::NEW_325, // using new 3.25" omnis
               450,                        // drivetrain rpm is 450
               8 // horizontal drift is 8 (for traction wheels)
    );

// imu
Imu imu(15);

// tracking wheels built from the blue drive motors
lemlib::TrackingWheel left_tracking_wheel(&left_odom_motors,
                                          lemlib::Omniwheel::NEW_325, -5, 450);
lemlib::TrackingWheel right_tracking_wheel(&right_odom_motors,
                                           lemlib::Omniwheel::NEW_325, 5, 450);

// odometry settings
lemlib::OdomSensors sensors(&left_tracking_wheel,  // vertical tracking wheel 1
                            &right_tracking_wheel, // vertical tracking wheel 2
                            nullptr, // horizontal tracking wheel 1
                            nullptr, // horizontal tracking wheel 2, set to
                                     // nullptr as we don't have a second one
                            &imu     //&imu // inertial sensor
);

// lateral PID controller
lemlib::ControllerSettings
    lateral_controller(6,   // proportional gain (kP)
                       0,   // integral gain (kI)
                       12,  // derivative gain (kD)
                       3,   // anti windup
                       1,   // small error range, in inches
                       100, // small error range timeout, in milliseconds
                       3,   // large error range, in inches
                       500, // large error range timeout, in milliseconds
                       20   // maximum acceleration (slew)
    );

// angular PID controller
lemlib::ControllerSettings angular_controller(3,   // kP
                                              0,   // kI
                                              28,  // kD
                                              3,   // anti windup
                                              1.5, // small error range
                                              100, // small error timeout
                                              3,   // large error range
                                              500, // large error timeout
                                              0    // slew
);

// input curve for throttle input during driver control
lemlib::ExpoDriveCurve
    throttle_curve(3,    // joystick deadband out of 127
                   10,   // minimum output where drivetrain will move out of 127
                   1.019 // expo curve gain
    );

// input curve for steer input during driver control
lemlib::ExpoDriveCurve
    steer_curve(3,    // joystick deadband out of 127
                10,   // minimum output where drivetrain will move out of 127
                1.019 // expo curve gain
    );

// create the chassis
lemlib::Chassis chassis(drivetrain, lateral_controller, angular_controller,
                        sensors, &throttle_curve, &steer_curve);

// initialize function. Runs on program startup

int loop = 0;

void initialize() {
  bprint(5, "version 3");
  printf("On\n");
  chassis.calibrate(); // calibrate sensors
  controller.rumble(".");
  // print position to brain screen

  // zero everything (lift MUST be all the way down when the program starts)
  lift_l.tare_position();
  lift_r.tare_position();
  lift_m.tare_position();
  // lift.tare_position_all();
  eoat.tare_position();

  // hold down motors!!
  lift_l.set_brake_mode_all(MotorBrake::brake);
  lift_r.set_brake_mode_all(MotorBrake::brake);
  lift_m.set_brake_mode_all(MotorBrake::brake);
  // lift.set_brake_mode_all(MotorBrake::brake);
  rollers.set_brake_mode(MotorBrake::brake);
  eoat.set_brake_mode(MotorBrake::hold);

  Task screen_task([&]() {
    while (true) {
      // print robot location to the brain screen
      bprint(0, "X: %8.2f", chassis.getPose().x);         // x
      bprint(1, "Y: %8.2f", chassis.getPose().y);         // y
      bprint(2, "Theta: %8.2f", chassis.getPose().theta); // heading

      bprint(3, "Lift L: %8.2f", lift_l.get_position());
      bprint(3, "Lift R: %8.2f", lift_r.get_position());
      // bprint(3, "Lift: %8.2f", lift.get_position());

      bprint(4, "EOAT: %8.2f", eoat.get_position());

      bprint(6, "Batt: %3.0f%%", pros::battery::get_capacity());
      bprint(7, "Temp L: %3.0f %3.0f R: %3.0f %3.0f",
             left_motor_group.get_temperature(0),
             left_motor_group.get_temperature(1),
             right_motor_group.get_temperature(0),
             right_motor_group.get_temperature(1));
      bprint(8, "INTK: %d RLR: %d mA", (int)intake.get_current_draw(),
             (int)rollers.get_current_draw());
      // bprint(3, "L: %6.0f R: %6.0f", lift.get_position(0),
      //        lift.get_position(1));
      // bprint(6, "Temp L: %3.0f R: %3.0f", lift.get_temperature(0),
      //        lift.get_temperature(1));

      // delay to save resources
      delay(20);
    }
  });
}

// smooth out the drivetrain by stepping each movement
int slew(int target, int current, int step) {
  if (target > current + step)
    return current + step;
  if (target < current - step)
    return current - step;
  return target;
}

int lift_speed = 0;

bool intaking = false;

void move_lift(double degrees, bool slewing = true) {
  float add = 0;
  if (degrees == 0)
    return;
  if (slewing) {
    lift_speed = slew(degrees, lift_speed, 25);
  } else {
    lift_speed = slew(degrees, lift_speed, 50);
  }
  if (degrees > 0) {
    lift_l.move(fmax(5, lift_speed));
    lift_r.move(fmax(5, lift_speed) - add);
    lift_m.move(fmax(5, lift_speed) - add);
  } else {
    lift_l.move(fmin(-5, lift_speed));
    lift_r.move(fmin(-5, lift_speed) + add);
    lift_m.move(fmin(-5, lift_speed) + add);
  }
}

bool is_slow(Motor &motor, float power, float max_rpm) {
  float expected = std::abs(power) / 127 * max_rpm;
  return std::abs(motor.get_actual_velocity()) < expected * 0.9;
}

bool any_button_pressed() {
  for (int b = E_CONTROLLER_DIGITAL_L1; b <= E_CONTROLLER_DIGITAL_A; b++) {
    if (controller.get_digital((controller_digital_e_t)b)) {
      return true;
    }
  }
  return false;
}

void opcontrol() {
  std::string roller_state = "reg";
  std::string eoat_state = "reg";
  float desire_roller_pos = 0;
  bool matchloading = false;
  int matchload_state = 0;
  // loop forever

  bool lift_rezeroing = false;
  int throttle = 0;
  int turn = 0;
  int turn_out = 0;
  float target_heading = 0;
  bool holding = false;
  int straight_loops = 0;

  bool lift_pressed = false;

  bool outtaking = false;
  bool eoat_down_on_lift_down = false;

  bool orienting = false;

  bool lift_homing = false;

  bool lift_started_on_outtake = false;
  bool lift_auto_raising = false;

  int dt_dir = 1;

  int temp_cooldown = 0;

  bool controller_override = false;

  bool toggling = false;

  int slow_loops = 0;

  bool eoat_max = false;

  while (true) {
    // get left y and right x positions
    int leftY = controller.get_analog(E_CONTROLLER_ANALOG_LEFT_Y) * 0.9;
    int rightX = controller.get_analog(E_CONTROLLER_ANALOG_RIGHT_X) * 1;

    // move

    throttle = slew(leftY * dt_dir, throttle, 30);
    float t = throttle_curve.curve(throttle);
    turn = rightX;
    float c = steer_curve.curve(turn) * 0.7;
    turn_out = slew(c, turn_out, 25);
    if (turn_out == 0 && t == 0) {
      left_motor_group.brake();
      right_motor_group.brake();
      holding = false;
      straight_loops = 0;
    } else {
      if (turn_out == 0 && t != 0) {
        if (!holding && straight_loops >= 8) {
          target_heading = imu.get_rotation();
          holding = true;
        }
        straight_loops += 1;
      } else {
        holding = false;
        straight_loops = 0;
      }
      float left = t + turn_out;
      float right = t - turn_out;
      float turn_error = target_heading - imu.get_rotation();
      turn_error = fmin(1.0 * turn_error, 20);
      turn_error = fmax(turn_error, -20);

      if (holding) {
        left += turn_error;
        right -= turn_error;
      }

      if (fabsf(left) > 127) {
        if (left > 127) {
          left = 127;
        } else {
          left = -127;
        }
      }
      if (fabsf(right) > 127) {
        if (right > 127) {
          right = 127;
        } else {
          right = -127;
        }
      }
      right_motor_group.move(right);
      left_motor_group.move(left);
      // right = right * 600 / 127;
      // left = left * 600 / 127;
      // right_motor_group.move_velocity(right);
      // left_motor_group.move_velocity(left);
    }

    // double lift_pos = lift.get_position();
    double lift_pos = (lift_l.get_position() + lift_r.get_position()) / 2;

    // down arrow, emergency re-zero
    if (controller.get_digital(E_CONTROLLER_DIGITAL_DOWN)) {
      move_lift(-40);
      // lift.move(-37);
      lift_rezeroing = true;
    } else {
      if (lift_rezeroing) {
        // driver just let go at the bottom -> this is the new zero
        // lift.tare_position_all();
        lift_l.tare_position();
        lift_r.tare_position();
        lift_m.tare_position();
        lift_pos = 0;
        lift_rezeroing = false;
      }

      if (controller.get_digital(E_CONTROLLER_DIGITAL_R1) ||
          controller.get_digital(E_CONTROLLER_DIGITAL_R2)) {
        if (!lift_pressed) {
          lift_pressed = true;
          lift_speed = 0;
        }
      } else {
        lift_pressed = false;
      }

      // R1 up
      if (controller.get_digital(E_CONTROLLER_DIGITAL_R1) &&
          lift_pos < LIFT_TOP) {
        if (toggling) {
          rollers.move(0);
          eoat.move_absolute(EOAT_END, 100);
          toggling = false;
        }
        if (lift_pos <= LIFT_BOTTOM + 5 && !eoat_rotated) {
          eoat.move_absolute(EOAT_END, 100);
          pros::Task intake_eoat(

              [&roller_state] {
                roller_state = "intake";
                rollers.move(100);
                pros::delay(1000);
                roller_state = "reg";
              });

          eoat_rotated = true;
        }
        if (intaking) {
          intaking = false;
          roller_state = "reg";
          dt_dir = 1;
          rollers.move(0);
          intake.move(0);
        }

        if (lift_pos > LIFT_BOTTOM + 400) {
          eoat_down_on_lift_down = true;
        }

        // lift.move(125);
        if (lift_pos > LIFT_TOP - 100) {
          // raise lift smoothly
          move_lift(110);
          // lift.move(90);
        } else {
          move_lift(127);
          // lift.move(121);
        }
        // R2 down
      } else if (controller.get_digital(E_CONTROLLER_DIGITAL_R2) &&
                 lift_pos > LIFT_BOTTOM) {
        if (toggling) {
          rollers.move(0);
          eoat.move_absolute(EOAT_END, 100);
          toggling = false;
        }
        if (lift_pos < LIFT_BOTTOM + 250) {
          // drop lift smoothly
          move_lift(-85);
          // lift.move(-42);
        } else {
          move_lift(-127);
          // lift.move(-72);
        }
      } else {
        if (!lift_homing && !lift_auto_raising) {
          lift_l.brake(); // holds position
          lift_r.brake();
          lift_m.brake();
          // lift.brake();
        }
      }
    }

    if ((controller.get_digital(E_CONTROLLER_DIGITAL_R1) &&
         lift_pos >= LIFT_TOP) ||
        (controller.get_digital(E_CONTROLLER_DIGITAL_R2) &&
         lift_pos <= LIFT_BOTTOM)) {
      controller.rumble("-");
      if (controller.get_digital(E_CONTROLLER_DIGITAL_R2) &&
          lift_pos <= LIFT_BOTTOM && eoat_down_on_lift_down) {
        // eoat.move_absolute(EOAT_START, 100);
        // eoat_rotated = false;
      }
    }

    // L1 out, L2 in
    if (controller.get_digital(E_CONTROLLER_DIGITAL_L2)) {
      if (roller_state == "reg") {
        rollers.move(127);
      }
    } else if (controller.get_digital(E_CONTROLLER_DIGITAL_L1)) {
      if (roller_state == "reg") {
        desire_roller_pos = rollers.get_position() - 360 * 2;
        roller_state = "outtake";
      }
    } else {
      if (roller_state == "reg") {
        rollers.brake();
      }
    }
    if (roller_state == "outtake") {
      if (rollers.get_position() < desire_roller_pos) {
        roller_state = "outtake_finish";
        desire_roller_pos = 0;
        pros::Task delay_eoat(
            [&roller_state, &lift_started_on_outtake, lift_pos] {
              if (lift_pos >= LIFT_TOP - 150) {
                roller_state = "outtake_eoat_move";
                rollers.move_absolute(rollers.get_position() - 360, 100);

                bool was_eoat_rot = eoat_rotated;
                eoat.move_absolute(EOAT_END + 200, 100);
                pros::delay(1000);

                if (was_eoat_rot) {
                  eoat.move_absolute(EOAT_END, 100);
                } else {
                  eoat.move_absolute(EOAT_START, 100);
                }
              }
              roller_state = "reg";
              lift_started_on_outtake = false;
            });

      } else {
        if (!lift_started_on_outtake && lift_pos < LIFT_TOP - 150) {
          lift_started_on_outtake = true;
          lift_auto_raising = true;
          pros::Task move_lift_first([&lift_auto_raising] {
            int i = 0;
            pros::delay(200);
            while (i < 35) {
              move_lift(127, false);
              i++;
              pros::delay(10);
            }
            lift_auto_raising = false;
          });
        }
        rollers.move(-40);
      }
    }

    // end effector, X
    if (controller.get_digital_new_press(E_CONTROLLER_DIGITAL_X)) {
      toggling = false;
      eoat_max = false;
      rollers.move(0);
      roller_state = "reg";
      eoat_rotated = !eoat_rotated;
      if (matchloading) {
        matchloading = false;
        matchload_state = 0;
        roller_state = "reg";
        rollers.move(0);
        intake.move(0);
        if (eoat_rotated) {
          eoat.move_absolute(EOAT_END, 100);
        } else {
          eoat.move_absolute(EOAT_START, 100);
        }
      } else {
        if (eoat_rotated) {
          if (intaking) {
            intaking = false;
            roller_state = "reg";
            rollers.move(0);
            intake.move(0);
            dt_dir = 1;
          }

          eoat.move_absolute(EOAT_END, 100);
          pros::Task intake_eoat(

              [&roller_state] {
                roller_state = "intake";
                rollers.move(100);
                pros::delay(1000);
                roller_state = "reg";
              });

        } else {
          eoat.move_absolute(EOAT_START, 100);
        }
      }
      controller.rumble(".");
    }

    // intake
    if (controller.get_digital_new_press(E_CONTROLLER_DIGITAL_Y) &&
        !matchloading) {
      eoat_max = false;
      if (toggling) {
        rollers.move(0);
        toggling = false;
      }
      if (intaking) {
        intaking = false;
        dt_dir = 1;
        roller_state = "reg";
        rollers.move(0);
        intake.move(0);
        controller.rumble(".");
      } else {
        slow_loops = 0;
        if (std::isinf(lift_r.get_position())) {
          intaking = true;
          roller_state = "intake";
          eoat.move_absolute(EOAT_START, 100);
          eoat_rotated = false;
          controller.rumble(".");
        } else if (lift_pos < LIFT_BOTTOM + 5) {
          intaking = true;
          eoat.move_absolute(EOAT_START, 100);
          eoat_rotated = false;
          roller_state = "intake";
          controller.rumble(".");
        } else if (lift_pos < (LIFT_TOP - LIFT_BOTTOM) * 0.8) {
          lift_homing = true;
          lift_l.move_absolute(LIFT_BOTTOM, 127);
          lift_r.move_absolute(LIFT_BOTTOM, 127);
          lift_m.move_absolute(LIFT_BOTTOM, 127);
          eoat.move_absolute(EOAT_START, 100);
          eoat_rotated = false;
          intaking = true;
          roller_state = "intake";
          controller.rumble(".");
        } else {
          controller.rumble("-");
        }
      }

    } else if (controller.get_digital(E_CONTROLLER_DIGITAL_B)) {
      intake.move(120);
      rollers.move(-127);
      outtaking = true;
    } else if (outtaking) {
      outtaking = false;
      intake.move(0);
      rollers.move(-0);
    }
    if (intaking) {
      intake.move(-120);
      rollers.move(127);

      if ((rollers.get_current_draw() > 2500 ||
           intake.get_current_draw() > 1200)) {
        slow_loops++;
      }
      if (slow_loops > 5 && (rollers.get_current_draw() > 2500 ||
                             intake.get_current_draw() > 1200)) {
        intaking = false;
        roller_state = "reg";

        rollers.move(0);
        intake.move(0);
        dt_dir = 1;

        eoat.move_absolute(EOAT_END, 100);
        eoat_rotated = true;
        pros::Task intake_eoat(

            [&roller_state] {
              roller_state = "intake";
              rollers.move(100);
              pros::delay(1000);
              roller_state = "reg";
            });
      }
    }

    if (controller.get_digital_new_press(E_CONTROLLER_DIGITAL_A)) {
      eoat_max = false;
      if (toggling) {
        rollers.move(0);
        eoat.move_absolute(EOAT_END, 100);
        toggling = false;
      }
      if (matchload_state == 0) {
        intaking = false;
        rollers.move(0);
        intake.move(0);
        matchloading = true;
        matchload_state = 1;
        roller_state = "matchload";
        eoat.move_absolute(EOAT_END + 140, 100);
        eoat_rotated = true;
        controller.rumble(".");
      } else if (matchload_state == 1) {
        matchload_state = 2;
        rollers.move(70);
        eoat.move_absolute(EOAT_END - 160, 100);
        pros::Task delay_eoat([&roller_state, &matchloading, &matchload_state] {
          pros::delay(1200);
          rollers.move(20);
          eoat.move_absolute(EOAT_END, 100);
          pros::delay(200);
          rollers.move(0);
          controller.rumble(".");
          roller_state = "reg";
          matchloading = false;
          matchload_state = 0;
          eoat_rotated = true;
        });
      }
    }

    // if (controller.get_digital_new_press(E_CONTROLLER_DIGITAL_A)) {
    //   if (!matchloading) {
    //     matchloading = true;
    //     intaking = false;
    //     roller_state = "matchload";
    //     eoat.move_absolute(EOAT_START, 100);
    //     eoat_rotated = true;
    //     controller.rumble(".");
    //   } else {
    //     matchloading = false;
    //     intake.move(0);
    //     intake_2.move(-0);
    //     rollers.move(0);
    //   }
    // }

    // if (matchloading) {
    //   intake.move(30);
    //   intake_2.move(-127);
    //   rollers.move(127);
    // }

    if (lift_homing) {
      if (lift_pos < LIFT_BOTTOM + 5) {
        lift_homing = false;
      }
    }

    if (controller.get_digital_new_press(E_CONTROLLER_DIGITAL_UP)) {
      controller.rumble("..");
      if (dt_dir == 1) {
        dt_dir = -1;
      } else {
        dt_dir = 1;
      }
    }

    if (controller.get_digital_new_press(E_CONTROLLER_DIGITAL_RIGHT)) {
      eoat_max = false;
      if (toggling) {
        toggling = false;
        eoat.move_absolute(EOAT_END, 100);
      } else {
        toggling = true;
        lift_auto_raising = true;
        eoat.move_absolute(EOAT_END + 150, 100);
        lift_l.move_absolute(125, 100);
        lift_r.move_absolute(125, 100);
        lift_m.move_absolute(125, 100);

        pros::Task delay_auto_raise([&lift_auto_raising] {
          int waited = 0;
          while (std::abs(lift_l.get_position() - 600) > 10 && waited < 3000) {
            pros::delay(10);
            waited += 10;
          }
          lift_auto_raising = false;
        });
      }
      eoat_rotated = true;
    }

    if (toggling) {
      rollers.move(-127);
    }

    if (controller.get_digital_new_press(E_CONTROLLER_DIGITAL_LEFT)) {
      if (!eoat_max) {
        eoat_max = true;
        eoat_rotated = false;
        pros::Task intake_eoat([&roller_state] {
          roller_state = "intake";
          rollers.move(100);
          pros::delay(300);
          roller_state = "reg";
        });
        eoat.move_absolute(EOAT_END + 250, 127);
      } else {
        eoat_max = false;
        eoat_rotated = true;
        pros::Task intake_eoat([&roller_state] {
          roller_state = "intake";
          rollers.move(100);
          pros::delay(300);
          roller_state = "reg";
        });
        eoat.move_absolute(EOAT_END, 127);
      }
    }

    if (left_motor_group.get_temperature(0) > 53 ||
        left_motor_group.get_temperature(1) > 53 ||
        right_motor_group.get_temperature(0) > 53 ||
        right_motor_group.get_temperature(1) > 53) {
      if (temp_cooldown > 1000) {
        controller.rumble("-");
        temp_cooldown = 0;
      } else {
        temp_cooldown += 25;
      }
    }
    if (left_motor_group.get_temperature(0) > 49 ||
        left_motor_group.get_temperature(1) > 49 ||
        right_motor_group.get_temperature(0) > 49 ||
        right_motor_group.get_temperature(1) > 49) {
      controller_override = true;
      controller.print(1, 0, "T:%.0f %.0f %.0f %.0f",
                       left_motor_group.get_temperature(0),
                       left_motor_group.get_temperature(1),
                       right_motor_group.get_temperature(0),
                       right_motor_group.get_temperature(1));
    } else {
      controller_override = false;
    }

    if (!controller_override && loop % 10 == 0) {
      double max_temp = 0.0;
      std::string name = "";
      for (auto &motor : motors) {
        auto temps = motor.motor->get_temperature_all();
        double avg_temp =
            std::reduce(temps.begin(), temps.end(), 0.0) / temps.size();
        if (avg_temp > max_temp) {
          max_temp = avg_temp;
          name = motor.name;
        }
      }

      std::string lift_text = lift_pos < LIFT_BOTTOM + 5 ? "LDN" : "LUP";
      if (intaking) {
        lift_text += " INTK";
      }
      char line[16];
      snprintf(line, sizeof(line), "%s:%.0f %s", name.c_str(), max_temp,
               lift_text.c_str());
      controller.print(1, 0, "%-15s", line);
    }

    // delay to save resources
    loop++;
    if (loop > 1000) {
      loop = 0;
    }
    delay(25);
  }
}

// tuning angular
// void autonomous() {
//   chassis.setPose(0, 0, 0);
//   chassis.turnToHeading(90, 5000);
//   chassis.waitUntilDone();
// }

// tuning lateral
// void autonomous() {
//   chassis.setPose(0, 0, 0);
//   chassis.moveToPoint(0, 24, 5000, {.maxSpeed = 60});
//   chassis.waitUntilDone();
//   pros::delay(1000);
//   chassis.moveToPoint(0, 0, 5000, {.forwards = false, .maxSpeed = 60});
//   chassis.waitUntilDone();
// }

// testing boomerang
// void autonomous() {
//   chassis.setPose(0, 0, 0);
//   for (int i = 0; i < 3; i++) {
//     drive_chassis_to_goal(1);
//     chassis.waitUntilDone();
//     pros::delay(1000);
//     drive_chassis_back(1);
//     chassis.waitUntilDone();
//     pros::delay(1000);
//   }
// }

void autonomous() {
  chassis.setPose(0, 0, 0);
  int side = 1; // something with distance sensors

  // first preload pin

  eoat.move_absolute(EOAT_END, 100);
  drive_chassis_to_goal(side);
  chassis.waitUntilDone();
  pros::Task delay_lift1([] {
    pros::delay(200);
    move_lift_to_simple(300);
  });
  move_motor_and_wait(rollers, rollers.get_position() - 360, 100);
  pros::Task delay_eoat([] {
    pros::delay(800);
    eoat.move_absolute(EOAT_START, 100);
    move_lift_to_simple(0);
  });

  drive_chassis_back(side);
  chassis.waitUntilDone();

  // second pinnacle

  move_motors_and_wait_s(intake, rollers, 2, -127, 100);
  pros::Task delay_stuff([] {
    pros::delay(500);
    move_lift_to_simple(800);
    rollers.move_absolute(rollers.get_position() + 360, 100);
    eoat.move_absolute(EOAT_END, 100);
  });
  intake.move_absolute(intake.get_position() - 1000, 127);
  rollers.move_absolute(intake.get_position() + 1200, 100);
  drive_chassis_to_goal(side);
  chassis.waitUntilDone();
  pros::Task delay_lift([] {
    pros::delay(200);
    move_lift_to_simple(1100);
  });
  move_motor_and_wait(rollers, rollers.get_position() - 360, 100);
  pros::Task delay_all([] {
    pros::delay(500);
    move_lift_to_simple(0);
    eoat.move_absolute(EOAT_START, 100);
  });
  intaking = true;
  drive_chassis_back(side);
  chassis.waitUntilDone();

  // third pinnacle (for later)

  // move_motors_and_wait_s(intake, rollers, 2, -127, 100);
  // move_lift_to_simple(1500);
  // rollers.move_absolute(rollers.get_position() + 360, 100);
  // eoat.move_absolute(EOAT_END, 100);
  // drive_chassis_to_goal(side);
  // chassis.waitUntilDone();
  // pros::Task delay_lift2([] {
  //   pros::delay(200);
  //   move_lift_to_simple(1800);
  // });
  // move_motor_and_wait(rollers, rollers.get_position() - 360, 100);
  // pros::Task delay_all2([] {
  //   pros::delay(500);
  //   move_lift_to_simple(0);
  //   eoat.move_absolute(EOAT_START, 100);
  // });
  // drive_chassis_back(side);
  // chassis.waitUntilDone();
}