#include "main.h"
#include "lemlib/api.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include <cstdio>

// extern "C" void display_initialize(void);
// auto keep_display = &display_initialize;

using namespace pros;

// Prints to the brain screen like printf, but with a line number first.
// Example: bprint(0, "X: %8.2f", x);
template <typename... Args>
void bprint(int line, const char *fmt, Args... args) {
  screen::print(E_TEXT_MEDIUM, line, fmt, args...);
}

MotorGroup lift({15, -1}, MotorGears::green, MotorUnits::degrees);
Motor rollers(14, MotorGears::green, MotorUnits::degrees);
Motor eoat(4, MotorGears::green, MotorUnits::degrees);

const double LIFT_BOTTOM = 10;
const double LIFT_TOP = 1800;

const double EOAT_START = 0;
const double EOAT_END = 90 * 5;

// main gears 36 teeth, large is 48, small is 12.

// left motor group
MotorGroup right_motor_group({-9, -8}, MotorGears::blue);
// right motor group
MotorGroup left_motor_group({16, 17}, MotorGears::blue);

MotorGroup right_odom_motors({-9, -8}, MotorGears::blue);
MotorGroup left_odom_motors({16, 17}, MotorGears::blue);

// controller
Controller controller(E_CONTROLLER_MASTER);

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
// Imu imu(13);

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
                            nullptr  //&imu // inertial sensor
);

// lateral PID controller
lemlib::ControllerSettings
    lateral_controller(6,   // proportional gain (kP)
                       0,   // integral gain (kI)
                       3,   // derivative gain (kD)
                       3,   // anti windup
                       1,   // small error range, in inches
                       100, // small error range timeout, in milliseconds
                       3,   // large error range, in inches
                       500, // large error range timeout, in milliseconds
                       20   // maximum acceleration (slew)
    );

// angular PID controller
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
void initialize() {
  bprint(5, "version 3");
  printf("On\n");
  chassis.calibrate(); // calibrate sensors
  // print position to brain screen

  // zero everything (lift MUST be all the way down when the program starts)
  lift.tare_position_all();
  eoat.tare_position();

  // hold down motors!!
  lift.set_brake_mode_all(MotorBrake::brake);
  rollers.set_brake_mode(MotorBrake::brake);
  eoat.set_brake_mode(MotorBrake::hold);

  Task screen_task([&]() {
    while (true) {
      // print robot location to the brain screen
      bprint(0, "X: %8.2f", chassis.getPose().x);         // x
      bprint(1, "Y: %8.2f", chassis.getPose().y);         // y
      bprint(2, "Theta: %8.2f", chassis.getPose().theta); // heading

      bprint(3, "Lift: %8.2f", lift.get_position());
      bprint(4, "EOAT: %8.2f", eoat.get_position());

      // delay to save resources
      delay(20);
    }
  });
}

void opcontrol() {
  // loop forever

  bool eoat_rotated = false; // eoat down
  bool lift_rezeroing = false;

  while (true) {
    // get left y and right x positions
    int leftY = controller.get_analog(E_CONTROLLER_ANALOG_LEFT_Y);
    int rightX = controller.get_analog(E_CONTROLLER_ANALOG_RIGHT_X);

    // move the robot
    chassis.arcade(leftY, rightX);

    double lift_pos = lift.get_position();

    // down arrow, emergency re-zero
    if (controller.get_digital(E_CONTROLLER_DIGITAL_DOWN)) {
      lift.move(-40);
      lift_rezeroing = true;
    } else {
      if (lift_rezeroing) {
        // driver just let go at the bottom -> this is the new zero
        lift.tare_position();
        lift_pos = 0;
        lift_rezeroing = false;
      }

      // R1 up
      if (controller.get_digital(E_CONTROLLER_DIGITAL_R1) &&
          lift_pos < LIFT_TOP) {
        lift.move(127);
        if (lift_pos > LIFT_TOP - 270) {
          // raise lift smoothly
          lift.move(95);
        } else {
          lift.move(127);
        }
        // R2 down
      } else if (controller.get_digital(E_CONTROLLER_DIGITAL_R2) &&
                 lift_pos > LIFT_BOTTOM) {
        if (lift_pos < LIFT_BOTTOM + 360) {
          // drop lift smoothly
          lift.move(-45);
        } else {
          lift.move(-80);
        }
      } else {
        lift.brake(); // holds position
      }
    }

    if ((controller.get_digital(E_CONTROLLER_DIGITAL_R1) &&
         lift_pos >= LIFT_TOP) ||
        (controller.get_digital(E_CONTROLLER_DIGITAL_R2) &&
         lift_pos <= LIFT_BOTTOM)) {
      controller.rumble("-");
    }

    // L1 in, L2 out
    if (controller.get_digital(E_CONTROLLER_DIGITAL_L1)) {
      rollers.move(127);
    } else if (controller.get_digital(E_CONTROLLER_DIGITAL_L2)) {
      rollers.move(-127);
    } else {
      rollers.brake();
    }

    // end effector, X
    if (controller.get_digital_new_press(E_CONTROLLER_DIGITAL_X)) {
      eoat_rotated = !eoat_rotated;
      if (eoat_rotated) {
        eoat.move_absolute(EOAT_END, 100);
      } else {
        eoat.move_absolute(EOAT_START, 100);
      }
      controller.rumble(".");
    }

    // delay to save resources
    delay(25);
  }
}
