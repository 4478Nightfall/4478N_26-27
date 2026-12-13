 #include "main.h"
#include <algorithm>
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/chassis/chassis.hpp"
#include "devices.h"
#include "vexAuton.h"
#include "distanceOdom.h"
#include "recfAuton.h"
#include "recfAutonSelector.h"
#include "vexAutonSelector.h"
#include "moveFunctions.h"
#include "PIDtuner.h"
#include "pros/misc.h"
#include "pros/motors.h"
#include <cmath>  // For fabs()
#include <cstdint>
using namespace pros;
using namespace lemlib;

// ---------- auton selector (rotation sensor), shared by RECF and VEX selectors ----------
int getAutonSelection(int numAutons)
{
    double rotation = autonSelector.get_position() / 100.0;

    while (rotation < 0)
        rotation += 360;
    rotation = fmod(rotation, 360);

    int segmentSize = 360 / numAutons;
    return (int)(rotation / segmentSize);
}

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize()
{
    claw.set_value(true);
    pros::lcd::initialize();
    chassis.calibrate(); // calibrate sensors

    // Initialize color sensor
    pros::delay(100);           // Allow sensor to stabilize

    casLTop.tare_position(); // cascade starts fully down = 0
    casLBottom.tare_position();
    casRTop.tare_position();
    casRBottom.tare_position();

    // Add a small delay to ensure solenoid has time to respond
    pros::delay(100);

    // Start handleMidGoal background task - runs in both autonomous and driver control
    // startHandleMidGoalTask();

    pros::Task screen_task([&]() {
        while (true) {
            // if (pidTuningActive) {
            //     pros::delay(100);
            //     continue;
            // }
            // // pros::lcd::print(1, "cas L %.0f R %.0f", casLTop.get_position(), casRTop.get_position()); 
            // const Pose lem = chassis.getPose();
            pros::lcd::print(0, "LEM %5.1f %5.1f h%4.0f", chassis.getPose().x, chassis.getPose().y, chassis.getPose().theta);

            // accumulated IMU rotation (doesn't wrap at 360): 10 turns should read ~3600
            pros::lcd::print(2, "rot %7.1f raw %7.1f", imu.get_rotation(), imu.get_raw_rotation());

            displayRECFSelection();

            // pros::lcd::print(6, "dist rst: opctl B/Dpad/Y");
            // pros::lcd::print(7, "raw in, obj sz");
            // pros::delay(100);
            pros::delay(20);
        }
    });
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled()
{
    // pros::lcd::register_btn1_cb(autonSelector); // Example for registering a callback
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
void competition_initialize() {}

/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
void autonomous()
{
    left_motors.set_brake_mode(MOTOR_BRAKE_COAST);
    right_motors.set_brake_mode(MOTOR_BRAKE_COAST);
    claw.set_value(true);

    runRecfAuton(); // run the route picked on the selector dial
    // PIDtuning();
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
void opcontrol()
{
    // Add a small delay to ensure solenoid has time to respond
    pros::delay(100);

    // Locked until L1+R1, then auton for 15s
    pros::delay(3000);
    while (!(controller.get_digital(E_CONTROLLER_DIGITAL_L1) && controller.get_digital(E_CONTROLLER_DIGITAL_R1))) pros::delay(20);
    pros::Task autoTask(autonomous);
    pros::delay(15000);
    // Only remove the task if it is still running. If the route finished before 15 s, PROS has
    // already deleted it and remove() on the dead handle corrupts the kernel task list (data abort).
    {
        const uint32_t st = autoTask.get_state();
        if (st != pros::E_TASK_STATE_DELETED && st != pros::E_TASK_STATE_INVALID) autoTask.remove();
    }
    stopDrivePIDAsync();   // background drivePID task would keep fighting the sticks
    chassis.cancelMotion(); // drop any LemLib motion the killed auton left running
    left_motors.brake();
    right_motors.brake();

    // Locked until L2+R2, then driver for 1:45
    while (!(controller.get_digital(E_CONTROLLER_DIGITAL_L2) && controller.get_digital(E_CONTROLLER_DIGITAL_R2))) pros::delay(20);
    uint32_t driverStart = pros::millis();

    // Main driver control loop
    bool clawOpen = false;
    // true while a casGoTo move (claw lift or R1 return) is running; the motors hold the
    // target on their own, so the manual code below must not brake them
    bool cascadeAuto = false;
    claw.set_value(true);
    while (pros::millis() - driverStart < 105000)
    {
        casLTop.set_brake_mode(MOTOR_BRAKE_HOLD);
        casLBottom.set_brake_mode(MOTOR_BRAKE_HOLD);
        casRTop.set_brake_mode(MOTOR_BRAKE_HOLD);
        casRBottom.set_brake_mode(MOTOR_BRAKE_HOLD);
        right_motors.set_brake_mode(MOTOR_BRAKE_COAST); // Coast for smoother drive
        left_motors.set_brake_mode(MOTOR_BRAKE_COAST);

        // Hold X to enter the PID tuner (blocks driving until B is pressed to exit)


        // Get joystick values for tank drive
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightY = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);

        // Apply exponential curve to joystick values for smoother control
        leftY = leftY * abs(leftY) / 100;
        rightY = rightY * abs(rightY) / 100;

        // Move the robot using tank drive
        chassis.tank(leftY, rightY);

        // Cascade: L1 up, L2 down (stops at the 0 floor)
        const bool cascadeManual = controller.get_digital(E_CONTROLLER_DIGITAL_L1) ||
                                   controller.get_digital(E_CONTROLLER_DIGITAL_L2);
        if (cascadeManual)
        {
            cascadeAuto = false; // driver input overrides the automatic move
        }

        if (cascadeAuto)
        {
            // casGoTo is running; leave the motors alone
        }
        else if (controller.get_digital(E_CONTROLLER_DIGITAL_L1))
        {
            if (casLTop.get_position() >= casUpVal) {
                // top limit reached - stop everything, can't go farther up
                casLTop.brake();
                casLBottom.brake();
                casRTop.brake();
                casRBottom.brake();
            } 
            else if(casLTop.get_position() >= casUpVal - 300) {
                // near the top limit - slow down to avoid overshooting
                casLTop.move(70);
                casLBottom.move(70);
                casRTop.move(70);
                casRBottom.move(70);
            }
            else {
                casLTop.move(127);
                casLBottom.move(127);
                casRTop.move(127);
                casRBottom.move(127);
            }
        }
        else if (controller.get_digital(E_CONTROLLER_DIGITAL_L2))
        {
            if (casLTop.get_position() <= casDownVal || casRTop.get_position() <= casDownVal) {
                casLTop.brake();
                casLBottom.brake();
                casRTop.brake();
                casRBottom.brake();
            } else {
                casLTop.move(-127);
                casLBottom.move(-127);
                casRTop.move(-127);
                casRBottom.move(-127);
            }
        }
        else if (controller.get_digital(E_CONTROLLER_DIGITAL_DOWN))
        {
            if (casLTop.get_position() <= casDownVal || casRTop.get_position() <= casDownVal) {
                casLTop.brake();
                casLBottom.brake();
                casRTop.brake();
                casRBottom.brake();
            } else {
                casLTop.move(-20);
                casLBottom.move(-20);
                casRTop.move(-20);
                casRBottom.move(-20);
            }
        }
        else
        {
            casLTop.brake();
            casLBottom.brake();
            casRTop.brake();
            casRBottom.brake();
        }

        // claw: A toggles, R1 opens, and it closes by itself when something is close
        if (controller.get_digital_new_press(E_CONTROLLER_DIGITAL_R2)) {
            const bool wasOpen = clawOpen;
            clawOpen = !clawOpen;
            claw.set_value(!clawOpen); // false = open, true = closed
            delay(200);
            if (wasOpen) {
                // closing on a game piece: lift the cascade ~60 degrees
                casGoTo(casLTop.get_position() + 300);
                cascadeAuto = true;
            }
        }
        if (controller.get_digital_new_press(E_CONTROLLER_DIGITAL_R1)){
            // send the cascade back to 0 degrees
            casGoTo(0);
            cascadeAuto = true;
        }
        // Y: back the robot square against a wall first, then press to reset the imu heading from the back sensors
        if (controller.get_digital_new_press(E_CONTROLLER_DIGITAL_Y)){
            resetOdom(false,true,false,false);
            controller.rumble(".");
        }
        // delay to save resources
        pros::delay(25);
    }

    // Time's up: stop everything and coast
    left_motors.set_brake_mode(MOTOR_BRAKE_COAST);
    right_motors.set_brake_mode(MOTOR_BRAKE_COAST);
    casLTop.set_brake_mode(MOTOR_BRAKE_COAST);
    casLBottom.set_brake_mode(MOTOR_BRAKE_COAST);
    casRTop.set_brake_mode(MOTOR_BRAKE_COAST);
    casRBottom.set_brake_mode(MOTOR_BRAKE_COAST);
    left_motors.brake();
    right_motors.brake();
    casLTop.brake();
    casLBottom.brake();
    casRTop.brake();
    casRBottom.brake();
}

