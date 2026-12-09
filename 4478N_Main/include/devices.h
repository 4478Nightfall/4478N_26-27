#pragma once

#include "main.h"
#include "api.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/chassis/chassis.hpp"
#include <string>
#include <iostream>
#include <cstdio>
#include <chrono>
#include <numeric>
#include <cmath>

using namespace pros;
using namespace lemlib;

extern Controller controller;
extern MotorGroup left_motors;
extern MotorGroup right_motors;
extern Motor casLTop;
extern Motor casLBottom;
extern Motor casRTop;
extern Motor casRBottom;
extern int casDownVal;
extern int casUpVal;
extern Rotation autonSelector;

extern Distance frontDistanceSensor;
extern Distance backDistance;
extern Distance leftDistanceSensor;
extern Distance rightDistanceSensor;
extern Distance liftDistance;

extern Distance* frontDistance;
extern Distance* backDistancePtr;
extern Distance* leftDistance;
extern Distance* rightDistance;

// IMU wrapper that applies a scale correction. pros::Imu::get_rotation()/get_heading() are virtual,
// so LemLib (which holds a pros::Imu*) picks up the scaled values automatically.
// Measured raw for 10 true turns (3600 deg): 3566.1, 3559.6, 3560 -> avg 3561.9 -> scale = 3600 / 3561.9
class ScaledImu : public pros::Imu {
public:
    static constexpr double SCALE = 3600.0 / 3561.9;
    using pros::Imu::Imu;
    double get_rotation() const override { return pros::Imu::get_rotation() * SCALE; }
    double get_heading() const override {
        double h = std::fmod(pros::Imu::get_heading() * SCALE, 360.0);
        return h < 0 ? h + 360.0 : h;
    }
    double get_raw_rotation() const { return pros::Imu::get_rotation(); }
};

extern ScaledImu imu1;

extern pros::Motor mbl;
extern pros::Motor mbr;
extern pros::Motor mfl;
extern pros::Motor mfr;
extern adi::Port claw;
extern lemlib::Drivetrain drivetrain;
extern lemlib::OdomSensors sensors;
extern lemlib::ControllerSettings lateral_controller;
extern lemlib::ControllerSettings angular_controller;
extern lemlib::ExpoDriveCurve throttleCurve;
extern lemlib::ExpoDriveCurve steerCurve;
extern lemlib::Chassis chassis;
enum TeamColor { red, blue, None };
extern TeamColor currentTeam;