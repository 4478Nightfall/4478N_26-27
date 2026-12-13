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
extern Distance backLeftDistance;
extern Distance backRightDistance;
extern Distance leftDistanceSensor;
extern Distance rightDistanceSensor;
extern Distance liftDistance;

extern Distance* frontDistance;
extern Distance* backDistancePtr;
extern Distance* leftDistance;
extern Distance* rightDistance;

// 2 imus averaged together, then one scale applied to the average (see cpp).
// SCALE: run the 10-turn test on get_raw_rotation() (the raw average), SCALE = 3600 / that reading.
// (imu1 alone measured 3561.9 -- don't reuse it, the average needs its own value)
class DualIMU : public pros::Imu {
private:
    pros::Imu* imu1;
    pros::Imu* imu2;

public:
    static constexpr double SCALE = 3600.0 / 3588.85; // 10-turn test on the raw average: 3589.3, 3588.4 -> avg 3588.85
    DualIMU(pros::Imu* imu1, pros::Imu* imu2);
    double get_raw_rotation() const; // unscaled average, for the 10-turn test

    std::int32_t reset(bool blocking = false) const override;
    std::int32_t set_data_rate(std::uint32_t rate) const override;

    double get_rotation() const override;
    double get_heading() const override;
    pros::quaternion_s_t get_quaternion() const override;
    pros::euler_s_t get_euler() const override;
    double get_pitch() const override;
    double get_roll() const override;
    double get_yaw() const override;
    pros::imu_gyro_s_t get_gyro_rate() const override;
    pros::imu_accel_s_t get_accel() const override;

    std::int32_t tare_rotation() const override;
    std::int32_t tare_heading() const override;
    std::int32_t tare_pitch() const override;
    std::int32_t tare_yaw() const override;
    std::int32_t tare_roll() const override;
    std::int32_t tare() const override;
    std::int32_t tare_euler() const override;

    std::int32_t set_heading(const double target) const override;
    std::int32_t set_rotation(const double target) const override;
    std::int32_t set_yaw(const double target) const override;
    std::int32_t set_pitch(const double target) const override;
    std::int32_t set_roll(const double target) const override;
    std::int32_t set_euler(const pros::euler_s_t target) const override;

    pros::ImuStatus get_status() const override;
    bool is_calibrating() const override;
    imu_orientation_e_t get_physical_orientation() const override;
};

extern Imu imu1;
extern Imu imu2;
extern DualIMU imu;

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