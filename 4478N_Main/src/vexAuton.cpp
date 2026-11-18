#include "distanceOdom.h"
#include "main.h"
#include "api.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/chassis/chassis.hpp"
#include "devices.h"
#include "vexAuton.h"
#include "pros/adi.h"
#include "sensor.h"
#include "moveFunctions.h"
#include <string>
#include <iostream>
#include <cstdio>
#include <chrono>
#include <numeric>
using namespace pros;
using namespace lemlib;

// ---------- auton routines ----------



void vexSkills(){
    allianceClose3Pin();
}

void allianceCloseAlleys(){
    closeClaw();
    chassis.setPose(-65,0,90);
    drivePID(-500,100,300);//toggle
    drivePID(4,100,200);
    drivePID(-500,100,300);//toggle
    chassis.setPose(-65,0,chassis.getPose().theta);
    casGoTo(800);
    chassis.moveToPose(-51,-22,160,1300,{.minSpeed = 90},false); //score preload
    drivePIDAsync(10,30,500);
    casGoTo(0);
    delay(200);
    openClaw();
    drivePID(-9,100,650);
    casGoTo(0);
    chassis.turnToHeading(218,800);
    drivePID(14,100,1000);
    chassis.swingToHeading(-90,DriveSide::RIGHT,700,{},false);
    closeClaw();
    left_motors.move(-70);
    delay(300);
    casGoTo(1600);
    chassis.turnToHeading(0,700);
    resetOdom(false,true,true,false);
    chassis.setPose(-59,chassis.getPose().y,chassis.getPose().theta);
    chassis.moveToPose(-49,23,30,1400,{},false); //score preload
    drivePIDAsync(10,30,500);
    casGoTo(600);
    delay(200);
    openClaw();
    delay(100);
    drivePID(-10,100,650);
    casGoTo(0);
    chassis.turnToHeading(320,700);
    drivePID(10,100,1200);
    chassis.swingToHeading(-90,DriveSide::LEFT,800,{},false);
    closeClaw();
    right_motors.move(-70);
    delay(300);
    casGoTo(1400);
    chassis.turnToHeading(180,700);
    resetOdom(false,true,false,true);
    chassis.setPose(-59,chassis.getPose().y,chassis.getPose().theta);
    chassis.moveToPose(-30,-23,160,1400,{},false); //score preload
    drivePIDAsync(10,30,1000);
    casGoTo(600);
    delay(200);
    openClaw();
    delay(100);
    drivePID(-11,100,650);
    resetOdom(false,false,false,true);
    chassis.setPose(chassis.getPose().x,2,chassis.getPose().theta);
    chassis.moveToPose(-18.5,-18.5,120,2000,{.maxSpeed = 60,.minSpeed = 60, .earlyExitRange = 10},true);
    delay(700);
    closeClaw();
    casGoTo(1400);
    chassis.moveToPose(-23,-43,160,700,{},false);
    casGoTo(600);
    delay(200);
    openClaw();
    delay(100);

}

void allianceClose3Pin(){
    closeClaw();
    chassis.setPose(-64,0,90);
    drivePID(-500,100,300);//toggle
    drivePID(4,100,200);
    drivePID(-500,100,300);//toggle
    chassis.setPose(-60,0,chassis.getPose().theta);
    casGoTo(800);
    chassis.moveToPose(-45,-27,160,1500,{},false); //score preload
    drivePIDAsync(10,30,500);
    casGoTo(0);
    delay(200);
    openClaw();
    drivePID(-11,100,650);
    resetOdom(false,false,false,true);
    chassis.setPose(chassis.getPose().x,2,chassis.getPose().theta);
    chassis.moveToPose(-18.5,-18.5,120,2000,{.maxSpeed = 60},true);
    delay(300);
    autoClamp(150);
    delay(300);
    casGoTo(1400);
    chassis.moveToPose(-80,-18,-90,1150,{},false);
    drivePIDAsync(10,30,500);
    casGoTo(301);
    delay(400);
    openClaw();
    drivePID(-10,100,800);
    resetOdom(false,false,true,false);
    chassis.setPose(-26,chassis.getPose().y,chassis.getPose().theta);
    casGoTo(0);
    chassis.moveToPose(-45,-55,210,1600,{.maxSpeed = 60},true);
    autoClamp(200);
    delay(300);
    casGoTo(2000);
    chassis.turnToHeading(0,800);
    resetOdom(false,true,false,false);
    chassis.setPose(-47,chassis.getPose().y, chassis.getPose().theta);    
    chassis.moveToPose(-62,-30,15,1500,{},false);
    drivePIDAsync(10,30,500);
    casGoTo(1400);
    delay(300);
    openClaw();
}

void dataloggingRoute(){
    startDatalogging();
    chassis.setPose(0,0,0);
    drivePID(48,100,2000);
    drivePID(-48,100,2000);
    stopDatalogging();
}

// measures real accel + decel: full-speed velocity command for 2s, then brake hold.
// needs ~10-12ft of clear runway. read the fast datalog csv afterwards
void accelDecelTest(){
    startFastDatalogging();
    pros::delay(200); // rest baseline

    datalogMarker = 1;
    left_motors.move_velocity(600);
    right_motors.move_velocity(600);
    pros::delay(1200);

    datalogMarker = 2;
    left_motors.set_brake_mode(MOTOR_BRAKE_HOLD);
    right_motors.set_brake_mode(MOTOR_BRAKE_HOLD);
    left_motors.brake();
    right_motors.brake();
    pros::delay(1000); // capture the whole stop

    stopFastDatalogging();
}

void PIDtuning(){
    chassis.setPose(0,0,0);
    chassis.moveToPose(0,48,0,2000,{},false);
    chassis.moveToPose(0,24,0,2000,{.forwards = false},false);
    chassis.moveToPose(0,12,0,2000,{.forwards = false},false);
    chassis.moveToPose(24,36,90,2000,{.horizontalDrift = 8, .lead = 0.5},false);
}