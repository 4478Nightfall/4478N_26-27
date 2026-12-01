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
    closeClaw();
    chassis.setPose(0,0,-90);
    drivePID(-18,100,700);
    casGoTo(800);
    chassis.turnToHeading(180,600,{},false);
    resetOdom(false,true,false,true);
    chassis.moveToPose(-49,30,180,800,{.minSpeed = 80},false);
    drivePIDAsync(10,50,500);
    casGoTo(400);
    delay(200);
    openClaw(); //score preload
    delay(400);
    chassis.turnToHeading(173,400);
    drivePID(-30,100,1050);
    casGoTo(0);
    chassis.turnToHeading(-86,600);
    drivePID(27,100,1050);
    closeClaw();
    casGoTo(1300);
    drivePID(-17,100,700);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-49,30,180,1100,{.minSpeed = 80},false);
    drivePIDAsync(10,50,500);
    casGoTo(600);
    delay(200);
    openClaw(); //score first matchload
    chassis.turnToHeading(180,300,{},false);
    drivePID(-28,100,800);
    casGoTo(0);
    chassis.turnToHeading(270,600,{},false);
    resetOdom(false,false,false,true);
    chassis.setPose(-46,chassis.getPose().y, chassis.getPose().theta);
    chassis.moveToPose(-67,62,270,800,{},false);
    closeClaw();
    casGoTo(1900);
    drivePID(-17 ,100,700);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-49,30,180,1100,{.minSpeed = 80},false);
    drivePIDAsync(10,50,500);
    casGoTo(1300);
    delay(400);
    openClaw(); //score 2nd matchload
    chassis.turnToHeading(180,300,{},false);
    drivePID(-28,100,800);
    casGoTo(0);
    chassis.turnToHeading(-90,600,{},false);
    resetOdom(false,false,false,true);
    chassis.setPose(-46,chassis.getPose().y, chassis.getPose().theta);
    chassis.moveToPose(-67,62,270,800,{},false);
    closeClaw();
    casGoTo(2300);
    drivePID(-17 ,100,700);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-49,30,180,1100,{.minSpeed = 80},false);
    drivePIDAsync(10,50,500);
    casGoTo(1600);
    delay(400);
    openClaw(); //score 3rd matchload
    chassis.turnToHeading(180,300,{},false);
    drivePID(-28,100,800);
    casGoTo(0);
    chassis.turnToHeading(-90,600,{},false);
    resetOdom(false,false,false,true);
    chassis.setPose(-46,chassis.getPose().y, chassis.getPose().theta);
    chassis.moveToPose(-67,62,270,800,{},false);
    closeClaw(); //grab pin for other side
    chassis.setPose(-68,62,chassis.getPose().theta);
    chassis.moveToPoint(-7,-14,1600,{.forwards = false},false);
    chassis.moveToPose(-65,0,90,2400,{.forwards = false, .minSpeed = 90},false);
    drivePID(5,100,300);
    drivePID(-500,100,300);//togglez

}

void closeAlleys(){
    closeClaw();
    chassis.setPose(-65,0,90);
    drivePID(-500,100,300);//toggle
    drivePID(5,100,200);
    drivePID(-500,100,300);//toggle
    chassis.setPose(-65,0,chassis.getPose().theta);
    casGoTo(600);
    chassis.moveToPose(-53,-20,160,1200,{},false); //score preload
    drivePIDAsync(10,30,500);
    casGoTo(0); 
    delay(200);
    openClaw();
    drivePID(-8,100,650);
    casGoTo(0);
    chassis.turnToHeading(223,550);
    drivePID(11,100,1200);
    chassis.swingToHeading(-90,DriveSide::RIGHT,500,{},false);
    closeClaw();
    drivePID(200,100,200);
    left_motors.move(-200);
    delay(350);
    casGoTo(1300);
    chassis.swingToHeading(0,DriveSide::LEFT,300,{},false);
    chassis.turnToHeading(0,500);
    delay(100);
    chassis.setPose(-59,-25,chassis.getPose().theta);
    delay(100);
    chassis.moveToPose(-50.5,17,25,1100,{},false); //score preload
    drivePIDAsync(10,30,500);
    casGoTo(1050);
    delay(300);
    openClaw();
    delay(300);
    drivePID(-9,100,550);
    casGoTo(0);
    chassis.turnToHeading(308,550);
    drivePID(15,100,1200);
    chassis.swingToHeading(-90,DriveSide::LEFT,500,{},false);
    closeClaw();
    drivePID(200,100,200);
    right_motors.move(-200);
    delay(350);
    casGoTo(1200);
    chassis.swingToHeading(180,DriveSide::RIGHT,300,{},false);
    chassis.turnToHeading(180,500);
    chassis.setPose(-59,25,chassis.getPose().theta);
    chassis.moveToPose(-48,-8,160,1000,{},false); //score preload
    drivePIDAsync(10,30,500);
    casGoTo(900);
    delay(300);
    openClaw();
    delay(100);
    drivePID(-11,100,650);
    casGoTo(0);
    resetOdom(false,false,false,true);
    chassis.setPose(chassis.getPose().x,2,chassis.getPose().theta);
    chassis.moveToPose(-21,-17,120,1000,{.maxSpeed = 80,.minSpeed = 70, .earlyExitRange = 13},true);
    delay(1000);
    closeClaw();
    chassis.cancelAllMotions();
    casGoTo(1400);
    chassis.moveToPose(-23,-43,160,700,{},false);
    casGoTo(800);
    delay(200);
    openClaw();
    delay(100);

}

void close3Pin(){
    closeClaw();
    chassis.setPose(-65,0,90);
    drivePID(-500,100,300);//toggle
    drivePID(5,100,300);
    drivePID(-500,100,300);//toggle
    chassis.setPose(-65,0,chassis.getPose().theta);
    casGoTo(600);
    chassis.moveToPose(-51,-27,160,1200,{.minSpeed = 90},false); //score preload
    drivePIDAsync(10,30,500);
    casGoTo(0); 
    delay(200);
    openClaw();
    drivePID(-11,100,650);
    resetOdom(false,false,false,true);
    chassis.setPose(chassis.getPose().x,2,chassis.getPose().theta);
    chassis.moveToPose(-31,-8,120,1200,{.maxSpeed = 80},false);
    closeClaw();
    casGoTo(1400);
    chassis.moveToPose(-80,-18,-90,1150,{},false);
    drivePIDAsync(10,30,500);
    casGoTo(600);
    delay(400);
    openClaw();
    drivePID(-10,100,800);
    resetOdom(false,false,true,false);
    chassis.setPose(-26,chassis.getPose().y,chassis.getPose().theta);
    casGoTo(0);
    chassis.moveToPose(-39,-47,210,1400,{.maxSpeed = 60},false);
    closeClaw();
    casGoTo(2000);
    chassis.turnToHeading(0,800);
    resetOdom(false,true,false,false);
    chassis.setPose(-47,chassis.getPose().y, chassis.getPose().theta);    
    chassis.moveToPose(-62,-60,0,500,{},false);
    drivePIDAsync(10,30,500);
    casGoTo(1400);
    delay(300);
    openClaw();
}

void soloAWP(){
    closeClaw();
    chassis.setPose(-65,0,90);
    drivePID(-500,100,300);//toggle
    drivePID(5,100,200);
    drivePID(-500,100,300);//toggle
    chassis.setPose(-65,0,chassis.getPose().theta);
    casGoTo(600);
    chassis.moveToPose(-53,-20,160,1200,{},false); //score preload
    drivePIDAsync(10,30,500);
    casGoTo(0); 
    delay(200);
    openClaw();
    drivePID(-8,100,650);
    casGoTo(0);
    chassis.turnToHeading(223,550);
    drivePID(11,100,1200);
    chassis.swingToHeading(-90,DriveSide::RIGHT,500,{},false);
    closeClaw();
    drivePID(200,100,200);
    left_motors.move(-200);
    delay(350);
    casGoTo(1300);
    chassis.swingToHeading(0,DriveSide::LEFT,300,{},false);
    chassis.turnToHeading(0,500);
    delay(100);
    chassis.setPose(-59,-25,chassis.getPose().theta);
    delay(100);
    chassis.moveToPose(-50.5,17,25,1100,{},false); //score preload
    drivePIDAsync(10,30,500);
    casGoTo(1050);
    delay(300);
    openClaw();
    delay(300);
    drivePID(-9,100,550);
    chassis.turnToHeading(180,700);
    resetOdom(false,false,false,true);
    chassis.setPose(chassis.getPose().x,2,chassis.getPose().theta);
    chassis.moveToPose(-21,-17,120,1000,{.maxSpeed = 80,.minSpeed = 70, .earlyExitRange = 13},true);
    delay(1000);
    closeClaw();
    chassis.cancelAllMotions();
    casGoTo(1400);
    chassis.moveToPose(-23,-43,160,700,{},false);
    casGoTo(800);
    delay(200);
    openClaw();
    drivePID(-10,100,800);
    resetOdom(false,false,false,true);
    chassis.setPose(chassis.getPose().x,-26,chassis.getPose().theta);
    chassis.moveToPose(-45,-45,225,1200,{.maxSpeed = 80},false);
    closeClaw();
    casGoTo(1400);
    chassis.moveToPose(-47,-26,0,1150,{},false);
    casGoTo(800);
    delay(300);
    openClaw();
}


void farAlleys(){
    closeClaw();
    chassis.setPose(0,-65,0);
    drivePID(-500,100,300);//toggle
    drivePID(5,100,200);
    drivePID(-500,100,300);//toggle
    chassis.setPose(0,-65,chassis.getPose().theta);
    casGoTo(600);
    chassis.moveToPose(-25,-57,-70,1400,{},false); //score preload
    drivePIDAsync(10,30,500);
    casGoTo(0); 
    delay(200);
    openClaw();
    drivePID(-9,100,550);
    casGoTo(0);
    chassis.turnToHeading(230,550);
    drivePID(9.5,100,1200);
    chassis.swingToHeading(180,DriveSide::LEFT,500,{},false);
    closeClaw();
    drivePID(200,100,200);
    chassis.swingToHeading(250,DriveSide::LEFT,400,{},false);
    chassis.swingToHeading(90,DriveSide::RIGHT,500,{},false);
    chassis.turnToHeading(90,500);
    casGoTo(1300);
    chassis.setPose(-25,-59,chassis.getPose().theta);
    delay(100);
    chassis.moveToPose(8,-53,70,1100,{},false); //score preload
    drivePIDAsync(10,30,500);
    casGoTo(1050);
    delay(300);
    openClaw();
    delay(300);
    drivePID(-9,100,550);
    casGoTo(0);
    chassis.turnToHeading(135,550);
    drivePID(14,100,1200);
    chassis.swingToHeading(180,DriveSide::RIGHT,500,{},false);
    closeClaw();
    drivePID(200,100,200);
    left_motors.move(-200);
    delay(350);
    casGoTo(1200);
    chassis.swingToHeading(-90,DriveSide::LEFT,300,{},false);
    chassis.turnToHeading(-90,500);
    chassis.setPose(25,-59,chassis.getPose().theta);
    chassis.moveToPose(-8,-53,-70,1200,{},false); //score preload
    drivePIDAsync(10,30,500);
    casGoTo(900);
    delay(300);
    openClaw();
    delay(100);
    drivePID(-11,100,650);
    casGoTo(0);
    resetOdom(false,false,true,false);
    chassis.setPose(-2,chassis.getPose().y,chassis.getPose().theta);
    chassis.moveToPose(-23,-21,-30,1000,{.maxSpeed = 80,.minSpeed = 70, .earlyExitRange = 13},true);
    delay(1000);
    closeClaw();
    chassis.cancelAllMotions();
    casGoTo(1400);
    chassis.moveToPose(-23,-43,160,700,{},false);
    casGoTo(800);
    delay(200);
    openClaw();
    delay(100);

}

void far3Pin(){

}

void dataloggingRoute(){
    startDatalogging();
    chassis.setPose(0,0,0);
    drivePID(48,100,2000);
    drivePID(-48,100,2000);
    stopDatalogging();
}

void PIDtuning(){
    chassis.setPose(0,0,0);
    chassis.moveToPose(0,48,0,2000,{},false);
    chassis.moveToPose(0,24,0,2000,{.forwards = false},false);
    chassis.moveToPose(0,12,0,2000,{.forwards = false},false);
    chassis.moveToPose(24,36,90,2000,{.horizontalDrift = 8, .lead = 0.5},false);
}