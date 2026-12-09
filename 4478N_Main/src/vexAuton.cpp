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
    drivePID(-14,100,700);
    casGoTo(800);
    chassis.turnToHeading(180,600,{},false);
    resetOdom(false,true,false,true);
    chassis.moveToPose(-50,30,180,800,{},false);
    drivePIDAsync(10,50,500);
    casGoTo(400);
    delay(200);
    openClaw(); //score preload
    delay(200);
    chassis.turnToHeading(180,400);
    drivePID(-28,100,1050);
    casGoTo(0);
    chassis.turnToHeading(270,600,{},false);
    resetOdom(false,false,false,true);
    chassis.setPose(-46,chassis.getPose().y, chassis.getPose().theta);
    chassis.moveToPose(-65,62,270,800,{},false);
    closeClaw();
    delay(400);
    casGoTo(1500);
    drivePID(-17,100,700);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-49,30,180,1200,{},false);
    drivePIDAsync(10,50,500);
    casGoTo(700);
    delay(300);
    openClaw(); //score first matchload
    delay(300);
    chassis.turnToHeading(180,300,{},false);
    drivePID(-28,100,800);
    casGoTo(0);
    chassis.turnToHeading(270,600,{},false);
    resetOdom(false,false,false,true);
    chassis.setPose(-46,chassis.getPose().y, chassis.getPose().theta);
    chassis.moveToPose(-65,62,270,800,{},false);
    closeClaw();
    delay(400);
    casGoTo(1900);
    drivePID(-17 ,100,700);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-49,30,180,1200,{},false);
    drivePIDAsync(10,50,500);
    casGoTo(1300);
    delay(400);
    openClaw(); //score 2nd matchload
    delay(200);
    chassis.turnToHeading(180,300,{},false);
    drivePID(-28,100,800);
    casGoTo(0);
    chassis.turnToHeading(-90,600,{},false);
    resetOdom(false,false,false,true);
    chassis.setPose(-46,chassis.getPose().y, chassis.getPose().theta);
    chassis.moveToPose(-65,62,270,800,{},false);
    closeClaw();
    delay(400);
    casGoTo(2400);
    drivePID(-17 ,100,700);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-49,30,180,1800,{.maxSpeed = 70},false);
    drivePIDAsync(10,50,500);
    casGoTo(2100);
    delay(400);
    openClaw(); //score 3rd matchload
    delay(200);
    chassis.turnToHeading(180,300,{},false);
    drivePID(-28,100,800);
    casGoTo(0);
    chassis.turnToHeading(-90,600,{},false);
    resetOdom(false,false,false,true);
    chassis.setPose(-46,chassis.getPose().y, chassis.getPose().theta);
    chassis.moveToPose(-67,62,270,1000,{},false);
    closeClaw(); 
    delay(400);
    casGoTo(2900);
    drivePID(-17 ,100,700);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-49,30,180,1800,{.maxSpeed = 70},false);
    drivePIDAsync(10,50,500);
    casGoTo(2500);
    delay(400);
    openClaw(); //score 4th matchload
    delay(200);
    chassis.turnToHeading(180,300,{},false);
    drivePID(-28,100,800);
    casGoTo(0);
    delay(400);
    chassis.turnToHeading(-90,600,{},false);
    resetOdom(false,false,false,true);
    chassis.setPose(-46,chassis.getPose().y, chassis.getPose().theta);
    chassis.moveToPose(-67,62,270,1000,{},false);
    closeClaw(); 
    delay(400);
    casGoTo(3400);
    drivePID(-17 ,100,700);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-49,30,180,1800,{.maxSpeed = 70},false);
    drivePIDAsync(10,50,500);
    casGoTo(3000);
    delay(400);
    openClaw(); //score 5th matchload
    delay(200);
    chassis.turnToHeading(180,300,{},false);
    drivePID(-28,100,800);
    casGoTo(0);
    delay(800);
    chassis.turnToHeading(-90,600,{},false);
    resetOdom(false,false,false,true);
    chassis.setPose(-46,chassis.getPose().y, chassis.getPose().theta);
    chassis.moveToPose(-67,62,270,1000,{},false);
    closeClaw(); //grab pin for other stack
    delay(400);
    chassis.setPose(-67,63,chassis.getPose().theta);
    drivePID(-5,100,500);
    chassis.turnToHeading(-43,500,{},false);
    drivePID(-60,1000,1400);
    chassis.turnToHeading(65,500,{},false);
    drivePID(-47,100,2000); 
   chassis.turnToHeading(90,600,{},false);
    drivePID(-10,60,800);
    drivePIDAsync(-10,5,500);
    toggleSlow(1300);
    delay(800);

    casGoTo(700);
    chassis.setPose(-65,0,chassis.getPose().theta);
    chassis.moveToPose(-46,-27,160,1200,{.minSpeed = 90},false);
    chassis.turnToHeading(160,500,{},false);
    drivePIDAsync(10,30,500);
    casGoTo(0); 
    delay(200);
    openClaw(); //score preload
    drivePID(-12,100,650);
    chassis.turnToHeading(90,550);
    drivePID(30,100,1500);
    // resetOdom(false,false,false,true);
    // chassis.setPose(chassis.getPose().x,2,chassis.getPose().theta);
    // chassis.moveToPose(-33,-9,120,1200,{.maxSpeed = 80},true);
    // delay(1200);
    // closeClaw();
    // casGoTo(1400);
    // chassis.moveToPose(-80,-18,-90,1150,{},false);
    // drivePIDAsync(10,30,500);
    // casGoTo(600);
    // delay(400);
    // openClaw(); //score 1st off field
    // drivePID(-10,100,800);
    // resetOdom(true,false,true,false);
    // casGoTo(0);
    // chassis.moveToPose(-46,-48,210,1400,{.maxSpeed = 60},false);
    // closeClaw();
    // casGoTo(2000);
    // chassis.turnToHeading(0,800,{},false);
    // resetOdom(false,true,true,false);
    // chassis.moveToPose(-53,-18,0,1000,{},false);
    // drivePIDAsync(10,30,500);
    // casGoTo(800);
    // delay(300);
    // openClaw(); //score 2nd off field
    // chassis.turnToHeading(0,500,{},false);
    // drivePID(-28,100,800);
    // casGoTo(0);
    // chassis.turnToHeading(270,700,{},false);
    // resetOdom(false,false,true,false);
    // chassis.setPose(-46,chassis.getPose().y, chassis.getPose().theta);
    // chassis.moveToPose(-67,-63,270,700,{.minSpeed = 100},false);
    // closeClaw(); //pick up 6th matchload
    // casGoTo(2300);
    // drivePID(-17 ,100,700);
    // resetOdom(true,false,true,false);
    // chassis.moveToPose(-57,-29,0,1300,{},false);
    // drivePIDAsync(10,30,500);
    // casGoTo(1400);
    // delay(400);
    // openClaw(); //score 6th pin
    // chassis.turnToHeading(0,500,{},false);
    // drivePID(-28,100,800);
    // casGoTo(0);
    // chassis.turnToHeading(270,700,{},false);
    // resetOdom(false,false,true,false);
    // chassis.setPose(-46,chassis.getPose().y, chassis.getPose().theta);
    // chassis.moveToPose(-67,-61,270,700,{.minSpeed = 100},false);
    // closeClaw();
    // chassis.setPose(-65,-60,chassis.getPose().theta);
    // casGoTo(1200);
    // chassis.moveToPose(-5,-5,225,2000,{.forwards = false, .earlyExitRange = 16},false);
    // chassis.moveToPose(5,5, 45, 2000,{},false);
    // drivePIDAsync(10,50,500);
    // delay(300);
    // casGoTo(800);
    // delay(200);
    // openClaw(); //score 7th pin
    // delay(200);


}

void closeAlleys(){
    closeClaw();
    chassis.setPose(-65,0,90);
    drivePIDAsync(-10,-30,400);
    drivePIDAsync(-10,5,500);
    toggleSlow(1300);
    delay(500);
    casGoTo(800);
    chassis.moveToPose(-50,-23,160,1200,{},false); //score preload
    drivePIDAsync(10,30,500);
    casGoTo(0); 
    delay(200);
    openClaw();
    drivePID(-8,100,650);
    casGoTo(0);
    chassis.turnToHeading(223,550);
    drivePID(11,100,1200);
    chassis.swingToHeading(-90,DriveSide::RIGHT,500,{.minSpeed = 100},false);
    closeClaw();
    drivePID(200,100,200);
    left_motors.move(-200);
    delay(350);
    casGoTo(1300);
    chassis.swingToHeading(0,DriveSide::LEFT,300,{},false);
    chassis.turnToHeading(0,500,{},false);
    resetOdom(false,false,true,false);
    chassis.setPose(chassis.getPose().x,-25,chassis.getPose().theta);    delay(100);
    chassis.moveToPose(-50,17,25,1100,{},false); //score preload
    drivePIDAsync(10,30,500);
    casGoTo(1050);
    delay(300);
    openClaw();
    delay(300);
    drivePID(-9,100,550);
    casGoTo(0);
    chassis.turnToHeading(312,550);
    drivePID(15,100,1200);
    chassis.swingToHeading(-90,DriveSide::LEFT,500,{.minSpeed = 100},false);
    closeClaw();
    drivePID(200,100,200);
    right_motors.move(-200);
    delay(350);
    chassis.swingToHeading(180,DriveSide::RIGHT,300,{},false);
    chassis.turnToHeading(180,500,{},false);
    resetOdom(false,false,false,true);
    casGoTo(1200);
    chassis.setPose(chassis.getPose().x,25,chassis.getPose().theta);
    chassis.moveToPose(-50,-8,160,1000,{},false); //score preload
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
    chassis.turnToHeading(0,800,{},false);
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
    casGoTo(1200);
    delay(500);
    casGoTo(1000);
    chassis.moveToPose(-52,-23,160,1200,{},false); //score preload
    drivePIDAsync(10,30,500);
    casGoTo(0); 
    delay(400);
    openClaw();
    drivePID(-8,100,650);
    casGoTo(0);
    chassis.turnToHeading(223,550);
    drivePID(11,100,1200);
    chassis.swingToHeading(-90,DriveSide::RIGHT,500,{},false);
    closeClaw();
    drivePID(200,100,200);
    chassis.swingToHeading(-135,DriveSide::RIGHT,300,{},false);
    casGoTo(1300);
    chassis.swingToHeading(0,DriveSide::LEFT,300,{},false);
    chassis.turnToHeading(0,500,{},false);
    resetOdom(false,false,true,false);
    chassis.setPose(chassis.getPose().x,-25,chassis.getPose().theta);    
    chassis.moveToPose(-48,15,25,1100,{},false); //score preload
    drivePIDAsync(10,30,500);
    casGoTo(900);
    delay(300);
    openClaw();
    chassis.turnToHeading(20,300,{},false);
    delay(300);
    drivePID(-9,100,550);
    casGoTo(0);
    chassis.turnToHeading(150,700,{},false);
    resetOdom(false,false,false,true);
    chassis.setPose(chassis.getPose().x,13,chassis.getPose().theta);
    chassis.moveToPose(-23,-21.5,140,1100,{},true);
    delay(1000);
    closeClaw();
    chassis.cancelAllMotions();
    casGoTo(1400);
    chassis.moveToPose(-24,-46,180,800,{},false);
    drivePIDAsync(10,30,500);
    casGoTo(800);
    delay(300);
    openClaw();
    chassis.turnToHeading(180,300,{},false);
    drivePID(-10,100,800);
    casGoTo(0);
    resetOdom(false,false,false,true);
    chassis.setPose(chassis.getPose().x,-30,chassis.getPose().theta);
    chassis.moveToPose(-47,-49,207,1000,{.maxSpeed = 80},true);
    delay(1000);
    closeClaw();
    casGoTo(1000);
    chassis.moveToPose(-50 ,-22,0,1150,{},false);
    casLBottom.set_brake_mode(MOTOR_BRAKE_COAST);
    casRBottom.set_brake_mode(MOTOR_BRAKE_COAST);
    casLTop.set_brake_mode(MOTOR_BRAKE_COAST);
    casRTop.set_brake_mode(MOTOR_BRAKE_COAST);
    drivePIDAsync(10,30,500);
    casGoTo(0);
    delay(300);
    openClaw();
}


void farAlleys(){
    closeClaw();
    chassis.setPose(0,-65,chassis.getPose().theta);
    drivePIDAsync(-10,5,500);
    toggleSlow(1300);
    delay(500);
    chassis.moveToPose(-25,-53,-75,1200,{.maxSpeed=90},true); //score preload
    delay(200);
    casGoTo(1000);
    delay(1000);
    drivePIDAsync(10,30,500);
    casGoTo(0); 
    delay(400);
    openClaw();
    delay(400);
    drivePID(-9,100,550);
    casGoTo(0);
    chassis.turnToHeading(236,550);
    drivePID(10,100,1100);
    chassis.swingToHeading(180,DriveSide::LEFT,500,{.minSpeed=100},false);
    closeClaw();
    drivePID(200,100,200);
    chassis.swingToHeading(230,DriveSide::LEFT,300,{},false);
    chassis.swingToHeading(90,DriveSide::RIGHT,500,{},false);
    chassis.turnToHeading(90,400,{},false); // block until settled so resetOdom sees heading ~90
    resetOdom(false,false,false,true);
    casGoTo(1300);
    chassis.setPose(-25,chassis.getPose().y,chassis.getPose().theta);
    chassis.moveToPose(8,-53,67,1000,{},false); //score preload
    drivePIDAsync(10,50,500);
    casGoTo(850);
    delay(200);
    openClaw();
    delay(200);
    drivePID(-8,100,500);
    casGoTo(0);
    chassis.turnToHeading(134,550);
    drivePID(13,100,1100);
    chassis.swingToHeading(180,DriveSide::RIGHT,500,{.minSpeed=100},false);
    closeClaw();
    drivePID(200,100,200);
    left_motors.move(-200);
    delay(350);
    chassis.swingToHeading(-90,DriveSide::LEFT,500,{},false);
    chassis.turnToHeading(-90,400,{},false);
    resetOdom(false,false,true,false);
    casGoTo(2000);
    chassis.setPose(25,chassis.getPose().y,chassis.getPose().theta);
    chassis.moveToPose(-11,-31,-70,1200,{.minSpeed = 70, .earlyExitRange = 10},true); //score preload
    chassis.moveToPose(-44,-27,-70,1600,{},false); //score preload
    drivePIDAsync(10,50,600);
    dropSlow(700);
    delay(800);
    openClaw();
    delay(200);
 
    // resetOdom(false,false,true,false);
    // chassis.setPose(-2,chassis.getPose().y,chassis.getPose().theta);
    // chassis.moveToPose(-19,-27,-30,1200,{.maxSpeed = 80},false);
    // closeClaw();
    // chassis.cancelAllMotions();
    // casGoTo(1000);
    // chassis.moveToPose(-55,-35,180,900,{.minSpeed = 100},false);
    // casLTop.set_brake_mode(MOTOR_BRAKE_COAST);
    // casLBottom.set_brake_mode(MOTOR_BRAKE_COAST);
    // casRTop.set_brake_mode(MOTOR_BRAKE_COAST);
    // casRBottom.set_brake_mode(MOTOR_BRAKE_COAST);
    // casGoTo(800);
    // delay(200);
    // openClaw();
    // delay(100);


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
    chassis.moveToPose(0,48,0,3000,{},false);
    chassis.moveToPose(0,24,0,3000,{.forwards = false},false);
    chassis.moveToPose(0,12,0,3000,{.forwards = false},false);
    chassis.moveToPose(24,24,90,3000,{},false);
    chassis.turnToHeading(180,2000,{},false);
    chassis.turnToHeading(90,2000,{},false);
    chassis.turnToHeading(45,2000,{},false);

}