#include "distanceOdom.h"
#include "main.h"
#include "api.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/chassis/chassis.hpp"
#include "devices.h"
#include "recfAuton.h"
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

// ---------- RECF auton routines ----------

void skillsNew(){
    closeClaw();
    chassis.setPose(0,0,-90);
    drivePID(-14,100,700);
    casGoTo(800);
    chassis.turnToHeading(180,600,{},false);
    resetOdom(false,true,false,true);
    chassis.moveToPose(-50,30,180,800,{},false);
    casGoTo(0);
    drivePIDAsync(10,50,500);
    delay(200);
    openClaw(); //score preload
    delay(200);
    chassis.turnToHeading(180,400);
    drivePID(-28,100,1150);
    casGoTo(0);
    chassis.turnToHeading(270,600,{},false);
    resetOdom(false,false,false,true);
    chassis.setPose(-46,chassis.getPose().y, chassis.getPose().theta);
    chassis.moveToPose(-70,61,270,1000,{.maxSpeed = 90},true);
    autoClamp(200);
    casGoTo(1500);
    drivePID(-36,100,1200);
    casGoTo(1500);
    chassis.turnToHeading(0,600,{},false);
    resetOdom(true, false, true,false);
    chassis.moveToPoint(-12,12,800,{.forwards = false, .maxSpeed = 90},false);
    chassis.turnToHeading(135,400,{},false);
    chassis.moveToPoint(-7,6,900,{.maxSpeed = 90},false);
    drivePIDAsync(10,50,500);
    toggleSlow(1100);
    delay(200);
    openClaw();//score first mid
    delay(200);
    chassis.setPose(-1,4,chassis.getPose().theta);
    chassis.moveToPose(-21,55,165,1600,{.forwards = false},true);
    delay(400);
    casGoTo(0);
    delay(1300);
    chassis.turnToHeading(270,600,{},false);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-70,61.5,270,1500,{.maxSpeed = 90},true);
    autoClamp(200);
    drivePID(-38,100,1200);
    casGoTo(2200);
    chassis.turnToHeading(180,600,{},false);
    resetOdom(false, true, false, true);
    chassis.moveToPoint(-9,9,2100,{.maxSpeed = 80},false);
    drivePIDAsync(10,30,500);
    toggleSlow(1400);
    delay(400);
    openClaw();//score second mid
    delay(200);
    chassis.setPose(-1,4,chassis.getPose().theta);
    chassis.moveToPose(-21,55,165,1600,{.forwards = false},true);
    delay(400);
    casGoTo(0);
    delay(1300);
    chassis.turnToHeading(270,600,{},false);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-70,61.5,270,1500,{.maxSpeed = 90},true);
    autoClamp(200);
    drivePID(-38,100,1200);
    casGoTo(2700);
    chassis.turnToHeading(180,600,{},false);
    resetOdom(false, true, false, true);
    chassis.moveToPoint(-9,9,2100,{.maxSpeed = 80},false);
    drivePIDAsync(10,30,500);
    toggleSlow(1800);
    delay(400);
    openClaw();//score third mid
    delay(200);
    chassis.setPose(-1,4,chassis.getPose().theta);
    chassis.moveToPose(-21,55,165,1600,{.forwards = false},true);
    delay(400);
    casGoTo(0);
    delay(1300);
    chassis.turnToHeading(270,600,{},false);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-70,61.5,270,1500,{.maxSpeed = 90},true);
    autoClamp(200);
    drivePID(-40 ,100,1200);
    casGoTo(3000);
    chassis.turnToHeading(180,600,{},false);
    resetOdom(false, true, false, true);
    chassis.moveToPoint(-8,8,2100,{.maxSpeed = 80},false);
    drivePIDAsync(10,30,500);
    toggleSlow(2400);
    delay(400);
    openClaw();//score fourth mid
    delay(200);
    chassis.setPose(-1,4,chassis.getPose().theta);
    chassis.moveToPose(-21,55,165,1600,{.forwards = false},true);
    delay(400);
    casGoTo(0);
    delay(1300);
    chassis.turnToHeading(270,600,{},false);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-70,61.5,270,1500,{.maxSpeed = 90},true);
    autoClamp(200);
    delay(200);
    casGoTo(1200);
    drivePID(-15,100,700);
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
    chassis.moveToPose(-70,61.5,270,1000,{.maxSpeed = 90},true);
    autoClamp(200);
    casGoTo(1900);
    drivePID(-15,100,700);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-48,30,180,1200,{},false);
    drivePIDAsync(10,50,500);
    casGoTo(1200);
    delay(400);
    openClaw(); //score 2nd matchload
    delay(200);
    chassis.turnToHeading(180,300,{},false);
    drivePID(-28,100,800);
    casGoTo(0);
    chassis.turnToHeading(-90,600,{},false);
    resetOdom(false,false,false,true);
    chassis.setPose(-46,chassis.getPose().y, chassis.getPose().theta);
    chassis.moveToPose(-70,61.5,270,1000,{},true);
    autoClamp(200);
    casGoTo(2400);
    drivePID(-15,100,700);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-49,30,180,1800,{.maxSpeed = 70},false);
    drivePIDAsync(10,50,500);
    casGoTo(1800);
    delay(400);
    openClaw(); //score 3rd matchload
    delay(200);
    chassis.turnToHeading(180,300,{},false);
    drivePID(-28,100,800);
    casGoTo(0);
    chassis.turnToHeading(-90,600,{},false);
    resetOdom(false,false,false,true);
    chassis.setPose(-46,chassis.getPose().y, chassis.getPose().theta);
    chassis.moveToPose(-70,61,270,1000,{},true);
    autoClamp(200);
    casGoTo(2900);
    drivePID(-15,100,700);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-49,30,180,1800,{.maxSpeed = 70},false);
    drivePIDAsync(10,50,500);
    casGoTo(2200);
    delay(400);
    openClaw(); //score 4th matchload
    delay(200);
    // chassis.turnToHeading(180,300,{},false);
    // drivePID(-28,100,800);
    // casGoTo(0);
    // delay(400);
    // chassis.turnToHeading(-90,600,{},false);
    // resetOdom(false,false,false,true);
    // chassis.setPose(-46,chassis.getPose().y, chassis.getPose().theta);
    // chassis.moveToPose(-70,61,270,1000,{},true);
    // autoClamp(200);

}

void left3_4(){
    closeClaw();
    chassis.setPose(0,0,153);
    casGoTo(600);
    drivePID(41,100,500);
    casGoTo(100);
    delay(200);
    openClaw();
    drivePIDAsync(10,50,500);
    delay(300);
    chassis.setPose(-48.5,27,chassis.getPose().theta);
    chassis.moveToPoint(-50,53,1000,{.forwards = false},false);
    casGoTo(0);
    chassis.turnToHeading(270,600,{},false);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-75,60,270,650,{.minSpeed = 100},true);
    autoClamp(200);
    casGoTo(900);
    drivePID(-11,100,300);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-53,30,180,1200,{},false);
    drivePIDAsync(10,50,500);
    casGoTo(750);
    delay(200);
    openClaw();
    delay(200);
    chassis.turnToHeading(180,300,{},false);
    drivePID(-28,100,800);
    casGoTo(0);
    chassis.turnToHeading(270,600,{},false);
    resetOdom(false,false,false,true);
    chassis.setPose(-46,chassis.getPose().y, chassis.getPose().theta);
    chassis.moveToPose(-75,60,270,650,{.minSpeed = 100},true);
    autoClamp(200);
    toggleSlow(1500);
    drivePID(-11,100,300);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-53,30,180,1300,{},false);
    drivePIDAsync(10,50,500);
    casGoTo(1200);
    delay(200);
    openClaw();
    delay(200);
    chassis.turnToHeading(180,300,{},false);
    drivePID(-28,100,800);
    casGoTo(0);
    chassis.turnToHeading(-90,600,{},false);
    resetOdom(false,false,false,true);
    chassis.setPose(-46,chassis.getPose().y, chassis.getPose().theta);
    chassis.moveToPose(-75,60,-90,650,{.minSpeed = 100},true);
    autoClamp(200);
    casGoTo(1000);
    drivePID(-35,100,700);
    resetOdom(true,false,false,true);
    chassis.moveToPose(4,51,120,950,{.minSpeed = 100},false);
    drivePIDAsync(10,30,1000);
    casGoTo(400);
    delay(200);
    openClaw();
    delay(200);
}

void left3_4Alliance(){
    closeClaw();
    chassis.setPose(0,0,153);
    casGoTo(600);
    drivePID(41,100,500);
    casGoTo(100);
    delay(200);
    openClaw();
    drivePIDAsync(10,50,500);
    delay(300);
    chassis.setPose(-48.5,27,chassis.getPose().theta);
    chassis.moveToPoint(-50,53,1000,{.forwards = false},false);
    casGoTo(0);
    chassis.turnToHeading(270,600,{},false);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-75,60,270,650,{.minSpeed = 100},true);
    autoClamp(200);
    casGoTo(900);
    drivePID(-11,100,300);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-53,29,180,1300,{},false);
    drivePIDAsync(10,50,500);
    casGoTo(750);
    delay(200);
    openClaw();
    delay(200);
    chassis.turnToHeading(180,300,{},false);
    drivePID(-28,100,800);
    casGoTo(0);
    chassis.turnToHeading(270,600,{},false);
    resetOdom(false,false,false,true);
    chassis.setPose(-46,chassis.getPose().y, chassis.getPose().theta);
    chassis.moveToPose(-75,60,270,650,{.minSpeed = 100},true);
    autoClamp(200);
    toggleSlow(1500);
    drivePID(-11,100,300);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-53,30,180,1200,{},false);
    drivePIDAsync(10,50,500);
    casGoTo(1100);
    delay(200);
    openClaw();
    delay(200);
    chassis.turnToHeading(180,300,{},false);
    drivePID(-28,100,800);
    casGoTo(0);
    chassis.turnToHeading(-90,600,{},false);
    resetOdom(false,false,false,true);
    chassis.setPose(-46,chassis.getPose().y, chassis.getPose().theta);
    chassis.moveToPose(-75,60,-90,650,{.minSpeed = 100},true);
    autoClamp(200);
    casGoTo(2200);
    drivePID(-11,100,300);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-52,30,180,1200,{.maxSpeed = 80},false);
    drivePIDAsync(10,30,500);
    toggleSlow(1600);
    delay(400);
    openClaw();
}

void leftToggle(){
    closeClaw();
    chassis.setPose(0,0,153);
    casGoTo(600);
    drivePID(41,100,500);
    casGoTo(100);
    delay(200);
    openClaw();
    drivePIDAsync(10,50,500);
    delay(300);
    chassis.setPose(-48.5,27,chassis.getPose().theta);
    chassis.moveToPoint(-50,53,1000,{.forwards = false},false);
    casGoTo(0);
    chassis.turnToHeading(270,600,{},false);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-75,60,270,650,{.minSpeed = 100},true);
    autoClamp(200);
    casGoTo(900);
    drivePID(-11,100,300);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-53,30,180,1200,{},false);
    drivePIDAsync(10,50,500);
    casGoTo(750);
    delay(200);
    openClaw();
    delay(200);
    chassis.turnToHeading(180,300,{},false);
    drivePID(-28,100,800);
    casGoTo(0);
    chassis.turnToHeading(270,600,{},false);
    resetOdom(false,false,false,true);
    chassis.setPose(-46,chassis.getPose().y, chassis.getPose().theta);
    chassis.moveToPose(-75,60,270,650,{.minSpeed = 100},true);
    autoClamp(200);
    casGoTo(1500);
    drivePID(-11,100,300);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-53,30,180,1200,{},false);
    drivePIDAsync(10,50,500);
    toggleSlow(1100);
    delay(200);
    openClaw();
    delay(200);
    chassis.turnToHeading(180,300,{},false);
    drivePID(-10,100,500);
    casGoTo(0);
    resetOdom(false,true,false,true);
    chassis.moveToPose(-57.5,23,180,700,{.lead = 0.4, .minSpeed = 80, .earlyExitRange = 10},false);
    chassis.moveToPose(-57.5,0,180,800,{.minSpeed = 100},false);
    chassis.turnToHeading(90,600);
    drivePID(-20,100,500);
    drivePIDAsync(-10,50,500);
    dropSlow(1100);

}

void right3_4(){
        closeClaw();
    chassis.setPose(0,0,26);
    casGoTo(600);
    drivePID(41,100,500);
    casGoTo(100);
    delay(200);
    openClaw();
    drivePIDAsync(10,50,500);
    delay(300);
    chassis.setPose(-48.5,-27,chassis.getPose().theta);
    chassis.moveToPoint(-50,-53,1000,{.forwards = false},false);
    casGoTo(0);
    chassis.turnToHeading(270,600,{},false);
    resetOdom(true,false,true,false);
    chassis.moveToPose(-75,-60,270,650,{.minSpeed = 100},true);
    autoClamp(200);
    casGoTo(800);
    drivePID(-11,100,300);
    resetOdom(true,false,true,false);
    chassis.moveToPose(-58.5,-30,0,1200,{},false);
    drivePIDAsync(10,50,500);
    casGoTo(650);
    delay(200);
    openClaw();
    delay(200);
    chassis.turnToHeading(0,300,{},false);
    drivePID(-28,100,800);
    casGoTo(0);
    chassis.turnToHeading(270,600,{},false);
    resetOdom(true,false,true,false);
    chassis.moveToPose(-75,-60,270,650,{.minSpeed = 100},true);
    autoClamp(200);
    casGoTo(1500);
    drivePID(-11,100,300);
    resetOdom(true,false,true,false);
    chassis.moveToPose(-58.5,-30,0,1300,{},false);
    drivePIDAsync(10,50,500);
    casGoTo(950);
    delay(200);
    openClaw();
    delay(200);
    chassis.turnToHeading(0,300,{},false);
    drivePID(-28,100,800);
    casGoTo(0);
    chassis.turnToHeading(-90,600,{},false);
    resetOdom(true,false,true,false);
    chassis.moveToPose(-75,-60,-90,650,{.minSpeed = 100},true);
    autoClamp(200);
    drivePID(-35,100,700);
    casGoTo(1000);
    resetOdom(true,false,true,false);
    chassis.moveToPose(4,-48,35,950,{.minSpeed = 127},false);
    drivePIDAsync(10,30,1000);
    casGoTo(400);
    delay(200);
    openClaw();
    delay(200);
}

void right3_4Alliance(){
        closeClaw();
    chassis.setPose(0,0,26);
    casGoTo(600);
    drivePID(41,100,500);
    casGoTo(100);
    delay(200);
    openClaw();
    drivePIDAsync(10,50,500);
    delay(300);
    chassis.setPose(-48.5,-27,chassis.getPose().theta);
    chassis.moveToPoint(-50,-53,1000,{.forwards = false},false);
    casGoTo(0);
    chassis.turnToHeading(270,600,{},false);
    resetOdom(true,false,true,false);
    chassis.moveToPose(-75,-60,270,650,{.minSpeed = 100},true);
    autoClamp(200);
    casGoTo(800);
    drivePID(-11,100,300);
    resetOdom(true,false,true,false);
    chassis.moveToPose(-58.5,-30,0,1200,{},false);
    drivePIDAsync(10,50,500);
    casGoTo(650);
    delay(200);
    openClaw();
    delay(200);
    chassis.turnToHeading(0,300,{},false);
    drivePID(-28,100,800);
    casGoTo(0);
    chassis.turnToHeading(270,600,{},false);
    resetOdom(true,false,true,false);
    chassis.moveToPose(-75,-60,270,650,{.minSpeed = 100},true);
    autoClamp(200);
    casGoTo(1500);
    drivePID(-11,100,300);
    resetOdom(true,false,true,false);
    chassis.moveToPose(-58.5,-30,0,1300,{},false);
    drivePIDAsync(10,50,500);
    casGoTo(850);
    delay(200);
    openClaw();
    delay(200);
    chassis.turnToHeading(0,300,{},false);
    drivePID(-28,100,800);
    casGoTo(0);
    chassis.turnToHeading(-90,600,{},false);
    resetOdom(true,false,true,false);
    chassis.moveToPose(-75,-60,-90,650,{.minSpeed = 100},true);
    autoClamp(200);
    casGoTo(2200);
    drivePID(-11,100,300);
    resetOdom(true,false,true,false);
    chassis.moveToPose(-59,-30,0,1200,{},false);
    drivePIDAsync(10,30,500);
    casGoTo(1500);
    delay(400);
    openClaw();
}

void rightToggle(){
    closeClaw();
    chassis.setPose(0,0,26);
    casGoTo(600);
    drivePID(41,100,500);
    casGoTo(100);
    delay(200);
    openClaw();
    drivePIDAsync(10,50,500);
    delay(300);
    chassis.setPose(-48.5,-27,chassis.getPose().theta);
    chassis.moveToPoint(-50,-53,1000,{.forwards = false},false);
    casGoTo(0);
    chassis.turnToHeading(270,600,{},false);
    resetOdom(true,false,true,false);
    chassis.moveToPose(-75,-60,270,650,{.minSpeed = 100},true);
    autoClamp(200);
    casGoTo(800);
    drivePID(-11,100,300);
    resetOdom(true,false,true,false);
    chassis.moveToPose(-58.5,-30,0,1200,{},false);
    drivePIDAsync(10,50,500);
    casGoTo(650);
    delay(200);
    openClaw();
    delay(200);
    chassis.turnToHeading(0,300,{},false);
    drivePID(-28,100,800);
    casGoTo(0);
    chassis.turnToHeading(270,600,{},false);
    resetOdom(true,false,true,false);
    chassis.moveToPose(-75,-60,270,650,{.minSpeed = 100},true);
    autoClamp(200);
    casGoTo(1500);
    drivePID(-11,100,300);
    resetOdom(true,false,true,false);
    chassis.moveToPose(-58.5,-30,0,1300,{},false);
    drivePIDAsync(10,50,500);
    casGoTo(850);
    delay(200);
    openClaw();
    delay(200);
    chassis.turnToHeading(0,300,{},false);
    drivePID(-10,100,500);
    casGoTo(0);
    resetOdom(false,true,true,false);
    chassis.moveToPose(-60,-23,0,1000,{.lead = 0.4, .earlyExitRange = 5},false);
    chassis.moveToPose(-60,0,0,1000,{},false);
    chassis.turnToHeading(90,600);
    drivePID(-10,100,300);
    drivePIDAsync(-10,50,1000);
    delay(200);
    dropSlow(1000);
}

void elimsRight(){
    closeClaw();
    chassis.setPose(-66,-50,90);
    chassis.moveToPose(-6,-50,90,1450,{.lead = 0.02,.minSpeed = 100},true);
    casGoTo(1000);
    delay(1400);
    drivePIDAsync(10,50,500);
    casGoTo(400);
    delay(300);
    openClaw(); // first score
    delay(200);
    chassis.turnToHeading(70,1000);
    drivePID(-40,100,1500);
    casGoTo(0);
    chassis.turnToHeading(-107,800);
    drivePID(40,70,1600);
    closeClaw();
    chassis.turnToHeading(-90,500);
    drivePID(-17,100,800);
    chassis.turnToHeading(0,800);
    drivePIDAsync(56,100,2000);
    casGoTo(1300);
    delay(1700);
    drivePIDAsync(10,50,500);
    casGoTo(600);
    delay(300);
    openClaw();
    delay(200);
    drivePID(-31,100,1200);
    casGoTo(0);
    chassis.turnToHeading(-93,800);
    drivePID(30,50,2000);
    closeClaw();
    drivePID(-17,100,800);
    chassis.turnToHeading(0,800);
    drivePIDAsync(62,60,2000);
    casGoTo(1800); 
    delay(1700);
    drivePIDAsync(10,50,500);
    casGoTo(1000);
    delay(300);
    openClaw();
    delay(200);
}

void elimsLeft(){
    closeClaw();
    chassis.setPose(-64,62,100);
    casGoTo(1000);
    chassis.moveToPose(-4,50,100,2000,{},true);
    delay(1200);
    casGoTo(400);
    delay(300);
    openClaw(); // first score
    delay(200);
    drivePID(-40,100,2000);
    casGoTo(0);
    chassis.turnToHeading(-90,800);
    drivePID(30,100,1500);
    closeClaw(); //matchload 1
    chassis.setPose(-66.5,58,chassis.getPose().theta);
    drivePID(-34,100,1400);
    resetOdom(false,false,false,true);
    chassis.setPose(chassis.getPose().x,58,chassis.getPose().theta);
    chassis.moveToPose(0,0,160,3000,{},true); //score 1
    casGoTo(1500);
    delay(2300);
    casGoTo(600);
    delay(300);
    openClaw(); //score 1
    chassis.moveToPose(-33,58,160,3000,{.forwards = false},true);
    casGoTo(0);
    delay(2500);
    chassis.turnToHeading(-90,800);
    drivePID(40,100,1500);
    closeClaw(); //matchload 2
    chassis.setPose(-66.5,58,chassis.getPose().theta);
    drivePID(-34,100,1400);
    resetOdom(false,false,true,false);
    chassis.setPose(chassis.getPose().x,58,chassis.getPose().theta);
    chassis.moveToPose(0,0,160,3000,{},true); //score 2
    casGoTo(2000);
    delay(2300);
    casGoTo(1100);
    delay(300);
    openClaw(); //score 2

}

void elimsRightCup(){
    closeClaw();
    chassis.setPose(-63,-64,90);
    chassis.moveToPose(-6,-50,80,2200,{.lead = 0.02},true);
    casGoTo(1200);
    delay(1500);
        drivePIDAsync(-10,50,500);
    casGoTo(400);
    delay(300);
    openClaw(); // first score
    chassis.turnToHeading(80,500);
        drivePID(-15,100,1000);

    turnToHeadingSmart(0,1000,{},false);
    casGoTo(0);
    resetOdom(false, true, true, false);
    chassis.moveToPose(0.75,-25,30,2000,{.maxSpeed = 60},true);
    delay(1400);
    closeClaw();
    chassis.turnToHeading(0,800);
    drivePIDAsync(35,100,1700);
    casGoTo(1800);
    delay(1400);
    drivePIDAsync(10,50,500);
    casGoTo(600);
    delay(300);
    openClaw();
    delay(200);
    turnToHeadingSmart(20,800);
    drivePID(-70,100,1800);
    chassis.turnToHeading(-92,900);
    casGoTo(0);
    drivePID(35,100,1400);
    closeClaw();
    drivePID(-40,100,1100);
    casGoTo(1500);
    chassis.turnToHeading(77,800);
    drivePIDAsync(50,100,1700);
    delay(1700);
    drivePIDAsync(10,50,500);
    delay(200);
    casGoTo(800);
    openClaw();
    delay(200);
    // drivePID(-10,100,1000);
}

void elimsLeftCup(){
    closeClaw();
    chassis.setPose(0,0,153);
    casGoTo(600);
    drivePID(41,100,500);
    casGoTo(100);
    delay(200);
    openClaw();
    drivePIDAsync(10,50,500);
    delay(300);
    chassis.setPose(-48.5,27,chassis.getPose().theta);
    chassis.moveToPoint(-50,53,1000,{.forwards = false},false);
    chassis.turnToHeading(180,1000,{},false);
    casGoTo(0);
    resetOdom(false, true, false, true);
    chassis.moveToPose(-5,21,150,1800,{.maxSpeed = 90},false);
    closeClaw();
    chassis.turnToHeading(178,800);
    drivePIDAsync(45,100,1500);
    casGoTo(1800);
    delay(1400);
    drivePIDAsync(10,50,500);
    casGoTo(600);
    delay(300);
    openClaw();
    delay(200);
    chassis.setPose(-1,4,chassis.getPose().theta);
    chassis.moveToPose(-21,55,165,1600,{.forwards = false},true);
    delay(400);
    casGoTo(0);
    delay(1300);
    chassis.turnToHeading(270,600,{},false);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-70,61.5,270,1700,{.maxSpeed = 90},true);
    autoClamp(200);
    delay(200);
    casGoTo(1200);
    drivePID(-15,100,700);
    resetOdom(true,false,false,true);
    chassis.moveToPose(-49,30,180,1200,{},false);
    drivePIDAsync(10,50,500);
    casGoTo(700);
    delay(300);
    openClaw(); //score first matchload
    delay(300);
}
