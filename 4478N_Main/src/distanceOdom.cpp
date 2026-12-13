#include "distanceOdom.h"
#include "devices.h"
#include "lemlib/api.hpp"
#include <cmath>

using namespace pros;
using namespace lemlib;

// ---------- distance odom ----------
// 140x140 field centered on 0,0 -- walls at +/-70. heading is lemlib theta (+Y is 0)
// body +x right +y fwd. calcs figure which wall youre facing and snap x or y

// sensor to center along each face (in) -- should match header constants
double frontOffset = 4;
double backOffset = 3.5; // back sensors sit 3.5 in behind center
double leftOffset = 6;
double rightOffset = 6;
// *EdgeOffsets: along bumper (F/B + = right +x, L/R + = forward +y). Cardinal*sin(d) added to perp distance after perpAlongNormal.
double frontEdgeOffset = -5;
double backLeftEdgeOffset = -3.75; // back-left sensor sits 3.75 in left of center
double backRightEdgeOffset = 3.75; // back-right is the mirror (spacing = 7.5 in)
double leftEdgeOffset = 1;
double rightEdgeOffset = -2;
const double fieldHalfSize = 73.0; // in, center-to-wall distance used in the math below

// working copy of the robot pose; the calc functions overwrite x or y, resetOdom pushes it to LemLib
static double theta = 0.0;
static double x = chassis.getPose().x;
static double y = chassis.getPose().y;

// misc helpers
// distance sensors report mm, field math is in inches
double mmToInches(double mm) { return mm / 25.4; }
double degreesToRadians(double degrees) {
    return degrees * M_PI / 180.0;
}
// wraps any angle into [0, 360)
double norm360(double deg) {
    deg = std::fmod(deg, 360.0);
    if (deg < 0) {
        deg += 360.0;
    }
    return deg;
}
// angle between two headings, always 0-180 (handles wraparound)
double smallestAngleDiffDeg(double aDeg, double bDeg) {
    double d = std::fabs(aDeg - bDeg);
    if (d > 180.0) {
        d = 360.0 - d;
    }
    return d;
}
// slant range * cos to get perp dist to wall
double perpAlongNormal(double rangeInches, double boreDeg, double normalDeg) {
    const double d = smallestAngleDiffDeg(norm360(boreDeg), norm360(normalDeg));
    return rangeInches * std::cos(degreesToRadians(d));
}
// ±inches from heading vs cardinals; scaled by sin(d), added to perpendicular (after perpAlongNormal).
// The sensor sits off to the side of the bumper's center, so when the robot is rotated its
// sideways offset shifts the reading. Which direction it shifts depends on which 45-90 degree
// sector the heading is in, so the sign of the offset flips every sector.
static double cardinalEdgeTerm(double headingDeg, double signedEdge) {
    const double t = norm360(headingDeg);
    if (t < 45) return -signedEdge;
    if (t <= 90) return signedEdge;
    if (t <= 135) return -signedEdge;
    if (t <= 180) return signedEdge;
    if (t <= 225) return -signedEdge;
    if (t <= 270) return signedEdge;
    if (t <= 315) return -signedEdge;
    return signedEdge;
}

// final edge correction: signed offset * sin(angle off the wall normal). Zero when square to the wall.
static double edgePerpCorr(double boreDeg, double normalDeg, double headingDeg, double signedEdge) {
    const double d = smallestAngleDiffDeg(norm360(boreDeg), norm360(normalDeg));
    return cardinalEdgeTerm(headingDeg, signedEdge) * std::sin(degreesToRadians(d));
}

// one calc per sensor - branches are which wall based on heading
// Each calc does: (1) get the sensor's direction (bore) and its reading to the robot center,
// (2) pick the wall it faces from the heading, (3) wall position -/+ perpendicular distance
// (+ edge correction) = robot x or y. Only one axis is updated per call.
void calcLeft(){
    const double boreL = theta - 90.0; // left sensor points 90 deg left of heading
    const double leftReading = mmToInches(leftDistance->get()) + leftOffset; // add sensor-to-center offset

    if(theta <= 45 || theta > 315){ // facing roughly +Y: left sensor sees the -X wall
        x = -fieldHalfSize + perpAlongNormal(leftReading, boreL, 270.0) +
            edgePerpCorr(boreL, 270.0, theta, leftEdgeOffset);
    }
    else if(theta >= 135 && theta <= 225){
        x = fieldHalfSize - perpAlongNormal(leftReading, boreL, 90.0) -
            edgePerpCorr(boreL, 90.0, theta, leftEdgeOffset);
    }
    else if (theta >= 45 && theta <= 135){
        y = fieldHalfSize - perpAlongNormal(leftReading, boreL, 0.0) -
            edgePerpCorr(boreL, 0.0, theta, leftEdgeOffset);
    }
    else if(theta >= 225 && theta <= 315){
        y = -fieldHalfSize + perpAlongNormal(leftReading, boreL, 180.0) +
            edgePerpCorr(boreL, 180.0, theta, leftEdgeOffset);
    }
} 


// same idea as calcLeft, but the sensor points 90 deg right of heading so the walls are mirrored
void calcRight(){
    const double boreR = theta + 90.0;
    const double rightReading = mmToInches(rightDistance->get()) + rightOffset;

    if(theta <= 45 || theta > 315){
        x = fieldHalfSize - perpAlongNormal(rightReading, boreR, 90.0) -
            edgePerpCorr(boreR, 90.0, theta, rightEdgeOffset);
    }
    else if(theta >= 135 && theta <= 225){
        x = -fieldHalfSize + perpAlongNormal(rightReading, boreR, 270.0) +
            edgePerpCorr(boreR, 270.0, theta, rightEdgeOffset);
    }
    else if (theta >= 45 && theta <= 135){
        y = -fieldHalfSize + perpAlongNormal(rightReading, boreR, 180.0) +
            edgePerpCorr(boreR, 180.0, theta, rightEdgeOffset);
    }
    else if(theta >= 225 && theta <= 315){
        y = fieldHalfSize - perpAlongNormal(rightReading, boreR, 0.0) -
            edgePerpCorr(boreR, 0.0, theta, rightEdgeOffset);
    }

}

// front sensor points along the heading: facing +Y reads the +Y wall, facing +X reads the +X wall, etc.
void calcFront(){
    const double boreF = theta;
    const double frontReading = mmToInches(frontDistance->get()) + frontOffset;

    if(theta >= 45 && theta <= 135){
        x = fieldHalfSize - perpAlongNormal(frontReading, boreF, 90.0) -
            edgePerpCorr(boreF, 90.0, theta, frontEdgeOffset);
    }
    else if(theta >= 225 && theta <= 315){
        x = -fieldHalfSize + perpAlongNormal(frontReading, boreF, 270.0) +
            edgePerpCorr(boreF, 270.0, theta, frontEdgeOffset);
    }
    else if (theta <= 45 || theta > 315){
        y = fieldHalfSize - perpAlongNormal(frontReading, boreF, 0.0) -
            edgePerpCorr(boreF, 0.0, theta, frontEdgeOffset);
    }
    else if(theta >= 135 && theta <= 225){
        y = -fieldHalfSize + perpAlongNormal(frontReading, boreF, 180.0) +
            edgePerpCorr(boreF, 180.0, theta, frontEdgeOffset);
    }
}

// the back sensors are read once per reset as an average, so calcBack and the heading use the same numbers
static double backLIn = 0, backRIn = 0;
static void sampleBack(){
    const int n = 10;
    double l = 0, r = 0;
    for(int i = 0; i < n; i++){
        l += backLeftDistance.get();
        r += backRightDistance.get();
        pros::delay(20);
    }
    backLIn = mmToInches(l / n);
    backRIn = mmToInches(r / n);
}

// both back sensors point opposite the heading, so they see the wall behind the robot.
// Each gives a wall coordinate; we average them (their equal-and-opposite edge offsets cancel).
void calcBack(){
    const double boreB = theta + 180.0;
    const double readL = backLIn + backOffset;
    const double readR = backRIn + backOffset;

    // wall coordinate (x or y, depending on heading) seen by one back sensor
    auto coord = [&](double reading, double edge) {
        if(theta >= 45 && theta <= 135){
            return -fieldHalfSize + perpAlongNormal(reading, boreB, 270.0) +
                   edgePerpCorr(boreB, 270.0, theta, edge);
        }
        else if(theta >= 225 && theta <= 315){
            return fieldHalfSize - perpAlongNormal(reading, boreB, 90.0) -
                   edgePerpCorr(boreB, 90.0, theta, edge);
        }
        else if(theta <= 45 || theta > 315){
            return -fieldHalfSize + perpAlongNormal(reading, boreB, 180.0) +
                   edgePerpCorr(boreB, 180.0, theta, edge);
        }
        return fieldHalfSize - perpAlongNormal(reading, boreB, 0.0) -
               edgePerpCorr(boreB, 0.0, theta, edge);
    };
    const double v = (coord(readL, backLeftEdgeOffset) + coord(readR, backRightEdgeOffset)) / 2.0;

    if((theta >= 45 && theta <= 135) || (theta >= 225 && theta <= 315)){
        x = v;
    } else {
        y = v;
    }
}

// Heading error (deg) seen from the back wall, + = robot rotated clockwise from square (LemLib theta goes up).
// Rotating clockwise swings the back left, so the left sensor reads farther than the right.
// Add this to the nearest cardinal heading to get the true heading. Only valid when the back faces a wall.
double backWallHeadingError(){
    const double spacing = backRightEdgeOffset - backLeftEdgeOffset;
    const double diff = backLIn - backRIn;
    return std::atan2(diff, spacing) * 180.0 / M_PI;
}

// call from auton or tester -- bools = which sensors to trust, sets pose from walls
void resetOdom(bool Front, bool Back, bool Left, bool Right){
    // LemLib heading can be negative or outside [0,360); wall branches require 0–360.
    // start from the current pose so any axis a sensor doesn't update keeps its old value
    theta = norm360(chassis.getPose().theta);
    x = chassis.getPose().x;
    y = chassis.getPose().y;

    // back to a wall: the two back sensors give the exact heading, so fix theta before any calc uses it.
    // snap the (slightly drifted) imu heading to the nearest wall angle, then add the angle error from the sensors
    bool headingFixed = false;
    if(Back){
        sampleBack(); // average 10 readings (~0.2 s), the robot should be still
        const double err = backWallHeadingError();
        if(std::fabs(err) < 10){ // >10 deg = bad reading, keep imu heading
            theta = norm360(std::round(theta / 90.0) * 90.0 + err);
            headingFixed = true;
        }
    }

    // each enabled sensor overwrites x or y (whichever wall it faces)
    if(Front){
        calcFront();
    }
    if(Back){
        calcBack(); 
    }
    if(Left){
        calcLeft();
    }
    if(Right){
        calcRight();
    }

    // reset the imu to the true heading too, wait one lemlib update so it doesn't count the jump as a turn
    if(headingFixed){
        imu.set_rotation(theta / DualIMU::SCALE);
        pros::delay(20);
    }

    // write the corrected position back to LemLib (heading only changes if the back sensors fixed it)
    chassis.setPose(x, y, theta);
}