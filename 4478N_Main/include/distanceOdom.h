#pragma once


void calcLeft();
void calcRight();
void calcFront();
void calcBack();
void resetOdom(bool Front, bool Back, bool Left, bool Right);
double mmToInches(double mm);
double backWallHeadingError(); // deg, + = clockwise from square; only valid with the back to a wall
