#include "devices.h"
#include "recfAutonSelector.h"
#include "recfAuton.h"
#include "vexAuton.h"
#include <string>
using namespace pros;
using namespace lemlib;

// Dial is split into 360/numAutons segments (40 degrees each).
const int numAutons = 9;

struct RecfAuton
{
    const char *name;
    void (*run)();
};

static const RecfAuton recfAutons[] = {
    {"Skills", skillsNew},                    // 0
    {"Left 3_4", left3_4},                    // 1
    {"Left 3_4 Alliance", left3_4Alliance},   // 2
    {"Left Toggle", leftToggle},              // 3
    {"Right 3_4", right3_4},                  // 4
    {"Right 3_4 Alliance", right3_4Alliance}, // 5
    {"Right Toggle", rightToggle},            // 6
    {"Elims Left Cup", elimsLeftCup},         // 7
    {"PID Tuning", PIDtuning},                // 8
};
static const int numRecfAutons = sizeof(recfAutons) / sizeof(recfAutons[0]);

// ---------- auton selector (rotation sensor) ----------
void displayRECFSelection()
{
    int selection = getAutonSelection(numAutons);
    std::string autonName = (selection < numRecfAutons) ? recfAutons[selection].name : "PID Tuning";

    pros::lcd::set_text(1, "Selected: " + autonName);
}

// ---------- run the RECF auton picked on the selector ----------
void runRecfAuton()
{
    int selection = getAutonSelection(numAutons);
    if (selection < numRecfAutons)
        recfAutons[selection].run();
    else
        PIDtuning();
}
