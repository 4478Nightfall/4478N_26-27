#include "devices.h"
#include "recfAutonSelector.h"
#include "recfAuton.h"
#include "vexAuton.h"
#include <string>
using namespace pros;
using namespace lemlib;

// Dial is split into 360/numAutons segments (30 degrees each).
// Slots past the last real routine fall back to PID tuning.
const int numAutons = 12;

struct RecfAuton
{
    const char *name;
    void (*run)();
};

static const RecfAuton recfAutons[] = {
    {"Skills", skillsNew},                  // 0
    {"Left 3_4", left3_4},                  // 1
    {"Left 3_4 Alliance", left3_4Alliance}, // 2
    {"Left Toggle", leftToggle},            // 3
    {"Right 3_4", right3_4},                // 4
    {"Right Toggle", rightToggle},          // 5
    {"Elims Right", elimsRight},            // 6
    {"Elims Left", elimsLeft},              // 7
    {"Elims Right Cup", elimsRightCup},     // 8
    {"Elims Left Cup", elimsLeftCup},       // 9
    {"PID Tuning", PIDtuning},              // 10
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
