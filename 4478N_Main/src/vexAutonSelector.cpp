#include "devices.h"
#include "vexAutonSelector.h"
#include "vexAuton.h"
#include <string>
using namespace pros;
using namespace lemlib;

const int numAutons = 7; // dial is split into 360/numAutons segments; 7 leaves a 3 degree sliver that maps past the last slot

// ---------- auton selector (rotation sensor) ----------
void displayVEXSelection()
{
    int selection = getAutonSelection(numAutons);

    std::string autonName;
    switch (selection)
    {
    case 0:
        autonName = "Skills";
        break;
    case 1:
        autonName = "Close Alleys";
        break;
    case 2:
        autonName = "Close 3 Pin";
        break;
    case 3:
        autonName = "Far Alleys";
        break;
    case 4:
        autonName = "Far 3 Pin";
        break;
    case 5:
        autonName = "Datalogging Route";
        break;
    case 6:
        autonName = "PID Tuning";
        break;
    default:
        autonName = "Unknown";
    }

    pros::lcd::set_text(1, "Selected: " + autonName);
}

// ---------- run the VEX auton picked on the selector ----------
void runVexAuton()
{
    switch (getAutonSelection(numAutons))
    {
    case 0:
        vexSkills();
        break;
    case 1:
        closeAlleys();
        break;
    case 2:
        close3Pin();
        break;
    case 3:
        farAlleys();
        break;
    case 4:
        far3Pin();
        break;
    case 5:
        dataloggingRoute();
        break;
    case 6:
        PIDtuning();
        break;
    default:
        break;
    }
}
