#include "vex.h"

using namespace vex;

// top, bumper, table, home
void calibrateGantry(double &table, double &x_cur)
{
    show("Calibrating");

    // claw up till it stalls
    raisetotop();

    // out to the bumper
    timer bumpTimer;
    bumpTimer.clear();
    xMotor.spin(forward, SPEED, percent);
    while (!Bumper7.pressing() && bumpTimer.time(seconds) < 15)
    {
        checkestop();
    }
    xMotor.stop(brake);
    wait(500, msec);

    // nothing under it here, so this is the table
    table = readtable();

    // back till it stalls, that's x = 0
    drivetostall(xMotor);
    wait(500, msec);
    xMotor.setPosition(0, turns);
    x_cur = 0;

    // claw wide open
    clawres();
    printf("[CAL] table %.1f mm\n", table);
}
