#include "vex.h"

using namespace vex;

// Open and close the claw.
void claw(bool open, double percentage)
{
    const int max = 180;
    double target = (percentage / 100) * max;

    clawMotor.resetPosition();
    timer clawTimer;
    clawTimer.clear();
    if (open)
    {
        clawMotor.spin(forward, SPEED, percent);
        while (clawMotor.position(degrees) < target && clawTimer.time(seconds) < 2)
        {
            checkestop();
        }
    }
    else
    {
        clawMotor.spin(reverse, SPEED, percent);
        while (clawMotor.position(degrees) > -target && clawTimer.time(seconds) < 2)
        {
            checkestop();
        }
    }
    clawMotor.stop(brake);
    if (!open)
    {
        clawMotor.stop(hold);
    }
}

void clawres()
{
    clawMotor.spin(forward, SPEED, percent);
    wait(2, seconds);
    clawMotor.stop(brake);
    clawMotor.resetPosition();
}
