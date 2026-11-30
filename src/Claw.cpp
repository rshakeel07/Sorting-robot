#include "vex.h"

using namespace vex;

// opens (open = true) or closes the claw by percentage of its maximum angle, at speed
// measured from where the claw is now. stops after CLAWTIMEOUT seconds if something (a box) blocks it,
// so it never keeps pushing against a box
void claw(bool open, double speed, double percentage)
{
    const int max = 180; // max claw angle
    double target = (percentage / 100) * max;

    clawMotor.resetPosition(); // measure the move from where the claw is now
    timer clawTimer;
    clawTimer.clear();
    if (open)
    {
        clawMotor.spin(forward, speed, percent);
        while (clawMotor.position(degrees) < target && clawTimer.time(seconds) < CLAWTIMEOUT)
        {
            checkestop(); // Touch LED pressed = emergency stop
        }
    }
    else
    {
        clawMotor.spin(reverse, speed, percent);
        while (clawMotor.position(degrees) > -target && clawTimer.time(seconds) < CLAWTIMEOUT)
        {
            checkestop(); // Touch LED pressed = emergency stop
        }
    }
    clawMotor.stop(brake);
    if (!open)
    {
        clawMotor.stop(hold); // keep squeezing the box so it can't slip out while it is lifted
    }
}

// opens the claw fully (drives it open for 2 seconds against its stop), then sets that as the zero position
void clawres()
{
    clawMotor.spin(forward, SPEED, percent);
    wait(2, seconds);
    clawMotor.stop(brake);
    clawMotor.resetPosition();
}
