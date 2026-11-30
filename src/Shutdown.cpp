#include "vex.h"

using namespace vex;

// LED pressed mid run = e-stop
void checkestop()
{
    if (TouchLED9.pressing())
    {
        estop();
    }
}

// everything off, red. press again to quit
void estop()
{
    xMotor.stop(brake);
    yMotor.stop(hold);
    clawMotor.stop(hold);
    TouchLED9.on(red);
    show("E-STOP");
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("Press LED to end");
    printf("[ESTOP] stopped\n");
    while (TouchLED9.pressing())
    {}
    while (!TouchLED9.pressing())
    {}
    Brain.programStop();
}

// claw up, home, green. press to quit
void finish(double &x_cur)
{
    raisetotop();
    movex(0, x_cur);
    TouchLED9.on(green);
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("Press LED to end");
    while (!TouchLED9.pressing())
    {}
    Brain.programStop();
}
