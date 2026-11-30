#include "vex.h"

using namespace vex;

// prints a full diagnostic report for a failure: what was expected, what happened, the live sensor and encoder
// readings, the likely cause, whether it can be recovered, and what the robot does next
void faultreport(const char *stage, const char *expected, const char *actual, const char *cause, bool recoverable,
                 const char *action)
{
    printf("[ERROR] ---------- Fault report (%s) ----------\n", stage);
    printf("[ERROR] Expected:     %s\n", expected);
    printf("[ERROR] Actual:       %s\n", actual);
    printf("[ERROR] Sensor:       distance %.1f mm, bumper %s\n", Distance4.objectDistance(mm),
           Bumper7.pressing() ? "pressed" : "not pressed");
    printf("[ERROR] Encoders:     x %.1f mm, y %.1f mm (0 = top), claw %.0f deg\n", xMotor.position(turns) * CONVERSION_X,
           yMotor.position(turns) * CONVERSION_Y, clawMotor.position(degrees));
    printf("[ERROR] Likely cause: %s\n", cause);
    printf("[ERROR] Recoverable:  %s\n", recoverable ? "yes" : "NO");
    printf("[%s] Action:       %s\n", recoverable ? "RECOVERY" : "SAFETY", action);
}

// stops every motor where it is (the claw motor holds, so a held box doesn't sink) and shows why
// used when continuing could be unsafe: nothing moves after this
void safetystop(const char *reason)
{
    xMotor.stop(brake);
    yMotor.stop(hold);
    clawMotor.stop(brake);
    TouchLED9.on(red);
    Brain.Screen.setCursor(3, 1);
    Brain.Screen.print("SAFETY STOP");
    printf("[SAFETY] All motors stopped: %s\n", reason);
    printf("[SAFETY] The robot will not move again. Check it, then restart the program.\n");
}

// ends the program. if safeToMove, it first raises the claw (verified) and only then goes home, so the claw can't
// drag through the boxes. if the claw can't be verified at the top, it stays where it is
void shutdown(double &x_cur, double &y_cur, bool safeToMove)
{
    if (safeToMove)
    {
        if (raisetotop(y_cur))
        {
            movex(0, SPEED, x_cur);
        }
        else
        {
            printf("[SAFETY] Not going home: the claw could not be verified at the top\n");
        }
    }
    else
    {
        printf("[SAFETY] Not going home: the robot stopped for safety\n");
    }

    xMotor.stop(brake);
    yMotor.stop(hold);
    clawMotor.stop(brake);

    // keep the message on the screen until the Touch LED is pressed
    Brain.Screen.setCursor(4, 1);
    Brain.Screen.print("Press LED to end");
    while (!TouchLED9.pressing())
    {}
    Brain.programStop();
}

// EMERGENCY STOP: stops every motor at once and turns the Touch LED red. once the LED is let go, it raises the claw
// to the top and drives the carriage home, both "until it stops", so it works even if the encoders are off.
// the claw stays closed, so a box it is carrying isn't dropped. then it waits for an LED press and ends the program
void emergencystop()
{
    xMotor.stop(brake);
    yMotor.stop(hold);
    clawMotor.stop(hold);
    TouchLED9.on(red);
    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("EMERGENCY STOP");
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("Going home...");
    printf("[SAFETY] EMERGENCY STOP: Touch LED pressed. Raising the claw, then going home\n");
    while (TouchLED9.pressing())
    {} // wait for the press to end, so the same press doesn't trigger it again on the way home

    drivetostall(yMotor, false, YSPEED, MOVETIMEOUT); // claw up first, so it can't drag through the boxes
    yMotor.stop(hold);
    drivetostall(xMotor, false, HOMESPEED, MOVETIMEOUT * 2);
    xMotor.stop(brake);

    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("At home       ");
    Brain.Screen.setCursor(4, 1);
    Brain.Screen.print("Press LED to end");
    printf("[SAFETY] Emergency stop: at home. Press the Touch LED to end\n");
    while (!TouchLED9.pressing())
    {}
    Brain.programStop();
}

// called inside every motor loop: pressing the Touch LED at any time during a run is an emergency stop
void checkestop()
{
    if (TouchLED9.pressing())
    {
        emergencystop();
    }
}
