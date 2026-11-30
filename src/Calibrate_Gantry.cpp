#include "vex.h"

using namespace vex;

// finds home (0, 0) and measures the empty table. Every step is checked, and calibration FAILS (returns false) if one
// doesn't happen, because then the robot doesn't know where it is:
//  1. claw up until the lead screw stops turning (the top). must stop before MOVETIMEOUT
//  2. zero y there and hold it
//  3. carriage to the bumper. the bumper must be pressed
//  4. measure the empty table there (median of 9 readings) = scanHeight. must be a sensible distance
//  5. back toward home fast, then creep until the carriage stops against the home end
//  6. the measured rail length must match CONVERSION_X within CONVTOL percent (if it's short, something stopped the
//     carriage before the real home end)
//  7. zero x there
//  8. open the claw fully and zero it
bool calibrateGantry(double &scanHeight)
{
    char actual[80];
    TouchLED9.off(); // the LED stays off unless there is an error (red) or the sort is done (green)
    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("Calibrating...");
    printf("[CALIBRATION] Starting\n");

    if (!Distance4.installed())
    {
        faultreport("CALIBRATION", "distance sensor on port 9", "no sensor detected", "unplugged or broken cable", false,
                    "stopping: check the sensor cable");
        TouchLED9.on(red);
        return false;
    }

    // 1-2. claw to the top
    // push up at full y speed until it stops, then push AGAIN: if the second push still moves it, the first one
    // stopped early (it only looked stopped), so keep pushing until a push moves it less than TOPCONFIRM mm
    double yStartTurns = yMotor.position(turns);
    bool yTop = false;
    bool yTimedOut = false;
    int pushes = 0;
    while (!yTop && !yTimedOut && pushes < TOPPUSHES)
    {
        double beforeTurns = yMotor.position(turns);
        bool stalled = drivetostall(yMotor, false, YSPEED, MOVETIMEOUT);
        yMotor.stop(hold);
        double movedMM = fabs(yMotor.position(turns) - beforeTurns) * CONVERSION_Y;
        pushes++;
        printf("[CALIBRATION] Claw push %d up: moved %.1f mm\n", pushes, movedMM);
        if (!stalled)
        {
            yTimedOut = true;
        }
        else if (pushes > 1 && movedMM < TOPCONFIRM)
        {
            yTop = true; // pushed again and it didn't go any higher: this is the real top
        }
    }
    if (!yTop)
    {
        if (yTimedOut)
        {
            snprintf(actual, sizeof(actual), "still moving after %d s (raised %.2f turns)", MOVETIMEOUT,
                     yStartTurns - yMotor.position(turns));
        }
        else
        {
            snprintf(actual, sizeof(actual), "still rising after %d pushes (raised %.2f turns)", TOPPUSHES,
                     yStartTurns - yMotor.position(turns));
        }
        faultreport("CALIBRATION", "claw stops at its upper limit", actual, "lead screw slipping or y motor problem",
                    false, "stopping: y = 0 can't be trusted");
        TouchLED9.on(red);
        return false;
    }
    wait(300, msec);
    yMotor.resetPosition();
    yMotor.setPosition(0, turns);
    yMotor.stop(hold); // hold again after zeroing (hold remembers the encoder value from when it was set)
    printf("[CALIBRATION] Claw at its upper limit (raised %.2f turns). y = 0 here\n", yStartTurns - yMotor.position(turns));

    // 3. carriage to the bumper
    timer safetyTimer;
    safetyTimer.clear();
    xMotor.spin(forward, SPEED, percent);
    while (!Bumper7.pressing() && safetyTimer.time(seconds) < MOVETIMEOUT)
    {
        checkestop(); // Touch LED pressed = emergency stop
    }
    xMotor.stop(brake);
    if (!Bumper7.pressing())
    {
        faultreport("CALIBRATION", "bumper pressed at the far end", "bumper never pressed", "carriage blocked or bumper unplugged",
                    false, "stopping");
        TouchLED9.on(red);
        Brain.Screen.setCursor(2, 1);
        Brain.Screen.print("Bumper not reached");
        return false;
    }
    wait(500, msec); // let the carriage stop completely
    double bumperTurns = xMotor.position(turns);
    printf("[CALIBRATION] Bumper pressed\n");

    // 4. the empty table
    double spread = 0;
    scanHeight = readmedian(9, spread);
    printf("[CALIBRATION] Empty table at the bumper: %.1f mm (9 readings spread over %.1f mm)\n", scanHeight, spread);
    if (scanHeight < BASELINEMIN || scanHeight > BASELINEMAX)
    {
        snprintf(actual, sizeof(actual), "%.1f mm", scanHeight);
        faultreport("CALIBRATION", "table reading between BASELINEMIN and BASELINEMAX", actual,
                    "something under the sensor at the bumper end, or sensor fault", false, "stopping");
        TouchLED9.on(red);
        return false;
    }
    if (spread > NOISELIMIT)
    {
        printf("[CALIBRATION] Warning: readings of the still table spread over %.1f mm (more than %d). "
               "Box detection may be unreliable\n", spread, NOISELIMIT);
    }

    // 5. home: fast until XSLOWZONE from home, then creep until it stops against the end
    double fastTurns = (XMAX - XSLOWZONE) / CONVERSION_X;
    safetyTimer.clear();
    xMotor.spin(reverse, SPEED, percent);
    while (bumperTurns - xMotor.position(turns) < fastTurns && safetyTimer.time(seconds) < MOVETIMEOUT)
    {
        checkestop(); // Touch LED pressed = emergency stop
    }
    xMotor.stop(brake);
    bool foundHome = drivetostall(xMotor, false, HOMESPEED, MOVETIMEOUT);
    wait(500, msec); // let the carriage stop completely before zeroing

    // 6. the rail length must make sense
    double railTurns = bumperTurns - xMotor.position(turns);
    double measuredConversion = 0;
    if (railTurns > 0)
    {
        measuredConversion = XMAX / railTurns;
    }
    double offPercent = fabs(measuredConversion - CONVERSION_X) / CONVERSION_X * 100;
    printf("[CALIBRATION] Rail is %.3f turns, so CONVERSION_X measures %.1f (set to %.1f, %.1f%% off)\n", railTurns,
           measuredConversion, (double)CONVERSION_X, offPercent);
    if (!foundHome)
    {
        faultreport("CALIBRATION", "carriage stops against the home end", "still moving at the timeout",
                    "x motor or rack slipping", false, "stopping");
        TouchLED9.on(red);
        return false;
    }
    if (offPercent > CONVTOL)
    {
        snprintf(actual, sizeof(actual), "rail measured %.1f mm/turn, expected %.1f", measuredConversion,
                 (double)CONVERSION_X);
        faultreport("CALIBRATION", "rail length matches CONVERSION_X", actual,
                    "something stopped the carriage before the real home end (or CONVERSION_X is wrong)", false,
                    "stopping: clear the rail. If the rail is clear, set CONVERSION_X to the measured value");
        TouchLED9.on(red);
        Brain.Screen.setCursor(2, 1);
        Brain.Screen.print("Home check failed");
        return false;
    }

    // 7. zero x at home
    xMotor.resetPosition();
    xMotor.setPosition(0, turns);

    // 8. open the claw fully and zero it
    clawres();

    TouchLED9.off();
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("Home ok CONV_X %.1f", measuredConversion);
    printf("[CALIBRATION] Done: home found, table baseline %.1f mm\n", scanHeight);
    return true;
}
