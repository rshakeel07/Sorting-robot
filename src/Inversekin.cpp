#include "vex.h"

using namespace vex;

// Inversekin.cpp: moving the gantry. Every move:
// - checks the target is on the gantry before moving
// - starts the motor with spin(), waits in a while loop until it arrives (or MOVETIMEOUT), then stop(brake)
// - updates x_cur / y_cur from the ENCODER (where it really is), not from the target
// - returns true only if it really arrived, so the caller never assumes a move worked

// moves the carriage to x_tar (mm). a forward move also stops if the bumper is pressed
bool movex(double x_tar, double speed, double &x_cur)
{
    if (x_tar < 0 || x_tar > XMAX)
    {
        printf("[SAFETY] movex refused: x = %.1f is outside the rail (0 to %d)\n", x_tar, XMAX);
        return false;
    }
    double target = x_tar / CONVERSION_X;
    double tol = MOVETOL / CONVERSION_X;
    double now = xMotor.position(turns);
    bool reached = fabs(now - target) <= tol;
    timer moveTimer;
    moveTimer.clear();

    if (!reached && now < target)
    {
        xMotor.spin(forward, speed, percent);
        while (xMotor.position(turns) < target - tol && !Bumper7.pressing() && moveTimer.time(seconds) < MOVETIMEOUT)
        {
            checkestop(); // Touch LED pressed = emergency stop
        }
        xMotor.stop(brake);
        // the bumper only counts as arriving when the target is the bumper end
        reached = xMotor.position(turns) >= target - tol || (Bumper7.pressing() && x_tar >= XMAX - 5);
        if (Bumper7.pressing() && !reached)
        {
            printf("[SAFETY] movex: bumper pressed at x = %.1f before reaching %.1f\n",
                   xMotor.position(turns) * CONVERSION_X, x_tar);
        }
    }
    else if (!reached)
    {
        xMotor.spin(reverse, speed, percent);
        while (xMotor.position(turns) > target + tol && moveTimer.time(seconds) < MOVETIMEOUT)
        {
            checkestop(); // Touch LED pressed = emergency stop
        }
        xMotor.stop(brake);
        reached = xMotor.position(turns) <= target + tol;
    }

    x_cur = xMotor.position(turns) * CONVERSION_X;
    if (!reached)
    {
        printf("[ERROR] movex did not arrive: wanted x = %.1f, stopped at %.1f after %.1f s\n", x_tar, x_cur,
               moveTimer.time(seconds));
    }
    if (x_cur < 0)
    {
        x_cur = 0;
    }
    if (x_cur > XMAX)
    {
        x_cur = XMAX;
    }
    return reached;
}

// moves the claw to depth y_tar (mm below the top), then holds it there
bool movey(double y_tar, double &y_cur)
{
    if (y_tar < 0 || y_tar > YMAX)
    {
        printf("[SAFETY] movey refused: y = %.1f is outside 0 to %d\n", y_tar, YMAX);
        return false;
    }
    double target = y_tar / CONVERSION_Y;
    double tol = MOVETOL / CONVERSION_Y;
    double now = yMotor.position(turns);
    bool reached = fabs(now - target) <= tol;
    timer moveTimer;
    moveTimer.clear();

    if (!reached && now < target)
    {
        yMotor.spin(forward, YSPEED, percent);
        while (yMotor.position(turns) < target - tol && moveTimer.time(seconds) < MOVETIMEOUT)
        {
            checkestop(); // Touch LED pressed = emergency stop
        }
        yMotor.stop(brake);
        reached = yMotor.position(turns) >= target - tol;
    }
    else if (!reached)
    {
        yMotor.spin(reverse, YSPEED, percent);
        while (yMotor.position(turns) > target + tol && moveTimer.time(seconds) < MOVETIMEOUT)
        {
            checkestop(); // Touch LED pressed = emergency stop
        }
        yMotor.stop(brake);
        reached = yMotor.position(turns) <= target + tol;
    }
    yMotor.stop(hold); // hold the claw where it is, or its weight slowly turns the lead screw and it sinks

    y_cur = yMotor.position(turns) * CONVERSION_Y;
    if (!reached)
    {
        printf("[ERROR] movey did not arrive: wanted y = %.1f, stopped at %.1f\n", y_tar, y_cur);
    }
    return reached;
}

// moves to (x_tar, y_tar): x first, then y. refuses to move sideways while the claw is down,
// so the claw can never be dragged through the boxes
bool moveto(double x_tar, double y_tar, double &x_cur, double &y_cur, double speed)
{
    bool ok = true;
    if (fabs(x_tar - x_cur) > MOVETOL)
    {
        if (y_cur > MOVETOL)
        {
            printf("[SAFETY] moveto refused to move sideways: the claw is %.1f mm down. Raise it first.\n", y_cur);
            ok = false;
        }
        else
        {
            ok = movex(x_tar, speed, x_cur);
        }
    }
    if (ok)
    {
        ok = movey(y_tar, y_cur);
    }
    return ok;
}

// drives a motor at speed until it runs into something and stops turning, or timeoutSeconds pass
// "stopped turning" = 3 checks in a row (100 ms apart) where it turned less than STALLTURNS
// always drives for STALLMINTIME first, so a slow start isn't mistaken for being stopped
// returns true if it stopped against something, false if it timed out
bool drivetostall(motor &stallMotor, bool forwardDir, double speed, double timeoutSeconds)
{
    timer stallTimer;
    stallTimer.clear();

    if (forwardDir)
    {
        stallMotor.spin(forward, speed, percent);
    }
    else
    {
        stallMotor.spin(reverse, speed, percent);
    }
    wait(STALLMINTIME, seconds);

    double lastPos = stallMotor.position(turns);
    int stoppedChecks = 0; // 100 ms checks in a row where it hardly turned
    while (stoppedChecks < 3 && stallTimer.time(seconds) < timeoutSeconds)
    {
        checkestop(); // Touch LED pressed = emergency stop
        wait(100, msec);
        double nowPos = stallMotor.position(turns);
        if (fabs(nowPos - lastPos) < STALLTURNS)
        {
            stoppedChecks++;
        }
        else
        {
            stoppedChecks = 0;
        }
        lastPos = nowPos;
    }
    stallMotor.stop(brake);

    return stoppedChecks >= 3;
}

// raises the claw until it reaches the real top and the lead screw stops turning, then holds it there
// checks the top it found against the last one (y = 0): stopping more than TOPTOL LOWER than that means something
// blocked it, so it does NOT pretend it's at the top
// if it really reached the top, it re-zeroes y there, so y = 0 always means "all the way up"
// returns true only if the claw is verified at the top. on false, y_cur is where the encoder says it is
bool raisetotop(double &y_cur)
{
    bool stalled = drivetostall(yMotor, false, YSPEED, MOVETIMEOUT);
    yMotor.stop(hold); // keep it up there, or its weight slowly turns the lead screw and it sags down
    double topMM = yMotor.position(turns) * CONVERSION_Y; // this top, measured from the last zero (should be about 0)
    bool atTop = stalled && topMM <= TOPTOL;

    if (atTop)
    {
        wait(300, msec); // let it settle before zeroing
        yMotor.resetPosition();
        yMotor.setPosition(0, turns);
        // hold AGAIN after zeroing: hold remembers the encoder value from when it was set, so the old hold
        // would try to drive the claw to the old value
        yMotor.stop(hold);
        y_cur = 0;
    }
    else
    {
        y_cur = topMM;
        if (!stalled)
        {
            printf("[SAFETY] Raise timed out after %d s: the claw never stopped at the top\n", MOVETIMEOUT);
        }
        else
        {
            printf("[SAFETY] The claw stopped %.1f mm BELOW the last known top: something is blocking it\n", topMM);
        }
    }
    printf("[VERIFY] Claw at the top: %s (sensor reads %.1f mm)\n", atTop ? "yes" : "NO", Distance4.objectDistance(mm));
    return atTop;
}

// quick lift: claw to y = 0 by the encoder (no waiting for it to stall at the top). only if that doesn't arrive does
// it fall back to raisetotop(). every scan still uses raisetotop(), so y = 0 is re-checked before each scan
// returns true if the claw is at the top
bool liftclaw(double &y_cur)
{
    bool atTop = movey(0, y_cur);
    if (!atTop)
    {
        printf("[SAFETY] Quick lift did not arrive: pushing up to the real top\n");
        atTop = raisetotop(y_cur);
    }
    return atTop;
}
