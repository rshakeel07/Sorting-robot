#include "vex.h"

using namespace vex;

// carriage to x. bumper stops it too
void movex(double x_tar, double &x_cur)
{
    // stay on the rail
    if (x_tar < 0)
    {
        x_tar = 0;
    }
    if (x_tar > XMAX)
    {
        x_tar = XMAX;
    }
    double target = x_tar / CONVERSION_X;
    double tol = 1 / CONVERSION_X;
    timer moveTimer;
    moveTimer.clear();

    if (xMotor.position(turns) < target - tol)
    {
        xMotor.spin(forward, SPEED, percent);
        while (xMotor.position(turns) < target - tol && !Bumper7.pressing() && moveTimer.time(seconds) < 15)
        {
            checkestop();
        }
    }
    else if (xMotor.position(turns) > target + tol)
    {
        xMotor.spin(reverse, SPEED, percent);
        while (xMotor.position(turns) > target + tol && moveTimer.time(seconds) < 15)
        {
            checkestop();
        }
    }
    xMotor.stop(brake);
    x_cur = xMotor.position(turns) * CONVERSION_X;
}

// reverse till it stops moving. top for y, home for x. 30 s, y is slow
void drivetostall(motor &stallMotor)
{
    double last = stallMotor.position(turns);
    int stopped = 0;
    timer stallTimer;
    stallTimer.clear();
    stallMotor.spin(reverse, SPEED, percent);
    while (stopped < 3 && stallTimer.time(seconds) < 30)
    {
        checkestop();
        wait(100, msec);
        double now = stallMotor.position(turns);
        // not moving, and it's had a second to get going
        if (fabs(now - last) < 0.02 && stallTimer.time(seconds) >= 1)
        {
            stopped++;
        }
        else
        {
            stopped = 0;
        }
        last = now;
    }
    stallMotor.stop(brake);
}

// claw all the way up
void raisetotop()
{
    drivetostall(yMotor);
    yMotor.stop(hold);
}

// claw down by dist mm, quits early if it lands on something. returns how far it got
double lowerby(double dist)
{
    double start = yMotor.position(turns);
    double last = start;
    int stopped = 0;
    timer lowerTimer;
    lowerTimer.clear();
    yMotor.spin(forward, SPEED, percent);
    while ((last - start) * CONVERSION_Y < dist - 1 && stopped < 3 && lowerTimer.time(seconds) < 30)
    {
        checkestop();
        wait(100, msec);
        double now = yMotor.position(turns);
        // 3 s grace before calling it stuck
        if (now - last < 0.02 && lowerTimer.time(msec) >= 3000)
        {
            stopped++;
        }
        else
        {
            stopped = 0;
        }
        last = now;
    }
    yMotor.stop(hold);
    return (last - start) * CONVERSION_Y;
}
