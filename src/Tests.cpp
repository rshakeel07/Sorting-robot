#include "vex.h"

using namespace vex;

// Hardware tests, picked from the Brain's test menu when TESTMODE is 1 (include/vex.h).
// Do them in order: tests 1-4 check one part on its own, and tests 5-9 each add one more real function.
// Results go on the Brain screen and are also printed to the console with printf.

// shows "Press LED" on the bottom row, then waits for the Touch LED to be pressed and let go
void waitforled()
{
    Brain.Screen.setCursor(5, 1);
    Brain.Screen.print("Press LED");
    while (!TouchLED9.pressing())
    {}
    while (TouchLED9.pressing())
    {}
}

// spins a motor at TESTSPEED until its encoder reaches targetTurns, or TESTTIMEOUT passes
// if watchBumper is true, a forward move also stops when the bumper is pressed (end of the rail)
// returns how many seconds the move took
double testjog(motor &testMotor, double targetTurns, bool watchBumper)
{
    timer jogTimer;
    jogTimer.clear();

    if (testMotor.position(turns) < targetTurns)
    {
        testMotor.spin(forward, TESTSPEED, percent);
        while (testMotor.position(turns) < targetTurns && jogTimer.time(seconds) < TESTTIMEOUT &&
               !(watchBumper && Bumper7.pressing()))
        {}
    }
    else
    {
        testMotor.spin(reverse, TESTSPEED, percent);
        while (testMotor.position(turns) > targetTurns && jogTimer.time(seconds) < TESTTIMEOUT)
        {}
    }
    testMotor.stop(brake);

    return jogTimer.time(seconds);
}

// asks for the claw to be raised by hand, then runs calibrateGantry()
// returns true if the robot found home, so the integration tests know where they are
bool teststart(double &x_cur, double &y_cur)
{
    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("Raise claw by hand");
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("Hands clear");
    waitforled();

    bool homed = calibrateGantry(); // prints its own messages on rows 1-2
    x_cur = 0;
    y_cur = 0;

    if (!homed)
    {
        Brain.Screen.setCursor(3, 1);
        Brain.Screen.print("Calibrate failed");
        Brain.Screen.setCursor(4, 1);
        Brain.Screen.print("Run test 5 first");
        printf("Calibration failed, test stopped\n");
        waitforled();
    }
    return homed;
}

// raises the claw, then goes home (same order as shutdown(), so the claw doesn't drag through boxes)
void testhome(double &x_cur, double &y_cur)
{
    moveto(x_cur, 0, x_cur, y_cur, TESTSPEED);
    moveto(0, 0, x_cur, y_cur, TESTSPEED);
}

// TEST 1: moves the carriage right (+x, towards the bumper) by TESTTURNSX turns, then back left
// checks the x motor direction, and lets you measure CONVERSION_X with a ruler
void testx()
{
    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("X TEST left/right");
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("Carriage near home");
    Brain.Screen.setCursor(3, 1);
    Brain.Screen.print("Rail clear");
    waitforled();

    xMotor.resetPosition();
    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("Moving +x...");
    double fwdTime = testjog(xMotor, TESTTURNSX, true);
    double fwdTurns = xMotor.position(turns);

    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("Fwd %.2f turns", fwdTurns);
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("Time %.1f s", fwdTime);
    Brain.Screen.setCursor(3, 1);
    if (Bumper7.pressing())
    {
        Brain.Screen.print("Stopped: bumper");
    }
    else if (fwdTime >= TESTTIMEOUT)
    {
        Brain.Screen.print("Stopped: timed out");
    }
    else
    {
        Brain.Screen.print("Reached target");
    }
    Brain.Screen.setCursor(4, 1);
    Brain.Screen.print("Went to bumper end?");
    printf("X test forward: %.2f turns in %.1f s, bumper %d\n", fwdTurns, fwdTime, (int)Bumper7.pressing());
    waitforled();

    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("Moving -x...");
    double backTime = testjog(xMotor, 0, false);

    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("Back at %.2f turns", xMotor.position(turns));
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("Time %.1f s", backTime);
    Brain.Screen.setCursor(3, 1);
    Brain.Screen.print("Ruler: mm moved");
    Brain.Screen.setCursor(4, 1);
    Brain.Screen.print("CONV_X = turns / mm");
    printf("X test back: at %.2f turns in %.1f s\n", xMotor.position(turns), backTime);
    waitforled();
}

// TEST 2: lowers the claw (+y) by TESTTURNSY turns, then raises it back up
// checks the y motor direction, and lets you measure CONVERSION_Y with a ruler
// if the claw goes UP first, the motor direction is wrong: stop the program before it hits the top
void testy()
{
    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("Y TEST up/down");
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("Claw a bit below top");
    Brain.Screen.setCursor(3, 1);
    Brain.Screen.print("Nothing under claw");
    waitforled();

    yMotor.resetPosition();
    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("Moving down...");
    double downTime = testjog(yMotor, TESTTURNSY, false);
    double downTurns = yMotor.position(turns);

    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("Down %.2f turns", downTurns);
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("Time %.1f s", downTime);
    Brain.Screen.setCursor(3, 1);
    if (downTime >= TESTTIMEOUT)
    {
        Brain.Screen.print("Stopped: timed out");
    }
    else
    {
        Brain.Screen.print("Reached target");
    }
    Brain.Screen.setCursor(4, 1);
    Brain.Screen.print("Did claw go DOWN?");
    printf("Y test down: %.2f turns in %.1f s\n", downTurns, downTime);
    waitforled();

    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("Moving up...");
    double upTime = testjog(yMotor, 0, false);

    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("Back at %.2f turns", yMotor.position(turns));
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("Time %.1f s", upTime);
    Brain.Screen.setCursor(3, 1);
    Brain.Screen.print("Ruler: mm moved");
    Brain.Screen.setCursor(4, 1);
    Brain.Screen.print("CONV_Y = turns / mm");
    printf("Y test up: at %.2f turns in %.1f s\n", yMotor.position(turns), upTime);
    waitforled();
}

// TEST 3: resets the claw, closes it, opens it, then closes it on a box held in it
// the last close should stop by timing out, which shows CLAWTIMEOUT works when a box blocks the claw
void testclaw()
{
    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("CLAW TEST");
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("Claw empty");
    waitforled();

    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("Opening (2 s)...");
    clawres();

    timer clawTestTimer;
    for (int step = 1; step <= 3; step++)
    {
        bool open = step == 2; // 1 = close empty, 2 = open, 3 = close on a box
        if (step == 3)
        {
            Brain.Screen.clearScreen();
            Brain.Screen.setCursor(1, 1);
            Brain.Screen.print("Hold a box in claw");
            waitforled();
        }

        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        if (open)
        {
            Brain.Screen.print("Opening...");
        }
        else
        {
            Brain.Screen.print("Closing...");
        }
        clawTestTimer.clear();
        claw(open, TESTSPEED, TESTCLAWPERCENT);
        double clawTime = clawTestTimer.time(seconds);
        double clawDeg = clawMotor.position(degrees);

        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("Moved %.0f deg", clawDeg);
        Brain.Screen.setCursor(2, 1);
        Brain.Screen.print("Target %.0f deg", TESTCLAWPERCENT / 100.0 * 180);
        Brain.Screen.setCursor(3, 1);
        Brain.Screen.print("Time %.1f s", clawTime);
        Brain.Screen.setCursor(4, 1);
        if (clawTime >= CLAWTIMEOUT)
        {
            Brain.Screen.print("Stopped: timed out");
        }
        else
        {
            Brain.Screen.print("Reached target");
        }
        printf("Claw test step %d (open %d): %.0f deg in %.1f s\n", step, (int)open, clawDeg, clawTime);
        waitforled();
    }

    // let go of the box
    claw(true, TESTSPEED, TESTCLAWPERCENT);
}

// TEST 4: shows live sensor and encoder readings until the Touch LED is pressed
// move the carriage, claw and boxes by hand to tune SCANHEIGHT, BOXTHRESHOLD and HOMEBRIGHTNESS
void testsensors()
{
    Optical3.setLight(ledState::off); // same as calibration, so brightness readings match
    xMotor.resetPosition();
    yMotor.resetPosition();
    clawMotor.resetPosition();

    while (!TouchLED9.pressing())
    {
        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("Dist %.0f mm", Distance4.objectDistance(mm));
        Brain.Screen.setCursor(2, 1);
        Brain.Screen.print("Bright %.0f", Optical3.brightness());
        Brain.Screen.setCursor(3, 1);
        Brain.Screen.print("Bumper %d", (int)Bumper7.pressing());
        Brain.Screen.setCursor(4, 1);
        Brain.Screen.print("X %.1f Y %.1f turns", xMotor.position(turns), yMotor.position(turns));
        Brain.Screen.setCursor(5, 1);
        Brain.Screen.print("Claw %.0f d LED=exit", clawMotor.position(degrees));
        wait(200, msec);
    }
    while (TouchLED9.pressing())
    {}
}

// TEST 5: runs calibrateGantry() on its own
void testcalibrate()
{
    double x_cur = 0;
    double y_cur = 0;
    bool homed = teststart(x_cur, y_cur);

    if (homed)
    {
        Brain.Screen.setCursor(3, 1);
        Brain.Screen.print("PASS");
        Brain.Screen.setCursor(4, 1);
        Brain.Screen.print("Carriage at home?");
        printf("Calibration passed\n");
        waitforled();
    }
}

// TEST 6: calibrates, then uses moveto() to visit a few points, showing where it thinks it is
// measure the real position with a ruler to check CONVERSION_X, CONVERSION_Y, XMAX and YMAX
void testmoveto()
{
    double x_cur = 0;
    double y_cur = 0;

    if (teststart(x_cur, y_cur))
    {
        // middle of the rail at the top, halfway down, back up, then home
        double targetX[4] = {XMAX / 2.0, XMAX / 2.0, XMAX / 2.0, 0};
        double targetY[4] = {0, YMAX / 2.0, 0, 0};

        for (int i = 0; i < 4; i++)
        {
            Brain.Screen.clearScreen();
            Brain.Screen.setCursor(1, 1);
            Brain.Screen.print("Going to %.0f, %.0f", targetX[i], targetY[i]);
            moveto(targetX[i], targetY[i], x_cur, y_cur, TESTSPEED);

            double encX = xMotor.position(turns) / CONVERSION_X;
            double encY = yMotor.position(turns) / CONVERSION_Y;
            Brain.Screen.clearScreen();
            Brain.Screen.setCursor(1, 1);
            Brain.Screen.print("Target %.0f, %.0f mm", targetX[i], targetY[i]);
            Brain.Screen.setCursor(2, 1);
            Brain.Screen.print("Cur %.0f, %.0f mm", x_cur, y_cur);
            Brain.Screen.setCursor(3, 1);
            Brain.Screen.print("Enc %.0f, %.0f mm", encX, encY);
            Brain.Screen.setCursor(4, 1);
            Brain.Screen.print("Check with ruler");
            printf("moveto test: target (%.1f, %.1f), cur (%.1f, %.1f), encoder (%.1f, %.1f) mm\n",
                   targetX[i], targetY[i], x_cur, y_cur, encX, encY);
            waitforled();
        }
    }
}

// TEST 7: calibrates, scans once with dataCollection(), and lists every box it found
// compare the x and heights with a ruler to check SCANSPEED, SCANHEIGHT and BOXTHRESHOLD
void testscan()
{
    double x_cur = 0;
    double y_cur = 0;

    if (teststart(x_cur, y_cur))
    {
        double boxes[ARRLENGTH][2];
        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("Scanning...");
        int m = dataCollection(boxes, true, x_cur, y_cur);

        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("Found %d boxes", m);
        printf("Scan test: found %d boxes\n", m);
        for (int i = 0; i < m; i++)
        {
            if (i < 3) // only 3 rows left on the screen; the console gets every box
            {
                Brain.Screen.setCursor(i + 2, 1);
                Brain.Screen.print("%d: x%.0f h%.0f mm", i + 1, boxes[i][0], boxes[i][1]);
            }
            printf("Box %d: x = %.1f mm, height = %.1f mm\n", i + 1, boxes[i][0], boxes[i][1]);
        }
        waitforled();

        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("Going home...");
        testhome(x_cur, y_cur);
    }
}

// TEST 8: calibrates, scans, picks up the first box and puts it back in the same place,
// then scans again to check the box didn't move
void testpickup()
{
    double x_cur = 0;
    double y_cur = 0;

    if (teststart(x_cur, y_cur))
    {
        double boxes[ARRLENGTH][2];
        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("Scanning...");
        int m = dataCollection(boxes, true, x_cur, y_cur);

        if (m == 0)
        {
            Brain.Screen.clearScreen();
            Brain.Screen.setCursor(1, 1);
            Brain.Screen.print("No boxes found");
            Brain.Screen.setCursor(2, 1);
            Brain.Screen.print("Run test 7 first");
            printf("Pickup test: no boxes found\n");
            waitforled();
        }
        else
        {
            double boxX = boxes[0][0];
            double boxHeight = boxes[0][1];
            Brain.Screen.clearScreen();
            Brain.Screen.setCursor(1, 1);
            Brain.Screen.print("Picking up box 1");
            Brain.Screen.setCursor(2, 1);
            Brain.Screen.print("x%.0f h%.0f mm", boxX, boxHeight);
            pickupandplace(boxX, boxHeight, x_cur, y_cur, boxX, YMAX - boxHeight);

            Brain.Screen.clearScreen();
            Brain.Screen.setCursor(1, 1);
            Brain.Screen.print("Did it grip and");
            Brain.Screen.setCursor(2, 1);
            Brain.Screen.print("put the box back?");
            waitforled();

            // scan again from home to see where the box ended up
            Brain.Screen.clearScreen();
            Brain.Screen.setCursor(1, 1);
            Brain.Screen.print("Rescanning...");
            moveto(0, 0, x_cur, y_cur, TESTSPEED);
            int mAfter = dataCollection(boxes, true, x_cur, y_cur);

            Brain.Screen.clearScreen();
            Brain.Screen.setCursor(1, 1);
            Brain.Screen.print("Boxes %d -> %d", m, mAfter);
            Brain.Screen.setCursor(2, 1);
            Brain.Screen.print("Before x%.0f h%.0f", boxX, boxHeight);
            if (mAfter > 0)
            {
                Brain.Screen.setCursor(3, 1);
                Brain.Screen.print("After  x%.0f h%.0f", boxes[0][0], boxes[0][1]);
                Brain.Screen.setCursor(4, 1);
                Brain.Screen.print("Moved %.0f mm", boxes[0][0] - boxX);
            }
            printf("Pickup test: %d boxes before, %d after\n", m, mAfter);
            printf("Box 1 before: x = %.1f, h = %.1f mm\n", boxX, boxHeight);
            if (mAfter > 0)
            {
                printf("Box 1 after:  x = %.1f, h = %.1f mm\n", boxes[0][0], boxes[0][1]);
            }
            waitforled();
        }

        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("Going home...");
        testhome(x_cur, y_cur);
    }
}

// TEST 9: the whole thing: calibrate, scan, sorting() and verifysort(), showing each stage's result
// like the real program, but it stays in the test menu afterwards
void testsort()
{
    double x_cur = 0;
    double y_cur = 0;

    if (teststart(x_cur, y_cur))
    {
        double boxes[ARRLENGTH][2];
        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("Scanning...");
        int m = dataCollection(boxes, true, x_cur, y_cur);
        printf("Sort test: found %d boxes\n", m);

        bool sorted = false;
        bool verified = false;
        if (m > 0)
        {
            Brain.Screen.clearScreen();
            Brain.Screen.setCursor(1, 1);
            Brain.Screen.print("Sorting %d boxes...", m);
            moveto(0, 0, x_cur, y_cur, TESTSPEED);
            sorted = sorting(boxes, m, x_cur, y_cur);

            if (sorted)
            {
                Brain.Screen.clearScreen();
                Brain.Screen.setCursor(1, 1);
                Brain.Screen.print("Verifying...");
                verified = verifysort(m, x_cur, y_cur);
            }
        }

        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("Boxes found: %d", m);
        Brain.Screen.setCursor(2, 1);
        Brain.Screen.print("Sorting: %s", sorted ? "done" : "FAILED");
        Brain.Screen.setCursor(3, 1);
        Brain.Screen.print("Verify: %s", verified ? "PASS" : "FAIL");
        if (verified)
        {
            TouchLED9.on(green);
        }
        else
        {
            TouchLED9.on(orange);
        }
        printf("Sort test: sorted %d, verified %d\n", (int)sorted, (int)verified);
        waitforled();

        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("Going home...");
        testhome(x_cur, y_cur);
    }
}

// the test menu: left/right Brain buttons pick a test, the check button runs it
void runtests()
{
    const int numTests = 10;
    const char *names[numTests] = {"1 X left/right", "2 Y up/down", "3 Claw", "4 Sensor readings",
                                   "5 Calibrate", "6 Move to points", "7 Scan boxes", "8 Pick up 1 box",
                                   "9 Full sort", "Exit tests"};
    int choice = 0;
    bool done = false;

    while (!done)
    {
        TouchLED9.on(blue);
        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("TEST MENU");
        Brain.Screen.setCursor(2, 1);
        Brain.Screen.print("> %s", names[choice]);
        Brain.Screen.setCursor(4, 1);
        Brain.Screen.print("Left/Right: pick");
        Brain.Screen.setCursor(5, 1);
        Brain.Screen.print("Check: run");

        while (!Brain.buttonLeft.pressing() && !Brain.buttonRight.pressing() && !Brain.buttonCheck.pressing())
        {}
        bool left = Brain.buttonLeft.pressing();
        bool right = Brain.buttonRight.pressing();
        while (Brain.buttonLeft.pressing() || Brain.buttonRight.pressing() || Brain.buttonCheck.pressing())
        {} // wait for the button to be let go

        if (left)
        {
            choice = (choice + numTests - 1) % numTests;
        }
        else if (right)
        {
            choice = (choice + 1) % numTests;
        }
        else
        {
            TouchLED9.off();
            printf("--- Running test: %s ---\n", names[choice]);
            if (choice == 0)
            {
                testx();
            }
            else if (choice == 1)
            {
                testy();
            }
            else if (choice == 2)
            {
                testclaw();
            }
            else if (choice == 3)
            {
                testsensors();
            }
            else if (choice == 4)
            {
                testcalibrate();
            }
            else if (choice == 5)
            {
                testmoveto();
            }
            else if (choice == 6)
            {
                testscan();
            }
            else if (choice == 7)
            {
                testpickup();
            }
            else if (choice == 8)
            {
                testsort();
            }
            else
            {
                done = true;
            }

            // every test ends with the motors stopped, in case one was left running
            xMotor.stop(brake);
            yMotor.stop(brake);
            clawMotor.stop(brake);
        }
    }

    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("Tests done");
}
