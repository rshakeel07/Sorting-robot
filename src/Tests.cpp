#include "vex.h"

using namespace vex;

// Hardware tests, picked from the Brain's test menu when TESTMODE is 1 (include/vex.h).
// Do them in order: 1-4 check one part on its own, 5-12 each add one more real function.
// Results go on the Brain screen and are printed to the terminal.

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

// spins a motor at SPEED until its encoder reaches targetTurns, or MOVETIMEOUT passes
// if watchBumper is true, a forward move also stops when the bumper is pressed (end of the rail)
// returns how many seconds the move took
double testjog(motor &testMotor, double targetTurns, bool watchBumper)
{
    timer jogTimer;
    jogTimer.clear();
    if (testMotor.position(turns) < targetTurns)
    {
        testMotor.spin(forward, SPEED, percent);
        while (testMotor.position(turns) < targetTurns && jogTimer.time(seconds) < MOVETIMEOUT &&
               !(watchBumper && Bumper7.pressing()))
        {}
    }
    else
    {
        testMotor.spin(reverse, SPEED, percent);
        while (testMotor.position(turns) > targetTurns && jogTimer.time(seconds) < MOVETIMEOUT)
        {}
    }
    testMotor.stop(brake);
    return jogTimer.time(seconds);
}

// asks for hands clear, then runs calibrateGantry() (which raises the claw itself)
// returns true if the robot found home, so the later tests know where they are
bool teststart(double &x_cur, double &y_cur, double &scanHeight)
{
    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("Claw rises itself");
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("Hands clear");
    waitforled();

    bool homed = calibrateGantry(scanHeight); // prints its own messages on rows 1-2
    x_cur = 0;
    y_cur = 0;
    if (!homed)
    {
        Brain.Screen.setCursor(3, 1);
        Brain.Screen.print("Calibrate failed");
        Brain.Screen.setCursor(4, 1);
        Brain.Screen.print("See terminal");
        printf("[ERROR] Calibration failed, test stopped\n");
        waitforled();
    }
    return homed;
}

// raises the claw (verified), then goes home. stays put if the claw can't be verified at the top
void testhome(double &x_cur, double &y_cur)
{
    if (raisetotop(y_cur))
    {
        movex(0, SPEED, x_cur);
    }
}

// TEST 1: moves the carriage +x (towards the bumper) by TESTTURNS turns, then back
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
    double fwdTime = testjog(xMotor, TESTTURNS, true);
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
    else if (fwdTime >= MOVETIMEOUT)
    {
        Brain.Screen.print("Stopped: timed out");
    }
    else
    {
        Brain.Screen.print("Reached target");
    }
    Brain.Screen.setCursor(4, 1);
    Brain.Screen.print("Went to bumper end?");
    printf("[INIT] X test forward: %.2f turns in %.1f s, bumper %d\n", fwdTurns, fwdTime, (int)Bumper7.pressing());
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
    Brain.Screen.print("CONV_X = mm / turns");
    printf("[INIT] X test back: at %.2f turns in %.1f s\n", xMotor.position(turns), backTime);
    waitforled();
}

// TEST 2: lowers the claw (+y) by TESTTURNS turns, then raises it back up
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
    double downTime = testjog(yMotor, TESTTURNS, false);
    double downTurns = yMotor.position(turns);

    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("Down %.2f turns", downTurns);
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("Time %.1f s", downTime);
    Brain.Screen.setCursor(3, 1);
    if (downTime >= MOVETIMEOUT)
    {
        Brain.Screen.print("Stopped: timed out");
    }
    else
    {
        Brain.Screen.print("Reached target");
    }
    Brain.Screen.setCursor(4, 1);
    Brain.Screen.print("Did claw go DOWN?");
    printf("[INIT] Y test down: %.2f turns in %.1f s\n", downTurns, downTime);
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
    Brain.Screen.print("CONV_Y = mm / turns");
    printf("[INIT] Y test up: at %.2f turns in %.1f s\n", yMotor.position(turns), upTime);
    waitforled();
}

// TEST 3: resets the claw, closes it, opens it, then closes it on a box held in it
// the last close should stop by timing out, which shows CLAWTIMEOUT works when a box blocks the claw
// also measure how far the fully open jaws reach each side of the claw's centre: that's CLAWHALFWIDTH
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
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("Measure open reach");
    Brain.Screen.setCursor(3, 1);
    Brain.Screen.print("= CLAWHALFWIDTH");
    printf("[INIT] Claw fully open: measure jaw reach each side of centre (CLAWHALFWIDTH, now %d mm)\n", CLAWHALFWIDTH);
    waitforled();

    // the pickup opening: closes CLAWPRECLOSE from fully open, like the pickup does before lowering.
    // measure the gap between the jaws: it should be about BOXWIDTH + 10 mm. too wide = raise CLAWPRECLOSE
    claw(false, SPEED, CLAWPRECLOSE);
    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("Pickup opening");
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("Gap should be %d mm", BOXWIDTH + 10);
    Brain.Screen.setCursor(3, 1);
    Brain.Screen.print("CLAWPRECLOSE %d", CLAWPRECLOSE);
    printf("[INIT] Pickup opening (CLAWPRECLOSE %d%%): measure the gap between the jaws, aim for %d mm. "
           "Too wide = raise CLAWPRECLOSE, too narrow = lower it\n", CLAWPRECLOSE, BOXWIDTH + 10);
    waitforled();
    clawres(); // fully open again for the rest of the test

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
        claw(open, SPEED, CLAWCLOSE);
        double clawTime = clawTestTimer.time(seconds);
        double clawDeg = clawMotor.position(degrees);

        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("Moved %.0f deg", clawDeg);
        Brain.Screen.setCursor(2, 1);
        Brain.Screen.print("Target %.0f deg", CLAWCLOSE / 100.0 * 180);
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
        printf("[INIT] Claw test step %d (open %d): %.0f deg in %.1f s\n", step, (int)open, clawDeg, clawTime);
        waitforled();
    }

    // let go of the box
    claw(true, SPEED, CLAWCLOSE);
}

// TEST 4: shows live sensor and encoder readings until the Touch LED is pressed
// "Med" is the median of 5 readings and "spread" how much they vary: hold the sensor over the still table to see
// the noise (should be well under BOXEXIT), and over a box to see the drop
void testsensors()
{
    xMotor.resetPosition();
    yMotor.resetPosition();
    clawMotor.resetPosition();

    while (!TouchLED9.pressing())
    {
        double spread = 0;
        double med = readmedian(5, spread);
        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("Dist %.0f mm %s", Distance4.objectDistance(mm), Distance4.installed() ? "" : "NO SENSOR");
        Brain.Screen.setCursor(2, 1);
        Brain.Screen.print("Med %.0f spread %.0f", med, spread);
        Brain.Screen.setCursor(3, 1);
        Brain.Screen.print("Bumper %d", (int)Bumper7.pressing());
        Brain.Screen.setCursor(4, 1);
        Brain.Screen.print("X %.1f Y %.1f turns", xMotor.position(turns), yMotor.position(turns));
        Brain.Screen.setCursor(5, 1);
        Brain.Screen.print("Claw %.0f d LED=exit", clawMotor.position(degrees));
        wait(100, msec);
    }
    while (TouchLED9.pressing())
    {}
}

// TEST 5: runs calibrateGantry() on its own
void testcalibrate()
{
    double x_cur = 0;
    double y_cur = 0;
    double scanHeight = 0;
    if (teststart(x_cur, y_cur, scanHeight))
    {
        Brain.Screen.setCursor(3, 1);
        Brain.Screen.print("PASS");
        Brain.Screen.setCursor(4, 1);
        Brain.Screen.print("Table %.0f mm", scanHeight);
        printf("[CALIBRATION] Test passed\n");
        waitforled();
    }
}

// TEST 6: calibrates, then uses moveto() to visit a few points, showing where it thinks it is
// measure the real position with a ruler to check CONVERSION_X, CONVERSION_Y, XMAX and YMAX
void testmoveto()
{
    double x_cur = 0;
    double y_cur = 0;
    double scanHeight = 0;
    if (teststart(x_cur, y_cur, scanHeight))
    {
        // middle of the rail at the top, halfway down, back up, then home
        double targetX[4] = {XMAX / 2.0, XMAX / 2.0, XMAX / 2.0, 0};
        double targetY[4] = {0, YMAX / 2.0, 0, 0};
        for (int i = 0; i < 4; i++)
        {
            Brain.Screen.clearScreen();
            Brain.Screen.setCursor(1, 1);
            Brain.Screen.print("Going to %.0f, %.0f", targetX[i], targetY[i]);
            bool arrived = moveto(targetX[i], targetY[i], x_cur, y_cur, SPEED);

            Brain.Screen.clearScreen();
            Brain.Screen.setCursor(1, 1);
            Brain.Screen.print("Target %.0f, %.0f mm", targetX[i], targetY[i]);
            Brain.Screen.setCursor(2, 1);
            Brain.Screen.print("Enc %.0f, %.0f mm", x_cur, y_cur);
            Brain.Screen.setCursor(3, 1);
            Brain.Screen.print(arrived ? "Arrived" : "DID NOT ARRIVE");
            Brain.Screen.setCursor(4, 1);
            Brain.Screen.print("Check with ruler");
            printf("[INIT] moveto test: target (%.1f, %.1f), encoder (%.1f, %.1f) mm, %s\n", targetX[i], targetY[i], x_cur,
                   y_cur, arrived ? "arrived" : "DID NOT ARRIVE");
            waitforled();
        }
    }
}

// TEST 7: calibrates, scans forward (home -> bumper) and then backward, and compares the two
// both should give the same x for each box (within a few mm) if SENSORLAGMS is right:
// reverse x bigger than forward x = raise SENSORLAGMS, smaller = lower it
// check the heights and widths with a ruler too
void testscan()
{
    double x_cur = 0;
    double y_cur = 0;
    double scanHeight = 0;
    if (teststart(x_cur, y_cur, scanHeight))
    {
        double fwd[ARRLENGTH][BOXDATA];
        double rev[ARRLENGTH][BOXDATA];
        int fwdStatus = SCAN_OK;
        int revStatus = SCAN_OK;
        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("Scanning fwd...");
        int nf = dataCollection(fwd, true, x_cur, y_cur, scanHeight, fwdStatus);
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("Scanning back...");
        int nr = dataCollection(rev, false, x_cur, y_cur, scanHeight, revStatus);

        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("Fwd %d, back %d boxes", nf, nr);
        printf("[PERCEPTION] Forward scan %s (%d), reverse scan %s (%d)\n", scanstatusname(fwdStatus), nf,
               scanstatusname(revStatus), nr);
        for (int i = 0; i < nf; i++)
        {
            // the reverse scan lists boxes from the bumper end, so match each forward box to the closest reverse one
            int k = chooseobject(rev, nr, fwd[i][BOXX], -1);
            if (i < 3)
            {
                Brain.Screen.setCursor(i + 2, 1);
                Brain.Screen.print("x%.0f h%.0f w%.0f", fwd[i][BOXX], fwd[i][BOXH], fwd[i][BOXW]);
            }
            if (k >= 0)
            {
                printf("[PERCEPTION] Box %d: forward x=%.1f, reverse x=%.1f (difference %.1f mm), heights %.1f / %.1f\n",
                       i + 1, fwd[i][BOXX], rev[k][BOXX], rev[k][BOXX] - fwd[i][BOXX], fwd[i][BOXH], rev[k][BOXH]);
            }
        }
        waitforled();
        testhome(x_cur, y_cur);
    }
}

// TEST 8: calibrates, scans, then checks spots with spotclear() (destination checking), without moving any box:
// - each box's own position must come out BLOCKED
// - each zone target is reported clear or blocked: compare with where the boxes really are
void testspot()
{
    double x_cur = 0;
    double y_cur = 0;
    double scanHeight = 0;
    if (teststart(x_cur, y_cur, scanHeight))
    {
        double boxes[ARRLENGTH][BOXDATA];
        int scanStatus = SCAN_OK;
        int m = dataCollection(boxes, true, x_cur, y_cur, scanHeight, scanStatus);
        int wrong = 0;
        for (int i = 0; i < m && i < MAXBOXES; i++)
        {
            if (spotclear(boxes[i][BOXX], BOXWIDTH, -1, x_cur, y_cur, scanHeight))
            {
                wrong++;
                printf("[ERROR] Spot test: the box at x=%.1f was NOT detected by the destination check\n", boxes[i][BOXX]);
            }
        }
        if (m >= 1 && m <= MAXBOXES)
        {
            double targets[MAXBOXES];
            double accept = 0;
            computetargets(m, targets, accept);
            for (int r = 0; r < m; r++)
            {
                bool clear = spotclear(targets[r], CLAWHALFWIDTH + BOXWIDTH / 2.0 + BUFFER, -1, x_cur, y_cur, scanHeight);
                printf("[PLACEMENT] Spot test: zone %d target x=%.1f is %s\n", r + 1, targets[r], clear ? "clear" : "blocked");
            }
        }
        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("Boxes %d", m);
        Brain.Screen.setCursor(2, 1);
        Brain.Screen.print(wrong == 0 ? "Boxes all detected" : "MISSED a box");
        Brain.Screen.setCursor(3, 1);
        Brain.Screen.print("Zones: see terminal");
        waitforled();
        testhome(x_cur, y_cur);
    }
}

// TEST 9: calibrates, scans, picks up the first box and puts it back where it was
void testpickup()
{
    double x_cur = 0;
    double y_cur = 0;
    double scanHeight = 0;
    if (teststart(x_cur, y_cur, scanHeight))
    {
        double boxes[ARRLENGTH][BOXDATA];
        int scanStatus = SCAN_OK;
        int m = dataCollection(boxes, true, x_cur, y_cur, scanHeight, scanStatus);
        int moved = MOVE_NOTFOUND;
        if (m == 0 || scanStatus != SCAN_OK)
        {
            Brain.Screen.clearScreen();
            Brain.Screen.setCursor(1, 1);
            Brain.Screen.print("Scan: %d boxes", m);
            Brain.Screen.setCursor(2, 1);
            Brain.Screen.print("%s", scanstatusname(scanStatus));
            waitforled();
        }
        else
        {
            double boxX = boxes[0][BOXX];
            double boxH = boxes[0][BOXH];
            Brain.Screen.clearScreen();
            Brain.Screen.setCursor(1, 1);
            Brain.Screen.print("Picking up box 1");
            Brain.Screen.setCursor(2, 1);
            Brain.Screen.print("x%.0f h%.0f mm", boxX, boxH);
            double landedX = -1;
            moved = pickupandplace(boxX, boxH, boxes[0][BOXT], boxX, true, x_cur, y_cur, scanHeight, landedX);

            Brain.Screen.clearScreen();
            Brain.Screen.setCursor(1, 1);
            Brain.Screen.print("%s", movestatusname(moved));
            if (moved == MOVE_OK)
            {
                Brain.Screen.setCursor(2, 1);
                Brain.Screen.print("Landed x%.0f (%.0f off)", landedX, landedX - boxX);
            }
            printf("[PICKUP] Pickup test: %s\n", movestatusname(moved));
            waitforled();
        }
        if (moved != MOVE_UNSAFE)
        {
            testhome(x_cur, y_cur);
        }
    }
}

// TEST 10: calibrates, scans, then picks up every box it found, one at a time, and puts each back where it was
void testpickupall()
{
    double x_cur = 0;
    double y_cur = 0;
    double scanHeight = 0;
    if (teststart(x_cur, y_cur, scanHeight))
    {
        double boxes[ARRLENGTH][BOXDATA];
        int scanStatus = SCAN_OK;
        int m = dataCollection(boxes, true, x_cur, y_cur, scanHeight, scanStatus);
        int good = 0;
        bool unsafe = false;
        for (int i = 0; i < m && i < MAXBOXES && !unsafe && scanStatus == SCAN_OK; i++)
        {
            Brain.Screen.clearScreen();
            Brain.Screen.setCursor(1, 1);
            Brain.Screen.print("Box %d of %d", i + 1, m);
            double landedX = -1;
            int moved = pickupandplace(boxes[i][BOXX], boxes[i][BOXH], boxes[i][BOXT], boxes[i][BOXX], true, x_cur, y_cur, scanHeight,
                                       landedX);
            printf("[PICKUP] Box %d at x=%.1f: %s\n", i + 1, boxes[i][BOXX], movestatusname(moved));
            if (moved == MOVE_OK)
            {
                good++;
            }
            unsafe = moved == MOVE_UNSAFE;
        }
        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("OK %d of %d", good, m);
        Brain.Screen.setCursor(2, 1);
        Brain.Screen.print("%s", unsafe ? "SAFETY STOP" : "See terminal");
        waitforled();
        if (!unsafe)
        {
            testhome(x_cur, y_cur);
        }
    }
}

// TEST 11: calibrates, scans and prints the whole plan, WITHOUT moving any box (check it makes sense first)
void testplan()
{
    double x_cur = 0;
    double y_cur = 0;
    double scanHeight = 0;
    if (teststart(x_cur, y_cur, scanHeight))
    {
        double boxes[ARRLENGTH][BOXDATA];
        int scanStatus = SCAN_OK;
        int m = dataCollection(boxes, true, x_cur, y_cur, scanHeight, scanStatus);
        int moveBox = -1;
        double moveDest = 0;
        int moveLevel = LEVEL_SAFE;
        int steps = -1;
        if (scanStatus == SCAN_OK && m >= 1)
        {
            steps = planmove(boxes, m, scanHeight, x_cur, true, moveBox, moveDest, moveLevel);
        }
        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("Boxes %d (%s)", m, scanstatusname(scanStatus));
        Brain.Screen.setCursor(2, 1);
        if (steps > 0)
        {
            Brain.Screen.print("Plan: %d moves", steps);
            Brain.Screen.setCursor(3, 1);
            Brain.Screen.print("1st: x%.0f -> x%.0f", boxes[moveBox][BOXX], moveDest);
        }
        else if (steps == 0)
        {
            Brain.Screen.print("Already sorted");
        }
        else
        {
            Brain.Screen.print("No plan possible");
        }
        Brain.Screen.setCursor(4, 1);
        Brain.Screen.print("Steps: see terminal");
        waitforled();
        testhome(x_cur, y_cur);
    }
}

// TEST 12: the whole thing (sortflow(), the same as the real program), but it stays in the test menu afterwards
void testsort()
{
    double x_cur = 0;
    double y_cur = 0;
    double scanHeight = 0;
    if (teststart(x_cur, y_cur, scanHeight))
    {
        int result = sortflow(x_cur, y_cur, scanHeight);
        waitforled();
        if (result != SORT_UNSAFE)
        {
            testhome(x_cur, y_cur);
        }
    }
}

// TEST 13: measures GRIPOFFSET. put your SHORTEST and TALLEST box on the rail. calibrates, scans, then for each box:
// 1. puts the sensor over the box centre and measures the distance to its top (topReading), claw at the top
// 2. moves the claw over the box (still at the top)
// 3. you jog the claw with the Brain buttons (Right = down, Left = up) until the fingers are where they should grip
//    the box, then press the Touch LED
// 4. it closes the claw and lifts: check it's holding the box, press the LED, and it puts the box back and opens
// offset = claw depth - boxTable. the boxes' offsets should be close: put the average in GRIPOFFSET in vex.h
void testgrip()
{
    double x_cur = 0;
    double y_cur = 0;
    double scanHeight = 0;
    if (teststart(x_cur, y_cur, scanHeight))
    {
        double boxes[ARRLENGTH][BOXDATA];
        int scanStatus = SCAN_OK;
        int m = dataCollection(boxes, true, x_cur, y_cur, scanHeight, scanStatus);
        double offsets[MAXBOXES];
        double heights[MAXBOXES];
        int measured = 0;
        bool unsafe = false;
        for (int i = 0; i < m && i < MAXBOXES && !unsafe && scanStatus == SCAN_OK; i++)
        {
            double boxTable = scanHeight;
            Brain.Screen.clearScreen();
            Brain.Screen.setCursor(1, 1);
            Brain.Screen.print("Box %d: finding it", i + 1);
            bool found = centreonbox(boxes[i][BOXX], boxes[i][BOXH], x_cur, y_cur, scanHeight, boxTable);
            double topReading = readdistance(5);
            double sensorX = x_cur;
            if (found && movex(sensorX + XOFFSET, CENTRESPEED, x_cur))
            {
                // the same depth limit as the real pickup
                double maxDepth = boxTable + GRIPMARGIN; // y = 0 is the top (the scan zeroed it there)
                Brain.Screen.clearScreen();
                Brain.Screen.setCursor(1, 1);
                Brain.Screen.print("Box %d top %.0f mm", i + 1, topReading);
                Brain.Screen.setCursor(2, 1);
                Brain.Screen.print("Right=down Left=up");
                Brain.Screen.setCursor(3, 1);
                Brain.Screen.print("LED = grip here");
                printf("[PICKUP] Grip test box %d: height %.1f, top %.1f mm below the sensor. Jog the claw down\n", i + 1,
                       boxTable - topReading, topReading);

                // jog: the claw moves only while a button is held, and holds still otherwise
                while (!TouchLED9.pressing())
                {
                    double depth = yMotor.position(turns) * CONVERSION_Y;
                    if (Brain.buttonRight.pressing() && depth < maxDepth)
                    {
                        yMotor.spin(forward, YSLOWSPEED, percent);
                    }
                    else if (Brain.buttonLeft.pressing() && depth > 0)
                    {
                        yMotor.spin(reverse, YSLOWSPEED, percent);
                    }
                    else
                    {
                        yMotor.stop(hold);
                    }
                    Brain.Screen.setCursor(4, 1);
                    Brain.Screen.print("Depth %.0f offset %.0f   ", depth, depth - boxTable);
                    wait(50, msec);
                }
                yMotor.stop(hold);
                while (TouchLED9.pressing())
                {}
                double gripTurns = yMotor.position(turns);
                double gripDepth = gripTurns * CONVERSION_Y;
                offsets[measured] = gripDepth - boxTable;
                heights[measured] = boxTable - topReading;
                measured++;
                printf("[PICKUP] Grip test box %d: grip depth %.1f mm, top %.1f mm -> offset %.1f mm\n", i + 1,
                       gripDepth, topReading, gripDepth - boxTable);

                // try the grip: close, lift, look
                claw(false, SPEED, CLAWCLOSE);
                if (!raisetotop(y_cur))
                {
                    safetystop("claw could not be raised in the grip test");
                    unsafe = true;
                }
                else
                {
                    double heldReading = readdistance(3);
                    Brain.Screen.clearScreen();
                    Brain.Screen.setCursor(1, 1);
                    Brain.Screen.print("Offset %.0f mm", gripDepth - boxTable);
                    Brain.Screen.setCursor(2, 1);
                    Brain.Screen.print("Holding the box?");
                    Brain.Screen.setCursor(3, 1);
                    Brain.Screen.print("Sensor %.0f mm", heldReading);
                    printf("[PICKUP] Grip test box %d lifted: sensor reads %.1f mm (box seen = under %.1f)\n", i + 1,
                           heldReading, boxTable - BOXENTER);
                    waitforled();

                    // put it back where it was and let go
                    double backTurns = 0;
                    int back = lowerclaw(gripTurns, backTurns);
                    claw(true, SPEED, CLAWCLOSE);
                    if (back == LOWER_TIMEOUT || !raisetotop(y_cur))
                    {
                        safetystop("claw could not put the box back in the grip test");
                        unsafe = true;
                    }
                }
            }
            else
            {
                printf("[PICKUP] Grip test box %d: could not get the claw over it\n", i + 1);
            }
        }

        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        if (measured == 0)
        {
            Brain.Screen.print("No boxes measured");
            Brain.Screen.setCursor(2, 1);
            Brain.Screen.print("Scan: %d (%s)", m, scanstatusname(scanStatus));
        }
        else
        {
            double sum = 0;
            double lowest = offsets[0];
            double highest = offsets[0];
            for (int k = 0; k < measured; k++)
            {
                sum = sum + offsets[k];
                printf("[PICKUP] Grip test: box height %.1f mm -> offset %.1f mm\n", heights[k], offsets[k]);
                if (offsets[k] < lowest)
                {
                    lowest = offsets[k];
                }
                if (offsets[k] > highest)
                {
                    highest = offsets[k];
                }
            }
            double average = sum / measured;
            Brain.Screen.print("GRIPOFFSET %.0f", average);
            Brain.Screen.setCursor(2, 1);
            Brain.Screen.print("Spread %.0f mm", highest - lowest);
            printf("[PICKUP] Grip test: put this in vex.h: #define GRIPOFFSET %.0f\n", average);
            if (highest - lowest > 2 * GRIPTOL)
            {
                Brain.Screen.setCursor(3, 1);
                Brain.Screen.print("Offsets differ a lot");
                printf("[PICKUP] Warning: the offsets differ by %.1f mm. The claw may need a different grip for "
                       "short and tall boxes: check the boxes were gripped at the same place\n", highest - lowest);
            }
        }
        waitforled();
        if (!unsafe)
        {
            testhome(x_cur, y_cur);
        }
    }
}

// TEST 14: measures CONVERSION_Y (mm the claw moves per y motor turn) with the distance sensor, no ruler.
// the sensor rides down with the claw, so over EMPTY table every mm the claw goes down = 1 mm less on the sensor.
// 1. calibrates, then goes to the middle of the rail (nothing may be under the sensor or the claw)
// 2. reads the table with the claw at the top
// 3. lowers in YCALSTEPS equal steps by the ENCODER, reading the sensor after each: mm per turn for every step.
//    all steps should give about the same number. if they drift, the lead screw slips or binds somewhere
// 4. goes back up to encoder 0 and reads again: a different reading = slip or backlash in the lead screw
// 5. pushes up to the real top: how far encoder 0 was from the top
// it stops lowering if the sensor gets within YCALMIN - 10 mm of the table (the claw's fingers hang below the sensor)
void testyconv()
{
    double x_cur = 0;
    double y_cur = 0;
    double scanHeight = 0;
    if (teststart(x_cur, y_cur, scanHeight))
    {
        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("Y CONVERSION");
        Brain.Screen.setCursor(2, 1);
        Brain.Screen.print("Rail middle EMPTY");
        waitforled();

        movex(XMAX / 2.0, SPEED, x_cur);
        raisetotop(y_cur);
        wait(300, msec);
        double spread = 0;
        double r0 = readmedian(9, spread);
        double startTurns = yMotor.position(turns);
        // how far to go down, planned with the current CONVERSION_Y guess
        double totalTurns = (r0 - YCALMIN) / CONVERSION_Y;
        if (totalTurns > YMAX / CONVERSION_Y)
        {
            totalTurns = YMAX / CONVERSION_Y;
        }
        printf("[INIT] Y conversion test: table %.1f mm below the sensor at the top (spread %.1f). Lowering %.2f turns "
               "in %d steps\n", r0, spread, totalTurns, YCALSTEPS);

        double lastTurns = startTurns;
        double lastRead = r0;
        double lowestConv = 0;
        double highestConv = 0;
        double totalTime = 0;
        int steps = 0;
        bool tooClose = false;
        timer stepTimer;
        for (int step = 1; step <= YCALSTEPS && !tooClose; step++)
        {
            Brain.Screen.clearScreen();
            Brain.Screen.setCursor(1, 1);
            Brain.Screen.print("Step %d of %d...", step, YCALSTEPS);
            double target = startTurns + totalTurns * step / YCALSTEPS;
            stepTimer.clear();
            yMotor.spin(forward, YSPEED, percent);
            while (yMotor.position(turns) < target && Distance4.objectDistance(mm) > YCALMIN - 10 &&
                   stepTimer.time(seconds) < MOVETIMEOUT)
            {}
            yMotor.stop(brake);
            yMotor.stop(hold);
            totalTime = totalTime + stepTimer.time(seconds);
            wait(300, msec); // let it settle before reading
            double r = readmedian(9, spread);
            double nowTurns = yMotor.position(turns);
            double stepMM = lastRead - r;
            double stepTurns = nowTurns - lastTurns;
            double conv = 0;
            if (stepTurns > 0.05)
            {
                conv = stepMM / stepTurns;
            }
            if (steps == 0 || conv < lowestConv)
            {
                lowestConv = conv;
            }
            if (steps == 0 || conv > highestConv)
            {
                highestConv = conv;
            }
            steps++;
            printf("[INIT] Y step %d: %.2f turns down in total, sensor %.1f mm (spread %.1f): this step %.1f mm in "
                   "%.2f turns = %.2f mm/turn\n", step, nowTurns - startTurns, r, spread, stepMM, stepTurns, conv);
            lastTurns = nowTurns;
            lastRead = r;
            tooClose = r <= YCALMIN - 10;
        }
        double downTurns = lastTurns - startTurns;
        double conversion = 0;
        if (downTurns > 0.05)
        {
            conversion = (r0 - lastRead) / downTurns;
        }
        double speed = 0;
        if (totalTime > 0)
        {
            speed = (r0 - lastRead) / totalTime;
        }

        // back up to encoder 0: the sensor should read what it did at the start
        stepTimer.clear();
        yMotor.spin(reverse, YSPEED, percent);
        while (yMotor.position(turns) > startTurns && stepTimer.time(seconds) < MOVETIMEOUT)
        {}
        yMotor.stop(brake);
        yMotor.stop(hold);
        wait(300, msec);
        double rBack = readmedian(9, spread);
        // then push up to the real top: how far above encoder 0 is it?
        drivetostall(yMotor, false, YSPEED, MOVETIMEOUT);
        yMotor.stop(hold);
        double topGap = (startTurns - yMotor.position(turns)) * CONVERSION_Y;
        raisetotop(y_cur); // re-zero y at the top for the next test

        double offPercent = 0;
        if (conversion > 0)
        {
            offPercent = (CONVERSION_Y - conversion) / conversion * 100;
        }
        printf("[INIT] Y conversion: %.1f mm in %.2f turns = %.2f mm/turn (vex.h has %.2f, %.1f%% off). Steps ranged "
               "%.2f to %.2f mm/turn\n", r0 - lastRead, downTurns, conversion, (double)CONVERSION_Y, offPercent,
               lowestConv, highestConv);
        printf("[INIT] Y speed at YSPEED %d: about %.1f mm/s (includes starting and stopping)\n", YSPEED, speed);
        printf("[INIT] Back at encoder 0 the sensor reads %.1f mm (started %.1f): %.1f mm of slip/backlash\n", rBack, r0,
               r0 - rBack);
        printf("[INIT] The real top is %.1f mm above encoder 0\n", topGap);
        printf("[INIT] Put this in vex.h: #define CONVERSION_Y %.2f\n", conversion);
        if (tooClose)
        {
            printf("[INIT] Stopped early: the sensor got close to the table (raise YCALMIN if the claw touched it)\n");
        }

        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("CONV_Y %.2f mm/turn", conversion);
        Brain.Screen.setCursor(2, 1);
        Brain.Screen.print("vex.h %.2f (%.0f%% off)", (double)CONVERSION_Y, offPercent);
        Brain.Screen.setCursor(3, 1);
        Brain.Screen.print("Steps %.2f-%.2f", lowestConv, highestConv);
        Brain.Screen.setCursor(4, 1);
        Brain.Screen.print("Slip %.1f, %.0f mm/s", r0 - rBack, speed);
        waitforled();
        testhome(x_cur, y_cur);
    }
}

// the test menu: left/right Brain buttons pick a test, the check button runs it
void runtests()
{
    const int numTests = 15;
    const char *names[numTests] = {"1 X left/right",  "2 Y up/down",      "3 Claw",          "4 Sensor readings",
                                   "5 Calibrate",     "6 Move to points", "7 Scan fwd+back", "8 Spot check",
                                   "9 Pick up 1 box", "10 Pick up all",   "11 Plan only",    "12 Full sort",
                                   "13 Grip depth",   "14 Y conversion",  "Exit tests"};
    int choice = 0;
    bool done = false;

    while (!done)
    {
        TouchLED9.off();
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
            printf("[INIT] --- Running test: %s ---\n", names[choice]);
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
                testspot();
            }
            else if (choice == 8)
            {
                testpickup();
            }
            else if (choice == 9)
            {
                testpickupall();
            }
            else if (choice == 10)
            {
                testplan();
            }
            else if (choice == 11)
            {
                testsort();
            }
            else if (choice == 12)
            {
                testgrip();
            }
            else if (choice == 13)
            {
                testyconv();
            }
            else
            {
                done = true;
            }

            // every test ends with the motors stopped (the claw holds, so it doesn't sink)
            xMotor.stop(brake);
            yMotor.stop(hold);
            clawMotor.stop(brake);
        }
    }

    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("Tests done");
}
