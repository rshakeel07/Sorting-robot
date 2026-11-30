#include "vex.h"

using namespace vex;

// pickup.cpp: moving ONE box, as a sequence of checked steps (pickupandplace()).
// Coordinates: every box x is where the SENSOR was over it. To put the CLAW over that box, the carriage moves to
// x + XOFFSET (see XOFFSET in vex.h). The two are never mixed up: sensor positions are named ...X,
// claw carriage positions are named claw... / ...Carriage.

// a short name for a pickupandplace() result, for the terminal
const char *movestatusname(int status)
{
    const char *name = "unknown";
    if (status == MOVE_OK)
    {
        name = "OK";
    }
    else if (status == MOVE_DESTBLOCKED)
    {
        name = "destination occupied";
    }
    else if (status == MOVE_NOTFOUND)
    {
        name = "box not found";
    }
    else if (status == MOVE_NOGRIP)
    {
        name = "pickup failed";
    }
    else if (status == MOVE_OBSTRUCTED)
    {
        name = "set-down obstructed (box returned)";
    }
    else if (status == MOVE_UNVERIFIED)
    {
        name = "landing not confirmed";
    }
    else if (status == MOVE_UNSAFE)
    {
        name = "UNSAFE, stopped";
    }
    return name;
}

// picks the object closest to xbox whose height matches hbox (within HEIGHTCHECKTOL; hbox < 0 = any height)
// ignores unreliable objects (their centre can't be trusted). returns its row number, or -1 if none matches
int chooseobject(double objects[ARRLENGTH][BOXDATA], int count, double xbox, double hbox)
{
    int best = -1;
    for (int i = 0; i < count; i++)
    {
        bool heightOk = hbox < 0 || fabs(objects[i][BOXH] - hbox) <= HEIGHTCHECKTOL;
        bool reliable = objects[i][BOXQ] != QUNRELIABLE;
        if (heightOk && reliable && (best < 0 || fabs(objects[i][BOXX] - xbox) < fabs(objects[best][BOXX] - xbox)))
        {
            best = i;
        }
    }
    return best;
}

// finds the box near xbox (height hbox) with live readings and moves the sensor over its centre (claw at the top)
// 1. slow sweep toward home, from CENTRERANGE past one edge of where the box should be to CENTRERANGE past the other;
//    keeps the matching box closest to xbox
// 2. if nothing matches: starts WIDEAHEAD past it (bumper side), creeps up to WIDETRAVEL toward home, stops at the first box
// returns false (without moving onto anything) if neither finds it
// boxTable = the table reading beside the box (the table isn't the same distance everywhere along the rail)
bool centreonbox(double xbox, double hbox, double &x_cur, double &y_cur, double scanHeight, double &boxTable)
{
    boxTable = scanHeight;
    double objects[ARRLENGTH][BOXDATA];
    int status = SCAN_OK;
    double half = BOXWIDTH / 2.0 + CENTRERANGE;
    printf("[PICKUP] Locating the box expected at x=%.1f (height %.1f)\n", xbox, hbox);

    int n = sweeprail(xbox + half, xbox - half, CENTRESPEED, scanHeight, false, objects, status, x_cur);
    printboxes("[PICKUP]  seen:", objects, n);
    int k = chooseobject(objects, n, xbox, hbox);
    if (k < 0 && status != SCAN_SENSOR)
    {
        printf("[PICKUP] Not within %d mm. Searching wider: from %d mm past it, up to %d mm toward home\n", CENTRERANGE,
               WIDEAHEAD, WIDETRAVEL);
        n = sweeprail(xbox + WIDEAHEAD, xbox - (WIDETRAVEL - WIDEAHEAD), CENTRESPEED, scanHeight, true, objects, status,
                      x_cur);
        printboxes("[PICKUP]  seen:", objects, n);
        k = chooseobject(objects, n, xbox, hbox);
    }
    if (k < 0)
    {
        printf("[PICKUP] No box of height %.1f found near x=%.1f\n", hbox, xbox);
        return false;
    }

    double centre = objects[k][BOXX];
    boxTable = objects[k][BOXT];
    if (!movex(centre, CENTRESPEED, x_cur))
    {
        return false;
    }
    printf("[PICKUP] Box located at x=%.1f (scan said %.1f, %.1f mm off), width %.1f mm, table beside it %.1f mm\n",
           centre, xbox, centre - xbox, objects[k][BOXW], boxTable);
    return true;
}

// checks with the live sensor (claw empty, at the top) that no box is within gap of destX: sweeps destX +- (gap + half
// a box + CHECKEXTRA) at SCANSPEED. the box at ignoreX (the one about to be moved) doesn't count; ignoreX < 0 = ignore nothing
// returns true only if the sweep worked and nothing is in the way
bool spotclear(double destX, double gap, double ignoreX, double &x_cur, double &y_cur, double scanHeight)
{
    double objects[ARRLENGTH][BOXDATA];
    int status = SCAN_OK;
    double reach = gap + BOXWIDTH / 2.0 + CHECKEXTRA; // extra: see a box near the end whole, or its centre is guessed wrong
    double fromX = destX + reach;
    double toX = destX - reach;
    if (fabs(x_cur - toX) < fabs(x_cur - fromX)) // start at the end nearer the carriage
    {
        fromX = destX - reach;
        toX = destX + reach;
    }
    printf("[PLACEMENT] Checking that x=%.1f is clear (nothing within %.1f mm)\n", destX, gap);

    int n = sweeprail(fromX, toX, SCANSPEED, scanHeight, false, objects, status, x_cur);
    bool clear = status == SCAN_OK;
    if (!clear)
    {
        printf("[PLACEMENT] Destination check could not finish (%s)\n", scanstatusname(status));
    }
    for (int i = 0; i < n; i++)
    {
        bool isMovingBox = ignoreX >= 0 && fabs(objects[i][BOXX] - ignoreX) <= BOXWIDTH;
        if (!isMovingBox && fabs(objects[i][BOXX] - destX) < gap)
        {
            clear = false;
            printf("[PLACEMENT] Destination blocked by an object at x=%.1f (height %.1f), %.1f mm from the spot\n",
                   objects[i][BOXX], objects[i][BOXH], fabs(objects[i][BOXX] - destX));
        }
    }
    if (clear)
    {
        printf("[PLACEMENT] Destination x=%.1f verified clear\n", destX);
    }
    return clear;
}

// lowers the claw by targetTurns (counted from where it is now) and stops THERE. the target is worked out before
// lowering (from the measured box top or the pickup depth), so the encoder decides where the claw stops, not a stall:
// - at YSPEED the whole way
// - every 100 ms it checks whether it has stopped moving (less than STALLTURNS, 3 times in a row). that is NOT how it
//   finds the box: it means something unexpected is in the way, so it stops early (LOWER_STALL).
//   not checked for the first LOWERGRACEMS, while the motor is still getting going
// - gives up after MOVETIMEOUT (LOWER_TIMEOUT)
// returns LOWER_DEPTH (reached the target), LOWER_STALL or LOWER_TIMEOUT
// loweredTurns = how far it really went down. the claw is held where it stopped
int lowerclaw(double targetTurns, double &loweredTurns)
{
    double startTurns = yMotor.position(turns);
    double tol = MOVETOL / CONVERSION_Y;
    double lastPos = startTurns;
    int stoppedChecks = 0;
    int ticks = 0;
    int result = LOWER_TIMEOUT;
    bool done = targetTurns <= tol;
    if (done)
    {
        result = LOWER_DEPTH;
    }

    timer lowerTimer;
    lowerTimer.clear();
    if (!done)
    {
        yMotor.spin(forward, YSPEED, percent);
    }
    while (!done && lowerTimer.time(seconds) < MOVETIMEOUT)
    {
        checkestop(); // Touch LED pressed = emergency stop
        wait(SAMPLEMS, msec);
        ticks++;
        double nowPos = yMotor.position(turns);
        if (nowPos - startTurns >= targetTurns - tol)
        {
            result = LOWER_DEPTH;
            done = true;
        }
        else if (ticks % 5 == 0) // every 100 ms: has it stopped moving?
        {
            if (lowerTimer.time(msec) >= LOWERGRACEMS && nowPos - lastPos < STALLTURNS)
            {
                stoppedChecks++;
            }
            else
            {
                stoppedChecks = 0; // moving, or still starting up (too early to call it stopped)
            }
            lastPos = nowPos;
            if (stoppedChecks >= 3)
            {
                result = LOWER_STALL;
                done = true;
            }
        }
    }
    yMotor.stop(brake);
    yMotor.stop(hold); // hold the claw at this height
    loweredTurns = yMotor.position(turns) - startTurns;
    return result;
}

// moves ONE box from xbox (height ybox) to destX (built for speed: the plan comes from a fresh scan, so the drop spot
// isn't swept first, and the box is only searched for slowly if the sensor doesn't see it where the scan said):
//  0. claw to the top (quick lift)
//  B. sensor straight to the scanned x: it must see a box of the right height there. if not: slow sweep (centreonbox())
//     and C. height confirmed
//  D. grip depth = table beside the box + GRIPOFFSET, capped at the table + GRIPMARGIN. claw moved over the box (XOFFSET shift
//     at the top), lowered by the encoder; a stall on the way (table or box) = grip there
//  E. claw closed, quick lift, grip checked with the sensor
//  F. carried at the top
//  G. set down: lowered by the pickup depth + SETDOWNEXTRA (by the encoder), so the box is back at table level.
//     stopping much too early = something under it: carried back to where it came from
//  H. claw opened, quick lift, and the landing checked with the sensor (landedX = where it really is)
// tight = this move was planned with a tight gap (only printed now: the destination isn't swept)
// returns MOVE_OK, a recoverable failure (rescan and re-plan), or MOVE_UNSAFE (motors stopped, don't continue)
int pickupandplace(double xbox, double ybox, double tableBox, double destX, bool tight, double &x_cur, double &y_cur, double &scanHeight,
                   double &landedX)
{
    char actual[96];
    landedX = -1;
    printf("[PICKUP] Moving the box at x=%.1f (height %.1f) to x=%.1f (%s move)\n", xbox, ybox, destX,
           tight ? "TIGHT" : "safe");

    // the claw positions this move needs must be on the rail
    if (xbox + XOFFSET < 0 || xbox + XOFFSET > XMAX || destX + XOFFSET < 0 || destX + XOFFSET > XMAX)
    {
        printf("[SAFETY] Move refused: the claw can't reach x=%.1f or x=%.1f\n", xbox, destX);
        return MOVE_NOTFOUND;
    }

    // 0. claw at the top before anything moves sideways (quick lift: the scan just before this verified the top)
    if (!liftclaw(y_cur))
    {
        faultreport("PICKUP", "claw at the top before moving", "raise failed", "something blocking the claw",
                    false, "stopping all motors");
        safetystop("claw height unknown");
        return MOVE_UNSAFE;
    }

    // (no destination sweep: the plan comes from a fresh scan, so the spot is trusted to be clear.
    //  set-down below stops when the box touches the table, and carries it back if something is under it)

    // B. go straight to where the scan says the box is and look. the table beside it = top reading + scanned height,
    //    which must be a believable table distance (otherwise it's the wrong box, or the sensor is off its edge)
    double topReading = 0;
    double boxTable = scanHeight;
    bool onBox = false;
    if (movex(xbox, SPEED, x_cur))
    {
        topReading = readdistance(5);
        boxTable = topReading + ybox;
        onBox = topReading < scanHeight - BOXENTER && fabs(boxTable - scanHeight) <= TABLEDRIFT;
    }
    if (onBox)
    {
        printf("[PICKUP] Box seen where the scan said: top %.1f mm below the sensor\n", topReading);
    }
    else
    {
        // not there: find it with the slow sweep, then confirm the height (C)
        printf("[PICKUP] Box not under the sensor at x=%.1f (reads %.1f mm): slow search\n", xbox, topReading);
        if (!centreonbox(xbox, ybox, x_cur, y_cur, scanHeight, boxTable))
        {
            return MOVE_NOTFOUND;
        }
        topReading = readdistance(5);
        double heightNow = boxTable - topReading;
        if (topReading >= boxTable - BOXENTER || fabs(heightNow - ybox) > HEIGHTCHECKTOL)
        {
            snprintf(actual, sizeof(actual), "sensor reads %.1f mm = height %.1f", topReading, heightNow);
            faultreport("PICKUP", "the expected box under the sensor", actual, "box moved, or a different box", true,
                        "not lowering; rescan and re-plan");
            return MOVE_NOTFOUND;
        }
        printf("[PICKUP] Confirmed box under the sensor: top %.1f mm below it (height %.1f)\n", topReading, heightNow);
    }
    double sensorX = x_cur; // the sensor is over the box now

    // D. work out how far down the claw must go BEFORE lowering. GRIPOFFSET (measured with test 13) is measured
    //    from the TABLE beside the box, not the box top: the fingers end at the same height above the table for every
    //    box, so tall boxes are gripped near their bottom too and lifted as high as short ones.
    //    the sensor can't watch the box on the way down (once the claw is
    //    over the box the sensor is XOFFSET to the side of it), so the encoder decides where it stops
    //    the table is the one the SCAN measured beside the box (tableBox), not topReading + the scanned height:
    //    a height read too small (short boxes) would otherwise stop the claw short. not believable = the baseline
    double gripTable = tableBox;
    if (gripTable <= 0 || fabs(gripTable - scanHeight) > TABLEDRIFT)
    {
        gripTable = scanHeight;
    }
    double gripDepth = gripTable + GRIPOFFSET; // same height above the table for every box (near its bottom)
    if (gripDepth < 0)
    {
        gripDepth = 0;
    }
    // backup limit: the table BESIDE THIS BOX plus GRIPMARGIN (near the bumper the table is ~10 mm further down than
    // the baseline). the YMAX cap moves by the same table difference
    double tableExtra = gripTable - scanHeight;
    if (tableExtra < 0)
    {
        tableExtra = 0;
    }
    double maxDepth = gripTable + GRIPMARGIN;
    if (maxDepth > YMAX + tableExtra + GRIPMARGIN)
    {
        maxDepth = YMAX + tableExtra + GRIPMARGIN;
    }
    if (gripDepth > maxDepth)
    {
        gripDepth = maxDepth; // as low as it can go: it stops on the table (stall) and grips there
    }
    printf("[PICKUP] Box top %.1f mm below the sensor, table %.1f -> lowering %.1f mm (GRIPOFFSET %d, limit %.1f)\n", topReading,
           gripTable, gripDepth, GRIPOFFSET, maxDepth);
    double pickCarriage = sensorX + XOFFSET;
    if (!movex(pickCarriage, SCANSPEED, x_cur))
    {
        faultreport("PICKUP", "claw moved over the box", "the move did not finish", "carriage blocked", true,
                    "not lowering; rescan and re-plan");
        return MOVE_NOTFOUND;
    }
    // close the fully open claw part way (CLAWPRECLOSE) before lowering, so the jaws are only about BOXWIDTH + 10 mm
    // apart and don't knock the neighbouring boxes. fully open is the claw's end stop, so this is the same every time
    claw(false, SPEED, CLAWPRECLOSE);
    double pickTurns = 0;
    int lowered = lowerclaw(gripDepth / CONVERSION_Y, pickTurns);
    double pickDepth = pickTurns * CONVERSION_Y;
    // reached the depth, or stopped on something on the way (the table or the box): grip where it is.
    // only a timeout fails (the grip check after lifting catches a miss)
    if (lowered == LOWER_TIMEOUT)
    {
        snprintf(actual, sizeof(actual), "still moving after %d s, %.1f mm down", MOVETIMEOUT, pickDepth);
        faultreport("PICKUP", "claw reaches the grip depth", actual, "y motor or lead screw problem", true,
                    "not gripping; raising, then rescan and re-plan");
        if (!raisetotop(y_cur))
        {
            safetystop("claw could not be raised after a failed pickup");
            return MOVE_UNSAFE;
        }
        claw(true, CLAWOPENSPEED, CLAWPRECLOSE); // back to fully open, ready for the next try
        return MOVE_NOGRIP;
    }
    if (lowered == LOWER_STALL)
    {
        printf("[PICKUP] Claw stopped on something %.1f mm down (aimed for %.1f): gripping there\n", pickDepth,
               gripDepth);
    }
    else
    {
        printf("[PICKUP] Claw at the grip depth: lowered %.1f mm\n", pickDepth);
    }

    // E. grip (the rest of the close: it was already closed CLAWPRECLOSE before lowering), lift, check
    claw(false, SPEED, CLAWCLOSE - CLAWPRECLOSE);
    if (!liftclaw(y_cur))
    {
        safetystop("claw could not be raised while holding a box");
        return MOVE_UNSAFE;
    }
    // the sensor is XOFFSET away from the claw, so it isn't over the held box: move back so it is, then look
    bool sensorOver = movex(sensorX, SCANSPEED, x_cur);
    double heldReading = readdistance(3);
    if (!sensorOver || heldReading >= boxTable - BOXENTER) // a held box sits right under the sensor
    {
        snprintf(actual, sizeof(actual), "sensor reads %.1f mm (table)", heldReading);
        faultreport("PICKUP", "held box right under the sensor after lifting", actual,
                    "the claw missed or the box slipped out", true,
                    "lowering back to where it picked up, opening the claw; rescan and re-plan");
        // never open the claw in the air: if it IS holding the box after all, this puts it back down gently
        double backTurns = 0;
        bool putBack = movex(pickCarriage, SCANSPEED, x_cur);
        if (putBack)
        {
            lowerclaw(pickTurns, backTurns);
        }
        claw(true, CLAWOPENSPEED, CLAWDROP); // open a little to let go, the rest at the top
        if (!raisetotop(y_cur))
        {
            safetystop("claw could not be raised after a failed grip");
            return MOVE_UNSAFE;
        }
        claw(true, CLAWOPENSPEED, CLAWCLOSE - CLAWDROP);
        return MOVE_NOGRIP;
    }
    printf("[PICKUP] Grip verified: held box %.1f mm under the sensor\n", heldReading);

    // F. carry it at the top
    if (!movex(destX + XOFFSET, SPEED, x_cur))
    {
        faultreport("PLACEMENT", "carriage carries the box to the destination", "the move did not finish",
                    "carriage blocked", false, "stopping all motors (holding the box)");
        safetystop("carriage blocked while carrying a box");
        return MOVE_UNSAFE;
    }

    // G. set it down: the claw lifted the box by the pickup depth, so lowering by the same amount puts the box's bottom
    //    back at table level (+ SETDOWNEXTRA, 0 by default). the encoder decides where it stops: pushing past the table
    //    and waiting for a stall jams the claw into it. where the table is a bit lower (near the bumper) the box is let
    //    go a few mm above it. outcomes:
    //    - stopped at or below (pickup depth - SETDOWNEARLY), or went the whole way: the box is on the table -> release
    //    - stopped higher than that: something is under the box -> carry it back (below)
    double expectDepth = pickDepth;
    printf("[PLACEMENT] Setting down: lowering up to %.1f mm (pickup depth %.1f + %d)\n", expectDepth + SETDOWNEXTRA,
           pickDepth, SETDOWNEXTRA);
    double downTurns = 0;
    int down = lowerclaw((expectDepth + SETDOWNEXTRA) / CONVERSION_Y, downTurns);
    double downDepth = downTurns * CONVERSION_Y;
    if (down == LOWER_TIMEOUT)
    {
        safetystop("set-down timed out while holding a box");
        return MOVE_UNSAFE;
    }
    bool early = down == LOWER_STALL && downDepth < expectDepth - SETDOWNEARLY;
    if (early)
    {
        // something is under the box: put it back where it came from (that spot was just emptied)
        snprintf(actual, sizeof(actual), "stopped %.1f mm down, expected about %.1f mm", downDepth, expectDepth);
        faultreport("PLACEMENT", "box reaches the set-down depth", actual,
                    "an object under the destination", true, "carrying the box back to where it came from");
        double backDown = 0;
        bool backOk = raisetotop(y_cur) && movex(pickCarriage, SPEED, x_cur);
        int back = LOWER_TIMEOUT;
        if (backOk)
        {
            back = lowerclaw(pickTurns, backDown);
        }
        if (!backOk || back == LOWER_TIMEOUT ||
            (back == LOWER_STALL && backDown * CONVERSION_Y < pickDepth - SETDOWNEARLY))
        {
            safetystop("could not set the box down anywhere");
            return MOVE_UNSAFE;
        }
        claw(true, CLAWOPENSPEED, CLAWDROP); // open a little to let go, the rest at the top
        if (!raisetotop(y_cur))
        {
            safetystop("claw could not be raised after returning the box");
            return MOVE_UNSAFE;
        }
        claw(true, CLAWOPENSPEED, CLAWCLOSE - CLAWDROP);
        printf("[RECOVERY] Box returned to its pickup spot\n");
        return MOVE_OBSTRUCTED;
    }
    if (down == LOWER_STALL)
    {
        printf("[PLACEMENT] Box touched the table %.1f mm down (picked up at %.1f): releasing\n", downDepth, pickDepth);
    }
    else
    {
        printf("[PLACEMENT] Lowered the full %.1f mm: box on the table\n", downDepth);
    }

    // H. release (open only CLAWDROP, so the jaws don't knock the box or its neighbours), raise, open the rest of the
    //    way at the top, and check the landing
    claw(true, CLAWOPENSPEED, CLAWDROP);
    printf("[PLACEMENT] Box released\n");
    if (!liftclaw(y_cur))
    {
        safetystop("claw could not be raised after releasing a box");
        return MOVE_UNSAFE;
    }
    claw(true, CLAWOPENSPEED, CLAWCLOSE - CLAWDROP);
    double objects[ARRLENGTH][BOXDATA];
    int status = SCAN_OK;
    double half = BOXWIDTH / 2.0 + CENTRERANGE;
    int n = sweeprail(destX + half, destX - half, SCANSPEED, scanHeight, false, objects, status, x_cur);
    int k = chooseobject(objects, n, destX, ybox);
    if (k < 0)
    {
        faultreport("PLACEMENT", "the box seen at the destination", "no matching box within CENTRERANGE",
                    "box tipped over or was dragged", true, "rescan and re-plan");
        return MOVE_UNVERIFIED;
    }
    landedX = objects[k][BOXX];
    printf("[PLACEMENT] Landing verified at x=%.1f (aimed for %.1f, %.1f mm off)\n", landedX, destX, landedX - destX);
    return MOVE_OK;
}
