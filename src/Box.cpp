#include "vex.h"

using namespace vex;

// Box.cpp: everything about reading the distance sensor and turning readings into boxes.
// Every sensor pass in the program (full scans, finding a box, checking a drop spot, checking a landing)
// goes through sweeprail(), so they all find edges the same way and give the same coordinates.

// the middle value of three readings: one bad reading can't move it (a "median filter")
double median3(double a, double b, double c)
{
    double middle = a;
    if ((b >= a && b <= c) || (b <= a && b >= c))
    {
        middle = b;
    }
    else if ((c >= a && c <= b) || (c <= a && c >= b))
    {
        middle = c;
    }
    return middle;
}

// takes up to 15 readings SAMPLEMS apart while the robot is still, and returns their median
// spread = biggest minus smallest reading (how noisy the sensor is right now)
double readmedian(int samples, double &spread)
{
    const int maxSamples = 15;
    double r[maxSamples];
    if (samples > maxSamples)
    {
        samples = maxSamples;
    }
    if (samples < 1)
    {
        samples = 1;
    }
    for (int i = 0; i < samples; i++)
    {
        r[i] = Distance4.objectDistance(mm);
        wait(SAMPLEMS, msec);
    }
    // bubble sort the readings, then take the middle one
    for (int i = 0; i < samples - 1; i++)
    {
        for (int j = 0; j < samples - 1 - i; j++)
        {
            if (r[j] > r[j + 1])
            {
                double temp = r[j];
                r[j] = r[j + 1];
                r[j + 1] = temp;
            }
        }
    }
    spread = r[samples - 1] - r[0];
    return r[samples / 2];
}

// same as readmedian() when the spread isn't needed
double readdistance(int samples)
{
    double spread = 0;
    return readmedian(samples, spread);
}

// turns one stretch of "box" readings into a row of a box array: x of the centre, height, width and reliability
// a and b are the two edges (either order); aCut / bCut = that edge is only where the sweep started or stopped,
// not a real edge of the box. minReading = closest filtered reading over the box (its top)
// tableNear = the table reading right beside this box (the table is not the same distance everywhere along the rail),
// so height = tableNear - minReading
// returns false if the stretch is too narrow to be a box (flicker), and then the row isn't filled in
bool recordbox(double row[BOXDATA], double a, double b, bool aCut, bool bCut, double minReading, double tableNear)
{
    double low = a; // edge closer to home
    double high = b;
    bool lowCut = aCut;
    bool highCut = bCut;
    if (a > b)
    {
        low = b;
        high = a;
        lowCut = bCut;
        highCut = aCut;
    }
    double width = high - low;
    double centre = (low + high) / 2;
    int quality = QFULL;
    bool isBox = true;

    if (lowCut && highCut)
    {
        quality = QUNRELIABLE; // the box covers the whole sweep: no real edge at all
    }
    else if (highCut)
    {
        centre = low + BOXWIDTH / 2.0; // only the home-side edge is real
        quality = QPARTIAL;
    }
    else if (lowCut)
    {
        centre = high - BOXWIDTH / 2.0; // only the bumper-side edge is real
        quality = QPARTIAL;
    }
    else if (width < MINBOXSEEN)
    {
        isBox = false; // flicker
    }
    else if (width > MAXOBJWIDTH)
    {
        quality = QUNRELIABLE; // too wide for one box (two touching boxes, or not a box)
    }
    else if (fabs(width - BOXWIDTH) > WIDTHTOL)
    {
        quality = QPARTIAL; // a strange width: probably only part of the box is under the beam
    }

    if (isBox)
    {
        row[BOXX] = centre;
        row[BOXH] = tableNear - minReading;
        row[BOXW] = width;
        row[BOXQ] = quality;
        row[BOXT] = tableNear;
    }
    return isBox;
}

// sweeps the sensor from fromX to toX at speed (the claw must already be at the top), recording every box it passes.
// - one reading every SAMPLEMS, filtered with the median of the last 3 (median3)
// - a box STARTS when the filtered reading is BOXENTER closer than the table for EDGECHECKS readings in a row,
//   and ENDS when it is back within BOXEXIT of the table for EDGECHECKS readings in a row. Two different levels
//   (hysteresis) mean a box right at the threshold can't flicker in and out
// - each edge is recorded at the first reading of its run, then moved back by (measured speed x sensor delay),
//   so forward and reverse sweeps, at any speed, give the same coordinates
// stopAtFirst = true: stop as soon as one whole box has been seen
// status: SCAN_OK, SCAN_TIMEOUT (didn't get to toX), SCAN_SENSOR (no sensor / mostly invalid readings),
// SCAN_TOOMANY (ran out of rows). returns the number of objects recorded in objects[]
int sweeprail(double fromX, double toX, double speed, double scanHeight, bool stopAtFirst,
              double objects[ARRLENGTH][BOXDATA], int &status, double &x_cur)
{
    fillarray(objects);
    status = SCAN_OK;
    if (fromX < 0)
    {
        fromX = 0;
    }
    if (fromX > XMAX)
    {
        fromX = XMAX;
    }
    if (toX < 0)
    {
        toX = 0;
    }
    if (toX > XMAX)
    {
        toX = XMAX;
    }
    if (!Distance4.installed())
    {
        status = SCAN_SENSOR;
        printf("[ERROR] Sweep: the distance sensor is not detected on its port\n");
        return 0;
    }
    if (!movex(fromX, SPEED, x_cur))
    {
        status = SCAN_TIMEOUT;
        printf("[ERROR] Sweep: could not get to the start x = %.1f (at %.1f)\n", fromX, x_cur);
        return 0;
    }
    wait(100, msec); // let the carriage settle

    bool forwardDir = toX > fromX;
    double dir = -1;
    if (forwardDir)
    {
        dir = 1;
    }
    // edges as they were seen during the sweep (corrected for the sensor delay afterwards)
    double rawStart[ARRLENGTH];
    double rawEnd[ARRLENGTH];
    double minRead[ARRLENGTH];
    double tableBefore[ARRLENGTH]; // the table reading just before / just after each box (-1 = not seen)
    double tableAfter[ARRLENGTH];
    bool cutStart[ARRLENGTH];
    bool cutEnd[ARRLENGTH];
    int count = 0;

    double xStart = xMotor.position(turns) * CONVERSION_X;
    double xNow = xStart;
    double first = readdistance(3);
    double r1 = first; // the last three readings
    double r2 = first;
    double r3 = first;

    // the table is not the same distance below the sensor all along the rail (on the robot it read ~147 mm at home and
    // ~155-160 mm near the bumper), so the sweep keeps track of the table where it is now (localTable) and measures
    // each box against the table right beside it. it starts from the first reading if that looks like table
    double localTable = scanHeight;
    if (first >= scanHeight - BOXENTER && fabs(first - scanHeight) <= TABLEDRIFT)
    {
        localTable = first;
    }
    double enterLevel = localTable - BOXENTER; // readings below this = box
    double exitLevel = localTable - BOXEXIT;   // readings above this = table again
    bool inBox = first < enterLevel; // already over a box when the sweep starts?
    if (inBox)
    {
        rawStart[0] = xStart;
        cutStart[0] = true;
        minRead[0] = first;
        tableBefore[0] = -1;
    }
    int run = 0;         // filtered readings in a row that disagree with inBox
    double runX = xNow;  // x of the first reading of that run (where the edge is)
    double runMin = first;
    int samples = 0;
    int badSamples = 0;
    bool atEnd = false;
    bool stopNow = false;

    timer sweepTimer;
    sweepTimer.clear();
    if (forwardDir)
    {
        xMotor.spin(forward, speed, percent);
    }
    else
    {
        xMotor.spin(reverse, speed, percent);
    }
    while (!atEnd && !stopNow && count < ARRLENGTH && sweepTimer.time(seconds) < MOVETIMEOUT)
    {
        checkestop(); // Touch LED pressed = emergency stop
        wait(SAMPLEMS, msec);
        xNow = xMotor.position(turns) * CONVERSION_X;
        double raw = Distance4.objectDistance(mm);
        samples++;
        if (raw <= 0 || raw >= SENSORMAXMM)
        {
            badSamples++;
            raw = r3; // ignore an invalid reading: keep the last one
        }
        r1 = r2;
        r2 = r3;
        r3 = raw;
        double f = median3(r1, r2, r3);

        if (!inBox)
        {
            if (f < enterLevel)
            {
                if (run == 0)
                {
                    runX = xNow;
                    runMin = f;
                }
                run++;
                if (f < runMin)
                {
                    runMin = f;
                }
            }
            else
            {
                run = 0;
                // a table reading: follow the table slowly. only readings near (or further than) the current table
                // count, so a box can never drag it, and it can't wander more than TABLEDRIFT from the baseline
                if (f > localTable - TABLETRACK && fabs(f - scanHeight) <= TABLEDRIFT)
                {
                    localTable = localTable + (f - localTable) / 4;
                    enterLevel = localTable - BOXENTER;
                    exitLevel = localTable - BOXEXIT;
                }
            }
            if (run >= EDGECHECKS) // a real front edge at runX
            {
                inBox = true;
                run = 0;
                rawStart[count] = runX;
                cutStart[count] = false;
                minRead[count] = runMin;
                tableBefore[count] = localTable;
            }
        }
        else
        {
            if (f < minRead[count])
            {
                minRead[count] = f;
            }
            if (f > exitLevel)
            {
                if (run == 0)
                {
                    runX = xNow;
                }
                run++;
            }
            else
            {
                run = 0;
            }
            if (run >= EDGECHECKS) // a real back edge at runX
            {
                inBox = false;
                run = 0;
                rawEnd[count] = runX;
                cutEnd[count] = false;
                tableAfter[count] = -1;
                if (fabs(f - scanHeight) <= TABLEDRIFT)
                {
                    tableAfter[count] = f; // back on the table: this reading is the table just after the box
                }
                count++;
                if (stopAtFirst)
                {
                    stopNow = true;
                }
            }
        }

        if (forwardDir)
        {
            atEnd = xNow >= toX - MOVETOL || Bumper7.pressing(); // never push against the bumper
        }
        else
        {
            atEnd = xNow <= toX + MOVETOL;
        }
    }
    xMotor.stop(brake);
    double elapsedMs = sweepTimer.time(msec);

    if (inBox && count < ARRLENGTH) // the sweep ended over a box: that edge is only the end of the sweep
    {
        rawEnd[count] = xNow;
        cutEnd[count] = true;
        tableAfter[count] = -1;
        count++;
    }
    if (!atEnd && !stopNow)
    {
        if (count >= ARRLENGTH)
        {
            status = SCAN_TOOMANY;
        }
        else
        {
            status = SCAN_TIMEOUT;
        }
    }
    if (samples > 0 && badSamples * 2 > samples)
    {
        status = SCAN_SENSOR;
    }

    // sensor delay: an edge is reported (speed x delay) after the sensor passes it, so move every real edge back.
    // the median of 3 adds about one more reading of delay
    double speedMeasured = 0;
    if (elapsedMs > 50)
    {
        speedMeasured = fabs(xNow - xStart) / (elapsedMs / 1000.0);
    }
    double lag = speedMeasured * (SENSORLAGMS + SAMPLEMS) / 1000.0;

    int kept = 0;
    for (int i = 0; i < count; i++)
    {
        double a = rawStart[i];
        double b = rawEnd[i];
        if (!cutStart[i])
        {
            a = a - dir * lag;
        }
        if (!cutEnd[i])
        {
            b = b - dir * lag;
        }
        // the table beside this box: the average of the table just before and just after it, or whichever was seen
        double tableNear = scanHeight;
        if (tableBefore[i] > 0 && tableAfter[i] > 0)
        {
            tableNear = (tableBefore[i] + tableAfter[i]) / 2;
        }
        else if (tableBefore[i] > 0)
        {
            tableNear = tableBefore[i];
        }
        else if (tableAfter[i] > 0)
        {
            tableNear = tableAfter[i];
        }
        if (recordbox(objects[kept], a, b, cutStart[i], cutEnd[i], minRead[i], tableNear))
        {
            kept++;
        }
    }

    x_cur = xMotor.position(turns) * CONVERSION_X;
    if (x_cur < 0)
    {
        x_cur = 0;
    }
    if (x_cur > XMAX)
    {
        x_cur = XMAX;
    }
    printf("[SCAN] Sweep %.1f -> %.1f mm at %.0f mm/s (delay correction %.1f mm): %d object(s), %s\n",
           xStart, xNow, speedMeasured, lag, kept, scanstatusname(status));
    return kept;
}

// waits 30 seconds at the bumper end so someone can put boxes down (main() then scans back toward home)
void nobox()
{
    printf("[SCAN] No boxes found. Waiting 30 s for boxes to be placed\n");
    timer waitTimer;
    waitTimer.clear();
    while (waitTimer.time(seconds) < 30)
    {
        checkestop(); // Touch LED pressed = emergency stop
    }
}
