#include "vex.h"

using namespace vex;

// table distance, middle of 9 readings
double readtable()
{
    double r[9];
    for (int i = 0; i < 9; i++)
    {
        r[i] = Distance4.objectDistance(mm);
        wait(20, msec);
    }
    for (int i = 0; i < 8; i++)
    {
        for (int j = 0; j < 8 - i; j++)
        {
            if (r[j] > r[j + 1])
            {
                double temp = r[j];
                r[j] = r[j + 1];
                r[j + 1] = temp;
            }
        }
    }
    return r[4];
}

// keep it if it's wide enough to be a box (6 mm)
int addbox(double boxes[MAXBOXES][BOXDATA], int count, double startX, double endX, double height)
{
    if (endX - startX >= 6)
    {
        boxes[count][BOXX] = (startX + endX) / 2;
        boxes[count][BOXH] = height;
        boxes[count][BOXW] = endX - startX;
        count++;
    }
    return count;
}

// sweep home -> bumper. box = reading closer than the table
int scanrail(double boxes[MAXBOXES][BOXDATA], double &x_cur, double table)
{
    show("Scanning");
    // claw up first, the sensor rides on it
    raisetotop();
    movex(0, x_cur);

    int count = 0;
    bool inBox = false;
    int run = 0;      // readings in a row saying there's an edge
    double edgeX = 0; // where that run began
    double startX = 0;
    double height = 0;
    double sweepStart = x_cur;

    timer sweepTimer;
    sweepTimer.clear();
    xMotor.spin(forward, SCANSPEED, percent);
    while (x_cur < XMAX && !Bumper7.pressing() && count < MAXBOXES && sweepTimer.time(seconds) < 15)
    {
        checkestop();
        wait(20, msec);
        x_cur = xMotor.position(turns) * CONVERSION_X;
        double diff = table - Distance4.objectDistance(mm);

        // tallest point
        if (inBox && diff > height)
        {
            height = diff;
        }

        // edge needs a few in a row
        if ((diff > BOXDIFF) != inBox)
        {
            if (run == 0)
            {
                edgeX = x_cur;
            }
            run++;
        }
        else
        {
            run = 0;
        }
        if (run >= EDGECHECKS)
        {
            run = 0;
            inBox = !inBox;
            if (inBox)
            {
                startX = edgeX;
                height = diff;
            }
            else
            {
                count = addbox(boxes, count, startX, edgeX, height);
            }
        }
    }
    xMotor.stop(brake);

    // rail ran out mid box
    if (inBox && count < MAXBOXES)
    {
        count = addbox(boxes, count, startX, x_cur, height);
    }

    // sensor's ~150 ms late, slide them back
    double lag = (x_cur - sweepStart) / sweepTimer.time(seconds) * 0.15;
    for (int i = 0; i < count; i++)
    {
        boxes[i][BOXX] -= lag;
        printf("[SCAN] box at x %.1f, height %.1f, width %.1f\n", boxes[i][BOXX], boxes[i][BOXH], boxes[i][BOXW]);
    }
    return count;
}

// bubble sort, shortest first. within 2.5 mm = same height, leave them
void sortboxes(double boxes[MAXBOXES][BOXDATA], int n)
{
    for (int i = 0; i < n - 1; i++)
    {
        for (int j = 0; j < n - 1 - i; j++)
        {
            if (boxes[j][BOXH] > boxes[j + 1][BOXH] + 2.5)
            {
                for (int k = 0; k < BOXDATA; k++)
                {
                    double temp = boxes[j][k];
                    boxes[j][k] = boxes[j + 1][k];
                    boxes[j + 1][k] = temp;
                }
            }
        }
    }
}

// nothing found. home, wait 15 s, then it scans once more
void nobox(double &x_cur)
{
    show("No boxes, waiting");
    printf("[SCAN] no boxes, waiting 15 s\n");
    movex(0, x_cur);
    timer waitTimer;
    waitTimer.clear();
    while (waitTimer.time(seconds) < 15)
    {
        checkestop();
    }
}
