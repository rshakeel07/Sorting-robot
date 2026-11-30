#include "vex.h"

using namespace vex;

// a short name for a scan status, for the terminal
const char *scanstatusname(int status)
{
    const char *name = "unknown";
    if (status == SCAN_OK)
    {
        name = "complete";
    }
    else if (status == SCAN_TIMEOUT)
    {
        name = "TIMED OUT";
    }
    else if (status == SCAN_TOOMANY)
    {
        name = "TOO MANY OBJECTS";
    }
    else if (status == SCAN_SENSOR)
    {
        name = "SENSOR FAULT";
    }
    else if (status == SCAN_MERGED)
    {
        name = "BOXES TOO CLOSE TO SEPARATE";
    }
    else if (status == SCAN_NOTTOP)
    {
        name = "CLAW NOT AT THE TOP";
    }
    return name;
}

// prints every box in an array, one line each
void printboxes(const char *prefix, double boxes[ARRLENGTH][BOXDATA], int count)
{
    for (int i = 0; i < count; i++)
    {
        const char *quality = "full width seen";
        if (boxes[i][BOXQ] == QPARTIAL)
        {
            quality = "PARTLY seen";
        }
        else if (boxes[i][BOXQ] == QUNRELIABLE)
        {
            quality = "UNRELIABLE";
        }
        printf("%s Box %d: x=%.1f mm, height=%.1f mm, width=%.1f mm (%s)\n", prefix, i + 1, boxes[i][BOXX],
               boxes[i][BOXH], boxes[i][BOXW], quality);
    }
}

// scans the whole rail with the claw at the top and records every box: boxes[i] = x of the centre, height, width, reliability
// forwardScan = true: home -> bumper. false: bumper -> home. Both give the same coordinates (sweeprail() corrects the delay)
// 1. raises the claw to the real top (raisetotop()), so every scan is from the same height
// 2. goes to the start end of the rail
// 3. re-measures the empty table there: within BASELINESHIFT of scanHeight = new baseline (scanHeight is by reference)
// 4. sweeps the rail at SCANSPEED (sweeprail())
// scanStatus tells whether the scan can be trusted: SCAN_OK, or why not (see scanstatusname())
// returns the number of objects found
int dataCollection(double boxes[ARRLENGTH][BOXDATA], bool forwardScan, double &x_cur, double &y_cur, double &scanHeight,
                   int &scanStatus)
{
    fillarray(boxes);
    scanStatus = SCAN_OK;
    printf("[SCAN] Starting a %s scan\n", forwardScan ? "forward (home -> bumper)" : "reverse (bumper -> home)");

    if (!raisetotop(y_cur))
    {
        scanStatus = SCAN_NOTTOP;
        printf("[ERROR] Scan not started: the claw did not reach the top, so the scanning height is unknown\n");
        return 0;
    }

    double startX = 0;
    double endX = XMAX;
    if (!forwardScan)
    {
        startX = XMAX;
        endX = 0;
    }
    if (!movex(startX, SPEED, x_cur))
    {
        scanStatus = SCAN_TIMEOUT;
        printf("[ERROR] Scan not started: could not reach the start of the rail (x = %.1f)\n", x_cur);
        return 0;
    }

    // re-measure the empty table at the start end
    double spread = 0;
    double tableNow = readmedian(7, spread);
    if (fabs(tableNow - scanHeight) <= BASELINESHIFT)
    {
        if (fabs(tableNow - scanHeight) > 1)
        {
            printf("[PERCEPTION] Table now reads %.1f mm (was %.1f): new baseline\n", tableNow, scanHeight);
        }
        scanHeight = tableNow;
    }
    else if (tableNow > scanHeight)
    {
        printf("[PERCEPTION] Table reads %.1f mm, further than the baseline %.1f: keeping the old baseline "
               "(is the claw higher than at calibration?)\n", tableNow, scanHeight);
    }
    else
    {
        printf("[PERCEPTION] Sensor reads %.1f mm at the start (baseline %.1f): something is under it, keeping the old baseline\n",
               tableNow, scanHeight);
    }

    int count = sweeprail(startX, endX, SCANSPEED, scanHeight, false, boxes, scanStatus, x_cur);

    if (scanStatus == SCAN_OK && count > MAXBOXES)
    {
        scanStatus = SCAN_TOOMANY;
    }
    for (int i = 0; i < count && scanStatus == SCAN_OK; i++)
    {
        if (boxes[i][BOXW] > MAXOBJWIDTH)
        {
            scanStatus = SCAN_MERGED;
        }
    }
    printf("[PERCEPTION] Scan %s: %d object(s), baseline %.1f mm\n", scanstatusname(scanStatus), count, scanHeight);
    printboxes("[PERCEPTION]", boxes, count);
    if (scanStatus == SCAN_TOOMANY)
    {
        printf("[ERROR] Found %d objects but the robot sorts at most %d. Remove the extra objects.\n", count, MAXBOXES);
    }
    if (scanStatus == SCAN_MERGED)
    {
        printf("[ERROR] An object wider than %d mm was seen: probably two boxes touching. Separate them.\n", MAXOBJWIDTH);
    }
    return count;
}
