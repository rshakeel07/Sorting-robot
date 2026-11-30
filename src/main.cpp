#include "vex.h"

using namespace vex;

// Devices: the only globals allowed. Constants and function declarations are in include/vex.h.
// The ports and "reversed" settings match the robot; only change them after a hardware test shows a wrong direction.
brain Brain;
motor xMotor = motor(PORT7, true);
motor yMotor = motor(PORT8, false);
motor clawMotor = motor(PORT3, true);
distance Distance4 = distance(PORT9);
bumper Bumper7 = bumper(PORT10);
touchled TouchLED9 = touchled(PORT6);

// everything after calibration: scan, handle no boxes / too many / already sorted, sort, verify, show the result
// (the real program and test 12 both use this, so they can't drift apart)
// returns SORT_DONE, SORT_FAILED (safe to go home) or SORT_UNSAFE (stay where it is)
int sortflow(double &x_cur, double &y_cur, double &scanHeight)
{
    double boxes[ARRLENGTH][BOXDATA];
    int scanStatus = SCAN_OK;
    int result = SORT_FAILED;

    // 1. scan home -> bumper
    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("Scanning...");
    int m = dataCollection(boxes, true, x_cur, y_cur, scanHeight, scanStatus);

    // 2. no boxes: wait, then scan back toward home in case boxes were put down
    if (scanStatus == SCAN_OK && m == 0)
    {
        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("No boxes, waiting...");
        nobox();
        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("Scanning again...");
        m = dataCollection(boxes, false, x_cur, y_cur, scanHeight, scanStatus);
    }

    Brain.Screen.setCursor(2, 1);
    if (scanStatus != SCAN_OK)
    {
        TouchLED9.on(orange);
        Brain.Screen.print("Scan: %s", scanstatusname(scanStatus));
        printf("[ERROR] Not sorting: the scan %s\n", scanstatusname(scanStatus));
        if (scanStatus == SCAN_NOTTOP)
        {
            safetystop("claw height unknown after a failed raise");
            result = SORT_UNSAFE;
        }
    }
    else if (m == 0)
    {
        TouchLED9.on(red);
        Brain.Screen.print("No boxes found");
        printf("[SCAN] No boxes found on either scan\n");
    }
    else if (arrangementok(boxes, m, m, ZONEMARGIN, true) || orderedandspaced(boxes, m, m, true))
    {
        // 3. already sorted (in their zones, or in height order with room between them, the same rule the final
        // check uses): don't move anything
        TouchLED9.on(green);
        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("Already sorted");
        Brain.Screen.setCursor(2, 1);
        Brain.Screen.print("%d boxes in order", m);
        printf("[VERIFY] Boxes already sorted (%d boxes): nothing to do\n", m);
        result = SORT_DONE;
    }
    else
    {
        // 4. sort, then 5. check with a completely new scan
        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("Sorting...");
        result = sorting(boxes, m, x_cur, y_cur, scanHeight);

        bool success = false;
        if (result == SORT_DONE)
        {
            Brain.Screen.clearScreen();
            Brain.Screen.setCursor(1, 1);
            Brain.Screen.print("Verifying...");
            success = verifysort(m, x_cur, y_cur, scanHeight);
            if (!success)
            {
                result = SORT_FAILED;
            }
        }
        Brain.Screen.setCursor(2, 1);
        if (success)
        {
            TouchLED9.on(green);
            Brain.Screen.print("Sorting Successful");
        }
        else
        {
            if (result != SORT_UNSAFE)
            {
                TouchLED9.on(orange);
            }
            Brain.Screen.print("Sorting Failed");
        }
    }
    printf("[INIT] Run finished: %s\n", result == SORT_DONE ? "sorted" : (result == SORT_UNSAFE ? "SAFETY STOP" : "not sorted"));
    return result;
}

int main()
{
    // test mode: open the test menu instead of the real program (set TESTMODE to 0 in include/vex.h for a real run)
    if (TESTMODE == 1)
    {
        runtests();
        Brain.programStop();
    }
    else
    {
        // current position and the table baseline are local and get passed into functions
        double x_cur = 0;
        double y_cur = 0;
        double scanHeight = 0;

        // 1. start-up: wait for the Touch LED to be pressed (a person starting the robot: no time limit on purpose)
        Brain.Screen.clearScreen();
        Brain.Screen.setCursor(1, 1);
        Brain.Screen.print("Press to start");
        printf("[INIT] Waiting for the Touch LED\n");
        while (!TouchLED9.pressing())
        {}

        if (calibrateGantry(scanHeight)) // prints its own messages and sets the Touch LED colour
        {
            x_cur = 0;
            y_cur = 0;
            int result = sortflow(x_cur, y_cur, scanHeight);
            // 6. shutdown: raise the claw, go home (only if that's known to be safe), stop everything
            shutdown(x_cur, y_cur, result != SORT_UNSAFE);
        }
        else
        {
            // calibration failed, so the robot doesn't know where it is: stop without moving
            safetystop("calibration failed");
            Brain.Screen.setCursor(4, 1);
            Brain.Screen.print("Press LED to end");
            while (!TouchLED9.pressing())
            {}
            Brain.programStop();
        }
    }
}
