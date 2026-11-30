#include "vex.h"

using namespace vex;

// ports
brain Brain;
motor xMotor = motor(PORT7, true);
motor yMotor = motor(PORT8, false);
motor clawMotor = motor(PORT3, true);
distance Distance4 = distance(PORT9);
bumper Bumper7 = bumper(PORT10);
touchled TouchLED9 = touchled(PORT6);

// one line on the brain
void show(const char *text)
{
    Brain.Screen.clearScreen();
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("%s", text);
}

int main()
{
    double boxes[MAXBOXES][BOXDATA];
    double x_cur = 0;
    double table = 0;

    // green = ready. press, let go, it starts
    TouchLED9.on(green);
    show("Press LED to start");
    while (!TouchLED9.pressing())
    {}
    while (TouchLED9.pressing())
    {}
    TouchLED9.off();

    calibrateGantry(table, x_cur);

    int n = scanrail(boxes, x_cur, table);
    if (n == 0)
    {
        // nothing, wait at home and look once more
        nobox(x_cur);
        n = scanrail(boxes, x_cur, table);
    }

    if (n > 0)
    {
        sortloop(boxes, n, x_cur, table);

        // one last look
        n = scanrail(boxes, x_cur, table);
        if (inorder(boxes, n))
        {
            show("Sorted");
            printf("[DONE] sorted\n");
        }
        else
        {
            show("Not sorted");
            printf("[DONE] not sorted\n");
        }
        finish(x_cur);
    }
    else
    {
        // still nothing, home and shut off
        printf("[DONE] no boxes\n");
        movex(0, x_cur);
        Brain.programStop();
    }
}
