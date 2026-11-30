#include "vex.h"

using namespace vex;

// grab the box at fromX, drop it at toX
void pickupandplace(double fromX, double toX, double &x_cur, double table)
{
    // over it, down, grab, up
    raisetotop();
    movex(fromX + XOFFSET, x_cur);
    double depth = lowerby(table + GRIPOFFSET);
    claw(false, CLAWCLOSE);
    raisetotop();

    // over the spot, same way down, let go, up
    movex(toX + XOFFSET, x_cur);
    lowerby(depth);
    claw(true, CLAWCLOSE);
    raisetotop();
}
