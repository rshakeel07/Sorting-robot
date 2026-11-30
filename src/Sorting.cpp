#include "vex.h"

using namespace vex;

// shorter one always on the home side? (within 2.5 mm = same height)
bool inorder(double boxes[MAXBOXES][BOXDATA], int n)
{
    bool ok = true;
    for (int i = 0; i < n; i++)
    {
        for (int j = 0; j < n; j++)
        {
            if (boxes[i][BOXX] < boxes[j][BOXX] && boxes[i][BOXH] > boxes[j][BOXH] + 2.5)
            {
                ok = false;
            }
        }
    }
    return ok;
}

// can box b sit at dest? on the rail, and half widths + claw from the rest
bool spotfree(double boxes[MAXBOXES][BOXDATA], int n, int b, double dest)
{
    bool ok = dest >= SPOTMIN && dest <= SPOTMAX;
    for (int i = 0; i < n; i++)
    {
        double gap = (boxes[b][BOXW] + boxes[i][BOXW]) / 2 + CLAWWIDTH;
        if (i != b && fabs(dest - boxes[i][BOXX]) < gap)
        {
            ok = false;
        }
    }
    return ok;
}

// cheapest way to get them in order within depth moves. gives back the first move
double plansearch(double boxes[MAXBOXES][BOXDATA], int n, double carriage, int depth, int lastBox, double limit,
                  int &moveBox, double &moveDest)
{
    if (inorder(boxes, n))
    {
        return 0;
    }
    if (depth == 0)
    {
        return NOPLAN;
    }
    if (depth > 1)
    {
        checkestop();
    }

    double best = NOPLAN;
    for (int b = 0; b < n; b++)
    {
        // rail ends, or right beside another box
        double spots[2 + 2 * MAXBOXES];
        int count = 2;
        spots[0] = SPOTMIN;
        spots[1] = SPOTMAX;
        for (int i = 0; i < n; i++)
        {
            if (i != b)
            {
                double beside = (boxes[b][BOXW] + boxes[i][BOXW]) / 2 + CLAWWIDTH + SLACK;
                spots[count] = boxes[i][BOXX] - beside;
                spots[count + 1] = boxes[i][BOXX] + beside;
                count += 2;
            }
        }

        // not the box that just moved
        for (int k = 0; k < count && b != lastBox; k++)
        {
            double dest = spots[k];
            double from = boxes[b][BOXX];
            bool nudge = fabs(dest - from) <= SLACK; // not worth a trip
            // 100 a move + a bit for distance
            double cost = 100 + 0.1 * (fabs(carriage - from) + fabs(dest - from));

            if (!nudge && cost < limit && spotfree(boxes, n, b, dest))
            {
                // try it, cost out the rest, put it back
                int nextBox = -1;
                double nextDest = 0;
                boxes[b][BOXX] = dest;
                cost += plansearch(boxes, n, dest, depth - 1, b, limit - cost, nextBox, nextDest);
                boxes[b][BOXX] = from;
                if (cost < best)
                {
                    best = cost;
                    limit = cost; // only cheaper from here
                    moveBox = b;
                    moveDest = dest;
                }
            }
        }
    }
    return best;
}

// plan 4 ahead, move one box, look again. till they're in order
void sortloop(double boxes[MAXBOXES][BOXDATA], int n, double &x_cur, double table)
{
    // what it's going for
    double goal[MAXBOXES][BOXDATA];
    memcpy(goal, boxes, sizeof(goal));
    sortboxes(goal, n);
    printf("[SORT] heights, home -> bumper:");
    for (int i = 0; i < n; i++)
    {
        printf(" %.0f", goal[i][BOXH]);
    }
    printf("\n");

    int moves = 0;
    bool done = false;
    while (n > 0 && !done)
    {
        int b = -1;
        double dest = 0;
        double cost = NOPLAN;
        if (!inorder(boxes, n) && moves < 8)
        {
            show("Planning");
            cost = plansearch(boxes, n, x_cur, 4, -1, NOPLAN, b, dest);
        }

        if (cost < NOPLAN)
        {
            moves++;
            printf("[PLAN] move %d: box at x %.1f -> x %.1f\n", moves, boxes[b][BOXX], dest);
            show("Moving a box");
            pickupandplace(boxes[b][BOXX], dest, x_cur, table);
            n = scanrail(boxes, x_cur, table);
        }
        else
        {
            // in order, stuck or out of moves
            done = true;
        }
    }
}
