#include "vex.h"

using namespace vex;

// Sorting.cpp: ranking boxes by height, working out their zones, planning moves, and running the sort.
// The planning functions (spotrange ... planmove) never move the robot: they work on a copy of the box positions,
// so they can be tested on a computer. sorting() is the only part here that moves anything.

// the lowest and highest x (sensor coordinates) a box can be placed at: RAILMARGIN from each end of the rail,
// and the claw (at x + XOFFSET) must be able to reach it
void spotrange(double &lowest, double &highest)
{
    lowest = BOXWIDTH / 2.0 + RAILMARGIN;
    if (-XOFFSET > lowest)
    {
        lowest = -XOFFSET;
    }
    highest = XMAX - BOXWIDTH / 2.0 - RAILMARGIN;
    if (XMAX - XOFFSET < highest)
    {
        highest = XMAX - XOFFSET;
    }
}

// splits the usable rail into m equal zones; targets[r] = the middle of zone r (zone 0 = closest to home)
// accept = how far from its target a box may be and still count as in its zone (ZONEACCEPT, smaller if zones are narrow)
// one box: its target is the middle of the usable rail
void computetargets(int m, double targets[MAXBOXES], double &accept)
{
    double lowest = 0;
    double highest = 0;
    spotrange(lowest, highest);
    if (m < 1)
    {
        m = 1;
    }
    if (m > MAXBOXES)
    {
        m = MAXBOXES;
    }
    double zone = (highest - lowest) / m;
    for (int r = 0; r < m; r++)
    {
        targets[r] = lowest + zone * (r + 0.5);
    }
    accept = ZONEACCEPT;
    double fit = zone / 2.0 - BOXWIDTH / 2.0 - 2; // a box inside this still sits fully inside its zone
    if (m > 1 && fit < accept)
    {
        accept = fit;
    }
    if (accept < MOVETOL)
    {
        accept = MOVETOL;
    }
}

// puts the box numbers in order of height in order[]: order[0] = shortest
// 1. sorts strictly by height
// 2. boxes within HEIGHTTOLERANCE / 2 of the shortest box of their group form a group of "equal" boxes,
//    and inside a group they are ordered by rail position (closer to home first)
// this gives one clear answer every time (a pairwise "within tolerance" comparison can contradict itself with 3 boxes),
// and boxes that only differ by sensor jitter never need to swap places
void rankboxes(double boxes[ARRLENGTH][BOXDATA], int count, int order[ARRLENGTH])
{
    for (int j = 0; j < count; j++)
    {
        order[j] = j;
    }
    // 1. strict height order
    for (int i = 0; i < count - 1; i++)
    {
        for (int k = 0; k < count - 1 - i; k++)
        {
            int a = order[k];
            int b = order[k + 1];
            if (boxes[a][BOXH] > boxes[b][BOXH] || (boxes[a][BOXH] == boxes[b][BOXH] && boxes[a][BOXX] > boxes[b][BOXX]))
            {
                order[k] = b;
                order[k + 1] = a;
            }
        }
    }
    // 2. groups of equal heights, ordered by x
    int start = 0;
    while (start < count)
    {
        // a group is every box within HEIGHTTOLERANCE / 2 of the group's SHORTEST box. half, because the final check
        // allows the whole HEIGHTTOLERANCE: the other half is room for sensor noise on that scan
        // (and comparing to the shortest, not the previous box, stops 63, 66, 68 being chained into one group)
        int end = start;
        while (end + 1 < count && boxes[order[end + 1]][BOXH] - boxes[order[start]][BOXH] <= HEIGHTTOLERANCE / 2.0)
        {
            end++;
        }
        for (int i = start; i < end; i++)
        {
            for (int k = start; k < end - (i - start); k++)
            {
                if (boxes[order[k]][BOXX] > boxes[order[k + 1]][BOXX])
                {
                    int temp = order[k];
                    order[k] = order[k + 1];
                    order[k + 1] = temp;
                }
            }
        }
        start = end + 1;
    }
}

// prints the boxes in height order (the sorted array), shortest first: every box in the terminal, and the heights
// on line 2 of the Brain screen, left there for 2 seconds so it can be read
void printsorted(double boxes[ARRLENGTH][BOXDATA], int m)
{
    int order[ARRLENGTH];
    rankboxes(boxes, m, order);
    printf("[SORT] Sorted array (shortest to tallest):\n");
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("Sorted:");
    for (int r = 0; r < m; r++)
    {
        printf("[SORT]   %d. height %.1f mm, at x = %.1f mm\n", r + 1, boxes[order[r]][BOXH], boxes[order[r]][BOXX]);
        Brain.Screen.print(" %.0f", boxes[order[r]][BOXH]);
    }
    wait(2, seconds);
}

// the width to plan with for box i: its measured width if both edges were seen and it looked right, otherwise BOXWIDTH.
// a partly seen box measured WIDER than BOXWIDTH uses that bigger width, so the plan leaves more room around it
// (the live destination check saw such a box about 9 mm away from where the scan put it)
double boxwidthof(double boxes[ARRLENGTH][BOXDATA], int i)
{
    double width = BOXWIDTH;
    if (boxes[i][BOXQ] == QFULL || (boxes[i][BOXQ] == QPARTIAL && boxes[i][BOXW] > BOXWIDTH))
    {
        width = boxes[i][BOXW];
    }
    return width;
}

// can box b be moved from pos[b] to dest? (pos, w, h = position, width, height of every box)
// returns LEVEL_SAFE, LEVEL_TIGHT, or -1 if the move is not allowed:
// - the claw must be able to reach the box (pos + XOFFSET on the rail), dest must be on the usable rail (spotrange())
//   and actually somewhere else (more than PLACEDRANGE away)
// - every other box must be at least half of both widths + TIGHTGAP from dest, or the box would be set down too
//   close to see it separately. closer than the open claw + BUFFER = TIGHT (the opening jaws may nudge it)
// - the open claw coming down to grab box b may land on a neighbour whose edge is within CLAWHALFWIDTH of box b's
//   centre (a finger on top of it). riskyPick = false: not allowed. riskyPick = true: allowed as TIGHT (only used
//   when no plan exists without it; the pickup notices if the claw stops on the neighbour and re-plans)
// - while carried, the box's bottom is as high above the table as the claw lowered to grip it
//   (table + GRIPOFFSET = scanHeight + GRIPOFFSET, the same for every box, capped at the table + GRIPMARGIN): every box under the path
//   must be at least TRANSPORTMARGIN lower than that
int movelevel(double pos[MAXBOXES], double w[MAXBOXES], double h[MAXBOXES], int n, int b, double dest, double scanHeight,
              bool riskyPick)
{
    double lowest = 0;
    double highest = 0;
    spotrange(lowest, highest);
    int level = LEVEL_SAFE;
    // the claw (at pos + XOFFSET) must be able to reach the box where it is now
    bool reachable = pos[b] + XOFFSET >= 0 && pos[b] + XOFFSET <= XMAX;
    if (!reachable || dest < lowest - 0.5 || dest > highest + 0.5 || fabs(dest - pos[b]) <= PLACEDRANGE)
    {
        level = -1;
    }
    double lift = scanHeight + GRIPOFFSET; // = how far the claw lowers to grip it (it lifts by the same amount)
    if (lift > scanHeight + GRIPMARGIN)
    {
        lift = scanHeight + GRIPMARGIN; // the pickup never lowers further than this
    }
    double pathLow = pos[b];
    double pathHigh = dest;
    if (dest < pos[b])
    {
        pathLow = dest;
        pathHigh = pos[b];
    }
    for (int i = 0; i < n && level >= 0; i++)
    {
        if (i != b)
        {
            double dDest = fabs(dest - pos[i]);
            double dPick = fabs(pos[b] - pos[i]);
            bool underPath = pos[i] + w[i] / 2 > pathLow - w[b] / 2 && pos[i] - w[i] / 2 < pathHigh + w[b] / 2;
            if (dDest < (w[b] + w[i]) / 2 + TIGHTGAP)
            {
                level = -1;
            }
            else if (dPick < CLAWHALFWIDTH + w[i] / 2 && !riskyPick)
            {
                level = -1; // the open claw coming down onto box b may land on box i (a finger on top of it)
            }
            else if (underPath && h[i] + TRANSPORTMARGIN > lift)
            {
                level = -1; // the carried box would hit box i
            }
            else if (dDest < CLAWHALFWIDTH + w[i] / 2 + BUFFER || dPick < CLAWHALFWIDTH + w[i] / 2)
            {
                level = LEVEL_TIGHT; // the claw opening at the destination may nudge box i, or (riskyPick only) the
                                     // open claw coming down may touch box i
            }
        }
    }
    return level;
}

// true if every box is within accept of its own target
bool planatgoal(double pos[MAXBOXES], double target[MAXBOXES], int n, double accept)
{
    bool atGoal = true;
    for (int i = 0; i < n; i++)
    {
        if (fabs(pos[i] - target[i]) > accept)
        {
            atGoal = false;
        }
    }
    return atGoal;
}

// up to 2 good places to PARK box b out of the way: the best one on the home side of it and the best one on the
// bumper side. "best" = blocks as few of the other boxes' targets as possible, then doesn't trap a box (parked so
// close that the open claw can't come down on it or its neighbour), then safe before tight, then closest
// plus the two ends of the usable rail (out of everyone's way), if box b may go there
// returns how many it found (0-4) in choices[]
int parkingchoices(double pos[MAXBOXES], double w[MAXBOXES], double h[MAXBOXES], double target[MAXBOXES], int n, int b,
                   double scanHeight, double choices[4], bool riskyPick)
{
    double lowest = 0;
    double highest = 0;
    spotrange(lowest, highest);
    double leftX = -1;
    double leftScore = NOPLAN;
    double rightX = -1;
    double rightScore = NOPLAN;
    for (double x = lowest; x <= highest + 0.01; x += PARKSTEP)
    {
        int level = movelevel(pos, w, h, n, b, x, scanHeight, riskyPick);
        if (level >= 0 && fabs(x - target[b]) > ZONEACCEPT) // going to its own target is planned separately
        {
            int covers = 0;
            int traps = 0;
            for (int j = 0; j < n; j++)
            {
                // PLANMARGIN extra: a parked box landing a few mm off must not make the next box's move tight
                if (j != b && fabs(x - target[j]) < CLAWHALFWIDTH + BOXWIDTH / 2.0 + BUFFER + PLANMARGIN)
                {
                    covers++;
                }
                // parked this close to box j, the open claw can't come down on either of them any more
                // (see movelevel()): one of them has to be picked up again later, so avoid it
                double wide = w[j];
                if (w[b] > wide)
                {
                    wide = w[b];
                }
                if (j != b && fabs(x - pos[j]) < CLAWHALFWIDTH + wide / 2 + PLANMARGIN)
                {
                    traps++;
                }
            }
            double score = covers * 1000 + traps * 500 + level * 100 + fabs(x - pos[b]);
            if (x < pos[b] && score < leftScore)
            {
                leftScore = score;
                leftX = x;
            }
            if (x > pos[b] && score < rightScore)
            {
                rightScore = score;
                rightX = x;
            }
        }
    }
    int count = 0;
    if (leftX >= 0)
    {
        choices[count] = leftX;
        count++;
    }
    if (rightX >= 0)
    {
        choices[count] = rightX;
        count++;
    }
    // the rail ends: the safest out-of-the-way spots, often the only way to free up the middle with 3 boxes.
    // where the claw's reach (x + XOFFSET on the rail) is what limits the end, keep PLANMARGIN from it: a box that
    // lands a few mm past the spot could otherwise be out of the claw's reach
    double ends[2] = {lowest, highest};
    if (ends[0] + XOFFSET - PLANMARGIN < 0)
    {
        ends[0] = PLANMARGIN - XOFFSET;
    }
    if (ends[1] + XOFFSET + PLANMARGIN > XMAX)
    {
        ends[1] = XMAX - XOFFSET - PLANMARGIN;
    }
    for (int e = 0; e < 2; e++)
    {
        bool isNew = fabs(ends[e] - leftX) > 0.5 && fabs(ends[e] - rightX) > 0.5;
        if (isNew && fabs(ends[e] - target[b]) > ZONEACCEPT && movelevel(pos, w, h, n, b, ends[e], scanHeight, riskyPick) >= 0)
        {
            choices[count] = ends[e];
            count++;
        }
    }
    return count;
}

// looks up to depthLeft moves ahead for the cheapest way to get every box to its target
// each move: one box goes to its own zone (middle or either side of it), or to one of its parking choices (moving the box that was just
// moved again is never useful, so lastBox is skipped). cost = MOVECOST per move + TIGHTCOST per tight move
// + TRAVELCOST per mm the carriage travels. returns the cost (NOPLAN if impossible), and the first move of that plan
// budget = only plans cheaper than this matter (NOPLAN = no limit). it makes the search much faster without changing
// which plan it finds: a branch that already costs as much as the best plan found so far is not explored further
double plansearch(double pos[MAXBOXES], double w[MAXBOXES], double h[MAXBOXES], double target[MAXBOXES], int n,
                  double accept, double scanHeight, double carriageX, int depthLeft, int lastBox,
                  int &firstBox, double &firstDest, int &firstLevel, bool riskyPick, double budget)
{
    double best = NOPLAN;
    bool atGoal = planatgoal(pos, target, n, accept);
    if (atGoal)
    {
        best = 0;
    }
    if (depthLeft >= 3)
    {
        // planning can take a moment: pause 1 ms now and then so the Brain keeps its screen and terminal running
        // (a long calculation with no pause can look frozen), and the Touch LED still works as an emergency stop
        wait(1, msec);
        checkestop();
    }
    // not done yet, and even one more move (at least MOVECOST) can't beat the budget: nothing to find here
    bool worthIt = !atGoal && depthLeft > 0 && budget > MOVECOST;
    for (int b = 0; b < n && worthIt; b++)
    {
        if (b != lastBox)
        {
            double dests[7];
            int nd = 0;
            if (fabs(pos[b] - target[b]) > accept)
            {
                // its zone: the middle, or half the allowed distance to either side of it. the middle can be too close
                // to a neighbour for the open claw to come down on either box again; a little to one side may not be
                dests[nd] = target[b];
                dests[nd + 1] = target[b] - accept / 2;
                dests[nd + 2] = target[b] + accept / 2;
                nd = nd + 3;
            }
            // parking spots are never more than ZONEACCEPT from the box's own target, so parking can't be the LAST move
            // of a finished plan: on the last move only the zone spots are tried (this is most of the time saved)
            if (depthLeft > 1)
            {
                double park[4];
                int np = parkingchoices(pos, w, h, target, n, b, scanHeight, park, riskyPick);
                for (int p = 0; p < np; p++)
                {
                    dests[nd] = park[p];
                    nd++;
                }
            }
            for (int d = 0; d < nd; d++)
            {
                double limit = best; // a plan through this move must cost less than this to be worth anything
                if (budget < limit)
                {
                    limit = budget;
                }
                int level = -1;
                double stepCost = MOVECOST + TRAVELCOST * (fabs(carriageX - pos[b]) + fabs(dests[d] - pos[b]));
                if (stepCost < limit)
                {
                    level = movelevel(pos, w, h, n, b, dests[d], scanHeight, riskyPick);
                }
                if (level >= 0)
                {
                    double next[MAXBOXES];
                    for (int i = 0; i < n; i++)
                    {
                        next[i] = pos[i];
                    }
                    next[b] = dests[d];
                    if (level == LEVEL_TIGHT)
                    {
                        stepCost += TIGHTCOST;
                    }
                    int fb = -1;
                    double fd = 0;
                    int fl = 0;
                    double rest = NOPLAN;
                    if (stepCost < limit)
                    {
                        rest = plansearch(next, w, h, target, n, accept, scanHeight, dests[d], depthLeft - 1, b, fb, fd,
                                          fl, riskyPick, limit - stepCost);
                    }
                    if (rest < NOPLAN && stepCost + rest < best)
                    {
                        best = stepCost + rest;
                        firstBox = b;
                        firstDest = dests[d];
                        firstLevel = level;
                    }
                }
            }
        }
    }
    return best;
}

// plans from the latest scan (n boxes in boxes[]) and returns the FIRST move to make: moveBox (its row in boxes[]),
// moveDest (x to put it at), moveLevel (LEVEL_SAFE / LEVEL_TIGHT)
// tries plans of 1, 2, ... MAXPLANDEPTH moves and keeps the cheapest; stops early once no longer plan could be cheaper
// returns 0 if the boxes are already in their zones, the number of moves in the plan, or -1 if no plan exists
// printPlan = also print every step of the plan
int planmove(double boxes[ARRLENGTH][BOXDATA], int n, double scanHeight, double carriageX, bool printPlan,
             int &moveBox, double &moveDest, int &moveLevel)
{
    if (n < 1 || n > MAXBOXES)
    {
        printf("[PLANNER] Can't plan for %d boxes (1 to %d)\n", n, MAXBOXES);
        return -1;
    }
    double pos[MAXBOXES];
    double w[MAXBOXES];
    double h[MAXBOXES];
    double target[MAXBOXES];
    double zones[MAXBOXES];
    double accept = 0;
    int order[ARRLENGTH];
    computetargets(n, zones, accept);
    accept = accept - ZONEMARGIN; // plan to well inside the zones, so the final check passes despite sensor noise
    rankboxes(boxes, n, order);
    for (int i = 0; i < n; i++)
    {
        pos[i] = boxes[i][BOXX];
        w[i] = boxwidthof(boxes, i);
        h[i] = boxes[i][BOXH];
    }
    for (int r = 0; r < n; r++)
    {
        target[order[r]] = zones[r];
        printf("[PLANNER] Rank %d (height %.1f, now at x=%.1f) -> zone %d, target x=%.1f (+-%.1f)\n", r + 1,
               h[order[r]], pos[order[r]], r + 1, zones[r], accept);
    }

    if (planatgoal(pos, target, n, accept))
    {
        printf("[PLANNER] Every box is already in its zone\n");
        return 0;
    }

    // pass 1: only moves where the open claw can't come down on a neighbour. pass 2 (only if pass 1 finds nothing):
    // also allow that, as TIGHT moves (each costs TIGHTCOST, so it still uses as few as it can)
    double best = NOPLAN;
    bool risky = false;
    for (int pass = 1; pass <= 2 && best >= NOPLAN; pass++)
    {
        risky = pass == 2;
        if (risky)
        {
            printf("[PLANNER] No fully safe plan. Trying again, allowing the open claw to come down close to a "
                   "neighbouring box (TIGHT pickups)\n");
        }
        bool stop = false;
        for (int depth = 1; depth <= MAXPLANDEPTH && !stop; depth++)
        {
            int fb = -1;
            double fd = 0;
            int fl = 0;
            double cost = plansearch(pos, w, h, target, n, accept, scanHeight, carriageX, depth, -1, fb, fd, fl, risky,
                                     best);
            if (cost < best)
            {
                best = cost;
                moveBox = fb;
                moveDest = fd;
                moveLevel = fl;
            }
            if (best <= MOVECOST * (depth + 1)) // any plan with more moves costs at least this much
            {
                stop = true;
            }
        }
    }
    if (best >= NOPLAN)
    {
        printf("[PLANNER] No sequence of up to %d moves exists for this arrangement, even with TIGHT pickups\n",
               MAXPLANDEPTH);
        return -1;
    }
    if (risky)
    {
        printf("[PLANNER] WARNING: this plan has TIGHT pickups next to another box. If the claw lands on that box, "
               "the pickup stops and re-plans\n");
    }

    // count (and optionally print) the steps by following the plan on a copy
    int steps = 0;
    double sim[MAXBOXES];
    for (int i = 0; i < n; i++)
    {
        sim[i] = pos[i];
    }
    double simCarriage = carriageX;
    int last = -1;
    bool following = true;
    for (int s = 0; s < MAXPLANDEPTH && following; s++)
    {
        int fb = moveBox;
        double fd = moveDest;
        int fl = moveLevel;
        double cost = 0;
        if (s > 0)
        {
            cost = plansearch(sim, w, h, target, n, accept, scanHeight, simCarriage, MAXPLANDEPTH - s, last, fb, fd, fl,
                              risky, NOPLAN);
        }
        if (planatgoal(sim, target, n, accept) || cost >= NOPLAN || fb < 0)
        {
            following = false;
        }
        else
        {
            if (printPlan)
            {
                printf("[PLANNER] Plan step %d: box at x=%.1f (height %.1f) -> x=%.1f (%s)%s\n", s + 1, sim[fb], h[fb], fd,
                       fl == LEVEL_TIGHT ? "TIGHT" : "safe", fabs(fd - target[fb]) <= accept ? "" : " [temporary parking]");
            }
            sim[fb] = fd;
            simCarriage = fd;
            last = fb;
            steps++;
        }
    }
    printf("[PLANNER] Next move: box at x=%.1f (height %.1f) -> x=%.1f, %s%s. Plan has %d move(s)\n", pos[moveBox],
           h[moveBox], moveDest, moveLevel == LEVEL_TIGHT ? "TIGHT" : "safe",
           fabs(moveDest - target[moveBox]) <= accept ? "" : " (temporary parking: it's in the way)", steps);
    return steps;
}

// true if the scanned heights (sorted) still match the heights seen at the start, within HEIGHTCHECKTOL each
// (a box that suddenly reads much shorter has probably tipped over)
bool heightsmatch(double boxes[ARRLENGTH][BOXDATA], int n, double expectH[MAXBOXES])
{
    double now[MAXBOXES];
    for (int i = 0; i < n; i++)
    {
        now[i] = boxes[i][BOXH];
    }
    for (int i = 0; i < n - 1; i++)
    {
        for (int k = 0; k < n - 1 - i; k++)
        {
            if (now[k] > now[k + 1])
            {
                double temp = now[k];
                now[k] = now[k + 1];
                now[k + 1] = temp;
            }
        }
    }
    bool match = true;
    for (int i = 0; i < n; i++)
    {
        if (fabs(now[i] - expectH[i]) > HEIGHTCHECKTOL)
        {
            match = false;
            printf("[VERIFY] Box heights changed: expected %.1f, now %.1f\n", expectH[i], now[i]);
        }
    }
    return match;
}

// scans the rail again until it sees exactly m boxes with a complete scan (up to SCANRETRIES scans)
// returns the number of boxes (m), or -1 if it never got a good scan (scanStatus says why)
int freshscan(double boxes[ARRLENGTH][BOXDATA], int m, double &x_cur, double &y_cur, double &scanHeight, int &scanStatus)
{
    int n = -1;
    bool done = false;
    for (int attempt = 1; attempt <= SCANRETRIES && !done; attempt++)
    {
        printf("[VERIFY] Rescanning the rail (attempt %d of %d)\n", attempt, SCANRETRIES);
        // start from whichever end is nearer (both directions give the same coordinates), so it doesn't drive home first
        bool forwardScan = x_cur < XMAX / 2.0;
        int count = dataCollection(boxes, forwardScan, x_cur, y_cur, scanHeight, scanStatus);
        if (scanStatus == SCAN_OK && count == m)
        {
            n = count;
            done = true;
            printf("[VERIFY] All %d boxes detected\n", m);
        }
        else if (scanStatus == SCAN_NOTTOP || scanStatus == SCAN_SENSOR || count > MAXBOXES)
        {
            done = true; // scanning again won't help
        }
        else
        {
            printf("[RECOVERY] Scan %s with %d of %d boxes: scanning again\n", scanstatusname(scanStatus), count, m);
        }
    }
    return n;
}

// sorts m boxes (boxes[] = a fresh scan) into their zones, shortest closest to home. one move at a time:
//   observe (scan) -> check (all boxes there, heights unchanged, already done?) -> plan -> make ONE move -> rescan
// ordinary failures (box not found, grip failed, destination occupied, landing not confirmed) are retried after a
// rescan, up to MAXFAILURES. anything unsafe stops at once
// returns SORT_DONE (the scan shows every box in its zone), SORT_FAILED (stopped, but safe) or SORT_UNSAFE
int sorting(double boxes[ARRLENGTH][BOXDATA], int m, double &x_cur, double &y_cur, double &scanHeight)
{
    if (m < 1 || m > MAXBOXES)
    {
        printf("[ERROR] Sorting needs 1 to %d boxes, the scan has %d\n", MAXBOXES, m);
        return SORT_FAILED;
    }
    printf("[PLANNER] Detected %d boxes\n", m);

    // heights at the start, sorted, to notice a box that changes (tips over)
    double expectH[MAXBOXES];
    for (int i = 0; i < m; i++)
    {
        expectH[i] = boxes[i][BOXH];
    }
    for (int i = 0; i < m - 1; i++)
    {
        for (int k = 0; k < m - 1 - i; k++)
        {
            if (expectH[k] > expectH[k + 1])
            {
                double temp = expectH[k];
                expectH[k] = expectH[k + 1];
                expectH[k + 1] = temp;
            }
        }
    }

    int result = -1; // still running
    int movesDone = 0;
    int failures = 0;
    bool needScan = false; // the first round uses the scan passed in
    int maxRounds = MAXMOVES + MAXFAILURES + 1;
    for (int round = 1; round <= maxRounds && result < 0; round++)
    {
        int scanStatus = SCAN_OK;
        int n = m;
        if (needScan)
        {
            n = freshscan(boxes, m, x_cur, y_cur, scanHeight, scanStatus);
        }
        if (n < 0)
        {
            faultreport("VERIFY", "a complete scan with every box", scanstatusname(scanStatus),
                        "a box moved, tipped over or is too close to another", scanStatus != SCAN_NOTTOP,
                        "stopping the sort");
            result = SORT_FAILED;
            if (scanStatus == SCAN_NOTTOP)
            {
                safetystop("claw height unknown");
                result = SORT_UNSAFE;
            }
        }
        else if (!heightsmatch(boxes, m, expectH))
        {
            faultreport("VERIFY", "the same box heights as at the start", "a height changed by more than HEIGHTCHECKTOL",
                        "a box tipped over", false, "stopping the sort: check the boxes");
            result = SORT_FAILED;
        }
        else if (arrangementok(boxes, m, m, ZONEMARGIN, false))
        {
            printf("[PLANNER] All boxes are in their zones after %d move(s)\n", movesDone);
            result = SORT_DONE;
        }
        else if (movesDone > 0 && orderedandspaced(boxes, m, m, true))
        {
            // already in height order with room between them: don't keep moving boxes just to centre them in zones
            // (only after at least one move, so the sort itself starts exactly as before)
            printf("[PLANNER] Boxes are in order after %d move(s): stopping\n", movesDone);
            result = SORT_DONE;
        }
        else if (movesDone >= MAXMOVES)
        {
            printf("[ERROR] Gave up after %d moves without finishing\n", movesDone);
            result = SORT_FAILED;
        }
        else
        {
            int moveBox = -1;
            double moveDest = 0;
            int moveLevel = LEVEL_SAFE;
            Brain.Screen.clearScreen();
            Brain.Screen.setCursor(1, 1);
            Brain.Screen.print("Planning...");
            printf("[PLANNER] Planning the next move\n");
            int steps = planmove(boxes, m, scanHeight, x_cur, true, moveBox, moveDest, moveLevel);
            if (steps < 0)
            {
                faultreport("PLANNER", "a safe sequence of moves", "none found",
                            "boxes too close together for the open claw, or a carried box would hit a taller one", false,
                            "stopping the sort: spread the boxes out");
                Brain.Screen.setCursor(3, 1);
                Brain.Screen.print("No safe plan");
                result = SORT_FAILED;
            }
            else
            {
                Brain.Screen.clearScreen();
                Brain.Screen.setCursor(1, 1);
                Brain.Screen.print("Sorting: move %d", movesDone + 1);
                Brain.Screen.setCursor(2, 1);
                Brain.Screen.print("x%.0f -> x%.0f", boxes[moveBox][BOXX], moveDest);
                double landedX = -1;
                int moved = pickupandplace(boxes[moveBox][BOXX], boxes[moveBox][BOXH], boxes[moveBox][BOXT], moveDest, moveLevel == LEVEL_TIGHT,
                                           x_cur, y_cur, scanHeight, landedX);
                printf("[PLANNER] Move result: %s\n", movestatusname(moved));
                if (moved == MOVE_OK)
                {
                    movesDone++;
                }
                else if (moved == MOVE_UNSAFE)
                {
                    result = SORT_UNSAFE;
                }
                else
                {
                    failures++;
                    printf("[RECOVERY] Failed attempt %d of %d: rescanning and re-planning\n", failures, MAXFAILURES);
                    if (failures >= MAXFAILURES)
                    {
                        printf("[ERROR] Too many failed attempts, stopping the sort\n");
                        result = SORT_FAILED;
                    }
                }
                needScan = true; // never plan from stale positions
            }
        }
    }
    if (result < 0)
    {
        result = SORT_FAILED;
    }
    return result;
}
