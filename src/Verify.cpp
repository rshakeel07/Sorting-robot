#include "vex.h"

using namespace vex;

// puts the box numbers in order along the rail in byX[]: byX[0] = closest to home
void orderbyx(double boxes[ARRLENGTH][BOXDATA], int n, int byX[ARRLENGTH])
{
    for (int i = 0; i < n; i++)
    {
        byX[i] = i;
    }
    for (int i = 0; i < n - 1; i++)
    {
        for (int k = 0; k < n - 1 - i; k++)
        {
            if (boxes[byX[k]][BOXX] > boxes[byX[k + 1]][BOXX])
            {
                int temp = byX[k];
                byX[k] = byX[k + 1];
                byX[k + 1] = temp;
            }
        }
    }
}

// true if heights don't go down from home toward the bumper: going along the rail, each box is at most
// HEIGHTTOLERANCE taller than the next one (so two boxes whose heights only differ by sensor noise count as in order)
bool inorder(double boxes[ARRLENGTH][BOXDATA], int n)
{
    int byX[ARRLENGTH];
    orderbyx(boxes, n, byX);
    bool ordered = true;
    for (int i = 0; i < n - 1; i++)
    {
        if (boxes[byX[i]][BOXH] > boxes[byX[i + 1]][BOXH] + HEIGHTTOLERANCE)
        {
            ordered = false;
        }
    }
    return ordered;
}

// checks a scan against the goal. true only if ALL of these hold:
// - exactly m objects (no box missing, nothing extra), each one measured reliably
// - going along the rail, the 1st box is in zone 1, the 2nd in zone 2, ... (see computetargets())
// - heights don't go down from home toward the bumper (inorder())
// - neighbouring boxes are physically separated (at least half of TIGHTGAP between their edges)
// margin = how far inside its zone each box must be: ZONEMARGIN while sorting (so noise on the next scan can't push a
// "finished" box out), 0 for the final check
// printDetails = print every check
bool arrangementok(double boxes[ARRLENGTH][BOXDATA], int n, int m, double margin, bool printDetails)
{
    bool ok = n == m && n > 0;
    if (n != m && printDetails)
    {
        printf("[VERIFY] Expected %d boxes, the scan saw %d\n", m, n);
    }
    if (ok)
    {
        double targets[MAXBOXES];
        double accept = 0;
        int order[ARRLENGTH];
        computetargets(n, targets, accept);
        accept = accept - margin;
        orderbyx(boxes, n, order);
        for (int r = 0; r < n; r++)
        {
            int j = order[r];
            double off = boxes[j][BOXX] - targets[r];
            bool inZone = fabs(off) <= accept;
            if (!inZone)
            {
                ok = false;
            }
            if (boxes[j][BOXQ] == QUNRELIABLE)
            {
                ok = false;
            }
            if (printDetails)
            {
                printf("[VERIFY] Box %d along the rail: height %.1f at x=%.1f, zone %d target %.1f (%.1f mm off): %s%s\n",
                       r + 1, boxes[j][BOXH], boxes[j][BOXX], r + 1, targets[r], off, inZone ? "in zone" : "NOT in zone",
                       boxes[j][BOXQ] == QUNRELIABLE ? ", measurement unreliable" : "");
            }
            if (r > 0)
            {
                int prev = order[r - 1];
                double gapEdge = fabs(boxes[j][BOXX] - boxes[prev][BOXX]) -
                                 (boxwidthof(boxes, j) + boxwidthof(boxes, prev)) / 2;
                if (gapEdge < TIGHTGAP / 2.0)
                {
                    ok = false;
                    if (printDetails)
                    {
                        printf("[VERIFY] Boxes at x=%.1f and x=%.1f are only %.1f mm apart\n", boxes[prev][BOXX],
                               boxes[j][BOXX], gapEdge);
                    }
                }
            }
        }
        if (!inorder(boxes, n))
        {
            ok = false;
            if (printDetails)
            {
                printf("[VERIFY] Heights do not increase from home toward the bumper\n");
            }
        }
    }
    return ok;
}

// true if the boxes are already in height order along the rail (shortest nearest home) with at least SORTEDGAP
// between neighbouring boxes, even if they are not in the middle of their zones. sorting() uses it to stop moving
// boxes once they are in order (only after it has made a move), and the final check accepts it too
bool orderedandspaced(double boxes[ARRLENGTH][BOXDATA], int n, int m, bool printDetails)
{
    bool ok = n == m && n > 0 && inorder(boxes, n);
    int byX[ARRLENGTH];
    orderbyx(boxes, n, byX);
    for (int r = 0; r < n && ok; r++)
    {
        if (boxes[byX[r]][BOXQ] == QUNRELIABLE)
        {
            ok = false;
        }
        if (r > 0)
        {
            double gapEdge = fabs(boxes[byX[r]][BOXX] - boxes[byX[r - 1]][BOXX]) -
                             (boxwidthof(boxes, byX[r]) + boxwidthof(boxes, byX[r - 1])) / 2;
            if (gapEdge < SORTEDGAP)
            {
                ok = false;
            }
        }
    }
    if (ok && printDetails)
    {
        printf("[VERIFY] All %d boxes are in height order with at least %d mm between them\n", n, SORTEDGAP);
    }
    return ok;
}

// the final check: a completely new scan from home, then arrangementok()
// returns true only if that scan completed and shows all m boxes in their zones, in height order and separated
bool verifysort(int m, double &x_cur, double &y_cur, double &scanHeight)
{
    double verifyBoxes[ARRLENGTH][BOXDATA];
    int scanStatus = SCAN_OK;
    printf("[VERIFY] Final check: independent scan of the whole rail\n");
    int verifyCount = dataCollection(verifyBoxes, true, x_cur, y_cur, scanHeight, scanStatus);
    bool ok = scanStatus == SCAN_OK &&
              (arrangementok(verifyBoxes, verifyCount, m, 0, true) || orderedandspaced(verifyBoxes, verifyCount, m, true));
    if (scanStatus != SCAN_OK)
    {
        printf("[VERIFY] Final scan %s\n", scanstatusname(scanStatus));
    }
    printf("[VERIFY] Final result: %s\n", ok ? "SORTED" : "NOT sorted");
    return ok;
}
