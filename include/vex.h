#ifndef VEX_H_
#define VEX_H_

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "iq2_cpp.h"

// =====================================================================================================
// SETTINGS - every number to tune is here (all distances in mm, times in ms unless the name says seconds)
// =====================================================================================================

// ---------- Robot measurements (only change after measuring the robot) ----------
#define XMAX 340          // rail length, home to bumper
#define YMAX 156          // how far the claw can go down, top to the table
#define CONVERSION_X 81.3 // mm the carriage moves per x motor turn (calibration prints the measured value)
#define CONVERSION_Y 5.82 // mm the claw moves per y motor turn (lead screw)
#define BOXWIDTH 35       // nominal box width along the rail (each box's measured width is used when it is reliable)
#define XOFFSET -4        // with the sensor over a point, the carriage moves this far toward the bumper to put the claw
                          // over that point (positive = the claw sits on the HOME side of the sensor).
                          // claw lands on the home side of the box = raise it; on the bumper side = lower it
#define CLAWHALFWIDTH 0  // the fully open claw reaches about this far each side of its centre
#define MAXBOXES 3        // the most boxes the robot sorts

// ---------- Speeds (percent) ----------
#define SPEED 70       // x moves and the claw motor
#define YSPEED 90      // y moves
#define YSLOWSPEED 30  // y when jogging the claw in test 13
#define HOMESPEED 30   // calibration: carriage into the home end (slow so it doesn't slam). the claw rises at YSPEED
#define SCANSPEED 40   // x during a full scan and a destination check (about 65 mm/s: one reading per ~1.3 mm)
#define CENTRESPEED 10 // x while sweeping slowly over a box to find its edges

// ---------- Safety limits ----------
#define MOVETIMEOUT 15  // seconds any single move, sweep or scan may take before it gives up
#define CLAWTIMEOUT 2   // seconds the claw motor may run in one open / close
#define STALLMINTIME 1  // seconds a "drive until it stops" move always runs before checking whether it has stopped
#define STALLTURNS 0.02 // motor turns in 100 ms below this = it has stopped (hit the top / the end / the table)
#define TOPPUSHES 4     // calibration: most times it pushes the claw up looking for the real top
#define TOPCONFIRM 2    // calibration: a push that moves the claw less than this (mm) = it's really at the top
#define XSLOWZONE 40    // calibration drives home fast until this far from home, then creeps at HOMESPEED
#define MOVETOL 1       // a move counts as arrived this close to its target
#define CONVTOL 5       // calibration fails if the measured rail is more than this many percent off CONVERSION_X
#define TOPTOL 8        // the top found when raising may be this much LOWER than the last one before it counts as blocked

// ---------- Seeing boxes (distance sensor) ----------
#define SAMPLEMS 20      // time between distance readings in every sweep and average
#define SENSORLAGMS 150  // how late the sensor reports an edge (from the log: scan 122.1 vs slow sweep 110.3 mm)
#define BOXENTER 5      // a box STARTS when the filtered reading is this much closer than the table (smallest box is 20)
#define BOXEXIT 8        // a box ENDS when the reading is back within this much of the table (hysteresis)
#define EDGECHECKS 3     // filtered readings in a row that must agree before an edge counts
#define MINBOXSEEN 6     // a stretch of "box" narrower than this is flicker, not a box
#define WIDTHTOL 8       // a measured width within this of BOXWIDTH is a full, reliable measurement
#define MAXOBJWIDTH 45   // anything wider than this is not one box (probably two touching boxes)
#define BASELINESHIFT 10 // before each scan the table is re-measured; within this of the old baseline = new baseline
#define BASELINEMIN 50   // a table reading outside BASELINEMIN..BASELINEMAX means something is wrong with the sensor
#define BASELINEMAX 400
#define NOISELIMIT 6      // calibration warns if 9 readings of the still table spread more than this
#define SENSORMAXMM 2000  // readings at or above this (or at 0) are invalid
#define HEIGHTTOLERANCE 5 // heights this close count as the same (the same box read 64.9-68.1 mm on different scans)
#define HEIGHTCHECKTOL 10 // a live height reading must match the scanned height within this (so it can't grab the wrong box)
#define TABLETRACK 4      // while sweeping, a reading this close to (or further than) the table counts as table and updates it
#define TABLEDRIFT 20     // the table may read up to this far from the baseline somewhere along the rail (measured: ~13)

// ---------- Finding and picking up a box ----------
#define CENTRERANGE 20    // first search: this far past each edge of where the scan says the box is
#define WIDEAHEAD 40      // second search (if the first finds nothing): starts this far past the box on the bumper side...
#define WIDETRAVEL 60     // ...and creeps up to this far toward home, stopping at the first box it sees
#define GRIPOFFSET -64    // MEASURE WITH TEST 13. the claw lowers to (sensor's distance to the TABLE + this) to grip a box,
                          // so the fingers grip every box at the same height above the table (near its bottom).
                          // fingers grip too high on the box = raise it; too low (or they hit the table) = lower it
                          // (it can be negative). the planner also uses it for how high a carried box hangs
#define GRIPTOL 4         // test 13 warns if the boxes' measured offsets differ by more than twice this
#define LOWERGRACEMS 3000 // lowering: no "has it stopped?" check for this long after it starts (motor still speeding up)
#define GRIPMARGIN 15     // backup limit: the grip depth may be at most the table beside the box plus this
#define CLAWCLOSE 50      // how far the claw closes on a box (percent of its max angle)
#define CLAWDROP 10       // when letting go of a box the claw opens only this much (percent); the rest once it is back at the top
#define CLAWOPENSPEED 30  // claw motor speed (percent) when opening, slower so it doesn't knock the boxes or itself
#define CLAWPRECLOSE 7  // MEASURE WITH TEST 3. before lowering to pick up, the claw closes this much (percent) from fully open,
                          // so the jaws are about BOXWIDTH + 10 mm apart. too wide = raise it; jaws land on the box = lower it
#define SETDOWNEXTRA 0    // set-down lowers the pickup depth + this. 0 = the box comes back to the height it was picked
                          // up from. raise to 2-3 if boxes are let go too high; more pushes the claw into the table
                          // (the lead screw is too strong for a stall to stop it in time)
#define SETDOWNEARLY 15   // stopping more than this ABOVE the pickup depth while setting down = something is under the box

// ---------- Sorting and planning ----------
#define BUFFER 10         // extra gap past the open claw for a normal ("safe") drop
#define TIGHTGAP 15       // smallest edge-to-edge gap a tight move may leave (the scan can still tell the boxes apart)
#define CHECKEXTRA 20     // destination check sweeps this much further past each end, so a box near the end is seen whole
#define ZONEACCEPT 25     // a box this close to its zone's target counts as in its zone
#define ZONEMARGIN 5      // while sorting, a box only counts as done this far INSIDE its zone (the final check uses the whole zone)
#define SORTEDGAP 10      // once the sort has made a move, boxes in height order with at least this gap (mm) between them count as done
#define PLACEDRANGE 15    // a move shorter than this is not a real move; also how close counts as "the same box"
#define TRANSPORTMARGIN 5 // a carried box must clear the boxes it passes over by at least this much
#define RAILMARGIN 10     // gap kept between a box and each end of the rail
#define PARKSTEP 10       // the planner tries parking spots this far apart
#define PLANMARGIN 8      // parking spots keep this much extra room from the other boxes' targets (landings are a few mm off)
#define MAXPLANDEPTH 4    // the planner looks this many moves ahead
#define MAXMOVES 8        // sorting gives up after this many completed moves
#define MAXFAILURES 3     // ...or after this many failed attempts (box not found, grip failed, ...)
#define SCANRETRIES 3     // a rescan that sees the wrong number of boxes is repeated up to this many times
#define MOVECOST 100      // planner cost of one move...
#define TIGHTCOST 150     // ...extra cost of a tight move...
#define TRAVELCOST 0.1    // ...and cost per mm the carriage travels (so shorter plans win ties)

// ---------- Box data arrays ----------
#define ARRLENGTH 10 // rows in a box array (the most objects one scan records)
#define BOXDATA 5    // columns: x of the centre, height, width, reliability, table distance beside the box
#define BOXX 0
#define BOXH 1
#define BOXW 2
#define BOXQ 3
#define BOXT 4        // the table reading beside the box (the box was measured against this)
#define QUNRELIABLE 0 // reliability: the width makes no sense (too wide / covers the whole sweep)
#define QPARTIAL 1    //              only part of the box was seen (cut off by the sweep end, or narrow / offset)
#define QFULL 2       //              both edges seen and the width looks right

// ---------- Result codes ----------
#define SCAN_OK 0 // dataCollection() / sweeprail() status
#define SCAN_TIMEOUT 1
#define SCAN_TOOMANY 2
#define SCAN_SENSOR 3
#define SCAN_MERGED 4
#define SCAN_NOTTOP 5
#define MOVE_OK 0 // pickupandplace() result
#define MOVE_DESTBLOCKED 1
#define MOVE_NOTFOUND 2
#define MOVE_NOGRIP 3
#define MOVE_OBSTRUCTED 4
#define MOVE_UNVERIFIED 5
#define MOVE_UNSAFE 9
#define LOWER_DEPTH 1 // lowerclaw() result: reached its target depth
#define LOWER_STALL 2 //                     stopped moving before the target (something in the way)
#define LOWER_TIMEOUT 3
#define SORT_DONE 0   // sorting() result
#define SORT_FAILED 1 // failed, but the robot is in a known, safe state
#define SORT_UNSAFE 2 // stopped because continuing could be unsafe
#define LEVEL_SAFE 0  // planner move levels
#define LEVEL_TIGHT 1
#define NOPLAN 1.0e9 // planner cost meaning "no plan"

// ---------- Tests (Tests.cpp) ----------
#define TESTMODE 1  // 1 = start the test menu, 0 = run the real program
#define TESTTURNS 2 // motor turns the x and y tests move
#define YCALSTEPS 5 // test 14: steps the claw is lowered in
#define YCALMIN 50  // test 14: lowering stops this far (mm) above the table, as read by the sensor

// ---------- Devices (the only globals; defined once in main.cpp) ----------
extern vex::brain Brain;
extern vex::motor xMotor;
extern vex::motor yMotor;
extern vex::motor clawMotor;
extern vex::distance Distance4;
extern vex::bumper Bumper7;
extern vex::touchled TouchLED9;

// ---------- Functions (so every file can call them) ----------
// main.cpp
int sortflow(double &x_cur, double &y_cur, double &scanHeight);
// Arrayfill.cpp
void fillarray(double arr[ARRLENGTH][BOXDATA]);
// Box.cpp: distance sensor readings, filtering and box detection
double median3(double a, double b, double c);
double readmedian(int samples, double &spread);
double readdistance(int samples);
bool recordbox(double row[BOXDATA], double a, double b, bool aCut, bool bCut, double minReading, double tableNear);
int sweeprail(double fromX, double toX, double speed, double scanHeight, bool stopAtFirst,
              double objects[ARRLENGTH][BOXDATA], int &status, double &x_cur);
void nobox();
// DataCollection.cpp: full rail scans
const char *scanstatusname(int status);
void printboxes(const char *prefix, double boxes[ARRLENGTH][BOXDATA], int count);
int dataCollection(double boxes[ARRLENGTH][BOXDATA], bool forwardScan, double &x_cur, double &y_cur, double &scanHeight,
                   int &scanStatus);
// Inversekin.cpp: coordinate movement
bool movex(double x_tar, double speed, double &x_cur);
bool movey(double y_tar, double &y_cur);
bool moveto(double x_tar, double y_tar, double &x_cur, double &y_cur, double speed);
bool drivetostall(vex::motor &stallMotor, bool forwardDir, double speed, double timeoutSeconds);
bool raisetotop(double &y_cur);
bool liftclaw(double &y_cur);
// Calibrate_Gantry.cpp
bool calibrateGantry(double &scanHeight);
// Claw.cpp
void claw(bool open, double speed, double percentage);
void clawres();
// pickup.cpp: finding, picking up and setting down one box
const char *movestatusname(int status);
int chooseobject(double objects[ARRLENGTH][BOXDATA], int count, double xbox, double hbox);
bool centreonbox(double xbox, double hbox, double &x_cur, double &y_cur, double scanHeight, double &boxTable);
bool spotclear(double destX, double gap, double ignoreX, double &x_cur, double &y_cur, double scanHeight);
int lowerclaw(double targetTurns, double &loweredTurns);
int pickupandplace(double xbox, double ybox, double tableBox, double destX, bool tight, double &x_cur, double &y_cur, double &scanHeight,
                   double &landedX);
// Sorting.cpp: ranking, zones and planning
void spotrange(double &lowest, double &highest);
void computetargets(int m, double targets[MAXBOXES], double &accept);
void rankboxes(double boxes[ARRLENGTH][BOXDATA], int count, int order[ARRLENGTH]);
void printsorted(double boxes[ARRLENGTH][BOXDATA], int m);
double boxwidthof(double boxes[ARRLENGTH][BOXDATA], int i);
int movelevel(double pos[MAXBOXES], double w[MAXBOXES], double h[MAXBOXES], int n, int b, double dest, double scanHeight,
              bool riskyPick);
bool planatgoal(double pos[MAXBOXES], double target[MAXBOXES], int n, double accept);
int parkingchoices(double pos[MAXBOXES], double w[MAXBOXES], double h[MAXBOXES], double target[MAXBOXES], int n, int b,
                   double scanHeight, double choices[4], bool riskyPick);
double plansearch(double pos[MAXBOXES], double w[MAXBOXES], double h[MAXBOXES], double target[MAXBOXES], int n,
                  double accept, double scanHeight, double carriageX, int depthLeft, int lastBox,
                  int &firstBox, double &firstDest, int &firstLevel, bool riskyPick, double budget);
int planmove(double boxes[ARRLENGTH][BOXDATA], int n, double scanHeight, double carriageX, bool printPlan,
             int &moveBox, double &moveDest, int &moveLevel);
bool heightsmatch(double boxes[ARRLENGTH][BOXDATA], int n, double expectH[MAXBOXES]);
int freshscan(double boxes[ARRLENGTH][BOXDATA], int m, double &x_cur, double &y_cur, double &scanHeight, int &scanStatus);
int sorting(double boxes[ARRLENGTH][BOXDATA], int m, double &x_cur, double &y_cur, double &scanHeight);
// Verify.cpp
void orderbyx(double boxes[ARRLENGTH][BOXDATA], int n, int byX[ARRLENGTH]);
bool inorder(double boxes[ARRLENGTH][BOXDATA], int n);
bool arrangementok(double boxes[ARRLENGTH][BOXDATA], int n, int m, double margin, bool printDetails);
bool orderedandspaced(double boxes[ARRLENGTH][BOXDATA], int n, int m, bool printDetails);
bool verifysort(int m, double &x_cur, double &y_cur, double &scanHeight);
// Shutdown.cpp: diagnostics and safe stopping
void faultreport(const char *stage, const char *expected, const char *actual, const char *cause, bool recoverable,
                 const char *action);
void safetystop(const char *reason);
void shutdown(double &x_cur, double &y_cur, bool safeToMove);
void emergencystop();
void checkestop();
// Tests.cpp
void waitforled();
double testjog(vex::motor &testMotor, double targetTurns, bool watchBumper);
bool teststart(double &x_cur, double &y_cur, double &scanHeight);
void testhome(double &x_cur, double &y_cur);
void testx();
void testy();
void testclaw();
void testsensors();
void testcalibrate();
void testmoveto();
void testscan();
void testpickup();
void testpickupall();
void testsort();
void testplan();
void testspot();
void testgrip();
void testyconv();
void runtests();

#endif
