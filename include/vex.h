#ifndef VEX_H_
#define VEX_H_

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "iq2_cpp.h"

// robot, mm
#define XMAX 340
#define CONVERSION_X 81.3
#define CONVERSION_Y 5.82
#define BOXWIDTH 35
#define CLAWWIDTH 15 // room the claw needs beside a box
#define XOFFSET -4   // claw vs sensor, nudge if it misses
#define MAXBOXES 3

// speeds, %
#define SPEED 70
#define SCANSPEED 40

// sensor
#define BOXDIFF 8 // this much closer than the table = box
#define EDGECHECKS 3

// grip
#define GRIPOFFSET -64
#define CLAWCLOSE 50

// sorting
#define SPOTMIN (BOXWIDTH / 2.0 + 10)
#define SPOTMAX (XMAX - BOXWIDTH / 2.0 - 10)
#define SLACK 5 // spare mm so a small scan error doesn't wreck the plan
#define NOPLAN 1.0e9

// box row
#define BOXDATA 3
#define BOXX 0
#define BOXH 1
#define BOXW 2

// devices
extern vex::brain Brain;
extern vex::motor xMotor;
extern vex::motor yMotor;
extern vex::motor clawMotor;
extern vex::distance Distance4;
extern vex::bumper Bumper7;
extern vex::touchled TouchLED9;

// main
void show(const char *text);

// calibrate
void calibrateGantry(double &table, double &x_cur);

// scan
double readtable();
int addbox(double boxes[MAXBOXES][BOXDATA], int count, double startX, double endX, double height);
int scanrail(double boxes[MAXBOXES][BOXDATA], double &x_cur, double table);
void sortboxes(double boxes[MAXBOXES][BOXDATA], int n);
void nobox(double &x_cur);

// plan + sort
bool inorder(double boxes[MAXBOXES][BOXDATA], int n);
bool spotfree(double boxes[MAXBOXES][BOXDATA], int n, int b, double dest);
double plansearch(double boxes[MAXBOXES][BOXDATA], int n, double carriage, int depth, int lastBox, double limit,
                  int &moveBox, double &moveDest);
void sortloop(double boxes[MAXBOXES][BOXDATA], int n, double &x_cur, double table);

// move
void movex(double x_tar, double &x_cur);
void drivetostall(vex::motor &stallMotor);
void raisetotop();
double lowerby(double dist);
void pickupandplace(double fromX, double toX, double &x_cur, double table);
void claw(bool open, double percentage);
void clawres();

// stop
void checkestop();
void estop();
void finish(double &x_cur);

#endif
