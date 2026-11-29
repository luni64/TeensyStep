// The machine of the example MiniPlanner: everything that depends on the hardware.
//
// A CoreXY x-y table, driven by a Teensy MicroMod on the driver board mmStep (github.com/luni64/mmStep).
// For another machine, change the values here and the functions in Machine.cpp; the planner in the sketch
// stays as it is.
#pragma once

#include "TeensyStepAdvanced.h"

// What the table can do, in mm
const float maxSpeed     = 600;  // mm/s along the path
const float acceleration = 3500; // mm/s^2 along the path, and as much sideways in a bend
const float cornerJump   = 100;  // mm/s: how much the velocity may change at a point without a ramp

// The figures stay within this distance from the centre, where the table stands at the start
const float sizeX = 25, sizeY = 55; // mm

extern TeensyStep::StepperGroup machine; // the motors of the table

void setupMachine();                             // drivers, limits of the motors
void toSteps(float x, float y, int32_t steps[2]); // the positions of the motors for a point in mm
