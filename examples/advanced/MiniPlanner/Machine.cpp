#include "Machine.h"
#include "Arduino.h"
#include "Wire.h"
using namespace TeensyStep;

//-------------------------------------------------------------------------
// The driver board mmStep
//
// STEP and DIR of its four drivers are pins of the Teensy MicroMod. Enable and step mode of the drivers are
// on a port expander (MCP23017, I2C address 0x20): port A, bits 0 to 3 for driver 3 (EN, M0, M1, M2) and
// bits 4 to 7 for driver 4; port B in the same way for the drivers 1 and 2. EN is active low.

static const uint8_t IODIRA = 0x00, IODIRB = 0x01, GPIOA = 0x12, GPIOB = 0x13; // registers of the expander

static void writeExpander(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(0x20);
    Wire.write(reg);
    Wire.write(value);
    Wire.endTransmission();
}

static void setupMMBoard()
{
    Wire.begin();
    writeExpander(GPIOA, 0x11); // EN high: all four drivers are off
    writeExpander(GPIOB, 0x11);
    writeExpander(IODIRA, 0x00); // then all pins of the expander become outputs
    writeExpander(IODIRB, 0x00);
}

// Switches the drivers 3 and 4 on or off, with 1/16 step (M2 high)
static void enableDrivers(bool on)
{
    writeExpander(GPIOA, on ? 0x88 : 0x99);
}

//-------------------------------------------------------------------------
// The machine: a CoreXY table on the drivers 3 and 4

static Stepper motorA(9, 26); // STEP, DIR
static Stepper motorB(45, 6);
StepperGroup machine{motorA, motorB};

static const float stepsPerMm = 3200 / 24.0f; // 1/16 step; one turn of the pulley moves the belt 24 mm

// How much faster than the table a motor can be. On a CoreXY a motor is fastest when the table moves
// diagonally: 1.41 times the speed of the table. With one motor for each axis the factor is 1.
static const float motorFactor = 1.41f;

void setupMachine()
{
    setupMMBoard();
    enableDrivers(false);

    for (Stepper* motor : {&motorA, &motorB})
    {
        // The library calls enableDrivers(): on 200 ms before a move, off 2 s after it
        motor->setEnable(enableDrivers, 200, 2000);

        // The limits of the motors follow from those of the table. They are 10 % above what the planner
        // asks for, since the points are rounded to steps.
        motor->setMaxSpeed(1.1f * motorFactor * maxSpeed * stepsPerMm);
        motor->setAcceleration(1.1f * motorFactor * acceleration * stepsPerMm);
    }
}

// CoreXY: both motors turn for a move along one axis
void toSteps(float x, float y, int32_t steps[2])
{
    steps[0] = lroundf((x + y) * stepsPerMm);
    steps[1] = lroundf((x - y) * stepsPerMm);
}
