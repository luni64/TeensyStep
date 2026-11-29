#include "Machine.h"
#include "Arduino.h"
#include "Wire.h"
using namespace TeensyStep;

// STEP and DIR of the drivers 3 and 4 of the mmStep board are pins of the Teensy MicroMod
static Stepper motorA(9, 26);
static Stepper motorB(45, 6);
StepperGroup machine{motorA, motorB};

static const float stepsPerMm = 3200 / 24.0f; // 1/16 step; one turn of the pulley moves the belt 24 mm

// How much faster than the table a motor can be. On a CoreXY a motor is fastest when the table moves
// diagonally: 1.41 times the speed of the table. With one motor for each axis the factor is 1.
static const float motorFactor = 1.41f;

// Enable and step mode of the drivers are not on pins of the processor, but on a port expander
// (MCP23017, I2C address 0x20). Its port A: bits 0 to 3 for driver 3 (EN, M0, M1, M2), bits 4 to 7 for
// driver 4. EN is active low; M2 high alone is 1/16 step.
static void writeExpander(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(0x20);
    Wire.write(reg);
    Wire.write(value);
    Wire.endTransmission();
}

// The library calls this function before a move (on) and after it (off): see setEnable() below
static void enableDrivers(bool on)
{
    writeExpander(0x12, on ? 0x88 : 0x99); // register GPIOA
}

void setupMachine()
{
    Wire.begin();
    enableDrivers(false);      // drivers 3 and 4 off, before the pins of the expander become outputs
    writeExpander(0x13, 0x11); // register GPIOB: drivers 1 and 2 off, they are not used
    writeExpander(0x00, 0x00); // registers IODIRA and IODIRB: all pins are outputs
    writeExpander(0x01, 0x00);

    // The limits of the motors follow from those of the table. They are 10 % above what the planner asks
    // for, since the points are rounded to steps.
    for (Stepper* motor : {&motorA, &motorB})
    {
        motor->setEnable(enableDrivers, 200, 2000); // on 200 ms before a move, off 2 s after it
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
