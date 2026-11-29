/*==========================================================================
 * MiniPlanner: a motion planner in one sketch
 *
 * An x-y table draws curved figures without stopping at their points.
 * The planner is the function plan(), with speedAt() and reachable().
 * The hardware is in Machine.h and Machine.cpp.
 *==========================================================================*/

#include "Machine.h"
using namespace TeensyStep;

advanced::GroupPath path(machine); // takes the moves of the motors ahead: no stop between them

// A figure is a list of points in mm. speed is how fast the table passes the point.
struct Point
{
    float x, y, speed;
};
const int maxPoints = 2500;
Point points[maxPoints];
int count = 0; // points of the figure
int given = 0; // points that were given to the library

const int figures        = 6;
const int turns[figures] = {3, 3, 1, 1, 3, 1}; // how often the angle t of a figure goes around
int figure               = 0;

float distance(const Point& a, const Point& b) { return hypotf(b.x - a.x, b.y - a.y); }

void addPoint(float px, float py)
{
    Point p = {px, py, 0};
    if (count > 0 && distance(points[count - 1], p) < 0.1f) return; // the same point again
    if (count < maxPoints) points[count++] = p;
}

void makePoints()
{
    count = 0;
    addPoint(0, 0); // where the table stands
    for (int i = 0; i <= 720 * turns[figure]; i++) // 720 points for each turn
    {
        float t = i * 2 * PI / 720;
        if (figure == 0) addPoint(sizeX * cosf(t), sizeY * sinf(t));                             // ellipse, three laps
        if (figure == 1) addPoint(sizeX * sinf(2 * t), sizeY * sinf(t));                         // figure eight, three laps
        if (figure == 2) addPoint(sizeX * sinf(5 * t), sizeY * sinf(4 * t));                     // Lissajous figure
        if (figure == 3) addPoint(sizeX * sinf(4 * t) * cosf(t), sizeY * sinf(4 * t) * sinf(t)); // rose with eight petals
        if (figure == 4) addPoint(sizeX * (0.6f * cosf(t) + 0.4f * cosf(7 * t / 3)),             // spirograph: a small circle
                                  sizeY * (0.6f * sinf(t) - 0.4f * sinf(7 * t / 3)));            // rolls in a large one
        if (figure == 5 && i <= 5) addPoint(sizeX * sinf(i * 4 * PI / 5), sizeY * cosf(i * 4 * PI / 5)); // star
    }
    addPoint(0, 0); // and back
}

//-------------------------------------------------------------------------
// The planner

// The speed after `way` mm with the acceleration, starting at `speed` (or before, when braking to it)
float reachable(float speed, float way) { return sqrtf(speed * speed + 2 * acceleration * way); }

// How fast may the table pass a point? It changes its direction there. `turn` is that change: 0 on a
// straight line, 1.41 for a right angle, 2 for a reversal. The velocity changes by speed * turn.
float speedAt(const Point& before, const Point& here, const Point& after)
{
    float in = distance(before, here), out = distance(here, after);
    float turn = hypotf((after.x - here.x) / out - (here.x - before.x) / in, (after.y - here.y) / out - (here.y - before.y) / in);
    if (turn < 0.0001f) return maxSpeed;
    float corner = cornerJump / turn;                           // a single corner: the jump the motors take
    float bend   = sqrtf(acceleration * (in + out) / 2 / turn); // a bend of many points: the acceleration sideways
    return fminf(maxSpeed, fminf(corner, bend));
}

void plan()
{
    points[0].speed = points[count - 1].speed = 0; // start and end at standstill
    for (int i = 1; i < count - 1; i++) points[i].speed = speedAt(points[i - 1], points[i], points[i + 1]);

    for (int i = count - 2; i > 0; i--) // backwards: slow enough to brake for what comes
        points[i].speed = fminf(points[i].speed, reachable(points[i + 1].speed, distance(points[i], points[i + 1])));
    for (int i = 1; i < count - 1; i++) // forwards: not faster than the table gets there
        points[i].speed = fminf(points[i].speed, reachable(points[i - 1].speed, distance(points[i - 1], points[i])));
}

//-------------------------------------------------------------------------

// Gives the library the next points, as many as it takes. One move runs, one waits.
void giveMoves()
{
    while (given < count && path.room() > 0)
    {
        advanced::PathMove move;
        move.length        = distance(points[given - 1], points[given]); // in mm: so the speeds are in mm/s
        move.speed         = maxSpeed;
        move.speedAtTarget = points[given].speed;
        move.acceleration  = acceleration;

        int32_t steps[2];
        toSteps(points[given].x, points[given].y, steps);
        path.add(steps, 2, move);
        given++;

        if (given == count / turns[figure]) path.overrideSpeed(1); // on at full speed after the first turn
    }
}

void startFigure()
{
    makePoints();
    plan();
    given = 1; // point 0 is where the table stands

    path.overrideSpeed(turns[figure] > 1 ? 0.2f : 1); // a figure of several turns starts at a fifth of the planned speeds
}

void waitForStart()
{
    Serial.println("Put the table to its centre, then send a character to start");
    Serial.clear();
    while (Serial.read() < 0) {}
}

void setup()
{
    setupMachine();
    waitForStart();
    startFigure();
}

void loop()
{
    giveMoves(); // the next move has to be there before the one that runs arrives

    if (given == count && !machine.isMoving()) // the figure is done
    {
        delay(400);
        figure = (figure + 1) % figures;
        if (figure == 0) waitForStart(); // all figures are drawn
        startFigure();
    }
}
