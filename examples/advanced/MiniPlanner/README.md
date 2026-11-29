# MiniPlanner

An example of the advanced functions (`TeensyStepAdvanced.h`): a motion planner in one sketch. An x-y
table draws six curved figures (ellipse, figure eight, Lissajous figure, rose, spirograph figure, star) and does not
stop at their points.

**What you learn**

- How little a motion planner needs on top of `advanced::GroupPath`: the points of a figure in mm, a
  speed for each point (`plan()`, `speedAt()` and `reachable()`, about 25 lines), and `giveMoves()` in
  `loop()`.
- What sets the speed at a point: the change of direction there, the acceleration of the table, and the
  change of velocity the motors take without a ramp (`cornerJump`).
- How the hardware is kept out of the planner: `Machine.h` and `Machine.cpp` hold the values of the
  table, the pins, the CoreXY formulas and the drivers.
- `setEnable()` with a function: the enable inputs of the drivers are on a port expander, and the library
  switches them on before a move and off after it.

**Boards:** Teensy MicroMod on the driver board [mmStep](https://github.com/luni64/mmStep), as written.
For another board or machine, change `Machine.h` and `Machine.cpp`; the sketch runs on Teensy 4.0, 4.1,
MicroMod, 3.5 and 3.6.

**Hardware:** a CoreXY table with two motors on the drivers 3 and 4 of the mmStep board (STEP and DIR on
pins 9/26 and 45/6, enable and step mode on its MCP23017), 133.3 steps per mm. The figures need 25 mm to
each side of the start position in x and 55 mm in y.

**What you see:** the sketch waits for a character from the serial monitor, then draws the six figures,
each from the centre and back to it, in about 30 seconds. The ellipse, the figure eight and the
spirograph figure take three turns: the first is run at a fifth of the speeds (`overrideSpeed()`), then
the table goes on at full speed without a stop. It reaches its 600 mm/s on the long bends and is slower where
they are tight; the star takes its corners at about 50 mm/s.

**Video:** [the example on its table](https://www.youtube.com/watch?v=BLSeupSbpsg), with the path, the speed and the code of the running figure

**Manual:** [Writing a motion planner](https://luni64.github.io/TeensyStep/advanced/motion-planner/)
