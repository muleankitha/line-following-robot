# Elliptical Path

Firmware for driving the line follower robot around a **continuous oval track**.
Part of the [Line Following Robot](../README.md) project.

| | |
|---|---|
| **Sketch** | [`EllipticalPath.ino`](EllipticalPath.ino) |
| **Controller** | Four-state decision tree with proportional trim |
| **Success rate** | 95% (10 runs) |
| **Hardware** | Arduino Uno + Parallax BOE Shield, 2 IR sensors, 2 continuous rotation servos ([wiring](../hardware/wiring.md)) |

![Elliptical track demo](images/demo.gif)

---

## The track

![Elliptical track](images/track.jpg)

A closed oval made of black tape on a white surface. The difficulty with an oval is that the robot is **almost always turning**: there are two long curves and two gentler sections. A controller that assumes "go straight unless corrected" spends the whole lap correcting. This firmware instead builds the curve into its default motion.

---

## Control strategy

### Left edge following
The robot does not try to centre itself over the line. It follows the **left edge** of the line:

- the **left sensor** rides on the black line
- the **right sensor** stays on the white surface

With only two sensors, edge following tells the robot *which side* it has drifted to. If both sensors were centred over the line, a drift to the left and a drift to the right would look the same at first (one sensor leaves the line), and the robot could not tell which way to correct as reliably.

### The four states

Each loop, both sensors are read and compared with `DARK_LEVEL` (550). Above the threshold means "on black". Two sensors give four combinations:

| Left | Right | State | What it means | Action | Left drive | Right drive |
|---|---|---|---|---|---|---|
| Black | White | `TRACK` | On the edge, as intended | Forward + preload + proportional trim | `20 + 8 − trim` | `20 − 8 + trim` |
| White | White | `both-white` | Line has slipped away to the right | Gentle right turn | `20 + trim` | `20 − trim` |
| Black | Black | `both-dark` | Robot is straddling the line | Gentle left turn | `20 − trim` | `20 + trim` |
| White | Black | `R-only` | Line has crossed fully to the right | Hard pivot left | `0` | `22` |

Drive values are speed offsets from the servo stop pulse (see [Servo commands](#servo-commands) below). A higher value on one wheel turns the robot towards the other side.

### Proportional trim
In the first three states, the size of the correction is **not fixed**. It grows with how far the sensor reading is from the threshold:

- `TRACK`: trim = (irL − irR) / 75, so the deeper the left sensor sits on the line, the stronger the pull back to the left
- `both-white`: trim = (550 − lowest reading) / 75, so the further onto white, the stronger the right turn
- `both-dark`: trim = (lowest reading − 550) / 75, so the further onto black, the stronger the left turn

Every trim is capped at `TRIM_LIMIT` (15). This is the "P" of a PID controller: small errors give small corrections, so the robot glides back instead of zig-zagging.

### Ellipse preload
In the `TRACK` state, a constant bias `ELLIPSE_PRELOAD` (8) is added to the left wheel and taken from the right wheel. With no trim, the wheels run at 28 and 12, so the robot **curves continuously** instead of driving straight.

Because the oval is mostly curves, this means the robot's natural motion already matches the track. The proportional trim only has to make small adjustments around that curve, instead of fighting a straight-line default all the time.

### Hard pivot recovery
If only the right sensor sees black, the line has passed completely under the robot to the right side. A gentle correction would be too slow here, so the robot **stops the left wheel** and drives only the right wheel (`RECOVERY_KICK` = 22). It pivots left around the left wheel until the left sensor finds the line again.

### Why not full PID?
The IR sensors react almost instantly to white → black, but take 500 to 800 ms to recover from black → white. A full PID controller reacted to this stale data and overshot. A decision tree with a capped P term proved more stable on this hardware. See the [main README](../README.md#why-proportional-control-instead-of-full-pid) for details.

---

## Implementation details

### Settled sensor reading
```cpp
analogRead(pin);          // throwaway sample
delayMicroseconds(50);
return analogRead(pin);   // real sample
```
The Arduino Uno has **one ADC** shared between all analog pins through a multiplexer. Right after switching from A1 to A0, the ADC's internal capacitor still holds charge from the previous pin, so the first reading can be pulled towards the old value. Discarding the first sample and waiting briefly gives a clean reading.

### Servo commands
The two servos are mounted **mirrored**, on opposite sides of the robot. To make both wheels roll forward, one must spin clockwise and the other anticlockwise:

```cpp
wheelL.writeMicroseconds(NEUTRAL_L - driveL);
wheelR.writeMicroseconds(NEUTRAL_R + driveR);
```

A positive drive value therefore always means "this wheel moves the robot forward", and the controller logic does not need to think about the mounting. Both commands are clamped to ±150 µs as a safety limit.

### Startup
On power-up, both servos are held at their stop pulse for 3 seconds. This gives the power supply time to settle and gives you time to place the robot on the track.

### Serial telemetry
Every 100 ms, the sketch prints a line like this (example values):
```
irL=812 irR=243 | TRACK | dL=21 dR=19
```
It shows both raw sensor values, the current state and both wheel commands. Open the Serial Monitor at **9600 baud** to watch the controller while tuning. Printing is time-limited (not every loop) so serial output does not slow down the control loop.

---

## Tuning parameters

| Parameter | Value | Purpose | Effect of increasing |
|---|---|---|---|
| `NEUTRAL_L` / `NEUTRAL_R` | 1490 µs | Servo stop pulse | Trim per servo until the wheels do not creep at idle |
| `DARK_LEVEL` | 550 | Black / white threshold | Sensor must see darker before counting as "on line" |
| `CRUISE_OFFSET` | 20 | Baseline forward speed | Faster laps, less time to react |
| `ELLIPSE_PRELOAD` | 8 | Constant curve bias | Tighter default curve |
| `TRIM_SCALE` | 75 | Divisor for proportional trim | Gentler corrections |
| `TRIM_LIMIT` | 15 | Maximum trim | Stronger corrections allowed |
| `RECOVERY_KICK` | 22 | Wheel speed during pivot | Faster, more aggressive pivot |

**Tuning order that worked:**
1. Set `NEUTRAL_L` / `NEUTRAL_R` with the robot on blocks, until the wheels stand still.
2. Watch the serial output over black and white to choose `DARK_LEVEL` roughly halfway between the two readings.
3. Set `CRUISE_OFFSET` low, then raise `ELLIPSE_PRELOAD` until the robot follows the curve with few corrections.
4. Adjust `TRIM_SCALE` and `TRIM_LIMIT` last, to remove wobble.

`DARK_LEVEL` depends on the surface, tape and lighting. Re-check it whenever the track or room changes.

---

## How to run

1. Open `EllipticalPath.ino` in the Arduino IDE.
2. Select **Board: Arduino Uno** and the correct port, then upload.
3. Place the robot with the **left sensor on the black line** and the **right sensor on white**.
4. Switch on the servo power. The robot waits 3 seconds, then starts.

---

## Results

- **95% success rate** over 10 runs (a run counts as successful when the robot completes the lap without leaving the track)
- Smooth tracking on the curves thanks to the preload, with the pivot state only needed for rare large deviations
