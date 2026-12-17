# Irregular Path

Firmware for driving the line follower robot around a **closed freeform track with bends, U-turns and a hairpin**.
Part of the [Line Following Robot](../README.md) project.

| | |
|---|---|
| **Sketch** | [`IrregularPath.ino`](IrregularPath.ino) |
| **Controller** | Bidirectional four-state decision tree with proportional trim and pivot recovery |
| **Success rate** | 95% (10 runs) |
| **Hardware** | Arduino Uno + Parallax BOE Shield, 2 IR sensors, 2 continuous rotation servos ([wiring](../hardware/wiring.md)) |

![Irregular path demo](images/demo.gif)

---

## The track

![Irregular path track](images/track.jpg)

A closed loop of black tape on a white surface, with bends in **both directions**, U-turns and a tight hairpin.

This is what makes it harder than the [elliptical path](../EllipticalPath/). On the oval the robot always turns the same way, so that controller follows one edge of the line and builds a constant curve into its default motion. Here, the next bend can go left or right, and on a U-turn or hairpin the line can disappear from under both sensors completely. The controller therefore has to be **symmetric** (it treats left and right the same way) and it has to **remember** which way the line went, so it can find it again.

---

## Control strategy

### Steer towards the line
The two sensors sit about 1 cm apart. Whichever sensor sees the black line, the robot steers **towards that side**:

- line under the **left** sensor → steer left
- line under the **right** sensor → steer right

Every time it steers, the robot stores the direction in `recoveryHeading` (−1 = left, +1 = right). This short memory is what lets it handle situations where neither sensor can see the line.

### The four states

Each loop, both sensors are read and compared with `DARK_LEVEL` (550). Above the threshold means "on black".

| Left | Right | State | What it means | Action | Left drive | Right drive |
|---|---|---|---|---|---|---|
| Black | White | `L-only:soft-L` | Line is to the left | Proportional turn left, remember "left" | `15 − trim` | `15 + trim` |
| White | Black | `R-only:soft-R` | Line is to the right | Proportional turn right, remember "right" | `15 + trim` | `15 − trim` |
| White | White | `lost:pivot-L` / `lost:pivot-R` | Line has left both sensors (U-turn, hairpin) | Pivot in the last remembered direction | `15 ∓ 35` | `15 ± 35` |
| White | White | `seek:fwd` | No line seen since start-up | Drive straight forward until a sensor finds the line | `15` | `15` |
| Black | Black | `both-dark:cont-L` / `cont-R` | Both sensors on the line, usually mid-curve | Keep turning in the last direction at full trim | `15 ∓ 25` | `15 ± 25` |

Drive values are speed offsets from the servo stop pulse. A positive value moves that wheel forward and a **negative value reverses it**. A higher value on one wheel turns the robot towards the other side.

### Proportional trim
In the two "soft" states, the strength of the turn grows with how far the readings are apart:

trim = (reading on the line − reading on white) / 50, capped at 25

A sensor only just over the line gives a small correction, while a sensor deep on the line gives a strong one. With the cap of 25, the inner wheel can go down to −10, meaning it **reverses slightly**. This lets the robot turn much more tightly than the elliptical controller, where the inner wheel only ever slows down.

### Pivot recovery for U-turns and the hairpin
On a U-turn or hairpin, the line bends away faster than the robot can follow, and both sensors end up on white. Instead of stopping or driving straight on, the robot **pivots in the direction it was last turning**, which is where the line went:

| Last turn | Left drive | Right drive | Result |
|---|---|---|---|
| Left | −20 (reverse) | +50 (forward) | Tight spin to the left |
| Right | +50 (forward) | −20 (reverse) | Tight spin to the right |

Because the wheels turn in opposite directions, the robot rotates almost on the spot. It keeps pivoting until a sensor finds the line again, and normal tracking takes over.

### Both sensors on black
When both sensors are on the line, the robot is usually straddling it in the middle of a sharp curve. The controller does not treat this as "centred, go straight". It keeps turning in the last direction at full trim, which carries the robot through the curve instead of stalling or drifting out of it.

### Start-up behaviour
At power-up, `recoveryHeading` is 0 because no line has been seen yet. If both sensors start on white, the robot drives straight ahead (`seek:fwd`) until one of them finds the line. Without this, the robot would have no direction to pivot in.

### Why not full PID?
The IR sensors react almost instantly to white → black, but take 500 to 800 ms to recover from black → white. A full PID controller reacted to this delayed data and overshot. A decision tree with a capped P term proved more stable on this hardware. See the [main README](../README.md#why-proportional-control-instead-of-full-pid) for details.

---

## Differences from the elliptical path

| | Elliptical path | Irregular path | Why |
|---|---|---|---|
| Strategy | Follow the left edge | Steer towards whichever sensor sees the line | Bends go both ways |
| Curve bias | `ELLIPSE_PRELOAD` = 8 | None | No preferred turning direction |
| `CRUISE_OFFSET` | 20 | 15 | Sharper turns need more time to react |
| `TRIM_SCALE` | 75 | 50 | Stronger response to the same error |
| `TRIM_LIMIT` | 15 | 25 | Inner wheel may reverse for tight turns |
| `RECOVERY_KICK` | 22 | 35 | U-turns and the hairpin need a harder pivot |
| Pivot style | Inner wheel stopped | Inner wheel reversed | Rotates almost on the spot |
| Lost-line recovery | Fixed direction | Last remembered direction | Line can leave on either side |

---

## Implementation details

### Settled sensor reading
Each sensor is read twice, and the first sample is thrown away. The Arduino Uno has one ADC shared between all analog pins through a multiplexer. Right after switching pins, the ADC can still hold charge from the previous pin, so the first value can be wrong. A short 50 µs wait and a second reading give a clean value.

### Servo commands
The servos are mounted mirrored, so one must turn clockwise and the other anticlockwise to drive forward:

```cpp
wheelL.writeMicroseconds(NEUTRAL_L - driveL);
wheelR.writeMicroseconds(NEUTRAL_R + driveR);
```

A positive drive value always means "forward" for that wheel, and a negative value means "reverse". Both commands are clamped to ±150 µs as a safety limit.

### Serial telemetry
Every 100 ms the sketch prints both sensor readings, the current state and both wheel commands, for example:
```
irL=230 irR=790 | R-only:soft-R | dL=26 dR=4
```
Open the Serial Monitor at **9600 baud**. Watching the state names is the quickest way to see what the robot does at each bend, for example whether it reaches `lost:pivot-L` on the hairpin.

---

## Tuning parameters

| Parameter | Value | Purpose | Effect of increasing |
|---|---|---|---|
| `NEUTRAL_L` / `NEUTRAL_R` | 1490 µs | Servo stop pulse | Trim per servo until the wheels do not creep at idle |
| `DARK_LEVEL` | 550 | Black / white threshold | Sensor must see darker before counting as "on line" |
| `CRUISE_OFFSET` | 15 | Baseline forward speed | Faster, but less time to react in sharp bends |
| `TRIM_SCALE` | 50 | Divisor for proportional trim | Gentler corrections |
| `TRIM_LIMIT` | 25 | Maximum trim, also used when both sensors are on black | Tighter turns; above 15 the inner wheel reverses |
| `RECOVERY_KICK` | 35 | Pivot strength when the line is lost | Faster spin back to the line, more risk of overshooting it |

`DARK_LEVEL` depends on the surface, tape and lighting. Re-check it with the serial output whenever the track or room changes.

---

## How to run

1. Open `IrregularPath.ino` in the Arduino IDE.
2. Select **Board: Arduino Uno** and the correct port, then upload.
3. Place the robot on the track, facing along the path, with the sensors over or next to the line.
4. Switch on the servo power. The robot waits 3 seconds, then starts.

---

## Results

- **95% success rate** over 10 runs
- The remembered direction lets the robot recover through U-turns and the hairpin, where both sensors briefly lose the line
