# Grid Path

Firmware for navigating a **6×6 grid of black lines** by following a pre-planned route of turns at each intersection.
Part of the [Line Following Robot](../README.md) project.

| | |
|---|---|
| **Sketch** | [`GridPath.ino`](GridPath.ino) |
| **Controller** | Four-state line follower + intersection detection + hybrid pivots |
| **Route** | Pre-planned sequence of decisions, one per intersection |
| **Success rate** | 85% (10 runs) |
| **Hardware** | Arduino Uno + Parallax BOE Shield, 2 IR sensors, 2 continuous rotation servos ([wiring](../hardware/wiring.md)) |

![Grid path demo](images/demo.gif)

---

## The task

![Grid track](images/track.jpg)

The track is a 6×6 grid of black lines on a white surface. The robot must drive from a start point to a goal by taking the right decision (straight, left or right) at each crossing.

This adds two problems that the [elliptical](../EllipticalPath/) and [irregular](../IrregularPath/) paths do not have:

1. **Recognising an intersection.** On a normal track, both sensors on black just means "on the line". On a grid it can also mean "at a crossing", and the robot has to tell the difference.
2. **Turning exactly 90°.** A turn must end with the robot lined up on the new line, not somewhere in between.

---

## How it works

The firmware has three layers:

```
┌─────────────────────────────────────────────┐
│  Route plan       "SSSLRRSRX"               │  what to do at each crossing
├─────────────────────────────────────────────┤
│  Intersection     both black ≥ 60 ms        │  when a crossing is reached
│  detector + maneuvers (centre, pivot, stop) │
├─────────────────────────────────────────────┤
│  Four-state line follower                   │  stay on the line between crossings
└─────────────────────────────────────────────┘
```

Each pass of the main loop first asks "am I at an intersection?". If yes, it performs the next planned maneuver. If not, it runs one step of the line follower.

### 1. Route plan

The route is stored as a string, with one character per intersection:

```cpp
const char PATH_PLAN[] = "SSSLRRSRX";
```

| Character | Action |
|---|---|
| `S` | Go straight through the crossing |
| `L` | Turn 90° left |
| `R` | Turn 90° right |
| `X` | Stop (end of route) |

The robot does not know its position on the grid. It **counts intersections** and looks up the next action in the plan. This is simple and needs no extra sensors, but it means every crossing must be detected exactly once (see [Limitations](#limitations)).

To drive a different route, change only this string. At start-up the sketch prints the active plan to the Serial Monitor, so you can confirm which route is loaded.

### 2. Line following between intersections

Between crossings, the robot uses the same four-state controller as the [irregular path](../IrregularPath/): it steers towards whichever sensor sees the line, with a proportional trim, and remembers the last direction to recover the line if both sensors lose it.

One state is changed for the grid:

| Left | Right | Irregular path | Grid path |
|---|---|---|---|
| Black | Black | Keep turning in the last direction | **Drive straight** |

On the irregular path, both sensors on black means "mid-curve". On the grid it usually means "arriving at a crossing", so the robot drives straight and lets the intersection detector decide.

The cruise speed is also lower (`CRUISE_OFFSET` = 10, compared with 15 on the irregular path). This gives the detector and the maneuvers more time and makes the robot's position at each crossing more repeatable.

### 3. Intersection detection

A crossing is detected when **both sensors read black for at least 60 ms** in a row.

- **Why 60 ms (debounce)?** Both sensors can see black for a moment without being at a crossing, for example while straddling the line or from a noisy reading. Waiting 60 ms filters out these short events.
- **Why a 600 ms lockout?** The robot is still on the crossing for a while after detecting it. Without the lockout, the same crossing would be counted again and the robot would skip a step of its plan. After each detection, and after each maneuver, the detector ignores the sensors for 600 ms.

### 4. Maneuver at an intersection

When a crossing is detected, the robot performs three steps:

**Step 1, centre on the crossing.** The sensors are at the front of the robot, but it turns around the midpoint between its wheels. When the sensors detect the crossing, the wheels have not reached it yet. The robot drives forward for 300 ms (`CENTER_FWD_MS`), still line following, so that it turns around the centre of the crossing and ends up on the new line.

**Step 2, perform the action** from the plan: carry straight on (`S`), pivot (`L` or `R`), or stop permanently (`X`).

**Step 3, settle.** The robot stops for 150 ms, resets the follower's remembered direction and restarts the lockout timer. Resetting the direction matters: after a turn, the "last direction" from before the crossing no longer means anything.

### 5. Hybrid pivot

A pivot that only uses time (for example "spin for 700 ms") drifts as the batteries run down. A pivot that only uses the sensor can stop too early, because the sensor may still be on the line the robot is leaving. The **hybrid pivot** combines both:

1. **Blind phase:** spin for a minimum time without checking the sensor, so the robot rotates away from the line it is leaving.
2. **Sensor phase:** keep spinning until the **right sensor** finds black (the new line), then continue for 80 ms and stop, so the robot ends up centred on the line instead of at its edge.
3. **Safety timeout:** if no line is found within 3.5 s, stop anyway, so a missed line can't make the robot spin forever.

**Different blind times for left and right turns.**
Testing showed the two directions behave differently, because the pivot always ends on the right sensor:

| Turn | Blind time | Reason |
|---|---|---|
| Left | 450 ms | The right sensor starts close to the line, so it needs longer before it is safely clear of it |
| Right | 250 ms | The right sensor leads the turn and leaves the line quickly |

**Different wheel speeds during a pivot.**
The two servos are not equally strong. For the robot to rotate on the spot, the left servo needs about 1.7× more pulse offset than the right (60 vs 35):

| Turn | Left wheel | Right wheel |
|---|---|---|
| Left | −60 (reverse) | +35 (forward) |
| Right | +60 (forward) | −35 (reverse) |

With equal values, the robot would rotate around an off-centre point and land beside the new line instead of on it.

### Why not full PID?
The IR sensors react almost instantly to white → black, but take 500 to 800 ms to recover from black → white. A full PID controller reacted to this delayed data and overshot. See the [main README](../README.md#why-proportional-control-instead-of-full-pid) for details.

---

## Serial output

At start-up:
```
=== GRID NAVIGATOR (four-state + hybrid pivot) ===
Path plan: SSSLRRSRX
```

At each crossing, for example:
```
Crossed intersection 4: turning LEFT... done.
```

And every 150 ms, both sensor readings with the current position in the plan:
```
irL=812 irR=790 | plan[4]=R
```

Open the Serial Monitor at **9600 baud**. If the robot takes a wrong turn, this output shows whether it miscounted a crossing (the intersection numbers don't match the grid) or whether the pivot itself failed (a `TIMEOUT` message).

---

## Tuning parameters

| Parameter | Value | Purpose |
|---|---|---|
| `NEUTRAL_L` / `NEUTRAL_R` | 1490 µs | Servo stop pulse |
| `DARK_LEVEL` | 550 | Black / white threshold |
| `CRUISE_OFFSET` | 10 | Forward speed between crossings |
| `TRIM_SCALE` | 50 | Divisor for proportional trim (larger = gentler) |
| `TRIM_LIMIT` | 25 | Maximum trim correction |
| `RECOVERY_KICK` | 35 | Pivot strength when the line is lost between crossings |
| `PIVOT_L` / `PIVOT_R` | 60 / 35 | Left and right wheel speed during a 90° pivot |
| `INTERSECTION_DEBOUNCE_MS` | 60 ms | How long both sensors must see black to count a crossing |
| `INTERSECTION_LOCKOUT_MS` | 600 ms | Ignore time after a crossing, so it isn't counted twice |
| `CENTER_FWD_MS` | 300 ms | Forward drive to centre the wheels on the crossing |
| `PIVOT_MIN_MS_LEFT` | 450 ms | Blind time for a left pivot |
| `PIVOT_MIN_MS_RIGHT` | 250 ms | Blind time for a right pivot |
| `PIVOT_MAX_MS` | 3500 ms | Safety timeout for a pivot |
| `POST_PIVOT_PAUSE_MS` | 150 ms | Settling pause after each maneuver |

**Tuning tips:**
- Turns ending **short** of the new line → increase the blind time for that direction.
- Turns **overshooting** the new line → reduce the 80 ms extra rotation, or reduce the pivot speeds.
- Robot landing **beside** the new line after a turn → adjust `CENTER_FWD_MS`, so the robot turns around the centre of the crossing.
- Crossings **counted twice** → increase `INTERSECTION_LOCKOUT_MS`. Crossings **missed** → reduce `INTERSECTION_DEBOUNCE_MS` or the cruise speed.

---

## How to run

1. Edit `PATH_PLAN` in `GridPath.ino` for your route, ending with `X`.
2. Open the sketch in the Arduino IDE, select **Board: Arduino Uno** and the correct port, then upload.
3. Place the robot on the start line, facing the first intersection.
4. Switch on the servo power. The robot waits 3 seconds, then starts.

---

## Results

- **85% success rate** over 10 runs
- This is the hardest of the three tracks: every run needs every crossing to be counted correctly and every turn to land on the new line

## Limitations

- **No position feedback.** The robot only counts crossings. If one is missed or counted twice, it follows the rest of the plan from the wrong place on the grid, and it cannot notice the error.
- **Timing depends on speed.** `CENTER_FWD_MS` and the pivot blind times are fixed times. As the batteries run down and the servos slow, the robot travels and rotates less in the same time, so these values may need re-tuning.
- **Blocking maneuvers.** During a maneuver the code waits in loops, and the main loop doesn't run. This is fine for this task, but a non-blocking state machine would be needed if the robot had to react to anything else while turning.

Possible improvements: detect the robot's position from the grid layout instead of counting alone, or replace the timed phases with wheel encoders.
