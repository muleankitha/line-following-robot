# Line Following Robot

A two-sensor line following robot built on an **Arduino Uno** with the **Parallax BOE Shield**, developed for the Robotics course in my M.Eng Information Technology program at SRH Hochschule Heidelberg.

The same robot runs three tracks of increasing difficulty. Each track has its own firmware, and the controller grows with each track: from following a smooth oval, to handling U-turns and a hairpin, to navigating a grid by a pre-planned route.

![Robot top view](hardware/images/robot_top_view.jpg)

---

## Tracks at a glance

| Track | Challenge | Key technique | Success rate (10 runs) |
|---|---|---|---|
| [**Elliptical Path**](EllipticalPath/) | Continuous oval, always turning the same way | Left-edge following with a constant curve bias | 95% |
| [**Irregular Path**](IrregularPath/) | Bends in both directions, U-turns and a hairpin | Symmetric steering + remembered direction for line recovery | 95% |
| [**Grid Path**](GridPath/) | 6×6 grid, follow a planned route of turns | Intersection detection + sensor-terminated 90° pivots | 85% |

Each folder contains the Arduino sketch and a README explaining that controller in detail.

---

## Demos

| Elliptical Path | Irregular Path | Grid Path |
|---|---|---|
| ![Elliptical path demo](EllipticalPath/images/demo.gif) | ![Irregular path demo](IrregularPath/images/demo.gif) | ![Grid path demo](GridPath/images/demo.gif) |

---

## Hardware

| Component | Details |
|---|---|
| Microcontroller | Arduino Uno R3 |
| Shield | Parallax Board of Education (BOE) Shield |
| Sensors | 2 × Flying Fish IR reflectance modules (analog output), about 1 cm apart |
| Actuators | 2 × Parallax continuous rotation servos, differential drive, mirror mounted |
| Power | AA battery pack through the shield |

| Signal | Arduino pin |
|---|---|
| Left servo | D12 |
| Right servo | D13 |
| Left IR sensor | A1 |
| Right IR sensor | A0 |

Full wiring and hardware notes: [`hardware/wiring.md`](hardware/wiring.md)

---

## System overview

Every sketch follows the same sense, decide, act cycle, many times per second:

```
 ┌──────────────┐     ┌──────────────────────┐     ┌──────────────────┐
 │    SENSE     │     │        DECIDE        │     │       ACT        │
 │ 2 IR sensors │ ──► │ classify into one of │ ──► │ set left / right │
 │ analog read  │     │ 4 states + compute   │     │ servo pulses     │
 │ (A1, A0)     │     │ proportional trim    │     │ (D12, D13)       │
 └──────────────┘     └──────────────────────┘     └──────────────────┘
                                 ▲
                                 │ (grid only)
                      ┌──────────────────────┐
                      │ route plan +         │
                      │ intersection handler │
                      └──────────────────────┘
```

### Sense
Each IR module returns an analog reflectance value: high over black tape, low over the white surface. A reading above `DARK_LEVEL` (550) counts as "on the line". Each pin is read twice and the first sample is thrown away, because the Uno's single ADC needs a moment to settle after switching between pins.

### Decide
With two sensors, each on black or white, there are four possible states. Each state has its own driving action. Within a state, the steering correction is **proportional**: it grows with how far the readings are from the threshold, up to a fixed limit. Small errors give gentle corrections, large errors give strong ones.

### Act
The servos are mounted mirrored, so one turns clockwise and the other anticlockwise to drive forward. The firmware hides this behind a single convention: a positive drive value always means "forward" for that wheel, and a negative value means "reverse".

### Telemetry
Every sketch prints sensor readings and the current state over serial (9600 baud). This made tuning much faster than guessing from watching the robot.

---

## How the controller evolved

| | Elliptical | Irregular | Grid |
|---|---|---|---|
| Line strategy | Follow the left edge | Steer towards whichever sensor sees the line | Same as irregular |
| Curve bias | Yes (oval always turns one way) | No | No |
| Line recovery | Fixed direction pivot | Pivot in the last remembered direction | Same as irregular |
| Inner wheel in sharp turns | Slows down | Reverses | Reverses |
| Both sensors on black | Steer left to re-centre | Keep turning (mid-curve) | Drive straight (possible intersection) |
| Extra layers | | | Intersection detection, route plan, hybrid pivots |
| Cruise speed (`CRUISE_OFFSET`) | 20 | 15 | 10 |

The cruise speed drops from track to track because each one needs more time to react: sharper bends on the irregular path, and precise stopping and turning at each crossing on the grid.

---

## Engineering decisions

### Why proportional control instead of full PID
The Flying Fish sensors turned out to be **asymmetric**: they detect a white to black transition almost instantly, but take **500 to 800 ms** to recover from black to white. Testing traced this to the shared power distribution between the two modules.

A full PID controller reacted to this delayed data and overshot: by the time a sensor reported "back on white", the robot had already turned too far. A decision tree with a capped proportional (P) term proved more stable on this hardware. The derivative and integral terms of PID were not helpful when the feedback itself was late.

### Why each servo needs its own calibration
Continuous rotation servos stop at roughly 1500 µs, but each servo is slightly different. Both were trimmed to 1490 µs so the wheels stand still at idle. For the grid's 90° pivots, the left servo also needed about 1.7× more pulse offset than the right for both wheels to turn at the same speed. Without this, the robot rotated around an off-centre point and missed the new line.

### Why intersections are debounced
On the grid, "both sensors on black" can mean a crossing, or just a moment of straddling the line. The robot only counts a crossing after **60 ms** of both sensors on black, and then ignores the sensors for **600 ms**, so a single crossing is never counted twice.

---

## Repository structure

```
line-following-robot/
├── README.md                  ← you are here
├── LICENSE
├── .gitignore
├── hardware/
│   ├── wiring.md              ← parts list, pin mapping, hardware notes
│   └── images/
├── EllipticalPath/
│   ├── README.md
│   ├── EllipticalPath.ino
│   └── images/
├── IrregularPath/
│   ├── README.md
│   ├── IrregularPath.ino
│   └── images/
└── GridPath/
    ├── README.md
    ├── GridPath.ino
    └── images/
```

---

## Getting started

1. Install the [Arduino IDE](https://www.arduino.cc/en/software). Only the built-in `Servo` library is needed.
2. Clone this repository, or download it as a ZIP with the green **Code** button.
3. Open the `.ino` file of the track you want, for example `EllipticalPath/EllipticalPath.ino`.
4. Select **Board: Arduino Uno** and the correct port, then upload.
5. Place the robot on the track as described in that track's README, then switch on the servo power. The robot waits 3 seconds before starting.

**Before the first run on a new surface:** open the Serial Monitor at 9600 baud, move the sensors over the white surface and over the black tape, and note the readings. Set `DARK_LEVEL` roughly halfway between the two. Lighting, tape and surface all change these values.

---

## Results

| Track | Test runs | Success rate |
|---|---|---|
| Elliptical Path | 10 | 95% |
| Irregular Path | 10 | 95% |
| Grid Path | 10 | 85% |

The grid is the hardest task because one mistake anywhere in the run (a missed crossing, a double count or a short turn) leads to the wrong route. The two continuous tracks can recover from small errors on their own.

---

## Key learnings

- **Characterise the sensors first.** The black to white recovery lag shaped the whole control design.
- **Simpler can be better.** A tuned P controller outperformed PID on hardware with slow, asymmetric feedback.
- **Real hardware is never symmetric.** Servos needed individual trims, and left and right pivots needed different speeds and timings.
- **Build in layers.** The grid controller reuses the irregular path follower unchanged and adds intersection logic on top, so each layer could be tested on its own.
- **Make the system observable.** Serial telemetry of states and wheel commands turned tuning from guesswork into measurement.

---

## Author

**Ankitha Mule**
M.Eng Information Technology (Embedded Systems), SRH Hochschule Heidelberg

## License

This project is licensed under the MIT License. See [`LICENSE`](LICENSE) for details.
