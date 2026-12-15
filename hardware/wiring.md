# Hardware and Wiring

The same robot and wiring are used for all three tracks.
Back to the [main README](../README.md).

![Robot top view](images/robot_top_view.jpg)

---

## Parts list

| Qty | Component | Notes |
|---|---|---|
| 1 | Arduino Uno R3 | Main controller |
| 1 | Parallax Board of Education (BOE) Shield | Servo headers, breadboard and power distribution |
| 2 | Parallax continuous rotation servos | Left and right drive wheels |
| 2 | Flying Fish IR reflectance modules | Analog output used, mounted about 1 cm apart at the front |
| 1 | AA battery pack | Powers the robot through the shield |

---

## Pin mapping

| Signal | Arduino pin | Notes |
|---|---|---|
| Left servo | D12 | Servo header on the BOE Shield |
| Right servo | D13 | Servo header on the BOE Shield |
| Left IR sensor (analog out) | A1 | Rides on the black line during tracking |
| Right IR sensor (analog out) | A0 | Stays on the white surface during tracking |
| IR sensor VCC | 5V | Both modules |
| IR sensor GND | GND | Both modules |

---

## Notes

### Mirrored servos
The two servos are mounted on opposite sides of the chassis, facing each other. To drive forward, one must turn clockwise and the other anticlockwise. In the firmware this is handled by subtracting the drive value for the left servo and adding it for the right servo, so a positive drive value always means "forward" for both wheels.

### Servo neutral point
A continuous rotation servo stops at a pulse width of roughly 1500 µs, but each servo is slightly different. Both servos here were trimmed to **1490 µs**, so the wheels do not creep when the robot should stand still.

### Sensor placement
The sensors sit about 1 cm apart. This spacing lets the robot follow one edge of the line: the left sensor sits over the black tape while the right sensor is just off it, on white.

### Sensor lag
The Flying Fish modules react almost instantly when moving from white to black, but take **500 to 800 ms** to recover from black to white. This was traced to the shared power distribution between the two modules, and it is the main reason a simple proportional controller was used instead of full PID.
