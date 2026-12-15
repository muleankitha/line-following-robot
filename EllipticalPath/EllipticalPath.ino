#include <Servo.h>

// ============================================================
//   LINE FOLLOWER  --  Elliptical Track
//   Four-state controller with proportional trim
// ============================================================

// -------- Hardware pins --------
#define MOTOR_L_PIN       12
#define MOTOR_R_PIN       13
#define IR_LEFT_PIN       A1
#define IR_RIGHT_PIN      A0

// -------- Servo neutral pulse widths (us) --------
// Trimmed per-servo so the wheels do not creep at idle.
#define NEUTRAL_L         1490
#define NEUTRAL_R         1490

// -------- Line detection --------
// Analog reading above this value = sensor is over the black line.
#define DARK_LEVEL        550

// -------- Motion parameters --------
#define CRUISE_OFFSET     20     // baseline forward speed
#define ELLIPSE_PRELOAD    8     // constant curve bias for the oval
#define TRIM_SCALE        75     // divisor: larger = gentler trim
#define TRIM_LIMIT        15     // cap on the soft proportional trim
#define RECOVERY_KICK     22     // wheel offset used during a full pivot

// -------- Recovery memory --------
int recoveryHeading = 1;         // last correction direction

// -------- Debug telemetry --------
#define DBG_INTERVAL_MS   100
unsigned long dbgLastMillis = 0;

// -------- Servo objects --------
Servo wheelL;
Servo wheelR;


// ============================================================
//   SETUP
// ============================================================
void setup() {
  Serial.begin(9600);

  wheelL.attach(MOTOR_L_PIN);
  wheelR.attach(MOTOR_R_PIN);

  // Hold both wheels stationary during power-up settling.
  wheelL.writeMicroseconds(NEUTRAL_L);
  wheelR.writeMicroseconds(NEUTRAL_R);

  delay(3000);
}


// ============================================================
//   Analog read with a throwaway sample to switch the ADC mux
// ============================================================
int sampleReflectance(int pin) {
  analogRead(pin);
  delayMicroseconds(50);
  return analogRead(pin);
}


// ============================================================
//   MAIN CONTROL LOOP
// ============================================================
void loop() {
  // ---- Sample both sensors ----
  int irL = sampleReflectance(IR_LEFT_PIN);
  int irR = sampleReflectance(IR_RIGHT_PIN);

  bool lOnLine = (irL > DARK_LEVEL);
  bool rOnLine = (irR > DARK_LEVEL);

  int driveL, driveR;
  const char* phase;

  // ---- Four-state decision tree ----

  if (lOnLine && !rOnLine) {
    // Left sensor is riding the line, right sensor is on white.
    // Intended tracking condition. Apply small proportional trim
    // based on how deep the left sensor sits on the line.
    int depth = irL - irR;
    int trim  = depth / TRIM_SCALE;
    trim = constrain(trim, -TRIM_LIMIT, TRIM_LIMIT);
    driveL = CRUISE_OFFSET + ELLIPSE_PRELOAD - trim;
    driveR = CRUISE_OFFSET - ELLIPSE_PRELOAD + trim;
    phase  = "TRACK";
  }
  else if (!lOnLine && !rOnLine) {
    // Both sensors on white -- line slipped off the left side and
    // is presumed to lie to the right. Gentle steer right.
    int trim = (DARK_LEVEL - min(irL, irR)) / TRIM_SCALE;
    trim = constrain(trim, 0, TRIM_LIMIT);
    driveL = CRUISE_OFFSET + trim;
    driveR = CRUISE_OFFSET - trim;
    recoveryHeading = 1;
    phase = "both-white:R";
  }
  else if (lOnLine && rOnLine) {
    // Both sensors on black -- robot straddling the line. Gentle
    // steer left to re-center on the line's left edge.
    int trim = (min(irL, irR) - DARK_LEVEL) / TRIM_SCALE;
    trim = constrain(trim, 0, TRIM_LIMIT);
    driveL = CRUISE_OFFSET - trim;
    driveR = CRUISE_OFFSET + trim;
    recoveryHeading = -1;
    phase = "both-dark:L";
  }
  else {
    // Right sensor on the line, left on white. Line has crossed
    // fully to the right side. Execute a hard pivot to the left.
    driveL = 0;
    driveR = RECOVERY_KICK;
    recoveryHeading = -1;
    phase = "R-only:pivot";
  }

  // ---- Safety clamp on wheel commands ----
  driveL = constrain(driveL, -150, 150);
  driveR = constrain(driveR, -150, 150);

  // ---- Emit pulses (mirror-mounted: opposite signs for forward) ----
  wheelL.writeMicroseconds(NEUTRAL_L - driveL);
  wheelR.writeMicroseconds(NEUTRAL_R + driveR);

  // ---- Throttled serial telemetry ----
  unsigned long nowMs = millis();
  if (nowMs - dbgLastMillis >= DBG_INTERVAL_MS) {
    dbgLastMillis = nowMs;
    Serial.print(F("irL="));   Serial.print(irL);
    Serial.print(F(" irR="));  Serial.print(irR);
    Serial.print(F(" | "));    Serial.print(phase);
    Serial.print(F(" | dL=")); Serial.print(driveL);
    Serial.print(F(" dR="));   Serial.println(driveR);
  }
}
