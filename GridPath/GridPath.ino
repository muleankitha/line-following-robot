#include <Servo.h>

// ============================================================
//   LINE FOLLOWER  --  Grid Path with Waypoint Navigation
//
//   Uses the four-state proportional controller (proven on the
//   bended path) for tracking. Layered on top:
//     - Intersection detection: BOTH sensors black for 60 ms
//     - Hybrid pivots: minimum time + sensor-driven termination
//
//   Path is a pre-planned sequence of intersection decisions.
// ============================================================

Servo wheelL;
Servo wheelR;

// -------- Hardware pins --------
#define MOTOR_L_PIN       12
#define MOTOR_R_PIN       13
#define IR_LEFT_PIN       A1
#define IR_RIGHT_PIN      A0

// -------- Servo neutral pulse widths (us) --------
#define NEUTRAL_L         1490
#define NEUTRAL_R         1490

// -------- Line detection --------
#define DARK_LEVEL        550

// -------- Four-state follower parameters --------
#define CRUISE_OFFSET     10
#define TRIM_SCALE        50
#define TRIM_LIMIT        25
#define RECOVERY_KICK     35

// -------- Pivot speeds (per wheel) --------
// Compensates for servo speed mismatch during pivots.
#define PIVOT_L           60
#define PIVOT_R           35

// -------- Intersection detection --------
#define INTERSECTION_DEBOUNCE_MS   60
#define INTERSECTION_LOCKOUT_MS    600

// -------- Intersection maneuver timing --------
// CENTER_FWD_MS: how long to drive forward after intersection
// detected, so the pivot axis is centered on the crossing.
#define CENTER_FWD_MS         300

// PIVOT_MIN_MS: minimum pivot time before checking sensor.
// Prevents noise from stopping the pivot too early.
#define PIVOT_MIN_MS_LEFT     450   // longer, sensor starts near line
#define PIVOT_MIN_MS_RIGHT    250    // shorter, sensor leaves line fast

// PIVOT_MAX_MS: safety timeout - stop pivoting even if line
// isn't found, so a lost line doesn't spin forever.
#define PIVOT_MAX_MS          3500

#define POST_PIVOT_PAUSE_MS   150

// -------- Follower state --------
int recoveryHeading = 0;

// -------- Debug telemetry --------
#define DBG_INTERVAL_MS   150
unsigned long dbgLastMillis = 0;

// ============================================================
//   PATH PLAN
// ============================================================
// One character per intersection.
//   'S' = go straight
//   'L' = turn 90 degrees left
//   'R' = turn 90 degrees right
//   'X' = stop (end of route)

const char PATH_PLAN[] = "SSSLRRSRX";

int planIndex = 0;

// ============================================================
//   Intersection detection state
// ============================================================
unsigned long bothBlackSinceMs  = 0;
bool          wasBothBlack      = false;
unsigned long lastIntersectionMs = 0;

// ============================================================
//   SETUP
// ============================================================
void setup() {
  Serial.begin(9600);
  wheelL.attach(MOTOR_L_PIN);
  wheelR.attach(MOTOR_R_PIN);
  wheelL.writeMicroseconds(NEUTRAL_L);
  wheelR.writeMicroseconds(NEUTRAL_R);
  Serial.println();
  Serial.println(F("=== GRID NAVIGATOR (four-state + hybrid pivot) ==="));
  Serial.print(F("Path plan: "));
  Serial.println(PATH_PLAN);
  Serial.println();
  delay(3000);
}

// ============================================================
//   Analog read with ADC mux settling
// ============================================================
int sampleReflectance(int pin) {
  analogRead(pin);
  delayMicroseconds(50);
  return analogRead(pin);
}

// ============================================================
//   Low-level wheel drive
// ============================================================
void setWheels(int driveL, int driveR) {
  driveL = constrain(driveL, -150, 150);
  driveR = constrain(driveR, -150, 150);
  wheelL.writeMicroseconds(NEUTRAL_L - driveL);
  wheelR.writeMicroseconds(NEUTRAL_R + driveR);
}

void stopWheels() {
  setWheels(0, 0);
}

// ============================================================
//   FOUR-STATE LINE FOLLOWER
// ============================================================
void followLineOneStep() {
  int irL = sampleReflectance(IR_LEFT_PIN);
  int irR = sampleReflectance(IR_RIGHT_PIN);

  bool lOnLine = (irL > DARK_LEVEL);
  bool rOnLine = (irR > DARK_LEVEL);

  int driveL, driveR;

  if (lOnLine && !rOnLine) {
    // Line under LEFT sensor: soft steer left
    int depth = irL - irR;
    int trim  = depth / TRIM_SCALE;
    trim = constrain(trim, 0, TRIM_LIMIT);
    driveL = CRUISE_OFFSET - trim;
    driveR = CRUISE_OFFSET + trim;
    recoveryHeading = -1;
  }
  else if (rOnLine && !lOnLine) {
    // Line under RIGHT sensor: soft steer right
    int depth = irR - irL;
    int trim  = depth / TRIM_SCALE;
    trim = constrain(trim, 0, TRIM_LIMIT);
    driveL = CRUISE_OFFSET + trim;
    driveR = CRUISE_OFFSET - trim;
    recoveryHeading = +1;
  }
  else if (!lOnLine && !rOnLine) {
    // Both sensors on white: continue in last known direction
    if (recoveryHeading == 0) {
      driveL = CRUISE_OFFSET;
      driveR = CRUISE_OFFSET;
    }
    else if (recoveryHeading < 0) {
      driveL = CRUISE_OFFSET - RECOVERY_KICK;
      driveR = CRUISE_OFFSET + RECOVERY_KICK;
    }
    else {
      driveL = CRUISE_OFFSET + RECOVERY_KICK;
      driveR = CRUISE_OFFSET - RECOVERY_KICK;
    }
  }
  else {
    // Both sensors on black: intersection in progress
    // (or transient wide-line crossing). Drive straight while
    // the intersection detector debounces.
    driveL = CRUISE_OFFSET;
    driveR = CRUISE_OFFSET;
  }

  setWheels(driveL, driveR);
}

// ============================================================
//   Intersection detector: BOTH sensors black for debounce
//   window. Fires exactly once per crossing (lockout window).
// ============================================================
bool atIntersection() {
  if (millis() - lastIntersectionMs < INTERSECTION_LOCKOUT_MS) {
    return false;
  }

  int irL = sampleReflectance(IR_LEFT_PIN);
  int irR = sampleReflectance(IR_RIGHT_PIN);
  bool bothBlack = (irL > DARK_LEVEL) && (irR > DARK_LEVEL);

  if (bothBlack && !wasBothBlack) {
    bothBlackSinceMs = millis();
    wasBothBlack = true;
    return false;
  }
  if (!bothBlack) {
    wasBothBlack = false;
    return false;
  }
  if (millis() - bothBlackSinceMs >= INTERSECTION_DEBOUNCE_MS) {
    wasBothBlack = false;
    lastIntersectionMs = millis();
    return true;
  }
  return false;
}

// ============================================================
//   Hybrid pivot: pivot for minimum time, then continue
//   pivoting until right sensor detects black (new line).
//   Times out after PIVOT_MAX_MS as a safety measure.
// ============================================================
void hybridPivot(bool pivotLeft) {
  unsigned long pivotStart = millis();
  unsigned long minTimeMs = pivotLeft ? PIVOT_MIN_MS_LEFT : PIVOT_MIN_MS_RIGHT;
  
  if (pivotLeft) {
    setWheels(-PIVOT_L, +PIVOT_R);
  } else {
    setWheels(+PIVOT_L, -PIVOT_R);
  }
  
  // Blind rotation phase (direction-specific duration)
  while (millis() - pivotStart < minTimeMs) {
    delay(10);
  }
  
  // Sensor-driven phase
  while (millis() - pivotStart < PIVOT_MAX_MS) {
    int irR = sampleReflectance(IR_RIGHT_PIN);
    if (irR > DARK_LEVEL) {
      delay(80);
      stopWheels();
      return;
    }
    delay(10);
  }
  stopWheels();
  Serial.print(F(" (TIMEOUT after "));
  Serial.print(PIVOT_MAX_MS);
  Serial.print(F(" ms)"));
}

// ============================================================
//   Execute a maneuver at an intersection
// ============================================================
void executeManeuver(char action) {
  int intersectionNumber = planIndex + 1;
  Serial.print(F("Crossed intersection "));
  Serial.print(intersectionNumber);
  Serial.print(F(": "));

  // Step 1: drive forward briefly to center pivot axis on
  // the crossing. Use the four-state follower during this
  // drive so the robot stays aligned with the line.
  unsigned long endT = millis() + CENTER_FWD_MS;
  while (millis() < endT) {
    followLineOneStep();
    delay(10);
  }

  // Step 2: execute the action
  if (action == 'S') {
    Serial.println(F("straight completed."));
    // No pivot; four-state follower will resume automatically
  }
  else if (action == 'L') {
    Serial.print(F("turning LEFT..."));
    hybridPivot(true);
    Serial.println(F(" done."));
  }
  else if (action == 'R') {
    Serial.print(F("turning RIGHT..."));
    hybridPivot(false);
    Serial.println(F(" done."));
  }
  else if (action == 'X') {
    Serial.println(F("END OF ROUTE."));
    stopWheels();
    while (true) { delay(1000); }
  }
  else {
    Serial.print(F("unknown action "));
    Serial.println(action);
  }

  // Step 3: settle pause and reset the follower state
  stopWheels();
  delay(POST_PIVOT_PAUSE_MS);
  recoveryHeading = 0;
  lastIntersectionMs = millis();
}

// ============================================================
//   MAIN LOOP
// ============================================================
void loop() {
  if (atIntersection()) {
    char action = PATH_PLAN[planIndex];
    executeManeuver(action);
    planIndex++;
  } else {
    followLineOneStep();
  }

  // Throttled telemetry
  unsigned long nowMs = millis();
  if (nowMs - dbgLastMillis >= DBG_INTERVAL_MS) {
    dbgLastMillis = nowMs;
    int irL = sampleReflectance(IR_LEFT_PIN);
    int irR = sampleReflectance(IR_RIGHT_PIN);
    Serial.print(F("irL="));   Serial.print(irL);
    Serial.print(F(" irR=")); Serial.print(irR);
    Serial.print(F(" | plan[")); Serial.print(planIndex);
    Serial.print(F("]=")); Serial.println(PATH_PLAN[planIndex]);
  }
}
