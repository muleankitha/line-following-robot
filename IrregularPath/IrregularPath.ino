#include <Servo.h>

// ============================================================
//   LINE FOLLOWER  --  Bended / U-turn Path (closed loop)
//   Bidirectional four-state controller with pivot recovery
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

// -------- Motion parameters (tuned for bidirectional path) --------
#define CRUISE_OFFSET     15     // slower than ellipse: sharper turns need more time
#define TRIM_SCALE        50     // smaller = more aggressive proportional response
#define TRIM_LIMIT        25     // maximum soft-turn strength
#define RECOVERY_KICK     35     // pivot strength for U-turns and hairpin

// -------- Recovery memory --------
// -1 = last correction was LEFT
// +1 = last correction was RIGHT
//  0 = no line detected yet
int recoveryHeading = 0;

// -------- Debug telemetry --------
#define DBG_INTERVAL_MS   100
unsigned long dbgLastMillis = 0;


// ============================================================
//   SETUP
// ============================================================
void setup() {
  Serial.begin(9600);

  wheelL.attach(MOTOR_L_PIN);
  wheelR.attach(MOTOR_R_PIN);

  wheelL.writeMicroseconds(NEUTRAL_L);
  wheelR.writeMicroseconds(NEUTRAL_R);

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
//   MAIN CONTROL LOOP
// ============================================================
void loop() {
  int irL = sampleReflectance(IR_LEFT_PIN);
  int irR = sampleReflectance(IR_RIGHT_PIN);

  bool lOnLine = (irL > DARK_LEVEL);
  bool rOnLine = (irR > DARK_LEVEL);

  int driveL, driveR;
  const char* phase;

  // ---- Case 1: line under LEFT sensor only -> steer LEFT ----
  if (lOnLine && !rOnLine) {
    int depth = irL - irR;
    int trim  = depth / TRIM_SCALE;
    trim = constrain(trim, 0, TRIM_LIMIT);
    driveL = CRUISE_OFFSET - trim;
    driveR = CRUISE_OFFSET + trim;
    recoveryHeading = -1;
    phase = "L-only:soft-L";
  }

  // ---- Case 2: line under RIGHT sensor only -> steer RIGHT ----
  else if (rOnLine && !lOnLine) {
    int depth = irR - irL;
    int trim  = depth / TRIM_SCALE;
    trim = constrain(trim, 0, TRIM_LIMIT);
    driveL = CRUISE_OFFSET + trim;
    driveR = CRUISE_OFFSET - trim;
    recoveryHeading = +1;
    phase = "R-only:soft-R";
  }

  // ---- Case 3: both sensors on white -> pivot in last-known direction ----
  else if (!lOnLine && !rOnLine) {
    if (recoveryHeading == 0) {
      // Never seen the line yet -- move forward and wait
      driveL = CRUISE_OFFSET;
      driveR = CRUISE_OFFSET;
      phase = "seek:fwd";
    }
    else if (recoveryHeading < 0) {
      // Last turn was left -- keep pivoting left to re-acquire
      driveL = CRUISE_OFFSET - RECOVERY_KICK;
      driveR = CRUISE_OFFSET + RECOVERY_KICK;
      phase = "lost:pivot-L";
    }
    else {
      // Last turn was right -- keep pivoting right to re-acquire
      driveL = CRUISE_OFFSET + RECOVERY_KICK;
      driveR = CRUISE_OFFSET - RECOVERY_KICK;
      phase = "lost:pivot-R";
    }
  }

  // ---- Case 4: both sensors on black -> in the middle of a sharp turn ----
  else {
    // Line under both sensors means the robot is straddling the line,
    // usually during a sharp curve. Continue in the last direction with
    // a full trim so we do not stall in place.
    if (recoveryHeading < 0) {
      driveL = CRUISE_OFFSET - TRIM_LIMIT;
      driveR = CRUISE_OFFSET + TRIM_LIMIT;
      phase = "both-dark:cont-L";
    }
    else {
      driveL = CRUISE_OFFSET + TRIM_LIMIT;
      driveR = CRUISE_OFFSET - TRIM_LIMIT;
      phase = "both-dark:cont-R";
    }
  }

  // ---- Safety clamp ----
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