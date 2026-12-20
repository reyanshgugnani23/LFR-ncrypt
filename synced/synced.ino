/*
  ===========================================================================
  Line Follower — Techgeeks Blueprint 01 Robot Controller Board
  ===========================================================================
  Board    : Blueprint 01 (Arduino Nano + TB6612FNG), via RCBoard library
             https://github.com/Techgeeks-store/Blueprint01-Robot-Controller-Board
  Sensors  : 8x analog IR, wired to the board's sensor rail A0-A7
             A0 = RIGHT-MOST sensor
             A7 = LEFT-MOST sensor

  WHAT THIS SKETCH DOES (and why it's more accurate than a basic loop)
  ---------------------------------------------------------------------------
  1. CALIBRATION: instead of trusting raw analogRead() values (which vary
     with ambient light, sensor age, and track surface), the bot records a
     real min/max for every sensor while sweeping itself across the line.
     Every reading afterwards is normalized 0-1000 against THOSE bounds, so
     sensor-to-sensor variation stops mattering.

  2. WEIGHTED POSITION: instead of "on/off" digital logic, each sensor's
     normalized (0-1000) reading is used as a WEIGHT, giving a continuous
     line-position estimate instead of 8 discrete states. This is what lets
     the bot react smoothly instead of jerking between fixed angles.

  3. PID STEERING: classic proportional-integral-derivative control on the
     position error, with integral clamping (anti-windup) so the I term
     can't quietly saturate and fight you on long straights.

  4. LINE-LOST RECOVERY: if every sensor reads "white", the bot doesn't just
     stop — it remembers which side the line was last seen on and turns
     that way to reacquire it until the line is found again.

  Install the RCBoard library first (Sketch -> Include Library -> Add .ZIP,
  or clone it into your libraries folder) before compiling this.
  ===========================================================================
*/

#include <RCBoard.h>

RCBoard Robot;

// ---------------------------------------------------------------------------
// SENSOR SETUP
// ---------------------------------------------------------------------------
const uint8_t NUM_SENSORS = 8;

// Index 0 -> A0 (right-most) ... Index 7 -> A7 (left-most)
const uint8_t sensorPins[NUM_SENSORS] = { A0, A1, A2, A3, A4, A5, A6, A7 };

// Position weight for each sensor. Right-most carries the most negative
// weight, left-most the most positive — matches RCBoard's own convention
// (negative correction = line has gone to the right).
//   A0 -> -3500   A1 -> -2500   ...   A6 -> 2500   A7 -> 3500
int sensorWeight[NUM_SENSORS];

int sensorMin[NUM_SENSORS];
int sensorMax[NUM_SENSORS];
int sensorRaw[NUM_SENSORS];
int sensorNorm[NUM_SENSORS];   // normalized 0-1000, 1000 = darkest seen

// Set true if your sensors are "lower reading = darker line" (common for
// some comparator-output or inverted modules). Most raw analog IR reflectance
// sensors give a HIGHER reading over black line — leave this false unless
// a test shows your values drop over the line.
const bool SENSOR_INVERTED = false;

// ---------------------------------------------------------------------------
// LINE DETECTION THRESHOLD
// ---------------------------------------------------------------------------
// After normalization (0-1000), a sensor is considered "seeing black line"
// above this value. Used only to detect "line lost" (all sensors below it).
const int LINE_THRESHOLD = 250;

// ---------------------------------------------------------------------------
// PID TUNING — start here, then tune live (see notes at bottom of file)
// ---------------------------------------------------------------------------
float Kp = 1.138;
float Ki = 0.0000;
float Kd = 0.258;

const int INTEGRAL_LIMIT = 2000;   // anti-windup clamp

float lastError = 0;
float integral = 0;

// ---------------------------------------------------------------------------
// SPEED SETTINGS
// ---------------------------------------------------------------------------
int BASE_SPEED   = 160;   // forward speed on a straight, well-centered line
int MAX_SPEED    = 200;
int SEARCH_SPEED = 70;    // in-place turn speed while reacquiring a lost line

// How much speed to shed on sharp corrections, as a fraction of BASE_SPEED
// (0.5 = up to 50% slower on a full-lock correction, 0.0 = no slowdown at
// all). Lower this if the bot feels sluggish; raise it if it overshoots
// and flies off corners.
const float CORNER_SLOWDOWN = 0.50;

// ---------------------------------------------------------------------------
// LINE-LOST RECOVERY
// ---------------------------------------------------------------------------
int   lastKnownSign = 1;          // +1 = line last seen left, -1 = right
unsigned long lostSinceMs = 0;
bool wasLost = false;

// How long to just COAST on the last known correction before switching to a
// full spin-search. This is what gets you through diamond/checkpoint markers
// and small gaps without spinning — real "I drove off the track" losses take
// much longer than this to resolve, so they still fall through to the search.
const unsigned long COAST_GRACE_MS = 180;

// How much to cut speed during the coast, so a genuine loss doesn't go far.
const int COAST_SPEED_SCALE_PCT = 70;

// ===========================================================================
void setup() {
  Serial.begin(9600);
  Robot.begin();

  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    pinMode(sensorPins[i], INPUT);
    sensorWeight[i] = (int)((i - 3.5) * 1000.0);
    sensorMin[i] = 1023;
    sensorMax[i] = 0;
  }

  Serial.println(F("Blueprint01 Line Follower ready."));
  Serial.println(F("Press LB to calibrate (bot will sweep itself)."));
  Robot.waitFor(LB);

  calibrate();

  Serial.println(F("Calibration done. Press RB to start."));
  Robot.ledOn(LED1);
  Robot.waitFor(RB);
  Robot.ledOff(LED1);
  Robot.ledOn(LED2);
}

// ===========================================================================
void loop() {
  readSensors();

  bool lineSeen;
  float position = computePosition(lineSeen);  // -3500..3500, 0 = centered

  if (lineSeen) {
    wasLost = false;
    runPID(position);
  } else {
    handleLineLost();
  }
}

// ===========================================================================
// Read every sensor and normalize against calibrated min/max.
// ===========================================================================
void readSensors() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    int v = analogRead(sensorPins[i]);
    sensorRaw[i] = v;

    int lo = sensorMin[i];
    int hi = sensorMax[i];
    int norm;

    if (hi <= lo) {
      norm = 0;  // calibration never saw a swing on this sensor — ignore it
    } else {
      norm = map(v, lo, hi, 0, 1000);
      norm = constrain(norm, 0, 1000);
    }

    if (SENSOR_INVERTED) norm = 1000 - norm;
    sensorNorm[i] = norm;
  }
}

// ===========================================================================
// Weighted-average line position from normalized readings.
// Sets lineSeen = false if no sensor currently sees the line.
// ===========================================================================
float computePosition(bool &lineSeen) {
  long weightedSum = 0;
  long total = 0;
  bool anyAboveThreshold = false;

  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    // Ignore weak/background readings so white-surface noise cannot pull the
    // estimated line position away from the actual dark track.
    if (sensorNorm[i] > LINE_THRESHOLD) {
      anyAboveThreshold = true;
      weightedSum += (long)sensorNorm[i] * sensorWeight[i];
      total += sensorNorm[i];
    }
  }

  lineSeen = anyAboveThreshold;

  if (total == 0) return lastError;  // nothing lit at all, hold last value

  float position = (float)weightedSum / (float)total;

  // Remember which side the line is drifting toward, for recovery.
  if (position > 0) lastKnownSign = 1;
  else if (position < 0) lastKnownSign = -1;

  return position;
}

// ===========================================================================
// PID steering from the current position error, then drive the motors.
// ===========================================================================
void runPID(float error) {
  // At a very sharp bend, pivot toward the line while an edge sensor still
  // sees it. Hysteresis prevents switching rapidly between pivot and PID.
  static bool pivotingForSharpTurn = false;
  float errorMagnitude = fabs(error);

  if (pivotingForSharpTurn) {
    if (errorMagnitude > 1400) {
      integral = 0;
      lastError = error;
      if (error > 0) Robot.drive(-SEARCH_SPEED, SEARCH_SPEED);
      else            Robot.drive(SEARCH_SPEED, -SEARCH_SPEED);
      return;
    }
    pivotingForSharpTurn = false;
    integral = 0;
    lastError = error;
  } else if (errorMagnitude > 2600) {
    pivotingForSharpTurn = true;
    integral = 0;
    lastError = error;
    if (error > 0) Robot.drive(-SEARCH_SPEED, SEARCH_SPEED);
    else            Robot.drive(SEARCH_SPEED, -SEARCH_SPEED);
    return;
  }

  integral += error;
  integral = constrain(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);

  float derivative = error - lastError;
  lastError = error;

  float correction = (Kp * error) + (Ki * integral) + (Kd * derivative);

  // Slow down on sharp corrections, speed up when the line is straight —
  // this is what lets you push BASE_SPEED higher without overshooting turns.
  float sharpness = fabs(correction) / (float)MAX_SPEED;
  sharpness = constrain(sharpness, 0.0, 1.0);
  int speed = BASE_SPEED - (int)(sharpness * (BASE_SPEED * CORNER_SLOWDOWN));

  // Keep normal PID steering from reversing either wheel; sharp bends pivot
  // above when an edge sensor still detects the line.
  int leftSpeed  = constrain(speed - (int)correction, 0, MAX_SPEED);
  int rightSpeed = constrain(speed + (int)correction, 0, MAX_SPEED);

  Robot.drive(leftSpeed, rightSpeed);
}

// ===========================================================================
// Line lost: keep searching toward the side it was last seen on until found.
// ===========================================================================
void handleLineLost() {
  if (!wasLost) {
    wasLost = true;
    lostSinceMs = millis();
  }

  unsigned long lostFor = millis() - lostSinceMs;

  // Phase 1 — COAST: briefly keep driving on the last known steering
  // correction, just slower. Carries the bot straight through diamond
  // markers and small gaps where the sensors see white for a moment but
  // the track hasn't actually ended.
  if (lostFor <= COAST_GRACE_MS) {
    int speed = (BASE_SPEED * COAST_SPEED_SCALE_PCT) / 100;
    int correction = (int)(Kp * lastError);  // gentle, P-only, no D kick from noise
    correction = constrain(correction, -speed, speed);
    Robot.drive(speed - correction, speed + correction);
    return;
  }

  // Keep turning in place toward the side the line was last seen drifting to
  // until the line is detected again.
  if (lastKnownSign > 0) {
    Robot.drive(-SEARCH_SPEED, SEARCH_SPEED);   // turn left
  } else {
    Robot.drive(SEARCH_SPEED, -SEARCH_SPEED);   // turn right
  }
}

// ===========================================================================
// Calibration: slowly sweep the bot left-right across the line while
// recording the real min/max each sensor sees. Far more accurate than
// fixed thresholds, since it adapts to your exact sensors and track.
// ===========================================================================
void calibrate() {
  Robot.ledOn(LED1);
  Serial.println(F("Calibrating... sweeping over the line."));

  const unsigned long CAL_TIME_MS = 3000;
  unsigned long start = millis();
  int phase = 0; // 0 = turn one way, 1 = turn the other

  while (millis() - start < CAL_TIME_MS) {
    // Gentle in-place rocking motion so every sensor crosses the line.
    if ((millis() - start) % 700 < 350) {
      Robot.drive(-70, 70);
    } else {
      Robot.drive(70, -70);
    }

    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      int v = analogRead(sensorPins[i]);
      if (v < sensorMin[i]) sensorMin[i] = v;
      if (v > sensorMax[i]) sensorMax[i] = v;
    }
  }

  Robot.stop();
  Robot.ledOff(LED1);

  Serial.println(F("Calibration ranges (min / max):"));
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    Serial.print(F("  A"));
    Serial.print(i);
    Serial.print(F(": "));
    Serial.print(sensorMin[i]);
    Serial.print(F(" / "));
    Serial.println(sensorMax[i]);
  }
}

/*
  ===========================================================================
  TUNING NOTES
  ===========================================================================
  1. Set Kp, Ki, Kd to (0.05, 0, 0) first — pure proportional. Raise
     BASE_SPEED until it follows the line but wobbles on straights.
  2. Lower Kp slightly until the wobble turns into a gentle drift.
  3. Add Kd (try 0.4-0.8) to damp that drift into a straight line. Kd will
     usually need to be much bigger than Kp — it's acting on the much
     smaller CHANGE in error, not the error itself.
  4. Leave Ki at 0 unless the bot consistently rides to one side of the
     line on straights — then add a tiny value (0.0001-0.001) and watch
     for slow oscillation, which means it's too high.
  5. If it cuts corners too fast and loses the line: lower BASE_SPEED,
     raise Kd, or raise CORNER_SLOWDOWN. If it feels sluggish on
     straights: raise BASE_SPEED or lower CORNER_SLOWDOWN.
  6. If it spins or stutters on diamond/checkpoint markers specifically:
     raise COAST_GRACE_MS a bit (e.g. 250-300) so it coasts through the
     gap longer before starting a search turn. Don't raise it too far
     or it'll coast straight past a genuine track end too.
  7. Re-run calibration (LB) any time lighting or the track surface
     changes — stale min/max values are the #1 cause of "accurate
     yesterday, jittery today."
  ===========================================================================
*/
