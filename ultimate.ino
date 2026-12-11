/*
  LINE-MAZE SOLVER v2  -  white line on black, 8x analog QTR, TB6612FNG, Arduino Nano
  Speed-run rewrite of claude.ino. Pins, switches, calibration and LED use are unchanged.

  HOW TO RUN (as before)
    power on -> LED blinks 3 s -> sw1: calibrate -> LED on -> sw1: left-hand rule /
    sw2: right-hand rule -> dry run -> stops in the end box, LED on 4 s -> put the robot
    back on the start -> sw2: speed run (starts again 4 s after every finish).
    LED blinking fast = the line was lost and could not be found again: the robot has
    stopped. Put it back on the start and press sw2.

  EXPLORATION (dry run): the same algorithm as claude.ino - left/right-hand rule, rolling
  through junctions, pivot turns that stop on the middle sensors, path recording,
  simplify_path(). Added:
    - the length of every segment is estimated while exploring (no encoders: the
      commanded PWM goes through a simple motor model and is summed up over time)
    - a short line-up phase at the very start, for a robot put down a little skewed
    - a few extra readings before deciding "is there a line straight on?" (CONFIRM_READS)
    - every sensor wait has a timeout, so the robot can no longer spin forever

  SPEED RUN (new): one continuous control loop.
    - straight-through junctions are crossed at speed, steering frozen on the cross-bar
    - a look-ahead planner uses the stored segment lengths: full speed, then down to the
      entry speed of the next turn just in time; no acceleration at all on short legs
    - 90 degree turns are forward "swing" turns: inside wheel held back, outside wheel
      driving, ended by the sensors. The robot never stops and comes out already moving.
    - a stiff "capture" PD locks onto the new line, then the normal PD takes over
    - safety nets: hot-entry braking, turn / search / lost-line timeouts, a line that has
      drifted to the edge of the bar is not taken for a junction, a straight-through
      junction missed while lining up is caught up from the distance estimate, the end
      box has to stay white, a run that overshoots the end stops by itself

  NAMING: 'L' = towards sensors[0] / motor1,  'R' = towards sensors[7] / motor2.
  (That is how the code has always behaved; "left/right" below follow the path letters.)
*/

#include <SparkFun_TB6612.h>
#include <QTRSensors.h>

// =============================================================================
//  PINS  (unchanged)
// =============================================================================
#define AIN1 5
#define AIN2 4
#define PWMA 3
#define BIN1 6
#define BIN2 8
#define PWMB 9
#define STBY_PIN 1     // D1 is also the UART TX pin. Serial.begin() parks it HIGH and that
                       // is what keeps the driver awake -> never Serial.print() in this sketch.
#define LED  7
#define sw1 10
#define sw2 11

#define NUM_SENSORS 8

// =============================================================================
//  TUNING  -  every adjustable number lives in this block
//  All speeds are PWM values (0..255). "per loop" = one control loop, about 4.5 ms.
// =============================================================================

// ---- 1. Sensors ------------------------------------------------------------
int thr = 500;                    // calibrated reading BELOW this = white line (0 = white, 1000 = black)
#define SAMPLES_PER_SENSOR   4    // ADC samples averaged per sensor. Changing it changes the loop
                                  // time, so Kd, RAMP_STEP and DECEL_STEP would need retuning.

// ---- 2. Line-following PD --------------------------------------------------
float Kp = 0.05;                  // exploration, and speed run at/below GAIN_SPEED_LOW
float Ki = 0.00000;
float Kd = 0.5;
float KpHigh = 0.05;              // speed run at/above GAIN_SPEED_HIGH (blended in between).
float KdHigh = 0.5;               //   Start equal to Kp/Kd; raise KdHigh first if it weaves at top speed.
#define GAIN_SPEED_LOW     150
#define GAIN_SPEED_HIGH    235
#define KD_FILTER          1.0f   // 1.0 = raw derivative, 0.5 = light low-pass (try if motors chatter)
#define STEER_TRIM         0      // constant steering offset if the robot sits off-centre on straights

// ---- 3. Straight-line speeds -----------------------------------------------
int BaseSpeed = 235;              // exploration cruise speed
int MaxSpeed  = 255;              // absolute PWM limit for either motor
#define FAST_SPEED_MAX     235    // speed-run top speed on straights
#define RAMP_START         120    // PWM to start from after a standstill
#define RAMP_STEP           12    // acceleration: PWM added per loop
#define DECEL_STEP          16    // deceleration towards a turn: PWM removed per loop
#define FINISH_ENTRY_SPEED 255    // speed to arrive at the end box with (>= FAST_SPEED_MAX = no slowing)

// ---- 4. Speed-run 90 degree turns (left and right tuned separately) ----------
#define FAST_SWING_TURNS       1    // 1 = momentum swing turns, 0 = old stop-and-pivot turns (fallback)

#define TURN_ENTRY_SPEED_L   150    // planner slows to this before a left turn
#define TURN_DELAY_MS_L        0    // keep going straight this long after the junction is seen, then swing.
                                    //   Raise if the robot cuts the corner, lower / go to 0 if it runs wide.
#define TURN_OUTER_PWM_L     205    // outside wheel during the swing
#define TURN_INNER_PWM_L     -30    // inside wheel: about 0 = held, more negative = pulled backwards (tighter,
                                    //   towards a pivot), positive = still rolling forwards (wider arc)
#define TURN_EXIT_SPEED_L    160    // base speed while locking onto the new line

#define TURN_ENTRY_SPEED_R   150
#define TURN_DELAY_MS_R        0
#define TURN_OUTER_PWM_R     205
#define TURN_INNER_PWM_R     -30
#define TURN_EXIT_SPEED_R    160

#define SHORT_FINAL_MS       150    // End box right behind the last turn: there is no room to lock onto the
                                    //   line before the box, so that one turn is done the old stop-and-pivot
                                    //   way. "Right behind" = the dry run covered the last segment in less
                                    //   than about this many ms at BaseSpeed. 0 = always swing.

// ---- 5. Turn detection and line re-acquisition -------------------------------
#define TURN_TIMEOUT_MS      700    // swing turn gives up after this and starts a search
#define HOT_ENTRY_MARGIN      15    // arriving this much faster than the entry speed = "too hot":
#define HOT_BRAKE_PWM          0    //   both wheels get this PWM (0 = short brake) before the swing,
#define HOT_BRAKE_MAX_MS      60    //   for at most this long
#define CAPTURE_KP             1    // stiff PD used only while locking onto the line after a turn
#define CAPTURE_KD            15
#define CAPTURE_DONE_ERROR   600    // line within this of centre (1000 = one sensor pitch)...
#define CAPTURE_DONE_RATE    150    // ...and moving slower than this per loop...
#define CAPTURE_DONE_LOOPS     3    // ...for this many loops in a row = locked on, back to normal PD
#define CAPTURE_GUARD_MS      25    // ignore junctions for this long after a turn
#define CAPTURE_MAX_MS       250    // after this, "centred" alone is enough to leave capture
#define CROSS_MIN_MS          10    // straight-through junction: steering frozen at least this long
#define CROSS_MAX_MS         150    // ...and at most this long
#define LINE_LOST_MS         200    // line gone for longer than this in the speed run -> stop and search
#define LOST_SPEED           120    // base speed while steering back towards a line that left the sensor bar
#define NODE_MAX_ERROR      1300    // an outer sensor going white is a junction only if the line was within
                                    //   this of centre just before (1000 = one sensor pitch), or a junction is
                                    //   due about here. Otherwise it is the line itself drifting to the edge.
#define LINE_END_READS         2    // line gone for this many readings while it was still inside the bar
#define LINE_END_ERROR      2500    //   (within this of centre) = the line ENDED: that is the corner

// ---- 6. Look-ahead speed planner ---------------------------------------------
#define PLAN_MARGIN_MS        40    // be at turn speed this long before the junction is expected
#define PLAN_MARGIN_PCT       12    // plus this % of the distance since the last junction (estimate error)
#define MOTOR_TAU_MS          80    // how fast the robot's speed follows the PWM (time constant)
#define ODO_DEADBAND          20    // PWM below which the robot does not move
#define NODE_OFFSET_MS        70    // time, at BaseSpeed, from "outer sensor reaches a cross-bar" to "wheels
                                    //   are on the junction" = (sensor-to-axle distance + half a line width)
                                    //   / speed at BaseSpeed.  e.g. 90 mm / 1.3 m/s = 70 ms

// ---- 7. U-turn at dead ends ----------------------------------------------------
#define UTURN_ENTRY_SPEED    120    // only used if a 'B' ever survives into the final path
#define UTURN_SPIN_PWM       127    // each wheel, opposite directions, until the outer sensor reaches the line
#define UTURN_SLOW_PWM        70    // then this until the line is under the middle sensors
#define UTURN_BACK_MS          0    // 0 = turn where the robot comes to rest, exactly as claude.ino does.
                                    //   500 = first back up (straight, at most this long) until the end of the line
                                    //   is under the sensors again, then roll forward until the wheels stand about
                                    //   where the line ends, then turn. Slower, but use it if the robot overshoots
                                    //   dead ends so far that the turn cannot find the line again (it spins and
                                    //   then stops with the LED blinking).
#define UTURN_BACK_PWM        90    // PWM for backing up
#define UTURN_FWD_PCT         60    // forward again by this % of the NODE_OFFSET_MS distance (section 6)
#define UTURN_ALIGN_LOOPS     10    // stiff-PD loops straight after the U-turn (follow_segment3)
#define UTURN_TIMEOUT_MS    2500

// ---- 8. Exploration junction handling and pivot turns (same values as claude.ino) --
#define CREEP_SPEED          120    // PWM while rolling through a junction
#define SAMPLE_MS             20    // keep watching for side arms this long after detection
#define CREEP_MIN_MS          25    // always roll at least this long
#define CREEP_MAX_MS         100    // never roll longer than this (also lets the end box be seen)
#define CONFIRM_READS          3    // up to this many extra readings after the cross-bar has been passed, before
                                    //   deciding "is there a line straight ahead?" (0 = as in claude.ino)
#define PIVOT_FAST_PWM       127    // pivot turn, each wheel, until the outer sensor reaches the new line
                                    //   (claude.ino: left()/right() with 255 - the library halves the number)
#define PIVOT_SLOW_PWM        70    // then this until the line is under the middle sensors (claude.ino: 140)
#define TURN_ALIGN_LOOPS      12    // stiff-PD loops straight after a 90 degree pivot (turn_pid)
#define PIVOT_TIMEOUT_MS    1500

// ---- 9. Start, end box and recovery ------------------------------------------------
#define START_ALIGN_MS       300    // start of a run: up to this long at RAMP_START with the stiff capture PD and
                                    //   no junction detection, to pull a slightly skewed robot onto the line.
                                    //   A well placed robot passes through it in 3 readings. 0 = off.
#define FINISH_CREEP_PWM      80    // roll into the end box at this PWM...
#define FINISH_CREEP_MS      400    // ...for this long
#define BOX_CONFIRM_MS        80    // speed run: the box must stay white for this much of that roll. A line that
                                    //   a lost robot crosses sideways-on is gone again by then. 0 = no check.
#define FINISH_OVERRUN_MS    400    // speed run: if the end box has not appeared after twice the expected
                                    //   last segment plus this much (ms at BaseSpeed), stop and blink
#define SEARCH_PWM            90    // spin speed when searching for a lost line
#define SEARCH_MS            900    // one way for this long, then twice as long the other way
#define LED_SHOWS_BRAKING      1    // speed run: LED on while the planner is slowing for a turn

#define MAX_PATH             100
// =============================================================================

Motor motor1 = Motor(AIN1, AIN2, PWMA, 1, STBY_PIN);   // 'L' side (sensors[0] side)
Motor motor2 = Motor(BIN1, BIN2, PWMB, 1, STBY_PIN);   // 'R' side (sensors[7] side)
QTRSensors qtra;

uint16_t sensors[NUM_SENSORS];

int s1;
int s2;
char dir;
char ch = 'L';                    // 'L' = left-hand rule (sw1), 'R' = right-hand rule (sw2)

// shortest path
char path[MAX_PATH];
uint16_t segLen[MAX_PATH + 1];    // estimated distance the wheels travel from junction i-1 to the point
                                  // where junction i is detected (segLen[path_length] = into the end box)
int path_length = 0;

int lastError = 0;
float integral = 0;

// speed / distance estimate (no encoders: built from the commanded PWM)
float vEst = 0;                   // estimated forward speed, in PWM units above the dead band
unsigned long odoAcc = 0;         // distance since the last reset, in PWM*ms
unsigned long lastModelUs = 0;
float loopMs = 4.3;               // measured control-loop time

// speed-run planner state
unsigned int nodeOffset = 0;      // NODE_OFFSET_MS as a distance (segLen units)
unsigned long nodeRemain = 0;     // expected distance to the next junction of any kind (segLen units)
unsigned int nodeMargin = 0;
unsigned long planRemain = 0;     // expected distance to the next turn
unsigned int planMargin = 0;
int planEntry = 0;
bool planBraking = false;

// ---- prototypes ----
void calibration();
void maze();
void explore();
bool fastRun();
void finishSequence(unsigned int alreadyMs);
bool boxConfirmed();
void failStop();
void pid(int startSpeed);
void sampleArms(unsigned char *fl, unsigned char *fr);
void rollThroughJunction(int speed, unsigned int minMs, unsigned int maxMs,
                         unsigned char *fl, unsigned char *fr);
char select_turnL(char found_left, char found_straight, char found_right);
char select_turnR(char found_right, char found_straight, char found_left);
void turn(char d);
void turn_pid();
void follow_segment3();
void alignBurst(unsigned char loops, int kd);
void simplify_path();
void setMotors(int m1, int m2);
void steerDrive(int base, long corr);
void startAlign();
void stopMotors();
void spin(bool left, int pwm);
void modelReset();
void modelUpdate(int cmd);
float effSpeed(int pwm);
unsigned int odoTake();
bool waitLine(unsigned char a, unsigned char b, unsigned int timeoutMs);
bool pivotTurn(bool left, int fastPwm, int slowPwm, unsigned int timeoutMs);
bool uTurn();
unsigned char swingTurn(bool left, int entry, unsigned int delayMs, int outer, int inner);
bool searchLine(bool left);
void planRun(unsigned char k, bool fromStraight);
int planTarget();

#define WHITE(i) (sensors[i] < (uint16_t)thr)

// swingTurn() results
#define TURN_FAIL  0
#define TURN_OK    1
#define TURN_FLOOD 2

// =============================================================================
//  SETUP  (unchanged)
// =============================================================================
void setup() {
  Serial.begin(9600);             // keep: see the note at STBY_PIN
  pinMode(LED, OUTPUT);

  qtra.setTypeAnalog();
  qtra.setSensorPins((const uint8_t[]){A7, A6, A5, A4, A3, A2, A1, A0}, NUM_SENSORS);
  qtra.setSamplesPerSensor(SAMPLES_PER_SENSOR);
  pinMode(sw1, INPUT);
  pinMode(sw2, INPUT);
  // Blink for 3 sec, place bot on the line
  for (int i = 0; i < 6; i++) {
    digitalWrite(LED, !digitalRead(LED));
    delay(500);
  }

  s1 = digitalRead(sw1);
  while (s1 == HIGH)
  {
    s1 = digitalRead(sw1);        // press sw1 to start calibration
  }
  calibration();

  digitalWrite(LED, HIGH);

  // Priority: sw1 = left-hand rule, sw2 = right-hand rule
  s1 = digitalRead(sw1);
  s2 = digitalRead(sw2);

  while (s1 == HIGH && s2 == HIGH)
  {
    s1 = digitalRead(sw1);
    s2 = digitalRead(sw2);
    if (s2 == LOW) {
      ch = 'R';
    }
  }

  digitalWrite(LED, LOW);
  delay(100);
}

void loop() {
  maze();
}

void calibration() {
  for (int i = 0; i <= 200; i++) {
    if (i < 50 || i >= 150) {
      left(motor1, motor2, 150);
    } else {
      right(motor1, motor2, 150);
    }
    qtra.calibrate();
    delay(10);
  }
  brake(motor1, motor2);
}

// =============================================================================
//  MOTORS + SPEED/DISTANCE ESTIMATE
// =============================================================================

// Every motor command goes through here so the speed estimate stays in step.
void setMotors(int m1, int m2) {
  m1 = constrain(m1, -MaxSpeed, MaxSpeed);
  m2 = constrain(m2, -MaxSpeed, MaxSpeed);
  motor1.drive(m1);
  motor2.drive(m2);
  modelUpdate((m1 + m2) / 2);
}

// base speed +/- steering. When one wheel hits the PWM limit the excess is taken
// off the other wheel, so the steering difference is kept (otherwise steering
// goes soft near top speed). Used by the speed run.
void steerDrive(int base, long corr) {
  corr = constrain(corr, -510, 510);
  int m1 = base - (int)corr;
  int m2 = base + (int)corr;
  if (m2 > MaxSpeed)      { m1 -= (m2 - MaxSpeed); m2 = MaxSpeed; }
  else if (m1 > MaxSpeed) { m2 -= (m1 - MaxSpeed); m1 = MaxSpeed; }
  if (m1 < 0) m1 = 0;
  if (m2 < 0) m2 = 0;
  setMotors(m1, m2);
}

void stopMotors() {
  brake(motor1, motor2);
  modelUpdate(0);
}

// Rotate on the spot: left = towards sensors[0].
void spin(bool left, int pwm) {
  if (left) setMotors(-pwm, pwm);
  else      setMotors(pwm, -pwm);
}

float effSpeed(int pwm) {
  return pwm > ODO_DEADBAND ? (float)(pwm - ODO_DEADBAND) : 0.0f;
}

void modelReset() {
  vEst = 0;
  odoAcc = 0;
  lastModelUs = micros();
}

// First-order model of the robot: its speed follows the commanded PWM with a
// time constant of MOTOR_TAU_MS. Integrating that speed gives a distance figure
// that is comparable between the dry run and the speed run.
void modelUpdate(int cmd) {
  unsigned long now = micros();
  unsigned long dtUs = now - lastModelUs;
  lastModelUs = now;
  if (dtUs > 50000UL) dtUs = 50000UL;
  float dt = dtUs * 0.001f;                              // ms
  if (dt > 2.0f && dt < 12.0f) loopMs += (dt - loopMs) * 0.1f;
  float a = dt * (1.0f / MOTOR_TAU_MS);
  if (a > 1.0f) a = 1.0f;
  vEst += (effSpeed(cmd) - vEst) * a;
  odoAcc += (unsigned long)(vEst * dt + 0.5f);
}

// Distance driven since the last reset (PWM*ms / 16, fits 16 bits), then restart.
unsigned int odoTake() {
  unsigned long d = odoAcc >> 4;
  odoAcc = 0;
  return d > 65535UL ? 65535U : (unsigned int)d;
}

// =============================================================================
//  MAZE:  exploration -> wait for sw2 -> speed run (repeats)
// =============================================================================
void maze() {
  explore();
  finishSequence(0);

  // switch 2 to start the speed run
  s2 = digitalRead(sw2);
  while (s2 == HIGH)
  {
    s2 = digitalRead(sw2);
  }
  delay(800);

  while (1)
  {
    if (fastRun()) finishSequence(BOX_CONFIRM_MS);   // reached the end box (already rolling into it)
    else           failStop();                       // lost: blink until sw2, then run again from the start
  }
}

// Roll a little further into the end box, stop, LED on for 4 s.
// alreadyMs: how much of the roll boxConfirmed() has done already.
void finishSequence(unsigned int alreadyMs) {
  stopMotors();
  setMotors(FINISH_CREEP_PWM, FINISH_CREEP_PWM);
  if (FINISH_CREEP_MS > alreadyMs) delay(FINISH_CREEP_MS - alreadyMs);
  stopMotors();
  digitalWrite(LED, HIGH);
  delay(4000);
  digitalWrite(LED, LOW);
}

// Speed run: sensors 1..6 all white looks like the end box, but so does a line that a
// robot which has lost its way crosses sideways-on. The box stays white much longer.
// So start the slow roll into the box at once (the stopping place does not change)
// and keep looking: false = the white went away again, it was not the box.
bool boxConfirmed() {
  stopMotors();
  setMotors(FINISH_CREEP_PWM, FINISH_CREEP_PWM);
  unsigned long t0 = millis();
  while (millis() - t0 < BOX_CONFIRM_MS) {
    lastError = 3500 - (int)qtra.readLineWhite(sensors);
    modelUpdate(FINISH_CREEP_PWM);
    if (!(WHITE(1) && WHITE(2) && WHITE(3) && WHITE(4) && WHITE(5) && WHITE(6))) return false;
  }
  return true;
}

// Controlled stop when the line cannot be found again: motors braked, LED blinking fast.
// Put the robot back and press sw2 to continue.
void failStop() {
  stopMotors();
  s2 = digitalRead(sw2);
  while (s2 == HIGH)
  {
    digitalWrite(LED, !digitalRead(LED));
    delay(60);
    s2 = digitalRead(sw2);
  }
  digitalWrite(LED, LOW);
  delay(800);
}

// The robot was put down by hand and may sit a little skewed. With the line near
// the edge of the sensor bar an outer sensor is white, and that would be taken for
// a junction. So both runs begin here: slow, stiff PD, no junction detection, until
// the line is centred and steady (or START_ALIGN_MS is up).
void startAlign() {
  unsigned long t0 = millis();
  unsigned char stable = 0;
  lastError = 3500 - (int)qtra.readLineWhite(sensors);
  while (millis() - t0 < START_ALIGN_MS) {
    int error = 3500 - (int)qtra.readLineWhite(sensors);
    int derivative = error - lastError;
    lastError = error;
    if (abs(error) <= CAPTURE_DONE_ERROR && abs(derivative) <= CAPTURE_DONE_RATE) {
      if (++stable >= CAPTURE_DONE_LOOPS) break;
    } else {
      stable = 0;
    }
    steerDrive(RAMP_START, (long)CAPTURE_KP * error + (long)CAPTURE_KD * derivative);
  }
}

// =============================================================================
//  EXPLORATION (dry run)
// =============================================================================
void explore() {
  int startSpeed = RAMP_START;
  bool rolledThrough = false;       // previous junction was passed straight, without stopping
  modelReset();
  nodeOffset = (unsigned int)(effSpeed(BaseSpeed) * NODE_OFFSET_MS / 16);
  startAlign();

  while (1) {
    pid(startSpeed);
    unsigned int seg = odoTake();   // length estimate of the segment just driven
    // After a straight pass the count started when the sensors reached the previous
    // junction, i.e. with the wheels still nodeOffset short of it. After a pivot it
    // started on the junction. Store both the same way: from the junction itself.
    if (rolledThrough) seg = (seg > nodeOffset) ? seg - nodeOffset : 0;

    // Finding dir of path
    unsigned char found_left = 0;
    unsigned char found_straight = 0;
    unsigned char found_right = 0;

    digitalWrite(LED, LOW);
    // Keep rolling through the intersection (no brake / stop-start). This also
    // helps in case we entered the intersection at an angle.
    rollThroughJunction(CREEP_SPEED, CREEP_MIN_MS, CREEP_MAX_MS, &found_left, &found_right);

    // sensors[] is fresh from the last read inside the roll
    if (WHITE(1) || WHITE(2) || WHITE(3) || WHITE(4) || WHITE(5) || WHITE(6))
    {
      found_straight = 1;
    }

    // Check for the ending spot.
    if (WHITE(1) && WHITE(2) && WHITE(3) && WHITE(4) && WHITE(5) && WHITE(6))
    {
      segLen[path_length] = seg;    // last segment, into the end box
      break;
    }

    if (ch == 'L') dir = select_turnL(found_left, found_straight, found_right);
    else           dir = select_turnR(found_right, found_straight, found_left);

    if (dir != 'S') {
      turn(dir);                    // only stops when it actually has to pivot
      startSpeed = RAMP_START;
      rolledThrough = false;
    } else {
      startSpeed = CREEP_SPEED;     // straight: keep momentum, pid() ramps up from here
      rolledThrough = true;
    }

    if (path_length < MAX_PATH) {
      path[path_length] = dir;
      segLen[path_length] = seg;
      path_length++;
      simplify_path();
    }
  }
}

// Follows the line until an intersection / dead end is seen.
// startSpeed: PWM to start from; ramps up to BaseSpeed by RAMP_STEP per loop.
void pid(int startSpeed) {
  int base = min(startSpeed, BaseSpeed);

  // Seed the D-term and clear the I-term so the first loop doesn't get a
  // derivative kick from a stale lastError.
  integral = 0;
  lastError = 3500 - (int)qtra.readLineWhite(sensors);

  while (1) {
    // White line on black background
    int position = qtra.readLineWhite(sensors);

    int error = 3500 - position;

    integral += error;
    integral = constrain(integral, -5000, 5000);   // prevents integral windup

    int derivative = error - lastError;
    lastError = error;

    int correction = Kp * error + Ki * integral + Kd * derivative;

    if (base < BaseSpeed) {
      base += RAMP_STEP;
      if (base > BaseSpeed) base = BaseSpeed;
    }

    int m1 = base - correction;
    int m2 = base + correction;

    m1 = constrain(m1, 0, MaxSpeed);
    m2 = constrain(m2, 0, MaxSpeed);

    setMotors(m1, m2);

    if (WHITE(0) || WHITE(7))   // sees white
    {
      return ;
      // Found an intersection.
    }
    else if (!WHITE(1) && !WHITE(2) && !WHITE(3) && !WHITE(4) && !WHITE(5) && !WHITE(6))
    {
      // There is no line visible ahead, and we didn't see any
      // intersection. Must be a dead end.
      return ;
    }
  }
}

// Look at the current sensors[] for side arms (same logic as before).
void sampleArms(unsigned char *fl, unsigned char *fr) {
  if (WHITE(0))
  {
    *fl = 1;
    if (WHITE(6))
    {
      *fr = 1;
    }
  }
  if (WHITE(7))
  {
    *fr = 1;
    if (WHITE(1))
    {
      *fl = 1;
    }
  }
}

// Roll through a junction WITHOUT stopping (exploration).
//  - Arms are sampled for the first SAMPLE_MS (starting with the reading that
//    triggered pid()).
//  - Rolls for at least minMs, then keeps going only while the cross-bar is still
//    under an outer sensor, capped at maxMs. At the end box the outer sensors
//    never clear, so the cap ends the roll with sensors[1..6] still white.
//  - Then up to CONFIRM_READS more readings (see below).
//  - On return, sensors[] holds a fresh reading for the straight / end-box check.
void rollThroughJunction(int speed, unsigned int minMs, unsigned int maxMs,
                         unsigned char *fl, unsigned char *fr) {
  unsigned long t0 = millis();
  setMotors(speed, speed);
  if (fl && fr) sampleArms(fl, fr);   // reading that triggered pid()
  while (1) {
    qtra.readLineWhite(sensors);
    modelUpdate(speed);
    unsigned long dt = millis() - t0;
    if (fl && fr && dt < SAMPLE_MS) sampleArms(fl, fr);
    if (dt >= maxMs) break;
    if (dt >= minMs && !WHITE(0) && !WHITE(7)) break;
  }
  // At an L or T corner the outer sensor leaves the side arm at the same moment the
  // inner sensors leave the end of the old line. If the robot is not perfectly
  // square, the inner ones can be a few mm late and the corner would be recorded
  // as "straight on". So while a middle sensor still sees white, look a few more
  // times: a line that really goes on is still there afterwards, the end of the old
  // line is not. (At a dead end nothing is white, so this costs no extra distance.)
  for (unsigned char i = 0; i < CONFIRM_READS; i++) {
    if (!(WHITE(1) || WHITE(2) || WHITE(3) || WHITE(4) || WHITE(5) || WHITE(6))) break;
    qtra.readLineWhite(sensors);
    modelUpdate(speed);
  }
}

char select_turnL(char found_left, char found_straight, char found_right)
{
  // Left-hand-on-the-wall strategy: always prefer the left turn
  if (found_left)
    return 'L';
  else if (found_straight)
    return 'S';
  else if (found_right)
    return 'R';
  else
    return 'B';
}

char select_turnR(char found_right, char found_straight, char found_left)
{
  // Right-hand-on-the-wall strategy: always prefer the right turn
  if (found_right)
    return 'R';
  else if (found_straight)
    return 'S';
  else if (found_left)
    return 'L';
  else
    return 'B';
}

// Exploration turn, as in claude.ino. L/R: pivot until the new line is under the
// middle of the sensor bar, brake, then a short stiff PD burst to line up; pid()
// carries on from there without another stop. B: the same, right round to the right.
void turn(char d) {
  bool ok;
  switch (d) {
    case 'L':
    case 'R':
      stopMotors();
      ok = pivotTurn(d == 'L', PIVOT_FAST_PWM, PIVOT_SLOW_PWM, PIVOT_TIMEOUT_MS);
      if (!ok && !searchLine(d == 'L')) failStop();
      stopMotors();
      odoAcc = 0;                 // the next segment is measured from here
      turn_pid();                 // short alignment - we're already near centre
      break;

    case 'B':
      stopMotors();
      ok = uTurn();
      if (!ok && !searchLine(false)) failStop();
      stopMotors();
      odoAcc = 0;
      follow_segment3();
      break;
  }
}

// Short, stiff PD burst right after a pivot: pulls the robot onto the new line.
void alignBurst(unsigned char loops, int kd) {
  for (unsigned char j = 0; j < loops; j++) {
    int error = 3500 - (int)qtra.readLineWhite(sensors);
    long c = (long)error + (long)kd * (error - lastError);   // Kp = 1
    lastError = error;
    c = constrain(c, -510, 510);
    int m1 = BaseSpeed - (int)c;
    int m2 = BaseSpeed + (int)c;
    setMotors(constrain(m1, 0, MaxSpeed), constrain(m2, 0, MaxSpeed));
    delay(1);
  }
}

void turn_pid()        { alignBurst(TURN_ALIGN_LOOPS, 15); }    // after a 90 degree pivot
void follow_segment3() { alignBurst(UTURN_ALIGN_LOOPS, 10); }   // after a U-turn

void simplify_path()
{
  // Path simplification. The strategy is that whenever we encounter a
  // sequence xBx, we can simplify it by cutting out the dead end.
  // (segLen[] needs no fixing up: the entry that survives is the segment that
  //  leads into the junction, and that is the same before and after.)

  if (path_length < 3 || path[path_length - 2] != 'B')      // simplify the path only if the second-to-last turn was a 'B'
    return;
  int total_angle = 0;
  int m;
  // Get the angle as a number between 0 and 360 degrees.
  for (m = 1; m <= 3; m++)
  {
    switch (path[path_length - m])
    {
      case 'R':
        total_angle += 90;
        break;
      case 'L':
        total_angle += 270;
        break;
      case 'B':
        total_angle += 180;
        break;
    }
  }
  // Replace all of those turns with a single one.
  total_angle = total_angle % 360;
  switch (total_angle)
  {
    case 0:
      path[path_length - 3] = 'S';
      break;
    case 90:
      path[path_length - 3] = 'R';
      break;
    case 180:
      path[path_length - 3] = 'B';
      break;
    case 270:
      path[path_length - 3] = 'L';
      break;
  }
  path_length -= 2;
}

// =============================================================================
//  TURN PRIMITIVES  (all sensor-terminated, all with a timeout)
// =============================================================================

// Keep reading until sensors[a] or sensors[b] sees the line. false = timed out.
bool waitLine(unsigned char a, unsigned char b, unsigned int timeoutMs) {
  unsigned long t0 = millis();
  while (1) {
    lastError = 3500 - (int)qtra.readLineWhite(sensors);
    modelUpdate(0);
    if (WHITE(a) || WHITE(b)) return true;
    if (millis() - t0 > timeoutMs) return false;
  }
}

// Turn on the spot, the way claude.ino does it: fast until the outer sensor on the
// turn side reaches the new line, then slow until a middle sensor sees it, so the
// robot ends up close to centred. Used for exploration turns and as the fallback
// speed-run turn.
bool pivotTurn(bool left, int fastPwm, int slowPwm, unsigned int timeoutMs) {
  unsigned char so = left ? 0 : 7;
  spin(left, fastPwm);
  if (!waitLine(so, so, timeoutMs)) return false;
  spin(left, slowPwm);
  return waitLine(3, 4, timeoutMs);
}

// U-turn at a dead end (round to the right, as in claude.ino).
// The robot runs over the end of the line at speed and comes to rest a few cm beyond
// it. If that is further than the sensor bar can reach back, turning on the spot
// never finds the line again. For such a robot set UTURN_BACK_MS, and it will first
//   1. back up, straight, until the end of the line is under the sensors again
//   2. go forward again, slowly: once the end of the line has passed under the
//      sensors, a set distance more, so that the wheels stand about where the line ends
// and then turn on the spot as usual. Each step has a time limit.
bool uTurn() {
  unsigned int backMs = UTURN_BACK_MS;
  if (backMs > 0) {
    unsigned long t0 = millis();
    bool found = false;
    setMotors(-UTURN_BACK_PWM, -UTURN_BACK_PWM);
    while (!found && millis() - t0 < backMs) {
      qtra.readLineWhite(sensors);
      modelUpdate(0);
      found = WHITE(1) || WHITE(2) || WHITE(3) || WHITE(4) || WHITE(5) || WHITE(6);
    }
    if (found) {
      const unsigned long want = (unsigned long)nodeOffset * UTURN_FWD_PCT / 100;
      bool past = false;                 // end of the line has gone under the sensors again
      t0 = millis();
      setMotors(CREEP_SPEED, CREEP_SPEED);
      while (millis() - t0 < backMs) {
        qtra.readLineWhite(sensors);
        modelUpdate(CREEP_SPEED);
        if (!past) {
          if (!(WHITE(1) || WHITE(2) || WHITE(3) || WHITE(4) || WHITE(5) || WHITE(6))) { past = true; odoAcc = 0; }
        } else if ((odoAcc >> 4) >= want) {
          break;
        }
      }
    }
    stopMotors();
  }
  return pivotTurn(false, UTURN_SPIN_PWM, UTURN_SLOW_PWM, UTURN_TIMEOUT_MS);
}

// Forward differential ("swing") turn towards sensors[0] (left) or sensors[7].
//
//   1. if the robot arrived faster than planned: brake both wheels briefly
//   2. optional straight delay (delayMs)
//   3. swing: inside wheel = inner PWM, outside wheel = outer PWM
//
// From the first moment it watches the outer sensor on the turn side:
//   stage 0  not on the cross-bar yet
//   stage 1  on the cross-bar. When it goes black with its neighbour still white,
//            the new line has slid inside the bar -> done (tight turn).
//            Black with the neighbour black too = the bar is behind us -> stage 2.
//   stage 2  past the cross-bar, swinging back towards the new line
//   stage 3  on the new line again; done when it goes black with the line inside.
// Either way it returns TURN_OK at the moment the line is just inside the sensor
// bar, and the caller's capture PD takes over.
// TURN_FLOOD = every sensor white after the cross-bar: that is not a line, it is
// the end box sitting right behind the corner. TURN_FAIL = timed out.
unsigned char swingTurn(bool left, int entry, unsigned int delayMs, int outer, int inner) {
  unsigned char so = left ? 0 : 7;      // outer sensor on the inside of the turn
  unsigned char sa = left ? 1 : 6;      // its two neighbours
  unsigned char sb = left ? 2 : 5;
  unsigned char stage = WHITE(so) ? 1 : 0;
  unsigned char inside = 0, flood = 0;
  unsigned char phase = 0;              // 0 = brake if too fast, 1 = straight delay, 2 = swing
  float hot = effSpeed(entry) + HOT_ENTRY_MARGIN;
  unsigned long t0 = millis();
  unsigned long tPhase = t0;

  while (1) {
    unsigned long now = millis();
    if (phase == 0 && !(vEst > hot && now - t0 < HOT_BRAKE_MAX_MS)) { phase = 1; tPhase = now; }
    if (phase == 1 && now - tPhase >= delayMs)                      { phase = 2; tPhase = now; }

    if (phase == 0)      setMotors(HOT_BRAKE_PWM, HOT_BRAKE_PWM);
    else if (phase == 1) setMotors(entry, entry);
    else if (left)       setMotors(inner, outer);
    else                 setMotors(outer, inner);

    lastError = 3500 - (int)qtra.readLineWhite(sensors);
    bool w = WHITE(so);

    switch (stage) {
      case 0:
        if (w) stage = 1;
        break;
      case 1:
        if (w) inside = 0;
        else if (WHITE(sa)) { if (phase == 2 && ++inside >= 2) return TURN_OK; }
        else stage = 2;
        break;
      case 2:
        if (w) stage = 3;
        break;
      default:
        if (!w && phase == 2 && (WHITE(sa) || WHITE(sb))) return TURN_OK;
        break;
    }
    if (stage >= 2) {
      bool all = WHITE(0) && WHITE(1) && WHITE(2) && WHITE(3) && WHITE(4) && WHITE(5) && WHITE(6) && WHITE(7);
      flood = all ? flood + 1 : 0;
      if (flood >= 3) return TURN_FLOOD;
    }
    if (phase == 2 && now - tPhase > TURN_TIMEOUT_MS) return TURN_FAIL;
  }
}

// Last resort: stop, spin towards the side given until the line is under the
// middle of the bar, then try the other way for twice as long. false = not found.
bool searchLine(bool left) {
  stopMotors();
  for (unsigned char pass = 0; pass < 2; pass++) {
    bool dirLeft = (pass == 0) ? left : !left;
    unsigned long limit = (pass == 0) ? (unsigned long)SEARCH_MS : 2UL * SEARCH_MS;
    unsigned long t0 = millis();
    spin(dirLeft, SEARCH_PWM);
    while (millis() - t0 < limit) {
      lastError = 3500 - (int)qtra.readLineWhite(sensors);
      modelUpdate(0);
      if (WHITE(2) || WHITE(3) || WHITE(4) || WHITE(5)) return true;
    }
  }
  stopMotors();
  return false;
}

// =============================================================================
//  SPEED RUN
// =============================================================================

// Look ahead from path index k: add up the segments to the next junction where
// the robot has to turn (straight-through junctions are just part of the run),
// and pick the speed it must have when it gets there.
// fromStraight: the distance count was just restarted at the DETECTION of a
// junction that is being crossed straight (wheels still nodeOffset short of it).
void planRun(unsigned char k, bool fromStraight) {
  unsigned long sum = (fromStraight ? nodeOffset : 0) + segLen[k];
  unsigned char m = k;
  nodeRemain = sum;                 // the very next junction (or the end box)
  unsigned long nm = (unsigned long)(effSpeed(BaseSpeed) * PLAN_MARGIN_MS) / 16
                     + sum * PLAN_MARGIN_PCT / 100;
  nodeMargin = nm > 65535UL ? 65535U : (unsigned int)nm;
  while (m < path_length && path[m] == 'S') {
    m++;
    sum += (unsigned long)nodeOffset + segLen[m];   // across that junction and on to the next one
  }
  if (m >= path_length)    planEntry = FINISH_ENTRY_SPEED;
  else if (path[m] == 'L') planEntry = TURN_ENTRY_SPEED_L;
  else if (path[m] == 'R') planEntry = TURN_ENTRY_SPEED_R;
  else                     planEntry = UTURN_ENTRY_SPEED;
  planRemain = sum;
  unsigned long mg = (unsigned long)(effSpeed(planEntry) * PLAN_MARGIN_MS) / 16
                     + sum * PLAN_MARGIN_PCT / 100;
  planMargin = mg > 65535UL ? 65535U : (unsigned int)mg;
  planBraking = false;
}

// Speed the robot should be aiming for right now: flat out until the distance
// left to the turn is no more than what it needs to slow down (plus a margin),
// then the turn's entry speed. Once braking has started it stays latched.
int planTarget() {
  if (planEntry >= FAST_SPEED_MAX) return FAST_SPEED_MAX;
  if (!planBraking) {
    long left = (long)planRemain - (long)(odoAcc >> 4);
    float vE = effSpeed(planEntry);
    float dv = vEst - vE;
    float need = 0;
    if (dv > 0) {
      // distance covered while the command ramps down by DECEL_STEP per loop,
      // plus the lag of the robot behind that command
      need = dv * ((vEst + vE) * loopMs * (0.5f / DECEL_STEP) + MOTOR_TAU_MS) * (1.0f / 16);
    }
    if (left <= (long)need + (long)planMargin) planBraking = true;
  }
  return planBraking ? planEntry : FAST_SPEED_MAX;
}

#define MODE_CRUISE  0    // normal PD line following
#define MODE_CROSS   1    // on the cross-bar of a straight-through junction: steering frozen
#define MODE_CAPTURE 2    // just out of a turn: stiff PD until the line is centred

// Drives the stored shortest path once. true = end box reached, false = lost.
bool fastRun() {
  unsigned char k = 0;                 // next path instruction
  unsigned char mode = MODE_CRUISE;
  unsigned char afterCross = MODE_CRUISE;   // mode to go back to once the cross-bar is behind us
  unsigned char stable = 0, barRun = 0, boxRun = 0, goneRun = 0;
  bool lost = false;
  bool odoGood = true;                 // distance count since the last junction can be trusted
  unsigned long lockOdo = 0;           // distance count at the moment capture last ended
  int lineErr = 0;
  int base = RAMP_START;
  int gainBase = -1;
  float kp = Kp, kd = Kd;
  float dFilt = 0;
  unsigned long modeT0 = 0, lostT0 = 0;
  const unsigned int shortFinal = (unsigned int)(effSpeed(BaseSpeed) * SHORT_FINAL_MS / 16);
  const unsigned long overrun = (unsigned long)(effSpeed(BaseSpeed) * FINISH_OVERRUN_MS / 16);

  modelReset();
  integral = 0;
  startAlign();                        // leaves lastError fresh
  planRun(0, false);

  while (1) {
    int position = qtra.readLineWhite(sensors);
    int error = 3500 - position;
    int prevErr = lastError;
    int derivative = error - prevErr;
    lastError = error;
    unsigned long now = millis();

    bool w0 = WHITE(0), w7 = WHITE(7);
    bool inner = WHITE(1) || WHITE(2) || WHITE(3) || WHITE(4) || WHITE(5) || WHITE(6);

    // ---- 1. junction detection ------------------------------------------------
    bool node = false;
    if (k >= path_length) {
      // Every instruction is used up, so the only thing left is the end box, and that
      // is the one place where all the middle sensors see white at once. A single
      // outer sensor touching the line must not end the run early. (The cross-bar of
      // the last straight-through junction looks the same, so not while still on it.)
      bool box = (mode != MODE_CROSS) &&
                 WHITE(1) && WHITE(2) && WHITE(3) && WHITE(4) && WHITE(5) && WHITE(6);
      boxRun = box ? boxRun + 1 : 0;
      node = (boxRun >= 2);
      // Run-away guard: the box should have been here long ago, so the robot is not
      // where the path says it is. Stop (LED blinking) instead of wandering about.
      if (!node && (odoAcc >> 4) > 2 * planRemain + overrun) {
        return false;
      }
    } else if (mode == MODE_CRUISE) {
      // A side arm turns an outer sensor white while the line itself is still near the
      // middle of the bar. If the line was already far off-centre one reading ago, it is
      // much more likely the line itself that has drifted out to the edge (a bump, a
      // wobble at speed): steer back, do not turn. Close to where the dry run says the
      // next junction is, an outer sensor is always believed.
      if (w0 || w7) {
        node = abs(prevErr) <= NODE_MAX_ERROR || (odoAcc >> 4) + nodeMargin >= nodeRemain;
        if (!node) {
          // drifted: get back onto the line with the stiff capture controller, slowly
          mode = MODE_CAPTURE; modeT0 = now; stable = 0; barRun = 0;
          if (base > LOST_SPEED) base = LOST_SPEED;
          odoGood = false;
        }
      }
    } else if (mode == MODE_CAPTURE) {
      // Still lining up, so an outer sensor may simply be on the new line itself
      // (crossing it at an angle lights up to 4 sensors). Only a solid block of 5
      // from an outer sensor counts as a junction here.
      bool bar = (w0 && WHITE(1) && WHITE(2) && WHITE(3) && WHITE(4)) ||
                 (w7 && WHITE(6) && WHITE(5) && WHITE(4) && WHITE(3));
      barRun = bar ? barRun + 1 : 0;
      node = (barRun >= 2) && (now - modeT0 >= CAPTURE_GUARD_MS);
    }

    // ---- 2. line completely gone ------------------------------------------------
    bool lineEnd = false;
    bool coast = false;
    if (w0 || w7 || inner) {
      lineErr = error;                                 // where the line was when last seen
      goneRun = 0;
    } else if (goneRun < 255) {
      goneRun++;
    }
    if (!node && mode != MODE_CROSS && !w0 && !w7 && !inner) {
      char nx = (k < path_length) ? path[k] : 0;
      // The line did not slide off the side of the bar, it stopped underneath it, a
      // turn is due next and at least half the distance to it has been covered: this
      // is that corner. (The robot came in skewed and the outer sensor never touched
      // the side arm.)
      bool ended = (nx == 'L' || nx == 'R') && abs(lineErr) <= LINE_END_ERROR &&
                   (odoAcc >> 3) >= nodeRemain;
      if (nx == 'B') {
        node = true;                                   // expected dead end
      } else if (ended && goneRun >= LINE_END_READS) {
        node = true;                                   // confirmed: turn here
        lineEnd = true;
      } else if (ended) {
        coast = true;                                  // one more reading to be sure; straight on meanwhile
      } else if (!lost) {
        lost = true;
        lostT0 = now;
        // It went off one side. Steer hard towards that side with the stiff capture
        // controller (readLineWhite keeps reporting the side it was last seen on).
        mode = MODE_CAPTURE; modeT0 = now; stable = 0; barRun = 0;
        if (base > LOST_SPEED) base = LOST_SPEED;
        odoGood = false;
      } else if (now - lostT0 > LINE_LOST_MS) {
        if (!searchLine(lastError > 0)) return false;
        lost = false;
        mode = MODE_CAPTURE; modeT0 = millis(); stable = 0; barRun = 0;
        if (base > LOST_SPEED) base = LOST_SPEED;
        planBraking = true;                            // distance count is no longer trustworthy
        continue;
      }
    } else {
      lost = false;
    }

    // ---- 3. act on a junction ---------------------------------------------------
    if (node) {
      // A straight-through junction can slip past unseen while the robot is still lining
      // up after a turn (its side arm hides behind the line). If this junction turns up
      // far beyond where the next 'S' was due, nearer to where the one after it should
      // be, and that 'S' was due while the robot was still capturing, the path is one
      // step behind: catch up.
      if (odoGood) {
        unsigned long d = odoAcc >> 4;
        unsigned long due = nodeRemain;
        unsigned long capEnd = (mode == MODE_CAPTURE) ? d : lockOdo;   // capture lasted up to here
        while (k < path_length && path[k] == 'S') {
          unsigned long gap = (unsigned long)nodeOffset + segLen[k + 1];
          if (due > capEnd + nodeMargin) break;        // it was due after capture: it would have been seen
          if (d <= due + gap / 2 || d <= due + 2UL * nodeMargin) break;
          k++;                                         // that 'S' is already behind us
          due += gap;
        }
      }
      if (k >= path_length) {
        if (boxConfirmed()) return true;               // that was the end box
        // Not the box. Carry on: find the line again, slowly.
        boxRun = 0;
        mode = MODE_CAPTURE; modeT0 = millis(); stable = 0; barRun = 0; lost = false;
        base = LOST_SPEED;
        odoGood = false;
        continue;
      }
      char ins = path[k++];
      odoAcc = 0;                                      // re-sync the distance estimate here
      odoGood = true;
      lockOdo = 0;

      if (ins == 'S') {
        planRun(k, true);
        afterCross = mode;                             // (still capturing? carry on with that afterwards)
        mode = MODE_CROSS; modeT0 = now;
      } else {
        bool left = (ins == 'L');
        bool ok;
        int exitSpeed;
        if (LED_SHOWS_BRAKING) digitalWrite(LED, LOW);

        if (ins == 'B') {
          stopMotors();
          left = false;
          ok = uTurn();
          odoAcc = 0;
          exitSpeed = RAMP_START;
        } else {
          // Last turn with the end box right behind it -> stop-and-pivot (see SHORT_FINAL_MS)
          bool swing = FAST_SWING_TURNS && !(k >= path_length && segLen[path_length] < shortFinal);
          if (swing) {
            unsigned char res;
            if (left) res = swingTurn(true,  TURN_ENTRY_SPEED_L, lineEnd ? 0 : TURN_DELAY_MS_L, TURN_OUTER_PWM_L, TURN_INNER_PWM_L);
            else      res = swingTurn(false, TURN_ENTRY_SPEED_R, lineEnd ? 0 : TURN_DELAY_MS_R, TURN_OUTER_PWM_R, TURN_INNER_PWM_R);
            if (res == TURN_FLOOD && k >= path_length && boxConfirmed()) return true;   // ran into the end box in mid-turn
            ok = (res != TURN_FAIL);
            odoAcc >>= 1;                              // about half of the arc is progress along the new line
          } else {
            // old-style turn: roll over the cross-bar, stop, pivot
            rollThroughJunction(left ? TURN_ENTRY_SPEED_L : TURN_ENTRY_SPEED_R, CREEP_MIN_MS, CREEP_MAX_MS, NULL, NULL);
            stopMotors();
            delay(5);
            ok = pivotTurn(left, PIVOT_FAST_PWM, PIVOT_SLOW_PWM, PIVOT_TIMEOUT_MS);
            odoAcc = 0;
          }
          exitSpeed = left ? TURN_EXIT_SPEED_L : TURN_EXIT_SPEED_R;
        }
        if (!ok) {
          if (!searchLine(left)) return false;
          odoGood = false;
        }

        planRun(k, false);
        mode = MODE_CAPTURE; modeT0 = millis(); stable = 0; barRun = 0; lost = false;
        base = exitSpeed;
        integral = 0;
        continue;                                      // lastError was kept fresh by the turn
      }
    }

    // ---- 4. speed plan ----------------------------------------------------------
    // (not while capturing, nor while crossing a junction in the middle of capturing)
    if (mode == MODE_CRUISE || (mode == MODE_CROSS && afterCross == MODE_CRUISE)) {
      int target = planTarget();
      if (base < target)      { base += RAMP_STEP;  if (base > target) base = target; }
      else if (base > target) { base -= DECEL_STEP; if (base < target) base = target; }
      if (LED_SHOWS_BRAKING) digitalWrite(LED, planBraking ? HIGH : LOW);
    }

    // ---- 5. steering ------------------------------------------------------------
    long corr = 0;
    if (mode == MODE_CROSS) {
      unsigned long dt = now - modeT0;
      if ((dt >= CROSS_MIN_MS && !w0 && !w7) || dt >= CROSS_MAX_MS) {
        mode = afterCross;                             // bar is behind us: steer again,
        derivative = 0;                                // but ignore the jump in the reading
        dFilt = 0;
        modeT0 = now; stable = 0; barRun = 0;
      }
    }
    if (mode == MODE_CAPTURE) {
      corr = (long)CAPTURE_KP * error + (long)CAPTURE_KD * derivative;
      bool centred = !w0 && !w7 && inner && abs(error) <= CAPTURE_DONE_ERROR;
      if (centred && abs(derivative) <= CAPTURE_DONE_RATE) stable++;
      else stable = 0;
      if (stable >= CAPTURE_DONE_LOOPS || (centred && now - modeT0 >= CAPTURE_MAX_MS)) {
        mode = MODE_CRUISE;
        dFilt = derivative;
        lockOdo = odoAcc >> 4;
      }
    } else if (mode == MODE_CRUISE) {
      if (base != gainBase) {                          // gains follow the speed (only redone when it changes)
        gainBase = base;
        float f = (float)(base - GAIN_SPEED_LOW) * (1.0f / (GAIN_SPEED_HIGH - GAIN_SPEED_LOW));
        f = constrain(f, 0.0f, 1.0f);
        kp = Kp + (KpHigh - Kp) * f;
        kd = Kd + (KdHigh - Kd) * f;
      }
      dFilt += KD_FILTER * (derivative - dFilt);
      integral += error;
      integral = constrain(integral, -5000, 5000);
      corr = (long)(kp * error + Ki * integral + kd * dFilt) + STEER_TRIM;
    }

    // ---- 6. mix and drive ---------------------------------------------------------
    if (coast) corr = 0;
    steerDrive(base, corr);
  }
}
