#include <SparkFun_TB6612.h>
#include <QTRSensors.h>

// Motor pins
#define AIN1 5
#define AIN2 4
#define PWMA 3
#define BIN1 6
#define BIN2 8
#define PWMB 9
#define STBY_PIN 1
#define LED  7

#define NUM_SENSORS 8

// Initialization of the controls
#define sw1 10
#define sw2 11
int s1;
int s2;
char dir;

// ====== TUNE THESE ======
float Kp = 0.05; // 0.3
float Ki = 0.00000; //0.000001
float Kd = 0.5; // 0.6

int BaseSpeed = 235; //120  // start slow while tuning
int MaxSpeed  = 255; // 200
// ========================

// ====== JUNCTION CREEP TUNING ======
// One continuous roll through the junction, brake only for a dead-end U-turn.
//
// Dry run
#define CREEP_SPEED       120   // PWM while rolling through the junction
#define SAMPLE_MS         20   // keep watching for left/right arms for this long after detection
#define CREEP_MIN_MS      25   // always roll at least this long
#define CREEP_MAX_MS     100   // never roll longer than this (also what lets the end-box be seen)
// Fast run
#define FAST_CREEP_SPEED 150
#define FAST_CREEP_MIN_MS 20
#define FAST_CREEP_MAX_MS 81
// Soft start of pid() after a stop / slow roll
#define RAMP_START        120   // PWM pid() starts from after a stop (only used after a U-turn or straight)
#define RAMP_STEP          12   // PWM added per loop until BaseSpeed (set 255 to disable the ramp)
// Analog samples averaged per sensor. 4 = library default = what you have now.
// 2 gives ~2x faster loop, BUT every Kd (and turn_pid etc.) would need retuning.
#define SAMPLES_PER_SENSOR 4
// ===================================

// ====== ROLLING TURN TUNING (L / R turns: no brake, no stop) ======
// The bot arcs through the turn instead of pivoting in place. The OUTER wheel
// keeps driving forward and the INNER wheel is slowed (or reversed) to steer.
// PWM values go straight to motor.drive(), so they are NOT halved like left()/right().
//
// Phase 1: arc until the outer sensor on the turn side finds the new line.
#define TURN_OUTER_FAST   255
#define TURN_INNER_FAST    60   // higher = wider, faster arc. 0 = pivot on the inner wheel. Negative = tighter.
// Phase 2: arc until that outer sensor has crossed the line (back on black).
#define TURN_OUTER_SLOW   220
#define TURN_INNER_SLOW     0
// Dead-end U-turn (must spin in place, so it still brakes first). Same values as before.
#define UTURN_FAST        255   // goes through left()/right(), so wheels get half of this
#define UTURN_SLOW        170
// ===================================================================

Motor motor1 = Motor(AIN1, AIN2, PWMA, 1, STBY_PIN);  // right motor
Motor motor2 = Motor(BIN1, BIN2, PWMB, 1, STBY_PIN);  // left motor
QTRSensors qtra;

uint16_t sensors[NUM_SENSORS];
int thr = 500;

// shortest path parameters
int num = 0;
char path[100];
int path_length = 0;
char ch = 'L';

int lastError = 0;
float integral = 0;

void calibration();
void pid(int startSpeed);
void sampleArms(unsigned char *fl, unsigned char *fr);
void rollThroughJunction(int speed, unsigned int minMs, unsigned int maxMs,
                         unsigned char *fl, unsigned char *fr);
void setArc(char d, int outer, int inner);
void rollingTurn(char d);

void setup() {
  Serial.begin(9600);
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
    s1 = digitalRead(sw1);      // Calibration phase where the bot get calibrated after pressing s1 switch
  }
  calibration();

  digitalWrite(LED, HIGH);

  // Priority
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
  // place the bot at the start of the line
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

// Look at the current sensors[] for side arms.
void sampleArms(unsigned char *fl, unsigned char *fr) {
  if (sensors[0] < thr)
  {
    *fl = 1;
    if (sensors[6] < thr)
    {
      *fr = 1;
    }
  }
  if (sensors[7] < thr)
  {
    *fr = 1;
    if (sensors[1] < thr)
    {
      *fl = 1;
    }
  }
}

// Roll through a junction WITHOUT stopping.
//  - Arms are sampled for the first SAMPLE_MS (starting with the reading that
//    triggered pid()), because we no longer brake to freeze the bot over the bar.
//  - Rolls for at least minMs, then keeps going only while the cross-bar is still
//    under an outer sensor (so pid() can't re-trigger on the same junction),
//    capped at maxMs. At the end-box the outer sensors never clear, so the cap
//    ends the roll with sensors[1..6] still white.
//  - On return, sensors[] holds a fresh reading for the straight / end-box check.
//  - Pass NULL for fl/fr if you don't need the arms (fast run).
void rollThroughJunction(int speed, unsigned int minMs, unsigned int maxMs,
                         unsigned char *fl, unsigned char *fr) {
  unsigned long t0 = millis();
  forward(motor1, motor2, speed);
  if (fl && fr) sampleArms(fl, fr);   // reading that triggered pid()
  while (1) {
    qtra.readLineWhite(sensors);
    unsigned long dt = millis() - t0;
    if (fl && fr && dt < SAMPLE_MS) sampleArms(fl, fr);
    if (dt >= maxMs) break;
    if (dt >= minMs && sensors[0] > thr && sensors[7] > thr) break;
  }
}

void maze() {
  int startSpeed = RAMP_START;

  while (1) {
    pid(startSpeed);

    // Finding dir of path
    unsigned char found_left = 0;
    unsigned char found_straight = 0;
    unsigned char found_right = 0;

    digitalWrite(LED, LOW);
    // Keep rolling through the intersection (no brake / stop-start). This also
    // helps in case we entered the intersection at an angle.
    rollThroughJunction(CREEP_SPEED, CREEP_MIN_MS, CREEP_MAX_MS, &found_left, &found_right);

    // sensors[] is fresh from the last read inside the roll
    if (sensors[1] < thr || sensors[2] < thr || sensors[3] < thr || sensors[4] < thr || sensors[5] < thr || sensors[6] < thr)
    {
      found_straight = 1;
    }

    // Check for the ending spot.
    if (sensors[1] < thr && sensors[2] < thr && sensors[3] < thr && sensors[4] < thr && sensors[5] < thr && sensors[6] < thr)
      break;

    if (ch == 'L') dir = select_turnL(found_left, found_straight, found_right);
    else if (ch == 'R') dir = select_turnR(found_right, found_straight, found_left);

    if (dir != 'S') {
      turn(dir);                   // L/R: rolling arc, no brake. B: brakes inside turn().
      // After an L/R arc the bot is already moving, so skip the ramp.
      startSpeed = (dir == 'B') ? RAMP_START : BaseSpeed;
    } else {
      startSpeed = CREEP_SPEED;    // straight: keep momentum, pid() ramps up from here
    }

    path[path_length] = dir;
    path_length++;

    simplify_path();
  }
  // Now the second half is the short run which is obtained after sorting the dry run
  brake(motor1, motor2);
  forward(motor1, motor2, 80);
  delay(400);                   // Move straight a bit on end point and glow a led
  brake(motor1, motor2);

  // Led last of dry run
  digitalWrite(LED, HIGH);
  delay(4000);
  digitalWrite(LED, LOW);

  // switch 2 to fast run
  s2 = digitalRead(sw2);
  while (s2 == HIGH)
  {
    s2 = digitalRead(sw2);     // Wait for pressing a switch
  }
  delay(800);

  startSpeed = RAMP_START;
  while (1)
  {
    int k;
    for (k = 0; k < path_length; k++)
    {
      pid(startSpeed);
      // After reaching an intersection roll through it, then follow the shortest path turn
      rollThroughJunction(FAST_CREEP_SPEED, FAST_CREEP_MIN_MS, FAST_CREEP_MAX_MS, NULL, NULL);
      if (path[k] != 'S') {
        turn(path[k]);             // L/R: rolling arc, no brake
        startSpeed = (path[k] == 'B') ? RAMP_START : BaseSpeed;
      } else {
        startSpeed = FAST_CREEP_SPEED;   // straight: no brake at all
      }
    }
    pid(startSpeed);
    brake(motor1, motor2);
    forward(motor1, motor2, 80);
    delay(400);
    brake(motor1, motor2);
    digitalWrite(LED, HIGH);
    delay(4000);
    digitalWrite(LED, LOW);
    startSpeed = RAMP_START;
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

    int rightSpeed = base - correction;
    int leftSpeed  = base + correction;

    rightSpeed = constrain(rightSpeed, 0, MaxSpeed);
    leftSpeed  = constrain(leftSpeed, 0, MaxSpeed);

    motor1.drive(rightSpeed);
    motor2.drive(leftSpeed);

    if ((sensors[0] < thr) || (sensors[7] < thr))   // sees white
    {
      return ;
      // Found an intersection.
    }
    else if (sensors[1] > thr && sensors[2] > thr && sensors[3] > thr && sensors[4] > thr && sensors[5] > thr && sensors[6] > thr)
    {
      // There is no line visible ahead, and we didn't see any
      // intersection. Must be a dead end.
      return ;
    }
  }
}

char select_turnL(char found_left, char found_straight, char found_right)
{
  // Left-hand-on-the-wall strategy: always prefer left turn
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
  // Right-hand-on-the-wall strategy: always prefer right turn
  if (found_right)
    return 'R';
  else if (found_straight)
    return 'S';
  else if (found_left)
    return 'L';
  else
    return 'B';
}

// Drive both wheels for an arc toward 'L' or 'R'.
// Polarity matches your old left(motor1, motor2, ...) / right(motor1, motor2, ...)
// calls: for a left turn motor1 is the inner wheel and motor2 the outer one,
// for a right turn it is the other way round.
void setArc(char d, int outer, int inner) {
  if (d == 'L') {
    motor1.drive(inner);
    motor2.drive(outer);
  } else {
    motor1.drive(outer);
    motor2.drive(inner);
  }
}

// Arc toward 'L' or 'R' without ever stopping the bot.
// Same sensor logic as the old pivot: go until the outer sensor on that side
// finds the new line, then until it has crossed it.
void rollingTurn(char d) {
  int idx = (d == 'L') ? 0 : 7;

  setArc(d, TURN_OUTER_FAST, TURN_INNER_FAST);
  qtra.readLineWhite(sensors);
  while (sensors[idx] > thr) qtra.readLineWhite(sensors);   // until outer sensor sees white

  setArc(d, TURN_OUTER_SLOW, TURN_INNER_SLOW);
  qtra.readLineWhite(sensors);
  while (sensors[idx] < thr) qtra.readLineWhite(sensors);   // until it is back on black
}

void turn(char dir) {
  switch (dir) {
    case 'L':
      rollingTurn('L');
      turn_pid();                 // fast alignment, bot keeps moving (no brake)
      break;
    case 'R':
      rollingTurn('R');
      turn_pid();                 // fast alignment, bot keeps moving (no brake)
      break;

    case 'B':
      // A U-turn at a dead end reverses direction, so it has to stop and spin.
      brake(motor1, motor2);
      right(motor1, motor2, UTURN_FAST);
      qtra.readLineWhite(sensors);
      while (sensors[7] > thr)
      {
        qtra.readLineWhite(sensors);
      }
      right(motor1, motor2, UTURN_SLOW);
      qtra.readLineWhite(sensors);
      while (sensors[7] < thr)
      {
        qtra.readLineWhite(sensors);
      }
      follow_segment3();
      break;
  }
}

void turn_pid() {
  // Fast pid after turn to get quickly align a bot on line
  int Kp = 1;
  int Kd = 15;
  // Seed the D-term so the first loop doesn't get a derivative kick.
  lastError = 3500 - (int)qtra.readLineWhite(sensors);
  for (int j = 0; j < 30; j++) {
    int position = qtra.readLineWhite(sensors);
    int error =  3500 - position;
    int motorSpeed = Kp * error + Kd * (error - lastError);
    lastError = error;
    int rightMotorSpeed = BaseSpeed - motorSpeed;
    int leftMotorSpeed = BaseSpeed + motorSpeed;
    if (rightMotorSpeed > MaxSpeed ) rightMotorSpeed = MaxSpeed;
    if (leftMotorSpeed > MaxSpeed ) leftMotorSpeed = MaxSpeed;
    if (rightMotorSpeed < 0)rightMotorSpeed = 0;
    if (leftMotorSpeed < 0)leftMotorSpeed = 0;
    motor1.drive(rightMotorSpeed);
    motor2.drive(leftMotorSpeed);
    delay(1);
  }
}

void follow_segment2()
{
  // Back moving pid (currently unused)
  int Kp = 1;
  int Kd = 50;
  int baseSpeed = 90;
  int maxSpeed = 90;
  for (int j = 0; j < 70; j++) {
    int position = qtra.readLineWhite(sensors);
    int error =  3500 - position;
    int motorSpeed = Kp * error + Kd * (error - lastError);
    lastError = error;
    int rightMotorSpeed = baseSpeed + motorSpeed;
    int leftMotorSpeed = baseSpeed - motorSpeed;
    if (rightMotorSpeed > maxSpeed ) rightMotorSpeed = maxSpeed;
    if (leftMotorSpeed > maxSpeed ) leftMotorSpeed = maxSpeed;
    if (rightMotorSpeed < 0)rightMotorSpeed = 0;
    if (leftMotorSpeed < 0)leftMotorSpeed = 0;
    motor1.drive(-rightMotorSpeed);
    motor2.drive(-leftMotorSpeed);
    delay(1);
  }
}

void follow_segment3()
{
  int Kp = 1;
  int Kd = 10;
  for (int j = 0; j < 10; j++) {
    int position = qtra.readLineWhite(sensors);
    int error = 3500 - position;
    int motorSpeed = Kp * error + Kd * (error - lastError);
    lastError = error;
    int rightMotorSpeed = BaseSpeed - motorSpeed;
    int leftMotorSpeed = BaseSpeed + motorSpeed;
    if (rightMotorSpeed > MaxSpeed ) rightMotorSpeed = MaxSpeed;
    if (leftMotorSpeed > MaxSpeed ) leftMotorSpeed = MaxSpeed;
    if (rightMotorSpeed < 0)rightMotorSpeed = 0;
    if (leftMotorSpeed < 0)leftMotorSpeed = 0;
    motor1.drive(rightMotorSpeed);
    motor2.drive(leftMotorSpeed);
    delay(1);
  }
}

void simplify_path()
{
  // Path simplification. Whenever we encounter a sequence xBx,
  // we can simplify it by cutting out the dead end.

  if (path_length < 3 || path[path_length - 2] != 'B')      // simplify only if the second-to-last turn was a 'B'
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