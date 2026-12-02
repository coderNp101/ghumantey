#include <SparkFun_TB6612.h>
#include <QTRSensors.h>

// Motor pins
#define AIN1 5
#define AIN2 4
#define PWMA 3
#define BIN1 6
#define BIN2 8
#define PWMB 9
#define STBY_PIN 7
#define LED  2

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

int BaseSpeed = 175; //120  // start slow while tuning
int MaxSpeed  = 255; // 200
// ========================

Motor motor1 = Motor(AIN1, AIN2, PWMA, 1, STBY_PIN);  // right motor
Motor motor2 = Motor(BIN1, BIN2, PWMB, 1, STBY_PIN);  // left motor
QTRSensors qtra;

uint16_t sensors[NUM_SENSORS];
int thr = 500;

// shorthest path parameters
int num = 0;
char path[100];
int path_length = 0;

int lastError = 0;
float integral = 0;

void calibration();

void setup() {
  Serial.begin(9600);
  pinMode(LED, OUTPUT);

  qtra.setTypeAnalog();
  qtra.setSensorPins((const uint8_t[]){A7, A6, A5, A4, A3, A2, A1, A0}, NUM_SENSORS);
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
  digitalWrite(LED, LOW);
  s2 = digitalRead(sw2);
  while (s2 == HIGH)
  {
    s2 = digitalRead(sw2);      // Press s2 switch to start a bot to follow the path
  }
  // 3 sec to place the bot at the start of the line
  delay(3000);
}

void loop() {
  // forward(motor1, motor2, 60);
  // delay(40);
  // forward(motor1, motor2, 80);
  // delay(40);                              // For graduly increasing speed so that bot dose not get direct high speed at the start
  // forward(motor1, motor2, 100);
  // delay(40);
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

  // for (int i = 0; i < NUM_SENSORS; i++)
  // {
  //   // thr[i] = (qtra.calibrationOn.minimum[i] + qtra.calibrationOn.maximum[i]) / 2;
  //   // Calculating the threshold value for making the decision above thr black line and below white line
  // }
}

void maze() {
  while (1) {
    pid();

    digitalWrite(LED, HIGH);
    brake(motor1, motor2);           // After getting intersetion fist thing that we have to do
                                     // Drive straight a bit. This helps us in case we entered the
                                     // intersection at an angle
    forward(motor1, motor2, 50);
    delay(30);
    brake(motor1, motor2);
    
    // Finding dir of path
    unsigned char found_left = 0;
    unsigned char found_straight = 0;
    unsigned char found_right = 0;
    
    qtra.readLineWhite(sensors);
    if (sensors[0] < thr)
    {
      found_left = 1;
      if (sensors[6] < thr)
      {
        found_right = 1;
      }
    }
    if (sensors[7] < thr)
    {
      found_right = 1;
      if (sensors[1] < thr)
      {
        found_left = 1;

      }
    }
    // Very impt delay
    forward(motor1, motor2, 60);
    delay(200); // 350 <- 200
    brake(motor1, motor2);
    // delay(10000);

    qtra.readLineWhite(sensors);
    if (sensors[1] < thr || sensors[2] < thr || sensors[3] < thr || sensors[4] < thr || sensors[5] < thr || sensors[6] < thr)
    {
      found_straight = 1;
    }

    // Check for the ending spot.
    if (sensors[1] < thr && sensors[2] < thr && sensors[3] < thr && sensors[4] < thr && sensors[5] < thr && sensors[6] < thr)
      break;

    dir = select_turnR(found_right, found_straight, found_left); // L, S, R before now R, S, L

    turn(dir);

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

  while (1)
  {
    int k;
    for (k = 0; k < path_length; k++)
    {
      pid();
      forward(motor1, motor2, 50);    // After reaching a intercetion follow the shortest path turn
      delay(50);
      forward(motor1, motor2, 60);
      delay(200);
      brake(motor1, motor2);
      delay(5);
      turn(path[k]);
    }
    pid();
    brake(motor1, motor2);
    forward(motor1, motor2, 80);
    delay(400);
    brake(motor1, motor2);
    digitalWrite(LED, HIGH);
    delay(4000);
    digitalWrite(LED, LOW);
  }
}

void pid() {
  while (1) {
    // White line on black background
  int position = qtra.readLineWhite(sensors);

  int error = 3500 - position;

  integral += error;
  integral = constrain(integral, -5000, 5000);   // prevents integral windup

  int derivative = error - lastError;
  lastError = error;

  int correction = Kp * error + Ki * integral + Kd * derivative;

  int rightSpeed = BaseSpeed - correction;
  int leftSpeed  = BaseSpeed + correction;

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
  // Make a decision about how to turn. The following code
  // Implements a left-hand-on-the-wall strategy, where we always preffer left turn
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
  // Make a decision about how to turn. The following code
  // Implements a left-hand-on-the-wall strategy, where we always preffer left turn
  if (found_right)
    return 'R';
  else if (found_straight)
    return 'S';
  else if (found_left)
    return 'L';
  else
    return 'B';
}

void turn(char dir) {
  int line_position;
  switch(dir) {
    case 'L':
      left(motor1, motor2, 240);
      qtra.readLineWhite(sensors);
      while (sensors[0] > thr)
      {
        line_position = qtra.readLineWhite(sensors);    //Move left until left extreme sensor detects white
      }
      left(motor1, motor2, 120);
      qtra.readLineWhite(sensors);
      while (sensors[0] < thr)
      {
        line_position = qtra.readLineWhite(sensors);        // Again move left until it get's on black 
      }
      turn_pid(); // fast alignment after turn
      brake(motor1, motor2);
      break;
    case'R':
      right(motor1, motor2, 240);
      qtra.readLineWhite(sensors);
      while (sensors[7] > thr)
      {
        line_position = qtra.readLineWhite(sensors);   //Move right until left extreme sensor goes out of the white line comes on black
      }
      right(motor1, motor2, 120);
      qtra.readLineWhite(sensors);
      while (sensors[0] < thr)
      {
        line_position = qtra.readLineWhite(sensors);         // Again move right until it get's on white line
      }
      turn_pid();      // Fast pid after turn to align a bot quickly on line
      brake(motor1, motor2);
      break;

    case'B':
      right(motor1, motor2, 240);
      qtra.readLineWhite(sensors);
      while (sensors[7] > thr)
      {
        line_position = qtra.readLineWhite(sensors);          // Take u turn using right turn
      }
      right(motor1, motor2, 120);
      qtra.readLineWhite(sensors);
      while (sensors[7] < thr)
      {
        line_position = qtra.readLineWhite(sensors);
      }
      follow_segment3();
      brake(motor1, motor2);
      delay(50);
      follow_segment2();    // Back moving pid
      forward(motor1, motor2, 40);
      delay(40);
      break;
  }
}

void turn_pid() {
  // Fast pid after turn to get quickly align a bot on line
  int Kp = 1;
  int Kd = 15;
  for (int j = 0; j < 30; j++) {
    int position = qtra.readLineWhite(sensors);       // FOR BLACK LINE FOLLOWER JUST REPLACE White WITH Black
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
  //Back moving pid
  int Kp = 1;
  int Kd = 50;
  int baseSpeed = 90;
  int maxSpeed = 90;
  for (int j = 0; j < 70; j++) {
    int position = qtra.readLineWhite(sensors);       // FOR BLACK LINE FOLLOWER JUST REPLACE White WITH Black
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
    int position = qtra.readLineWhite(sensors);       // FOR BLACK LINE FOLLOWER JUST REPLACE White WITH Black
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
  // Path simplification. The strategy is that whenever we encounter a
  // sequence xBx, we can simplify it by cutting out the dead end.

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
