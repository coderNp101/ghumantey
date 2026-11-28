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

Motor motor1 = Motor(AIN1, AIN2, PWMA, 1, STBY_PIN);
Motor motor2 = Motor(BIN1, BIN2, PWMB, 1, STBY_PIN);
QTRSensors qtra;

uint16_t sensors[NUM_SENSORS];

void calibration();

void setup() {
  Serial.begin(9600);
  pinMode(LED, OUTPUT);

  qtra.setTypeAnalog();
  qtra.setSensorPins((const uint8_t[]){A7, A6, A5, A4, A3, A2, A1, A0}, NUM_SENSORS);

  // 3 second countdown: place the bot so the line is under the sensors
  Serial.println("Place bot on the line. Calibration starts in 3 sec...");
  for (int i = 0; i < 6; i++) {
    digitalWrite(LED, !digitalRead(LED));
    delay(500);
  }

  digitalWrite(LED, HIGH);
  calibration();
  digitalWrite(LED, LOW);

  Serial.println("Calibration done. Printing values...");
  Serial.println("Format: 8 calibrated values | line pattern | position");
  Serial.println("Pattern: 1 = sees WHITE line, 0 = sees black");
  delay(1000);
}

void loop() {
  // White line on black background
  int position = qtra.readLineWhite(sensors);

  // Calibrated values (0-1000). Over WHITE the value is LOW, over BLACK it is HIGH
  for (int i = 0; i < NUM_SENSORS; i++) {
    Serial.print(sensors[i]);
    Serial.print('\t');
  }

  // Pattern: 1 = white line under this sensor
  Serial.print("| ");
  for (int i = 0; i < NUM_SENSORS; i++) {
    Serial.print(sensors[i] < 500 ? 1 : 0);
  }

  // 0 = line far left, 3500 = centered, 7000 = line far right
  Serial.print(" | Pos: ");
  Serial.println(position);

  delay(100);
}

void calibration() {
  // Swing left, right, left so sensors see both the line and the black background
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

  Serial.print("MIN: ");
  for (int i = 0; i < NUM_SENSORS; i++) {
    Serial.print(qtra.calibrationOn.minimum[i]);
    Serial.print('\t');
  }
  Serial.println();

  Serial.print("MAX: ");
  for (int i = 0; i < NUM_SENSORS; i++) {
    Serial.print(qtra.calibrationOn.maximum[i]);
    Serial.print('\t');
  }
  Serial.println();
}