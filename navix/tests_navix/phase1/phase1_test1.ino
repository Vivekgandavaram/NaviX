#include <Arduino.h>
#include <Wire.h>
#include "Adafruit_VL53L0X.h"

// ---------------- PIN DEFINITIONS ----------------
// Left Motor
#define IN1 16
#define IN2 17

// Right Motor
#define IN3 18
#define IN4 19

#define IR_PIN 5
#define BUZZER_PIN 33

#define SDA_PIN 21
#define SCL_PIN 22

// ---------------- CONSTANTS ----------------
#define BASE_SPEED 120
#define TURN_SPEED 90

#define OBSTACLE_STOP_DIST 250   // mm
#define OBSTACLE_CLEAR_DIST 400  // mm

// ---------------- VL53 OBJECT ----------------
Adafruit_VL53L0X lox = Adafruit_VL53L0X();

// ---------------- STATE MACHINE ----------------
enum State {
  FOLLOW_LINE,
  AVOID_OBSTACLE,
  SEARCH_LINE
};

State currentState = FOLLOW_LINE;

// ---------------- PWM SETTINGS ----------------
const int pwmFreq = 1000;
const int pwmResolution = 8;

// ---------------- SETUP ----------------
void setup() {
  Serial.begin(115200);

  pinMode(IR_PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // NEW ESP32 LEDC API (core v3.x)
  ledcAttach(IN1, pwmFreq, pwmResolution);
  ledcAttach(IN2, pwmFreq, pwmResolution);
  ledcAttach(IN3, pwmFreq, pwmResolution);
  ledcAttach(IN4, pwmFreq, pwmResolution);

  Wire.begin(SDA_PIN, SCL_PIN);

  if (!lox.begin()) {
    Serial.println("❌ VL53L0X not detected");
    while (1);
  }

  Serial.println("✅ ESP32 DevKit Ready (New LEDC API)");
}

// ---------------- MOTOR CONTROL ----------------
void setLeftMotor(int speed, bool forward) {
  speed = constrain(speed, 0, 255);
  if (forward) {
    ledcWrite(IN1, speed);
    ledcWrite(IN2, 0);
  } else {
    ledcWrite(IN1, 0);
    ledcWrite(IN2, speed);
  }
}

void setRightMotor(int speed, bool forward) {
  speed = constrain(speed, 0, 255);
  if (forward) {
    ledcWrite(IN3, speed);
    ledcWrite(IN4, 0);
  } else {
    ledcWrite(IN3, 0);
    ledcWrite(IN4, speed);
  }
}

void stopMotors() {
  ledcWrite(IN1, 0);
  ledcWrite(IN2, 0);
  ledcWrite(IN3, 0);
  ledcWrite(IN4, 0);
}

// ---------------- VL53 READ ----------------
int readDistance() {
  VL53L0X_RangingMeasurementData_t measure;
  lox.rangingTest(&measure, false);

  if (measure.RangeStatus != 4) {
    return measure.RangeMilliMeter;
  }
  return 9999;
}

// ---------------- MAIN LOOP ----------------
void loop() {
  int irValue = digitalRead(IR_PIN);
  int distance = readDistance();

  // -------- BUZZER LOGIC --------
  if (distance < OBSTACLE_STOP_DIST) {
    tone(BUZZER_PIN, 2000);   // 2 kHz alert
  } else {
    noTone(BUZZER_PIN);
  }

  Serial.print("IR: ");
  Serial.print(irValue);
  Serial.print("  Distance: ");
  Serial.println(distance);

  switch (currentState) {

    // ---------- FOLLOW LINE ----------
    case FOLLOW_LINE:

      if (distance < OBSTACLE_STOP_DIST) {
        stopMotors();
        delay(200);
        currentState = AVOID_OBSTACLE;
        break;
      }

      if (irValue == LOW) {   // BLACK detected
        setLeftMotor(BASE_SPEED - 30, true);
        setRightMotor(BASE_SPEED + 30, true);
      } else {
        setLeftMotor(BASE_SPEED + 30, true);
        setRightMotor(BASE_SPEED - 30, true);
      }
      break;

    // ---------- AVOID OBSTACLE ----------
    case AVOID_OBSTACLE:

      stopMotors();
      delay(300);

      setLeftMotor(TURN_SPEED, false);
      setRightMotor(TURN_SPEED, true);
      delay(300);

      stopMotors();
      delay(200);

      distance = readDistance();

      if (distance > OBSTACLE_CLEAR_DIST) {
        setLeftMotor(BASE_SPEED, true);
        setRightMotor(BASE_SPEED, true);
        delay(500);
      } else {
        setLeftMotor(TURN_SPEED, true);
        setRightMotor(TURN_SPEED, false);
        delay(600);

        setLeftMotor(BASE_SPEED, true);
        setRightMotor(BASE_SPEED, true);
        delay(500);
      }

      stopMotors();
      delay(200);
      currentState = SEARCH_LINE;
      break;

    // ---------- SEARCH LINE ----------
    case SEARCH_LINE:

      setLeftMotor(TURN_SPEED, false);
      setRightMotor(TURN_SPEED, true);

      if (digitalRead(IR_PIN) == LOW) {
        stopMotors();
        delay(200);
        currentState = FOLLOW_LINE;
      }
      break;
  }
}
