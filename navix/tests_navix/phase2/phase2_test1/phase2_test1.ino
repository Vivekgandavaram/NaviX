#include <Arduino.h>
#include <Wire.h>
#include "Adafruit_VL53L0X.h"
#include "HUSKYLENS.h"

// ---------------- PIN DEFINITIONS ----------------
// Left Motor
#define IN1 2
#define IN2 4

// Right Motor
#define IN3 13
#define IN4 12

// HuskyLens Serial
#define HUSKY_RX 16
#define HUSKY_TX 17

#define IR_PIN 5
#define BUZZER_PIN 33

#define SDA_PIN 21
#define SCL_PIN 22

// ---------------- CONSTANTS ----------------
#define BASE_SPEED 120
#define TURN_SPEED 90

#define OBSTACLE_STOP_DIST 250   // mm
#define OBSTACLE_CLEAR_DIST 400  // mm

// AprilTag IDs
#define TAG_LEFT 1
#define TAG_RIGHT 2
#define TAG_STOP 3

// ---------------- OBJECTS ----------------
Adafruit_VL53L0X lox = Adafruit_VL53L0X();
HUSKYLENS huskylens;

// ---------------- STATE MACHINE ----------------
enum State {
  FOLLOW_LINE,
  AVOID_OBSTACLE,
  SEARCH_LINE,
  EXECUTE_TAG_COMMAND,
  STOPPED
};

State currentState = FOLLOW_LINE;
int detectedTagID = 0;

// ---------------- PWM SETTINGS ----------------
const int pwmFreq = 1000;
const int pwmResolution = 8;

// ---------------- SETUP ----------------
void setup() {
  Serial.begin(115200);
  Serial2.begin(9600, SERIAL_8N1, HUSKY_RX, HUSKY_TX);

  pinMode(IR_PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // ESP32 LEDC API
  ledcAttach(IN1, pwmFreq, pwmResolution);
  ledcAttach(IN2, pwmFreq, pwmResolution);
  ledcAttach(IN3, pwmFreq, pwmResolution);
  ledcAttach(IN4, pwmFreq, pwmResolution);

  // Initialize I2C for VL53L0X
  Wire.begin(SDA_PIN, SCL_PIN);

  if (!lox.begin()) {
    Serial.println("❌ VL53L0X not detected");
    while (1);
  }

  // Initialize HuskyLens
  delay(1000);
  Serial.println("Initializing Huskylens...");
  while (!huskylens.begin(Serial2)) {
    Serial.println("❌ Huskylens connection failed! Check wiring.");
    delay(1000);
  }
  
  huskylens.writeAlgorithm(ALGORITHM_TAG_RECOGNITION);
  Serial.println("✅ Huskylens connected - AprilTag mode active");
  Serial.println("✅ ESP32 Robot Ready");
  Serial.println("Tag 1 = Turn Left | Tag 2 = Turn Right | Tag 3 = Stop\n");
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

void turnLeft() {
  Serial.println("🔄 Executing LEFT turn");
  stopMotors();
  delay(200);
  
  // Turn left 90 degrees
  setLeftMotor(TURN_SPEED, false);
  setRightMotor(TURN_SPEED, true);
  delay(600);
  
  stopMotors();
  delay(200);
}

void turnRight() {
  Serial.println("🔄 Executing RIGHT turn");
  stopMotors();
  delay(200);
  
  // Turn right 90 degrees
  setLeftMotor(TURN_SPEED, true);
  setRightMotor(TURN_SPEED, false);
  delay(600);
  
  stopMotors();
  delay(200);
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

// ---------------- HUSKYLENS TAG DETECTION ----------------
int detectTag() {
  if (!huskylens.request()) {
    return 0;
  }
  
  if (!huskylens.isLearned() || !huskylens.available()) {
    return 0;
  }
  
  // Read first detected tag
  while (huskylens.available()) {
    HUSKYLENSResult result = huskylens.read();
    if (result.command == COMMAND_RETURN_BLOCK) {
      Serial.print("📷 Tag detected: ID = ");
      Serial.println(result.ID);
      return result.ID;
    }
  }
  
  return 0;
}

// ---------------- MAIN LOOP ----------------
void loop() {
  int irValue = digitalRead(IR_PIN);
  int distance = readDistance();
  int tagID = detectTag();

  // -------- BUZZER LOGIC --------
  if (distance < OBSTACLE_STOP_DIST) {
    tone(BUZZER_PIN, 2000);
  } else {
    noTone(BUZZER_PIN);
  }

  // Debug output
  Serial.print("IR: ");
  Serial.print(irValue);
  Serial.print(" | Dist: ");
  Serial.print(distance);
  Serial.print(" | Tag: ");
  Serial.print(tagID);
  Serial.print(" | State: ");
  Serial.println(currentState);

  switch (currentState) {

    // ---------- FOLLOW LINE ----------
    case FOLLOW_LINE:

      // Check for obstacle first
      if (distance < OBSTACLE_STOP_DIST) {
        stopMotors();
        delay(200);
        currentState = AVOID_OBSTACLE;
        break;
      }

      // Check for AprilTag commands
      if (tagID == TAG_LEFT || tagID == TAG_RIGHT || tagID == TAG_STOP) {
        detectedTagID = tagID;
        currentState = EXECUTE_TAG_COMMAND;
        break;
      }

      // Normal line following
      if (irValue == LOW) {   // BLACK detected (on line)
        setLeftMotor(BASE_SPEED - 30, true);
        setRightMotor(BASE_SPEED + 30, true);
      } else {                // WHITE detected (off line)
        setLeftMotor(BASE_SPEED + 30, true);
        setRightMotor(BASE_SPEED - 30, true);
      }
      break;

    // ---------- EXECUTE TAG COMMAND ----------
    case EXECUTE_TAG_COMMAND:

      stopMotors();
      delay(300);

      if (detectedTagID == TAG_LEFT) {
        turnLeft();
        currentState = SEARCH_LINE;
      } 
      else if (detectedTagID == TAG_RIGHT) {
        turnRight();
        currentState = SEARCH_LINE;
      } 
      else if (detectedTagID == TAG_STOP) {
        Serial.println("🛑 STOP command received");
        currentState = STOPPED;
      }

      detectedTagID = 0;
      break;

    // ---------- AVOID OBSTACLE ----------
    case AVOID_OBSTACLE:

      stopMotors();
      delay(300);

      // Try turning right first
      setLeftMotor(TURN_SPEED, true);
      setRightMotor(TURN_SPEED, false);
      delay(400);

      stopMotors();
      delay(200);

      distance = readDistance();

      if (distance > OBSTACLE_CLEAR_DIST) {
        // Path is clear, move forward
        setLeftMotor(BASE_SPEED, true);
        setRightMotor(BASE_SPEED, true);
        delay(500);
      } else {
        // Still blocked, try left
        setLeftMotor(TURN_SPEED, false);
        setRightMotor(TURN_SPEED, true);
        delay(800);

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

      // Rotate to find the line
      setLeftMotor(TURN_SPEED, false);
      setRightMotor(TURN_SPEED, true);

      if (digitalRead(IR_PIN) == LOW) {
        stopMotors();
        delay(200);
        currentState = FOLLOW_LINE;
        Serial.println("✅ Line found, resuming");
      }
      break;

    // ---------- STOPPED ----------
    case STOPPED:
      stopMotors();
      noTone(BUZZER_PIN);
      // Robot stays stopped - could add restart logic if needed
      delay(1000);
      break;
  }

  delay(50); // Small delay for stability
}
