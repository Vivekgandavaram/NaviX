#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "Adafruit_VL53L0X.h"
#include "HUSKYLENS.h"

// ---------------- OLED DEFINITIONS ----------------
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_DC     25
#define OLED_CS     26
#define OLED_RESET  27
// Using hardware SPI: SCK=18, MOSI(SDA)=23

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT,
  &SPI, OLED_DC, OLED_RESET, OLED_CS);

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

// ---------------- DISPLAY DATA ----------------
String robotStatus = "INIT";
int lidarDistance = 0;
String huskyStatus = "NO TAG";
int tagX = 0;
int tagY = 0;
int currentTagID = 0;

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

  // Initialize OLED
  SPI.begin();
  if(!display.begin(SSD1306_SWITCHCAPVCC)) {
    Serial.println(F("❌ SSD1306 allocation failed"));
    while(1);
  }
  
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("ROBOT INIT...");
  display.display();
  delay(1000);

  // ESP32 LEDC API
  ledcAttach(IN1, pwmFreq, pwmResolution);
  ledcAttach(IN2, pwmFreq, pwmResolution);
  ledcAttach(IN3, pwmFreq, pwmResolution);
  ledcAttach(IN4, pwmFreq, pwmResolution);

  // Initialize I2C for VL53L0X
  Wire.begin(SDA_PIN, SCL_PIN);

  if (!lox.begin()) {
    Serial.println("❌ VL53L0X not detected");
    display.clearDisplay();
    display.setCursor(0, 0);
    display.println("ERROR:");
    display.println("VL53L0X FAILED");
    display.display();
    while (1);
  }

  // Initialize HuskyLens
  delay(1000);
  Serial.println("Initializing Huskylens...");
  
  display.clearDisplay();
  display.setCursor(0, 0);
  display.println("Init HuskyLens...");
  display.display();
  
  while (!huskylens.begin(Serial2)) {
    Serial.println("❌ Huskylens connection failed!");
    delay(1000);
  }
  
  huskylens.writeAlgorithm(ALGORITHM_TAG_RECOGNITION);
  Serial.println("✅ Huskylens connected - AprilTag mode active");
  Serial.println("✅ ESP32 Robot Ready");
  Serial.println("Tag 1 = Turn Left | Tag 2 = Turn Right | Tag 3 = Stop\n");

  display.clearDisplay();
  display.setCursor(0, 0);
  display.println("SYSTEM READY!");
  display.println("Tag1=LEFT");
  display.println("Tag2=RIGHT");
  display.println("Tag3=STOP");
  display.display();
  delay(2000);

  robotStatus = "READY";
  updateDisplay();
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
  robotStatus = "STOPPED";
}

void turnLeft() {
  Serial.println("🔄 Executing LEFT turn");
  robotStatus = "TURN LEFT";
  updateDisplay();
  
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
  robotStatus = "TURN RIGHT";
  updateDisplay();
  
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
    lidarDistance = measure.RangeMilliMeter;
    return measure.RangeMilliMeter;
  }
  lidarDistance = 9999;
  return 9999;
}

// ---------------- HUSKYLENS TAG DETECTION ----------------
int detectTag() {
  if (!huskylens.request()) {
    huskyStatus = "NO SIGNAL";
    return 0;
  }
  
  if (!huskylens.isLearned() || !huskylens.available()) {
    huskyStatus = "NO TAG";
    currentTagID = 0;
    tagX = 0;
    tagY = 0;
    return 0;
  }
  
  // Read first detected tag
  while (huskylens.available()) {
    HUSKYLENSResult result = huskylens.read();
    if (result.command == COMMAND_RETURN_BLOCK) {
      currentTagID = result.ID;
      tagX = result.xCenter;
      tagY = result.yCenter;
      
      huskyStatus = "TAG " + String(currentTagID);
      
      Serial.print("📷 Tag detected: ID = ");
      Serial.print(currentTagID);
      Serial.print(" at (");
      Serial.print(tagX);
      Serial.print(", ");
      Serial.print(tagY);
      Serial.println(")");
      
      return result.ID;
    }
  }
  
  huskyStatus = "NO TAG";
  return 0;
}

// ---------------- OLED DISPLAY UPDATE ----------------
void updateDisplay() {
  display.clearDisplay();
  
  // Title
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("=== ROBOT STATUS ===");
  
  // Robot Status
  display.setCursor(0, 12);
  display.print("Move: ");
  display.println(robotStatus);
  
  // Lidar Status
  display.setCursor(0, 24);
  display.print("Dist: ");
  if (lidarDistance >= 9999) {
    display.println("OUT OF RANGE");
  } else {
    display.print(lidarDistance);
    display.println(" mm");
  }
  
  // HuskyLens Status
  display.setCursor(0, 36);
  display.print("Husky: ");
  display.println(huskyStatus);
  
  // Tag Coordinates
  display.setCursor(0, 48);
  if (currentTagID > 0) {
    display.print("X:");
    display.print(tagX);
    display.print(" Y:");
    display.println(tagY);
  } else {
    display.println("X:--- Y:---");
  }
  
  // State indicator
  display.setCursor(0, 56);
  display.print("State:");
  switch(currentState) {
    case FOLLOW_LINE: display.print("FOLLOW"); break;
    case AVOID_OBSTACLE: display.print("AVOID"); break;
    case SEARCH_LINE: display.print("SEARCH"); break;
    case EXECUTE_TAG_COMMAND: display.print("EXEC"); break;
    case STOPPED: display.print("STOP"); break;
  }
  
  display.display();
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
        robotStatus = "OBSTACLE!";
        updateDisplay();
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
        robotStatus = "FWD";
        setLeftMotor(BASE_SPEED - 30, true);
        setRightMotor(BASE_SPEED + 30, true);
      } else {                // WHITE detected (off line)
        robotStatus = "ADJUST";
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
        robotStatus = "STOPPED";
        updateDisplay();
        currentState = STOPPED;
      }

      detectedTagID = 0;
      break;

    // ---------- AVOID OBSTACLE ----------
    case AVOID_OBSTACLE:

      stopMotors();
      robotStatus = "AVOIDING";
      updateDisplay();
      delay(300);

      // Try turning right first
      robotStatus = "TRY RIGHT";
      updateDisplay();
      setLeftMotor(TURN_SPEED, true);
      setRightMotor(TURN_SPEED, false);
      delay(400);

      stopMotors();
      delay(200);

      distance = readDistance();

      if (distance > OBSTACLE_CLEAR_DIST) {
        // Path is clear, move forward
        robotStatus = "CLEAR FWD";
        updateDisplay();
        setLeftMotor(BASE_SPEED, true);
        setRightMotor(BASE_SPEED, true);
        delay(500);
      } else {
        // Still blocked, try left
        robotStatus = "TRY LEFT";
        updateDisplay();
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

      robotStatus = "SEARCHING";
      // Rotate to find the line
      setLeftMotor(TURN_SPEED, false);
      setRightMotor(TURN_SPEED, true);

      if (digitalRead(IR_PIN) == LOW) {
        stopMotors();
        robotStatus = "LINE FOUND";
        updateDisplay();
        delay(200);
        currentState = FOLLOW_LINE;
        Serial.println("✅ Line found, resuming");
      }
      break;

    // ---------- STOPPED ----------
    case STOPPED:
      stopMotors();
      noTone(BUZZER_PIN);
      robotStatus = "STOPPED";
      // Robot stays stopped - could add restart logic if needed
      delay(1000);
      break;
  }

  // Update display every loop
  updateDisplay();
  delay(50); // Small delay for stability
}