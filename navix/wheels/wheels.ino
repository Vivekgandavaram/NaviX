#include <Arduino.h>

// ---------------- PIN DEFINITIONS ----------------
// Left Motor
#define IN1 2
#define IN2 4

// Right Motor
#define IN3 13
#define IN4 12

// ---------------- CONSTANTS ----------------
#define BASE_SPEED 150
#define TURN_SPEED 120

// ---------------- PWM SETTINGS ----------------
const int pwmFreq = 1000;
const int pwmResolution = 8;

// ---------------- SETUP ----------------
void setup() {
  Serial.begin(115200);
  
  // ESP32 LEDC API for motor control
  ledcAttach(IN1, pwmFreq, pwmResolution);
  ledcAttach(IN2, pwmFreq, pwmResolution);
  ledcAttach(IN3, pwmFreq, pwmResolution);
  ledcAttach(IN4, pwmFreq, pwmResolution);
  
  stopMotors();
  
  Serial.println("\n========================================");
  Serial.println("     ROBOT WHEEL TEST - WASD CONTROL");
  Serial.println("========================================");
  Serial.println("Commands:");
  Serial.println("  W = Forward");
  Serial.println("  A = Left");
  Serial.println("  S = Backward");
  Serial.println("  D = Right");
  Serial.println("  X = Stop");
  Serial.println("========================================\n");
  Serial.println("Ready! Send commands...\n");
}

// ---------------- MOTOR CONTROL FUNCTIONS ----------------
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

// ---------------- MOVEMENT FUNCTIONS ----------------
void moveForward() {
  Serial.println("⬆️  FORWARD - Both motors moving forward");
  setLeftMotor(BASE_SPEED, true);
  setRightMotor(BASE_SPEED, true);
}

void moveBackward() {
  Serial.println("⬇️  BACKWARD - Both motors reversing");
  setLeftMotor(BASE_SPEED, false);
  setRightMotor(BASE_SPEED, false);
}

void turnLeft() {
  Serial.println("⬅️  LEFT - Left motor reverse, Right motor forward");
  setLeftMotor(TURN_SPEED, false);
  setRightMotor(TURN_SPEED, true);
}

void turnRight() {
  Serial.println("➡️  RIGHT - Left motor forward, Right motor reverse");
  setLeftMotor(TURN_SPEED, true);
  setRightMotor(TURN_SPEED, false);
}

void stopRobot() {
  Serial.println("🛑 STOP - All motors halted");
  stopMotors();
}

// ---------------- MAIN LOOP ----------------
void loop() {
  if (Serial.available() > 0) {
    char command = Serial.read();
    
    // Clear any extra characters from buffer
    while(Serial.available() > 0) {
      Serial.read();
    }
    
    switch(command) {
      case 'w':
      case 'W':
        moveForward();
        break;
        
      case 's':
      case 'S':
        moveBackward();
        break;
        
      case 'a':
      case 'A':
        turnLeft();
        break;
        
      case 'd':
      case 'D':
        turnRight();
        break;
        
      case 'x':
      case 'X':
        stopRobot();
        break;
        
      case '\n':
      case '\r':
        // Ignore newline characters
        break;
        
      default:
        Serial.print("❌ Invalid command: '");
        Serial.print(command);
        Serial.println("' - Use W/A/S/D/X");
        break;
    }
  }
}