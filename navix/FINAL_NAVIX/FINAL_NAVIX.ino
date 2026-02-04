#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "Adafruit_VL53L0X.h"
#include "HUSKYLENS.h"
#include <WiFi.h>
#include <WebServer.h>

// ---------------- WIFI CREDENTIALS ----------------
const char* ssid = "______";//ENTER YOUR  WIFI SSID
const char* password = "_____";//ENTER YOUR  WIFI PASSWORD

WebServer server(80);

// ---------------- OLED DEFINITIONS ----------------
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_DC     25
#define OLED_CS     26
#define OLED_RESET  27

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &SPI, OLED_DC, OLED_RESET, OLED_CS);

// ---------------- PIN DEFINITIONS ----------------
// IMPORTANT: IR Sensors have INVERTED LOGIC
// HIGH = BLACK (on line)
// LOW = WHITE (off line)
#define IN1 2
#define IN2 4
#define IN3 13
#define IN4 12
#define HUSKY_RX 16
#define HUSKY_TX 17
#define IR_LEFT_PIN 5
#define IR_RIGHT_PIN 15
#define BUZZER_PIN 33
#define SDA_PIN 21
#define SCL_PIN 22

// ---------------- CONSTANTS ----------------
#define BASE_SPEED 120
#define TURN_SPEED 90
#define OBSTACLE_STOP_DIST 250
#define OBSTACLE_CLEAR_DIST 400

// Line following precision
#define LINE_FOLLOW_SPEED_DIFF 20   // Speed difference for gentle correction
#define LINE_CORRECT_SPEED_DIFF 40  // Speed difference for stronger correction

// ---------------- OBJECTS ----------------
Adafruit_VL53L0X lox = Adafruit_VL53L0X();
HUSKYLENS huskylens;

// ---------------- JUNCTION MAP ----------------
// Map structure: from each position, which tag leads to which direction
struct JunctionMap {
  char position;
  int tagForward;    // Tag to continue forward
  int tagLeft;       // Tag to turn left
  int tagRight;      // Tag to turn right
  int tagBack;       // Tag to go back
};

// Based on your image:
// J1 has tags: 2, 3, 4, 5
// J2 has tags: 6, 7, 8, 9
// J3 has tags: 10, 11, 12, 13

JunctionMap junctions[] = {
  // At START (going up to J1)
  {'S', 2, 5, 3, 4},  // Forward=2(to J2), Left=5(to C), Right=3(to A), Back=4
  
  // At J1 (from different directions)
  {'1', 2, 5, 3, 4},  // Same as above
  
  // At J2 (tags 6,7,8,9)
  {'2', 10, 8, 7, 9}, // Forward=10(to J3), Left=8(to D), Right=7(to B), Back=9(to J1)
  
  // At J3 (tags 10,11,12,13)
  {'3', 0, 12, 11, 13} // Forward=none, Left=12(to F), Right=11(to E), Back=13(to J2)
};

// ---------------- PATH PLANNING ----------------
struct PathNode {
  char from;
  char to;
  int requiredTag;
  char direction; // 'F'=forward, 'L'=left, 'R'=right, 'B'=back
};

// Based on uploaded image - EXACT tag positions:
// Robot starts from BOTTOM moving UP
// J1 (bottom): 4(top-left), 3(top-right), 5(bottom-left), 2(bottom-right)
// J2 (middle): 8(top-left), 7(top-right), 9(bottom-left), 6(bottom-right)
// J3 (top): 12(left), 11(right), 13(bottom-left), 10(bottom-right)

// Predefined paths from START to each destination
PathNode pathFromStart[][5] = {
  // Path to A: At J1, take tag 3 (top-right = turn right to A)
  {{'S', '1', 3, 'R'}, {'1', 'A', 0, 'F'}, {0, 0, 0, 0}},
  
  // Path to B: At J1, continue forward (between tags) -> at J2, take tag 7 (top-right = turn right to B)
  {{'S', '1', 0, 'F'}, {'1', '2', 7, 'R'}, {'2', 'B', 0, 'F'}, {0, 0, 0, 0}},
  
  // Path to C: At J1, take tag 4 (top-left = turn left to C)
  {{'S', '1', 4, 'L'}, {'1', 'C', 0, 'F'}, {0, 0, 0, 0}},
  
  // Path to D: At J1, forward -> at J2, take tag 8 (top-left = turn left to D)
  {{'S', '1', 0, 'F'}, {'1', '2', 8, 'L'}, {'2', 'D', 0, 'F'}, {0, 0, 0, 0}},
  
  // Path to E: At J1, forward -> at J2, forward -> at J3, take tag 11 (right to E)
  {{'S', '1', 0, 'F'}, {'1', '2', 0, 'F'}, {'2', '3', 11, 'R'}, {'3', 'E', 0, 'F'}, {0, 0, 0, 0}},
  
  // Path to F: At J1, forward -> at J2, forward -> at J3, take tag 12 (left to F)
  {{'S', '1', 0, 'F'}, {'1', '2', 0, 'F'}, {'2', '3', 12, 'L'}, {'3', 'F', 0, 'F'}, {0, 0, 0, 0}}
};

// ---------------- STATE MACHINE ----------------
enum State {
  WAITING_DESTINATION,
  FOLLOW_LINE,
  AT_JUNCTION,
  EXECUTE_TURN,
  AVOID_OBSTACLE,
  SEARCH_LINE,
  REACHED_DESTINATION
};

State currentState = WAITING_DESTINATION;

// ---------------- NAVIGATION VARIABLES ----------------
char destination = 'X';  // User's destination (A, B, C, D, E, F)
int currentPathIndex = 0;
PathNode* currentPath = nullptr;
int pathLength = 0;
bool onFinalSegment = false;  // True when following line to final destination
unsigned long finalSegmentStartTime = 0;  // Track time on final segment
bool lineLost = false;  // Track if line is lost
unsigned long lineLostTime = 0;  // When line was lost

String robotStatus = "INIT";
int lidarDistance = 0;
String huskyStatus = "NO TAG";
int currentTagID = 0;
int tagX = 0;
int tagY = 0;
int irLeftState = LOW;   // LOW = WHITE (off line) initially
int irRightState = LOW;  // LOW = WHITE (off line) initially

// Detected tags at junction
int detectedTags[4] = {0, 0, 0, 0};
int numTagsDetected = 0;

// ---------------- PWM SETTINGS ----------------
const int pwmFreq = 1000;
const int pwmResolution = 8;

// ---------------- WEB SERVER FUNCTIONS ----------------
void handleRoot() {
  String html = "<!DOCTYPE html><html><head>";
  html += "<meta name='viewport' content='width=device-width, initial-scale=1.0'>";
  html += "<style>";
  html += "body { font-family: Arial; margin: 20px; background: #f0f0f0; }";
  html += ".container { max-width: 600px; margin: auto; background: white; padding: 20px; border-radius: 10px; box-shadow: 0 2px 10px rgba(0,0,0,0.1); }";
  html += "h1 { color: #333; text-align: center; }";
  html += ".status { background: #e3f2fd; padding: 15px; border-radius: 5px; margin: 10px 0; }";
  html += ".destination { background: #fff3e0; padding: 15px; border-radius: 5px; margin: 10px 0; }";
  html += "button { width: 80px; height: 80px; margin: 5px; font-size: 24px; font-weight: bold; ";
  html += "background: #4CAF50; color: white; border: none; border-radius: 10px; cursor: pointer; }";
  html += "button:hover { background: #45a049; }";
  html += ".btn-grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 10px; justify-items: center; }";
  html += "</style></head><body>";
  html += "<div class='container'>";
  html += "<h1>🤖 Robot Navigation Control</h1>";
  
  html += "<div class='status'>";
  html += "<h3>Current Status</h3>";
  html += "<p><strong>State:</strong> " + robotStatus + "</p>";
  html += "<p><strong>Destination:</strong> " + String(destination == 'X' ? "Not Set" : String(destination)) + "</p>";
  html += "<p><strong>Distance:</strong> " + String(lidarDistance) + " mm</p>";
  html += "<p><strong>Tag Status:</strong> " + huskyStatus + "</p>";
  html += "<p><strong>IR Left:</strong> " + String(irLeftState == HIGH ? "BLACK" : "WHITE") + " | ";
  html += "<strong>IR Right:</strong> " + String(irRightState == HIGH ? "BLACK" : "WHITE") + "</p>";
  html += "</div>";
  
  html += "<div class='destination'>";
  html += "<h3>Select Destination</h3>";
  html += "<div class='btn-grid'>";
  html += "<button onclick=\"setDest('A')\">A</button>";
  html += "<button onclick=\"setDest('B')\">B</button>";
  html += "<button onclick=\"setDest('C')\">C</button>";
  html += "<button onclick=\"setDest('D')\">D</button>";
  html += "<button onclick=\"setDest('E')\">E</button>";
  html += "<button onclick=\"setDest('F')\">F</button>";
  html += "</div></div>";
  
  html += "<script>";
  html += "function setDest(dest) {";
  html += "  fetch('/setDestination?dest=' + dest).then(() => {";
  html += "    alert('Destination set to: ' + dest);";
  html += "    setTimeout(() => location.reload(), 500);";
  html += "  });";
  html += "}";
  html += "setInterval(() => location.reload(), 3000);";
  html += "</script>";
  
  html += "</div></body></html>";
  
  server.send(200, "text/html", html);
}

void handleSetDestination() {
  if (server.hasArg("dest")) {
    String destStr = server.arg("dest");
    destination = destStr.charAt(0);
    
    Serial.println("🎯 Destination set to: " + String(destination));
    
    // Load the path
    loadPath(destination);
    
    if (currentPath != nullptr) {
      currentState = FOLLOW_LINE;
      robotStatus = "TO " + String(destination);
      server.send(200, "text/plain", "Destination set: " + String(destination));
    } else {
      server.send(400, "text/plain", "Invalid destination");
    }
  } else {
    server.send(400, "text/plain", "Missing destination parameter");
  }
}

void handleStatus() {
  String json = "{";
  json += "\"status\":\"" + robotStatus + "\",";
  json += "\"destination\":\"" + String(destination) + "\",";
  json += "\"distance\":" + String(lidarDistance) + ",";
  json += "\"huskyStatus\":\"" + huskyStatus + "\",";
  json += "\"tagID\":" + String(currentTagID) + ",";
  json += "\"tagX\":" + String(tagX) + ",";
  json += "\"tagY\":" + String(tagY);
  json += "}";
  
  server.send(200, "application/json", json);
}

// ---------------- PATH LOADING ----------------
void loadPath(char dest) {
  currentPathIndex = 0;
  onFinalSegment = false;  // Reset final segment flag
  
  switch(dest) {
    case 'A':
      currentPath = pathFromStart[0];
      pathLength = 2;  // Turn right at J1, then follow to A
      break;
    case 'B':
      currentPath = pathFromStart[1];
      pathLength = 3;  // Forward to J2, turn right, follow to B
      break;
    case 'C':
      currentPath = pathFromStart[2];
      pathLength = 2;  // Turn left at J1, then follow to C
      break;
    case 'D':
      currentPath = pathFromStart[3];
      pathLength = 3;  // Forward to J2, turn left, follow to D
      break;
    case 'E':
      currentPath = pathFromStart[4];
      pathLength = 4;  // Forward to J2, forward to J3, turn right, follow to E
      break;
    case 'F':
      currentPath = pathFromStart[5];
      pathLength = 4;  // Forward to J2, forward to J3, turn left, follow to F
      break;
    default:
      currentPath = nullptr;
      pathLength = 0;
      Serial.println("❌ Invalid destination");
      return;
  }
  
  Serial.println("✅ Path loaded for destination: " + String(dest));
  Serial.println("📍 Path length: " + String(pathLength) + " segments");
}

// ---------------- SETUP ----------------
void setup() {
  Serial.begin(115200);
  Serial2.begin(9600, SERIAL_8N1, HUSKY_RX, HUSKY_TX);

  pinMode(IR_LEFT_PIN, INPUT);
  pinMode(IR_RIGHT_PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // Initialize OLED
  SPI.begin();
  if(!display.begin(SSD1306_SWITCHCAPVCC)) {
    Serial.println(F("❌ SSD1306 failed"));
    while(1);
  }
  
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("ROBOT INIT...");
  display.display();
  delay(1000);

  // Motor PWM setup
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
  while (!huskylens.begin(Serial2)) {
    Serial.println("❌ Huskylens connection failed!");
    delay(1000);
  }
  huskylens.writeAlgorithm(ALGORITHM_TAG_RECOGNITION);
  Serial.println("✅ Huskylens connected");

  // Connect to WiFi
  display.clearDisplay();
  display.setCursor(0, 0);
  display.println("Connecting WiFi...");
  display.display();
  
  WiFi.begin(ssid, password);
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 20) {
    delay(500);
    Serial.print(".");
    attempts++;
  }
  
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n✅ WiFi Connected!");
    Serial.print("📡 IP Address: ");
    Serial.println(WiFi.localIP());
    
    display.clearDisplay();
    display.setCursor(0, 0);
    display.println("WiFi Connected!");
    display.println(WiFi.localIP());
    display.display();
    delay(2000);
  } else {
    Serial.println("\n❌ WiFi Connection Failed");
    display.clearDisplay();
    display.setCursor(0, 0);
    display.println("WiFi Failed!");
    display.display();
  }

  // Setup web server
  server.on("/", handleRoot);
  server.on("/setDestination", handleSetDestination);
  server.on("/status", handleStatus);
  server.begin();
  
  Serial.println("✅ Web Server Started");
  Serial.println("🌐 Open browser and go to: http://" + WiFi.localIP().toString());
  
  robotStatus = "WAIT DEST";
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
}

void turnLeft90() {
  Serial.println("🔄 Turn LEFT 90°");
  stopMotors();
  delay(200);
  setLeftMotor(TURN_SPEED, false);
  setRightMotor(TURN_SPEED, true);
  delay(15000);
  stopMotors();
  delay(200);
}

void turnRight90() {
  Serial.println("🔄 Turn RIGHT 90°");
  stopMotors();
  delay(200);
  setLeftMotor(TURN_SPEED, true);
  setRightMotor(TURN_SPEED, false);
  delay(15000);
  stopMotors();
  delay(200);
}

void moveForward() {
  setLeftMotor(BASE_SPEED, true);
  setRightMotor(BASE_SPEED, true);
}

// ---------------- SENSOR FUNCTIONS ----------------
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

void scanForTags() {
  numTagsDetected = 0;
  for (int i = 0; i < 4; i++) {
    detectedTags[i] = 0;
  }
  
  Serial.println("🔍 Starting comprehensive tag scan...");
  
  // Scan for 3 seconds to detect all tags at junction
  unsigned long startTime = millis();
  while (millis() - startTime < 3000) {
    if (huskylens.request() && huskylens.available()) {
      while (huskylens.available()) {
        HUSKYLENSResult result = huskylens.read();
        if (result.command == COMMAND_RETURN_BLOCK) {
          // Check if this tag is already detected
          bool alreadyDetected = false;
          for (int i = 0; i < numTagsDetected; i++) {
            if (detectedTags[i] == result.ID) {
              alreadyDetected = true;
              break;
            }
          }
          
          if (!alreadyDetected && numTagsDetected < 4) {
            detectedTags[numTagsDetected] = result.ID;
            numTagsDetected++;
            Serial.println("📷 Detected Tag ID: " + String(result.ID) + 
                          " at X:" + String(result.xCenter) + 
                          " Y:" + String(result.yCenter));
          }
        }
      }
    }
    delay(100);
  }
  
  Serial.println("✅ Scan complete. Total tags detected: " + String(numTagsDetected));
  Serial.print("📋 Detected tags: ");
  for (int i = 0; i < numTagsDetected; i++) {
    Serial.print(detectedTags[i]);
    if (i < numTagsDetected - 1) Serial.print(", ");
  }
  Serial.println();
  
  huskyStatus = String(numTagsDetected) + " TAGS";
}

int getNextTagToFollow() {
  if (currentPath == nullptr || currentPathIndex >= pathLength) {
    return -1;
  }
  
  return currentPath[currentPathIndex].requiredTag;
}

// ---------------- DISPLAY UPDATE ----------------
void updateDisplay() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("=== NAV SYSTEM ===");
  
  display.setCursor(0, 12);
  display.print("Status: ");
  display.println(robotStatus);
  
  display.setCursor(0, 24);
  display.print("Dest: ");
  display.print(destination == 'X' ? "NONE" : String(destination));
  display.print(" Tags:");
  display.println(huskyStatus);
  
  display.setCursor(0, 36);
  display.print("Dist: ");
  if (lidarDistance >= 9999) {
    display.println("OUT");
  } else {
    display.print(lidarDistance);
    display.println("mm");
  }
  
  display.setCursor(0, 48);
  display.print("IR_L:");
  display.print(digitalRead(IR_LEFT_PIN) == HIGH ? "BLK" : "WHT");
  display.print(" R:");
  display.println(digitalRead(IR_RIGHT_PIN) == HIGH ? "BLK" : "WHT");
  
  display.setCursor(0, 56);
  display.print("IP:");
  display.println(WiFi.localIP().toString().substring(10)); // Show last part
  
  display.display();
}

// ---------------- MAIN LOOP ----------------
void loop() {
  server.handleClient();
  
  int irLeft = digitalRead(IR_LEFT_PIN);
  int irRight = digitalRead(IR_RIGHT_PIN);
  int distance = readDistance();

  // Store IR states for display
  irLeftState = irLeft;
  irRightState = irRight;

  // Buzzer for obstacles
  if (distance < OBSTACLE_STOP_DIST) {
    tone(BUZZER_PIN, 2000);
  } else {
    noTone(BUZZER_PIN);
  }

  // Debug output
  Serial.print("IR_L: ");
  Serial.print(irLeft == HIGH ? "BLACK" : "WHITE");
  Serial.print(" | IR_R: ");
  Serial.print(irRight == HIGH ? "BLACK" : "WHITE");
  Serial.print(" | Dist: ");
  Serial.print(distance);
  Serial.print("mm | State: ");
  Serial.println(robotStatus);

  switch (currentState) {

    // ---------- WAITING FOR DESTINATION ----------
    case WAITING_DESTINATION:
      stopMotors();
      robotStatus = "WAIT DEST";
      // State changes when user sets destination via web
      break;

    // ---------- FOLLOW LINE ----------
    case FOLLOW_LINE:
      // Check for obstacle
      if (distance < OBSTACLE_STOP_DIST) {
        stopMotors();
        robotStatus = "OBSTACLE!";
        currentState = AVOID_OBSTACLE;
        break;
      }

      // If on final segment, check if we've been following for enough time or reached end
      if (onFinalSegment) {
        // After 5 seconds on final segment, assume we reached destination
        if (millis() - finalSegmentStartTime > 5000) {
          Serial.println("⏱️ Time limit reached on final segment");
          currentState = REACHED_DESTINATION;
          break;
        }
        
        // If both sensors lose the line completely, we might be at destination
        if (irLeft == LOW && irRight == LOW) {
          // Both off line - could be end of path
          stopMotors();
          delay(500);
          // Check again
          if (digitalRead(IR_LEFT_PIN) == LOW && digitalRead(IR_RIGHT_PIN) == LOW) {
            Serial.println("🏁 End of line detected - reached destination");
            currentState = REACHED_DESTINATION;
            break;
          }
        }
      }

      // Quick tag count check to see if we're approaching a junction
      {
        int quickTagCount = 0;
        if (huskylens.request() && huskylens.available()) {
          while (huskylens.available()) {
            HUSKYLENSResult result = huskylens.read();
            if (result.command == COMMAND_RETURN_BLOCK) {
              quickTagCount++;
            }
          }
        }
        
        // Only stop at junction if NOT on final segment
        if (quickTagCount >= 3 && !onFinalSegment) {
          stopMotors();
          delay(300);
          currentState = AT_JUNCTION;
          break;
        }
      }

      // Precise line following with dual IR sensors
      // HIGH = BLACK (on line), LOW = WHITE (off line) - INVERTED LOGIC
      if (irLeft == HIGH && irRight == HIGH) {
        // Both sensors on black line - go straight
        setLeftMotor(BASE_SPEED, true);
        setRightMotor(BASE_SPEED, true);
        robotStatus = onFinalSegment ? "TO " + String(destination) : "STRAIGHT";
      } 
      else if (irLeft == HIGH && irRight == LOW) {
        // Left on black, right on white - turn slightly left
        setLeftMotor(BASE_SPEED - LINE_FOLLOW_SPEED_DIFF, true);
        setRightMotor(BASE_SPEED + LINE_FOLLOW_SPEED_DIFF, true);
        robotStatus = onFinalSegment ? "TO " + String(destination) : "ADJ LEFT";
      } 
      else if (irLeft == LOW && irRight == HIGH) {
        // Left on white, right on black - turn slightly right
        setLeftMotor(BASE_SPEED + LINE_FOLLOW_SPEED_DIFF, true);
        setRightMotor(BASE_SPEED - LINE_FOLLOW_SPEED_DIFF, true);
        robotStatus = onFinalSegment ? "TO " + String(destination) : "ADJ RIGHT";
      } 
      else {
        // Both sensors off line (both LOW = both WHITE)
        if (!onFinalSegment) {
          // Not on final segment - search for line
          setLeftMotor(BASE_SPEED + LINE_CORRECT_SPEED_DIFF, true);
          setRightMotor(BASE_SPEED - LINE_CORRECT_SPEED_DIFF, true);
          robotStatus = "SEARCHING";
        } else {
          // On final segment and lost line - might be at destination
          stopMotors();
          delay(500);
          currentState = REACHED_DESTINATION;
        }
      }
      break;

    // ---------- AT JUNCTION ----------
    case AT_JUNCTION:
      {
        stopMotors();
        robotStatus = "AT JUNCT";
        updateDisplay();
        delay(500);

        // Scan for all 4 tags at junction - keep scanning until we get all 4
        Serial.println("🔍 Scanning for all 4 tags at junction...");
        scanForTags();
        
        // If we don't have 4 tags, scan again
        int scanAttempts = 0;
        while (numTagsDetected < 4 && scanAttempts < 3) {
          Serial.println("⚠️ Only " + String(numTagsDetected) + " tags detected. Scanning again...");
          delay(500);
          scanForTags();
          scanAttempts++;
        }
        
        if (numTagsDetected < 4) {
          Serial.println("⚠️ Warning: Only detected " + String(numTagsDetected) + " tags at junction");
        } else {
          Serial.println("✅ All 4 tags detected!");
        }

        // Get which tag we need to follow
        int targetTag = getNextTagToFollow();
        
        if (targetTag == -1) {
          // Reached destination
          currentState = REACHED_DESTINATION;
          break;
        }

        // If targetTag is 0, it means just go straight through junction
        if (targetTag == 0) {
          Serial.println("➡️ Going straight through junction");
          currentState = EXECUTE_TURN;  // Will execute 'F' (forward)
          break;
        }

        // Check if target tag was detected
        bool foundTarget = false;
        for (int i = 0; i < numTagsDetected; i++) {
          if (detectedTags[i] == targetTag) {
            foundTarget = true;
            currentTagID = targetTag;
            break;
          }
        }

        if (foundTarget) {
          Serial.println("✅ Found target tag: " + String(targetTag));
          Serial.println("🎯 Direction: " + String(currentPath[currentPathIndex].direction));
          currentState = EXECUTE_TURN;
        } else {
          Serial.println("❌ Target tag " + String(targetTag) + " not found!");
          currentState = SEARCH_LINE;
        }
      }
      break;

    // ---------- EXECUTE TURN ----------
    case EXECUTE_TURN:
      {
        char dir = currentPath[currentPathIndex].direction;
        
        switch(dir) {
          case 'L':
            Serial.println("🔄 Executing precise LEFT turn on black line");
            robotStatus = "TURN LEFT";
            updateDisplay();
            
            // Move forward a bit to position on junction center
            setLeftMotor(BASE_SPEED, true);
            setRightMotor(BASE_SPEED, true);
            delay(300);
            stopMotors();
            delay(200);
            
            // Turn left while staying on black line
            setLeftMotor(TURN_SPEED, false);
            setRightMotor(TURN_SPEED, true);
            delay(600);
            stopMotors();
            delay(200);
            break;
            
          case 'R':
            Serial.println("🔄 Executing precise RIGHT turn on black line");
            robotStatus = "TURN RIGHT";
            updateDisplay();
            
            // Move forward a bit to position on junction center
            setLeftMotor(BASE_SPEED, true);
            setRightMotor(BASE_SPEED, true);
            delay(300);
            stopMotors();
            delay(200);
            
            // Turn right while staying on black line
            setLeftMotor(TURN_SPEED, true);
            setRightMotor(TURN_SPEED, false);
            delay(600);
            stopMotors();
            delay(200);
            break;
            
          case 'F':
            Serial.println("➡️ Continuing FORWARD on black line");
            robotStatus = "GO FWD";
            updateDisplay();
            
            // Just move forward on the line through junction
            setLeftMotor(BASE_SPEED, true);
            setRightMotor(BASE_SPEED, true);
            delay(800);
            stopMotors();
            delay(200);
            break;
        }

        currentPathIndex++;
        
        // Check if this was the last path segment
        if (currentPathIndex >= pathLength) {
          Serial.println("🎯 Reached final destination: " + String(destination));
          currentState = REACHED_DESTINATION;
        } else {
          // Check if next segment has requiredTag = 0 (meaning just follow line to end)
          if (currentPath[currentPathIndex].requiredTag == 0) {
            Serial.println("📍 Final segment: Following line to destination " + String(destination));
            robotStatus = "TO " + String(destination);
            onFinalSegment = true;
            finalSegmentStartTime = millis();
            updateDisplay();
            currentState = SEARCH_LINE;  // Find line and follow to destination
          } else {
            // More junctions ahead
            onFinalSegment = false;
            currentState = SEARCH_LINE;
          }
        }
      }
      break;

    // ---------- AVOID OBSTACLE ----------
    case AVOID_OBSTACLE:
      stopMotors();
      delay(300);

      // Try right
      setLeftMotor(TURN_SPEED, true);
      setRightMotor(TURN_SPEED, false);
      delay(400);
      stopMotors();
      delay(200);

      distance = readDistance();
      if (distance > OBSTACLE_CLEAR_DIST) {
        moveForward();
        delay(500);
      } else {
        // Try left
        setLeftMotor(TURN_SPEED, false);
        setRightMotor(TURN_SPEED, true);
        delay(800);
        moveForward();
        delay(500);
      }

      stopMotors();
      currentState = SEARCH_LINE;
      break;

    // ---------- SEARCH LINE ----------
    case SEARCH_LINE:
      robotStatus = "SEARCHING";
      updateDisplay();
      
      // Rotate slowly to find the line
      setLeftMotor(TURN_SPEED - 20, false);
      setRightMotor(TURN_SPEED - 20, true);

      // Check if either sensor found the black line (HIGH = BLACK)
      if (digitalRead(IR_LEFT_PIN) == HIGH || digitalRead(IR_RIGHT_PIN) == HIGH) {
        stopMotors();
        robotStatus = "LINE FOUND";
        updateDisplay();
        Serial.println("✅ Black line found, resuming precise following");
        delay(300);
        
        // Move forward a bit to get both sensors on the line
        setLeftMotor(BASE_SPEED, true);
        setRightMotor(BASE_SPEED, true);
        delay(200);
        stopMotors();
        delay(200);
        
        currentState = FOLLOW_LINE;
      }
      break;

    // ---------- REACHED DESTINATION ----------
    case REACHED_DESTINATION:
      stopMotors();
      noTone(BUZZER_PIN);
      robotStatus = "AT " + String(destination);
      Serial.println("🎉 REACHED DESTINATION: " + String(destination));
      
      // Beep celebration
      for (int i = 0; i < 3; i++) {
        tone(BUZZER_PIN, 1000);
        delay(200);
        noTone(BUZZER_PIN);
        delay(200);
      }
      
      // Reset for next destination
      destination = 'X';
      currentPath = nullptr;
      currentPathIndex = 0;
      onFinalSegment = false;
      currentState = WAITING_DESTINATION;
      break;
  }

  updateDisplay();
  delay(50);
}
