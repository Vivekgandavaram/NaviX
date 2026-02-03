#include "HUSKYLENS.h"

// Initialize Huskylens with Serial2
HUSKYLENS huskylens;

// Define serial pins for ESP32
#define RX_PIN 16
#define TX_PIN 17

void setup() {
  Serial.begin(115200);
  Serial2.begin(9600, SERIAL_8N1, RX_PIN, TX_PIN);
  
  delay(1000);
  Serial.println("Initializing Huskylens...");
  
  // Connect to Huskylens
  while (!huskylens.begin(Serial2)) {
    Serial.println("Huskylens connection failed! Check wiring.");
    delay(1000);
  }
  
  Serial.println("Huskylens connected successfully!");
  
  // Set algorithm to Tag Recognition (AprilTag)
  huskylens.writeAlgorithm(ALGORITHM_TAG_RECOGNITION);
  Serial.println("Algorithm set to Tag Recognition (AprilTag)");
  Serial.println("\nPlace AprilTags in view of the camera...\n");
}

void loop() {
  // Request data from Huskylens
  if (!huskylens.request()) {
    Serial.println("Failed to request data");
    delay(100);
    return;
  }
  
  // Check if any tags are detected
  if (!huskylens.isLearned()) {
    Serial.println("No AprilTags detected");
    delay(500);
    return;
  }
  
  // Check for blocks (detected tags)
  if (huskylens.available()) {
    Serial.println("=== AprilTags Detected ===");
    
    // Read all detected blocks
    while (huskylens.available()) {
      HUSKYLENSResult result = huskylens.read();
      
      if (result.command == COMMAND_RETURN_BLOCK) {
        // Block data contains tag information
        Serial.print("Tag ID: ");
        Serial.println(result.ID);
        
        Serial.print("Position - X: ");
        Serial.print(result.xCenter);
        Serial.print(", Y: ");
        Serial.println(result.yCenter);
        
        Serial.print("Size - Width: ");
        Serial.print(result.width);
        Serial.print(", Height: ");
        Serial.println(result.height);
        
        // Calculate distance estimation (larger size = closer)
        float estimatedDistance = 1000.0 / result.width; // Simple approximation
        Serial.print("Estimated Distance: ");
        Serial.print(estimatedDistance);
        Serial.println(" (arbitrary units)");
        
        Serial.println("---");
      }
    }
    Serial.println();
  }
  
  delay(200); // Adjust polling rate as needed
}

// Optional: Function to check for specific tag ID
bool isTagDetected(int targetID) {
  if (!huskylens.request() || !huskylens.available()) {
    return false;
  }
  
  while (huskylens.available()) {
    HUSKYLENSResult result = huskylens.read();
    if (result.command == COMMAND_RETURN_BLOCK && result.ID == targetID) {
      return true;
    }
  }
  return false;
}

// Optional: Get tag position
bool getTagPosition(int targetID, int &x, int &y) {
  if (!huskylens.request() || !huskylens.available()) {
    return false;
  }
  
  while (huskylens.available()) {
    HUSKYLENSResult result = huskylens.read();
    if (result.command == COMMAND_RETURN_BLOCK && result.ID == targetID) {
      x = result.xCenter;
      y = result.yCenter;
      return true;
    }
  }
  return false;
}