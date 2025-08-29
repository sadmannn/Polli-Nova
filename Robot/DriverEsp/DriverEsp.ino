/*
 * Polli Nova Robot - Motor Driver ESP32 (Simple Version)
 * WRO 2025 - Space Pollination Robot
 * 
 * Controls 4 x 12V gear motors using 4 x BTS7960 motor drivers
 * Simple movement functions for prototype
 * 
 * Motor Layout:
 * Motor 1: Front Left    Motor 2: Front Right
 * Motor 3: Rear Left     Motor 4: Rear Right
 */

// ===== BTS7960 PIN DEFINITIONS =====
// Motor 1 - Front Left
#define M1_RPWM  2   // Right PWM (Forward)
#define M1_LPWM  4   // Left PWM (Backward)
#define M1_REN   16  // Right Enable
#define M1_LEN   17  // Left Enable

// Motor 2 - Front Right
#define M2_RPWM  5   
#define M2_LPWM  18  
#define M2_REN   19  
#define M2_LEN   21  

// Motor 3 - Rear Left
#define M3_RPWM  22  
#define M3_LPWM  23  
#define M3_REN   25  
#define M3_LEN   26  

// Motor 4 - Rear Right
#define M4_RPWM  27  
#define M4_LPWM  14  
#define M4_REN   12  
#define M4_LEN   13  

// Status LED
#define STATUS_LED 15

// ===== GLOBAL VARIABLES =====
String receivedCommand = "";

// Motor direction fix - set to true if right side motors are wired in reverse
bool reverseRightMotors = true;

void setup() {
  Serial.begin(9600);
  
  // Initialize all motor pins
  setupMotorPins();
  
  // Status LED
  pinMode(STATUS_LED, OUTPUT);
  digitalWrite(STATUS_LED, HIGH);
  
  // Stop all motors on startup
  stopAllMotors();
  
  Serial.println("Motor Driver Ready!");
  
  // Startup blink
  for (int i = 0; i < 3; i++) {
    digitalWrite(STATUS_LED, LOW);
    delay(200);
    digitalWrite(STATUS_LED, HIGH);
    delay(200);
  }
}

void loop() {
  // Listen for commands from Main ESP32
  if (Serial.available()) {
    receivedCommand = Serial.readStringUntil('\n');
    receivedCommand.trim();
    
    processCommand(receivedCommand);
  }
  
  delay(10);
}

void setupMotorPins() {
  // Set all pins as outputs
  pinMode(M1_RPWM, OUTPUT); pinMode(M1_LPWM, OUTPUT);
  pinMode(M1_REN, OUTPUT);  pinMode(M1_LEN, OUTPUT);
  
  pinMode(M2_RPWM, OUTPUT); pinMode(M2_LPWM, OUTPUT);
  pinMode(M2_REN, OUTPUT);  pinMode(M2_LEN, OUTPUT);
  
  pinMode(M3_RPWM, OUTPUT); pinMode(M3_LPWM, OUTPUT);
  pinMode(M3_REN, OUTPUT);  pinMode(M3_LEN, OUTPUT);
  
  pinMode(M4_RPWM, OUTPUT); pinMode(M4_LPWM, OUTPUT);
  pinMode(M4_REN, OUTPUT);  pinMode(M4_LEN, OUTPUT);
  
  // Enable all motors (BTS7960 needs enable pins HIGH)
  digitalWrite(M1_REN, HIGH); digitalWrite(M1_LEN, HIGH);
  digitalWrite(M2_REN, HIGH); digitalWrite(M2_LEN, HIGH);
  digitalWrite(M3_REN, HIGH); digitalWrite(M3_LEN, HIGH);
  digitalWrite(M4_REN, HIGH); digitalWrite(M4_LEN, HIGH);
}

void processCommand(String command) {
  Serial.println("Received: " + command);
  
  if (command.startsWith("FORWARD:")) {
    int speed = command.substring(8).toInt();
    moveForward(speed);
  }
  else if (command.startsWith("BACKWARD:")) {
    int speed = command.substring(9).toInt();
    moveBackward(speed);
  }
  else if (command.startsWith("LEFT:")) {
    int speed = command.substring(5).toInt();
    turnLeft(speed);
  }
  else if (command.startsWith("RIGHT:")) {
    int speed = command.substring(6).toInt();
    turnRight(speed);
  }
  else if (command.startsWith("ROTATE_LEFT:")) {
    int speed = command.substring(12).toInt();
    rotateLeft(speed);
  }
  else if (command.startsWith("ROTATE_RIGHT:")) {
    int speed = command.substring(13).toInt();
    rotateRight(speed);
  }
  else if (command.startsWith("STOP") || command.startsWith("EMERGENCY_STOP")) {
    stopAllMotors();
  }
  else if (command.startsWith("INIT")) {
    Serial.println("Motor controller initialized");
  }
}

// ===== MOVEMENT FUNCTIONS =====
void moveForward(int speed) {
  // All motors forward (with right side correction if needed)
  setMotor(M1_RPWM, M1_LPWM, speed);  // Front Left forward
  
  if (reverseRightMotors) {
    setMotor(M2_LPWM, M2_RPWM, speed);  // Front Right forward (reversed)
    setMotor(M4_LPWM, M4_RPWM, speed);  // Rear Right forward (reversed)
  } else {
    setMotor(M2_RPWM, M2_LPWM, speed);  // Front Right forward (normal)
    setMotor(M4_RPWM, M4_LPWM, speed);  // Rear Right forward (normal)
  }
  
  setMotor(M3_RPWM, M3_LPWM, speed);  // Rear Left forward
  
  Serial.println("Moving Forward - Speed: " + String(speed));
}

void moveBackward(int speed) {
  // All motors backward (with right side correction if needed)
  setMotor(M1_LPWM, M1_RPWM, speed);  // Front Left backward
  
  if (reverseRightMotors) {
    setMotor(M2_RPWM, M2_LPWM, speed);  // Front Right backward (reversed)
    setMotor(M4_RPWM, M4_LPWM, speed);  // Rear Right backward (reversed)
  } else {
    setMotor(M2_LPWM, M2_RPWM, speed);  // Front Right backward (normal)
    setMotor(M4_LPWM, M4_RPWM, speed);  // Rear Right backward (normal)
  }
  
  setMotor(M3_LPWM, M3_RPWM, speed);  // Rear Left backward
  
  Serial.println("Moving Backward - Speed: " + String(speed));
}

void turnLeft(int speed) {
  // Left side slower, right side faster (with right side correction if needed)
  setMotor(M1_RPWM, M1_LPWM, speed/2);  // Front Left slower
  setMotor(M3_RPWM, M3_LPWM, speed/2);  // Rear Left slower
  
  if (reverseRightMotors) {
    setMotor(M2_LPWM, M2_RPWM, speed);    // Front Right normal (reversed)
    setMotor(M4_LPWM, M4_RPWM, speed);    // Rear Right normal (reversed)
  } else {
    setMotor(M2_RPWM, M2_LPWM, speed);    // Front Right normal
    setMotor(M4_RPWM, M4_LPWM, speed);    // Rear Right normal
  }
  
  Serial.println("Turning Left - Speed: " + String(speed));
}

void turnRight(int speed) {
  // Right side slower, left side faster (with right side correction if needed)
  setMotor(M1_RPWM, M1_LPWM, speed);    // Front Left normal
  setMotor(M3_RPWM, M3_LPWM, speed);    // Rear Left normal
  
  if (reverseRightMotors) {
    setMotor(M2_LPWM, M2_RPWM, speed/2);  // Front Right slower (reversed)
    setMotor(M4_LPWM, M4_RPWM, speed/2);  // Rear Right slower (reversed)
  } else {
    setMotor(M2_RPWM, M2_LPWM, speed/2);  // Front Right slower
    setMotor(M4_RPWM, M4_LPWM, speed/2);  // Rear Right slower
  }
  
  Serial.println("Turning Right - Speed: " + String(speed));
}

void rotateLeft(int speed) {
  // Left side backward, right side forward (with right side correction if needed)
  setMotor(M1_LPWM, M1_RPWM, speed);  // Front Left backward
  setMotor(M3_LPWM, M3_RPWM, speed);  // Rear Left backward
  
  if (reverseRightMotors) {
    setMotor(M2_LPWM, M2_RPWM, speed);  // Front Right forward (reversed)
    setMotor(M4_LPWM, M4_RPWM, speed);  // Rear Right forward (reversed)
  } else {
    setMotor(M2_RPWM, M2_LPWM, speed);  // Front Right forward
    setMotor(M4_RPWM, M4_LPWM, speed);  // Rear Right forward
  }
  
  Serial.println("Rotating Left - Speed: " + String(speed));
}

void rotateRight(int speed) {
  // Left side forward, right side backward (with right side correction if needed)
  setMotor(M1_RPWM, M1_LPWM, speed);  // Front Left forward
  setMotor(M3_RPWM, M3_LPWM, speed);  // Rear Left forward
  
  if (reverseRightMotors) {
    setMotor(M2_RPWM, M2_LPWM, speed);  // Front Right backward (reversed)
    setMotor(M4_RPWM, M4_LPWM, speed);  // Rear Right backward (reversed)
  } else {
    setMotor(M2_LPWM, M2_RPWM, speed);  // Front Right backward
    setMotor(M4_LPWM, M4_RPWM, speed);  // Rear Right backward
  }
  
  Serial.println("Rotating Right - Speed: " + String(speed));
}

void stopAllMotors() {
  // Stop all motors
  analogWrite(M1_RPWM, 0); analogWrite(M1_LPWM, 0);
  analogWrite(M2_RPWM, 0); analogWrite(M2_LPWM, 0);
  analogWrite(M3_RPWM, 0); analogWrite(M3_LPWM, 0);
  analogWrite(M4_RPWM, 0); analogWrite(M4_LPWM, 0);
  
  Serial.println("All Motors Stopped");
}

// Helper function to control individual motor
void setMotor(int forwardPin, int backwardPin, int speed) {
  speed = constrain(speed, 0, 255);
  
  analogWrite(forwardPin, speed);
  analogWrite(backwardPin, 0);
}