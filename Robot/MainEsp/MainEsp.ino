/*
 * Polli Nova Robot - Main ESP32 Controller with Dual Control Modes
 * WRO 2025 - Space Pollination Robot
 *
 * Features:
 * - SMOOTH SERVO MOVEMENTS for all control methods
 * - Dual control modes: LoRa (priority) and Bluetooth
 * - LoRa RC transmitter control with direct motor response
 * - 6-DOF robotic arm with 7 servos
 * - Mode switching with priority management
 * - Debug mode for controller data monitoring
 * - Sends movement commands to Motor Driver ESP32 via Serial
 */

 #include <BluetoothSerial.h>
 #include <ESP32Servo.h>
 #include <SPI.h>
 #include <LoRa.h>
 
 // ===== DEBUG MODE CONFIGURATION =====
 // Set to true to enable debug output, false to disable
 bool DEBUG_MODE = true;  // Toggle this for debugging
 int DEBUG_INTERVAL = 80;  // Debug print interval in milliseconds (500ms = 2 times per second)
 
 // ===== CONTROL MODE CONFIGURATION =====
 enum ControlMode {
   MODE_LORA = 0,      // Priority 0 (highest)
   MODE_BLUETOOTH = 1   // Priority 1 (lower)
 };
 
 ControlMode currentMode = MODE_LORA;  // Default to LoRa mode
 const int MODE_PRIORITY_LORA = 0;
 const int MODE_PRIORITY_BLUETOOTH = 1;
 
 // ===== PIN DEFINITIONS =====
 // LoRa SX1278 RA-02 pins
 #define LORA_SCK     18
 #define LORA_MISO    19
 #define LORA_MOSI    23
 #define LORA_CS      5
 #define LORA_RST     14
 #define LORA_DIO0    2
 
 // Serial communication with Motor Driver ESP32
 #define MOTOR_RX     16
 #define MOTOR_TX     17
 
 // Simple status LED
#define LED_STATUS   4

// Relay control pin (low-active)
#define RELAY_PIN    22
 
 // ===== SERVO PINS =====
 #define BASE_SERVO_PIN         32
 #define SHOULDER_SERVO_1_PIN   33
 #define SHOULDER_SERVO_2_PIN   25
 #define ELBOW_SERVO_PIN        26
 #define WRIST_PITCH_SERVO_PIN  27
 #define WRIST_ROLL_SERVO_PIN   13
 #define GRIPPER_SERVO_PIN      12
 
 // ===== LORA CONFIGURATION =====
 #define LORA_FREQUENCY 433E6
 #define LORA_BANDWIDTH 250E3
 #define LORA_SPREADING 7
 #define LORA_CODING_RATE 5
 #define LORA_SYNC_WORD 0x34
 #define FAILSAFE_TIMEOUT 500
 
 // ===== LORA DATA STRUCTURES =====
 struct ControlPacket {
   uint8_t header;
   uint8_t sequence;
   uint16_t pot1;
   uint16_t pot2;
   uint16_t pot3;
   uint16_t pot4;
   uint16_t joy1X;
   uint16_t joy1Y;
   uint16_t joy2X;
   uint16_t joy2Y;
   uint8_t switches;
   uint8_t rssi;
   uint8_t checksum;
 } __attribute__((packed));
 
 ControlPacket rxPacket;
 ControlPacket currentData;
 
 // ===== JOYSTICK CALIBRATION =====
// Based on your actual center values
const int JOY1_X_CENTER = 1870;  // X-axis: 0=up, 4095=down
const int JOY1_Y_CENTER = 1875;  // Y-axis: 0=right, 4095=left
const int JOY2_X_CENTER = 1875;  // X-axis: 0=down, 4095=up
const int JOY2_Y_CENTER = 1845;  // Y-axis: 0=left, 4095=right
const int JOY_DEADZONE = 200;    // Deadzone around center
const int JOY_MIN = 0;
const int JOY_MAX = 4095;

// ===== POTENTIOMETER INCREMENTAL CONTROL =====
const int POT_CENTER = 2047;     // Center value for 4095 range potentiometers
const int POT_DEADZONE = 300;    // Deadzone around center for incremental control
const float POT_MIN_SPEED = 0.4; // Minimum increment speed (degrees per update)
const float POT_MAX_SPEED = 1.8; // Maximum increment speed (degrees per update)
 
// ===== WRIST CONTROL SPEED CONSTANTS =====
const float WRIST_MIN_SPEED = 0.5;  // Minimum wrist speed (degrees per update)
const float WRIST_MAX_SPEED = 3.0;  // Maximum wrist speed (degrees per update)
 
 // ===== VALUE STABILIZATION =====
// Moderate filter size for balanced smooth response
const int FILTER_SIZE = 4;  // Balanced filter for smooth movement
int joy1XFilter[FILTER_SIZE];
int joy1YFilter[FILTER_SIZE];
int joy2XFilter[FILTER_SIZE];
int joy2YFilter[FILTER_SIZE];
int pot1Filter[FILTER_SIZE];  // NEW: Filter for pot1 (shoulder)
int pot3Filter[FILTER_SIZE];  // NEW: Filter for pot3 (base)
int pot4Filter[FILTER_SIZE];  // NEW: Filter for pot4 (elbow)
int filterIndex = 0;

// ===== EXPONENTIAL SMOOTHING FOR ULTRA-SMOOTH MOVEMENT =====
float baseSmooth = 0;          // Exponentially smoothed base target
float shoulderSmooth = 0;      // Exponentially smoothed shoulder target
float elbowSmooth = 0;         // Exponentially smoothed elbow target
const float SMOOTHING_FACTOR = 0.6; // Higher = more responsive with new formula (0.0-1.0)
 
 // ===== SERVO OBJECTS =====
 Servo base_servo;
 Servo shoulder_servo_1;
 Servo shoulder_servo_2;
 Servo elbow_servo;
 Servo wrist_pitch_servo;
 Servo wrist_roll_servo;
 Servo gripper_servo;
 
 // ===== SERVO POSITION VARIABLES =====
 // Current physical positions
 float base_pos = 96;
 float shoulder_pos = 29;
 float elbow_pos = 178;
 float wrist_pitch_pos = 81;
 float wrist_roll_pos = 86;
 float gripper_pos = 90;
 
 // Target positions for smooth movement
 float base_target = 96;
 float shoulder_target = 29;
 float elbow_target = 178;
 float wrist_pitch_target = 81;
 float wrist_roll_target = 86;
 float gripper_target = 90;
  
 // ===== DEFAULT SERVO POSITIONS =====
 const int DEFAULT_BASE_POS = 96;
 const int DEFAULT_SHOULDER_POS = 29;
 const int DEFAULT_ELBOW_POS = 178;
 const int DEFAULT_WRIST_PITCH_POS = 81;
 const int DEFAULT_WRIST_ROLL_POS = 86;
 const int DEFAULT_GRIPPER_POS = 90;

 // ===== ULTRA-SMOOTH MOVEMENT PARAMETERS =====
const float SERVO_SPEED = 1.2;        // Default speed for ultra-smooth movement (degrees per update)
const float SERVO_SPEED_SLOW = 0.6;   // Slow speed for precise movements
const float SERVO_SPEED_FAST = 2.0;   // Fast speed for quick movements (reduced)
const float SERVO_SPEED_HOMING = 1.8; // Speed for homing movements (reduced)
const float SERVO_SPEED_INIT = 1.5;   // Speed for initial positioning (reduced)
const float SERVO_THRESHOLD = 0.2;    // Smaller threshold for smoother motion
 
 // Speed settings for different servos (can be customized per servo)
 float base_speed = SERVO_SPEED;
 float shoulder_speed = SERVO_SPEED;
 float elbow_speed = SERVO_SPEED;
 float wrist_pitch_speed = SERVO_SPEED;
 float wrist_roll_speed = SERVO_SPEED;
 float gripper_speed = SERVO_SPEED_FAST;  // Gripper can move faster
 
 // ===== SERVO REVERSE FLAGS FOR BLUETOOTH =====
 bool reverseBase = true;
 bool reverseShoulder = false;
 bool reverseElbow = false;
 bool reverseWristPitch = true;
 bool reverseWristRoll = false;
 bool reverseGripper = false;
 
 // ===== SERVO REVERSE FLAGS FOR LORA CONTROL =====
 bool loraReverseBase = true;
 bool loraReverseShoulder = false;
 bool loraReverseElbow = false;
 bool loraReverseWristPitch = true;
 bool loraReverseWristRoll = false;
 bool loraReverseGripper = false;
 
 // ===== SERVO LIMITS =====
 const int SERVO_MIN = 0;
 const int SERVO_MAX = 180;
 const int GRIPPER_MIN = 30;  // Fully closed
 const int GRIPPER_MAX = 120; // Fully open
 
 // ===== GLOBAL VARIABLES =====
 BluetoothSerial SerialBT;
 HardwareSerial MotorSerial(2);
 
 String btCommand = "";
 int robotSpeed = 30;     // Default speed (0-255)
 int maxSpeed = 255;      // Maximum allowed speed - CHANGED TO 255 for full motor range
 int currentMotorSpeed = 0;  // Actual current speed
 int targetMotorSpeed = 0;    // Target speed
 
 // ===== LORA CONTROL VARIABLES =====
 unsigned long lastPacketTime = 0;
 unsigned long lastControlUpdate = 0;
 unsigned long lastDebugPrint = 0;  // For debug output timing
 unsigned long lastServoUpdate = 0; // For smooth servo updates
 bool loraConnected = false;
 bool failsafeActive = false;
 int16_t rssi = 0;
 
 // Previous states for edge detection
bool prevJ2Button = false;
bool prevSW1 = false;
bool prevSW2 = false;

// Homing state flags for each incremental servo
bool baseHoming = false;
bool shoulderHoming = false;
bool elbowHoming = false;

// SW1 Relay control
bool relayActive = false;

// Gripper state (for Bluetooth control)
bool gripperOpen = true;

// SW2 Wrist roll oscillation control
bool wristOscillationActive = false;
bool oscillationDirection = true;  // true = moving positive, false = moving negative
float wristOscillationTarget = 86; // Current oscillation target
unsigned long lastOscillationUpdate = 0;
const unsigned long OSCILLATION_DELAY = 2000; // 2 seconds between direction changes
const float WRIST_ROLL_DEFAULT = 86;
const float WRIST_ROLL_POSITIVE = 131; // 86 + 45
const float WRIST_ROLL_NEGATIVE = 41;  // 86 - 45
 
 // Debug variables
 String lastMotorCommand = "STOP";
 int lastMotorSpeed = 0;
 
 // ===== FUNCTION DECLARATIONS =====
void initializeServos();
void updateServoPositions();
void setServoTarget(float &target, float newTarget, float min_val, float max_val);
void moveServoSmooth(Servo &servo, float &currentPos, float &targetPos, float speed, bool reverse);
void moveShoulderServosSmooth();
void homeArm();
void homeArmSmooth();
int constrainAngle(int angle);
void initLoRa();
void processLoRaPackets();
void updateLoRaControl();
void checkFailsafe();
uint8_t calculateChecksum(ControlPacket* packet);
void sendAck(uint8_t sequence);
int getFilteredValue(int newValue, int* filterArray);
int getPotFilteredValue(int newValue, int* filterArray); // NEW: Specific pot filtering
float exponentialSmooth(float current, float target, float factor); // NEW: Exponential smoothing
void updateMotorSpeed();
void processMovement(int joyX, int joyY, int speedPot);
void switchControlMode(ControlMode newMode);
void printDebugData();
void processBluetoothCommand(String command, String source);
void sendMotorCommand(String command, int value);
void updateSwitchControls();
void updateWristOscillation();
 
 void setup() {
   Serial.begin(115200);
 
   // Initialize serial communication with Motor Driver ESP32
   MotorSerial.begin(9600, SERIAL_8N1, MOTOR_RX, MOTOR_TX);
 
     // Initialize status LED
  pinMode(LED_STATUS, OUTPUT);
  digitalWrite(LED_STATUS, HIGH);

  // Initialize relay pin (low-active relay, so HIGH = OFF)
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, HIGH);
 
   // Initialize Bluetooth
   SerialBT.begin("Polli_Nova_Robot");
   Serial.println("Bluetooth Device: Polli_Nova_Robot");
 
   // Initialize servos
   initializeServos();
 
   // Initialize LoRa
   initLoRa();
 
     // Initialize filters
  for (int i = 0; i < FILTER_SIZE; i++) {
    joy1XFilter[i] = JOY1_X_CENTER;
    joy1YFilter[i] = JOY1_Y_CENTER;
    joy2XFilter[i] = JOY2_X_CENTER;
    joy2YFilter[i] = JOY2_Y_CENTER;
    pot1Filter[i] = POT_CENTER;  // Initialize pot filters to center
    pot3Filter[i] = POT_CENTER;  // Initialize base pot filter to center
    pot4Filter[i] = POT_CENTER;
  }

  // Initialize exponential smoothing targets to current positions
  baseSmooth = base_pos;          // Use current position, not target
  shoulderSmooth = shoulder_pos;  // Use current position, not target
  elbowSmooth = elbow_pos;        // Use current position, not target
 
     Serial.println("=================================");
  Serial.println("Polli Nova Robot Ready!");
  Serial.println("Control Mode: LoRa (Priority)");
  Serial.println("Max Speed: 255 (Full motor range)");
  Serial.println("Direct motor control enabled");
  Serial.println("ULTRA-SMOOTH SERVO MOTION ENABLED");
  Serial.println("Anti-jitter mode active");
  Serial.println("INCREMENTAL CONTROL: Base/Shoulder/Elbow");
  Serial.print("Pot deadzone: ±"); Serial.println(POT_DEADZONE);
  Serial.print("Smoothing factor: "); Serial.println(SMOOTHING_FACTOR);
  Serial.print("Speed range: "); Serial.print(POT_MIN_SPEED); Serial.print(" - "); Serial.println(POT_MAX_SPEED);
  Serial.print("Filter size: "); Serial.println(FILTER_SIZE);
  if (DEBUG_MODE) {
    Serial.println("DEBUG MODE: ENABLED");
    Serial.print("Debug interval: ");
    Serial.print(DEBUG_INTERVAL);
    Serial.println("ms");
  }
  Serial.println("=================================");
 
   // Send init command to motor controller
   MotorSerial.println("INIT");
   delay(500);
 }
 
 void loop() {
   // Update servo positions smoothly
   updateServoPositions();
 
   // Process LoRa packets (highest priority)
   processLoRaPackets();
 
   // Check failsafe
   checkFailsafe();
 
     // Update control based on current mode - NO DELAY
  if (currentMode == MODE_LORA && loraConnected && !failsafeActive) {
    updateLoRaControl();
  }

  // Update switch controls (SW1 and SW2)
  updateSwitchControls();

  // Update wrist oscillation if active
  updateWristOscillation();
 
   // Handle Bluetooth commands (always listen for mode switch)
   if (SerialBT.available()) {
     btCommand = SerialBT.readStringUntil('\n');
     btCommand.trim();
 
     // Check for mode switch command first
     if (btCommand == "MODE_BLUETOOTH" || btCommand == "MB") {
       switchControlMode(MODE_BLUETOOTH);
       SerialBT.println("Switched to Bluetooth mode");
     }
     else if (btCommand == "MODE_LORA" || btCommand == "ML") {
       switchControlMode(MODE_LORA);
       SerialBT.println("Switched to LoRa mode");
     }
     else if (btCommand == "MODE_STATUS") {
       String modeStr = (currentMode == MODE_LORA) ? "LoRa" : "Bluetooth";
       SerialBT.println("Current mode: " + modeStr);
     }
     else if (btCommand == "DEBUG_ON") {
       DEBUG_MODE = true;
       SerialBT.println("Debug mode enabled");
     }
     else if (btCommand == "DEBUG_OFF") {
       DEBUG_MODE = false;
       SerialBT.println("Debug mode disabled");
     }
     else if (currentMode == MODE_BLUETOOTH) {
       // Only process other commands if in Bluetooth mode
       processBluetoothCommand(btCommand, "BT");
     }
   }
 
   // Handle USB Serial commands (always active for debugging)
   if (Serial.available()) {
     btCommand = Serial.readStringUntil('\n');
     btCommand.trim();
 
     // Mode switching via USB
     if (btCommand == "MODE_BLUETOOTH" || btCommand == "MB") {
       switchControlMode(MODE_BLUETOOTH);
     }
     else if (btCommand == "MODE_LORA" || btCommand == "ML") {
       switchControlMode(MODE_LORA);
     }
     else if (btCommand == "MODE_STATUS") {
       String modeStr = (currentMode == MODE_LORA) ? "LoRa" : "Bluetooth";
       Serial.println("Current mode: " + modeStr);
     }
     else if (btCommand == "DEBUG_ON") {
       DEBUG_MODE = true;
       Serial.println("Debug mode enabled");
     }
     else if (btCommand == "DEBUG_OFF") {
       DEBUG_MODE = false;
       Serial.println("Debug mode disabled");
     }
     else {
       processBluetoothCommand(btCommand, "USB");
     }
   }
 
   // Print debug data if enabled
   if (DEBUG_MODE && currentMode == MODE_LORA && loraConnected) {
     printDebugData();
   }
 
   delay(5);  // Small delay for stability
 }
 
 // ===== UPDATE SERVO POSITIONS ULTRA-SMOOTHLY =====
void updateServoPositions() {
  // Update servos at slower intervals for ultra-smooth motion
  if (millis() - lastServoUpdate < 20) return;  // Update every 20ms for ultra-smooth motion (50Hz)
  lastServoUpdate = millis();
 
   // Get reverse flags based on control mode
   bool useReverseBase = (currentMode == MODE_LORA) ? loraReverseBase : reverseBase;
   bool useReverseElbow = (currentMode == MODE_LORA) ? loraReverseElbow : reverseElbow;
   bool useReverseWristPitch = (currentMode == MODE_LORA) ? loraReverseWristPitch : reverseWristPitch;
   bool useReverseWristRoll = (currentMode == MODE_LORA) ? loraReverseWristRoll : reverseWristRoll;
   bool useReverseGripper = (currentMode == MODE_LORA) ? loraReverseGripper : reverseGripper;
 
   // Update each servo position smoothly
   moveServoSmooth(base_servo, base_pos, base_target, base_speed, useReverseBase);
   moveShoulderServosSmooth();
   moveServoSmooth(elbow_servo, elbow_pos, elbow_target, elbow_speed, useReverseElbow);
   moveServoSmooth(wrist_pitch_servo, wrist_pitch_pos, wrist_pitch_target, wrist_pitch_speed, useReverseWristPitch);
   moveServoSmooth(wrist_roll_servo, wrist_roll_pos, wrist_roll_target, wrist_roll_speed, useReverseWristRoll);
   moveServoSmooth(gripper_servo, gripper_pos, gripper_target, gripper_speed, useReverseGripper);
 }
 
 // ===== MOVE SERVO SMOOTHLY =====
 void moveServoSmooth(Servo &servo, float &currentPos, float &targetPos, float speed, bool reverse) {
   if (abs(currentPos - targetPos) < SERVO_THRESHOLD) {
     currentPos = targetPos;
     return;
   }
 
   // Calculate movement step
   float diff = targetPos - currentPos;
   float step = speed;
   
   if (abs(diff) < step) {
     currentPos = targetPos;
   } else if (diff > 0) {
     currentPos += step;
   } else {
     currentPos -= step;
   }
 
   // Write position to servo
   int writePos = round(currentPos);
   if (reverse) {
     servo.write(180 - writePos);
   } else {
     servo.write(writePos);
   }
 }
 
 // ===== MOVE SHOULDER SERVOS SMOOTHLY =====
 void moveShoulderServosSmooth() {
   if (abs(shoulder_pos - shoulder_target) < SERVO_THRESHOLD) {
     shoulder_pos = shoulder_target;
     return;
   }
 
   // Calculate movement step
   float diff = shoulder_target - shoulder_pos;
   float step = shoulder_speed;
   
   if (abs(diff) < step) {
     shoulder_pos = shoulder_target;
   } else if (diff > 0) {
     shoulder_pos += step;
   } else {
     shoulder_pos -= step;
   }
 
   // Write position to both shoulder servos
   int writePos = round(shoulder_pos);
   bool useReverse = (currentMode == MODE_LORA) ? loraReverseShoulder : reverseShoulder;
 
   if (useReverse) {
     shoulder_servo_1.write(180 - writePos);
     shoulder_servo_2.write(writePos); // Opposite motion
   } else {
     shoulder_servo_1.write(writePos);
     shoulder_servo_2.write(180 - writePos); // Opposite motion
   }
 }
 
 // ===== SET SERVO TARGET =====
 void setServoTarget(float &target, float newTarget, float min_val, float max_val) {
   target = constrain(newTarget, min_val, max_val);
 }
 
 // ===== PRINT DEBUG DATA =====
 void printDebugData() {
   // Print debug data at specified interval
   if (millis() - lastDebugPrint < DEBUG_INTERVAL) return;
   lastDebugPrint = millis();
 
   Serial.println("\n====== DEBUG ======");
 
   // Compact format for better readability
   Serial.print("POT: ");
   Serial.print(currentData.pot1); Serial.print(",");
   Serial.print(currentData.pot2); Serial.print(",");
   Serial.print(currentData.pot3); Serial.print(",");
   Serial.print(currentData.pot4);
 
   Serial.print(" | JOY1: ");
   Serial.print(currentData.joy1X); Serial.print(",");
   Serial.print(currentData.joy1Y);
 
   Serial.print(" | JOY2: ");
   Serial.print(currentData.joy2X); Serial.print(",");
   Serial.print(currentData.joy2Y);
 
   Serial.print(" | SW: ");
   Serial.print((currentData.switches & 0x01) ? "1" : "0");
   Serial.print((currentData.switches & 0x02) ? "1" : "0");
   Serial.print((currentData.switches & 0x04) ? "1" : "0");
   Serial.print((currentData.switches & 0x08) ? "1" : "0");
 
   Serial.println();
 
   Serial.print("MOT: ");
   Serial.print(lastMotorCommand);
   Serial.print(" S:"); Serial.print(currentMotorSpeed);
   Serial.print("/"); Serial.print(maxSpeed);
 
   Serial.print(" | ARM: B");
   Serial.print(base_pos, 0);
   Serial.print(" S"); Serial.print(shoulder_pos, 0);
   Serial.print(" E"); Serial.print(elbow_pos, 0);
   Serial.print(" P"); Serial.print(wrist_pitch_pos, 0);
   Serial.print(" R"); Serial.print(wrist_roll_pos, 0);
   Serial.print(" G"); Serial.print(gripper_pos, 0);
 
   Serial.print(" | RSSI:"); Serial.print(rssi);
   Serial.println(failsafeActive ? " FAIL" : " OK");
 }
 
 // ===== INITIALIZE LORA =====
 void initLoRa() {
   Serial.print("Initializing LoRa... ");
 
   SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
   LoRa.setPins(LORA_CS, LORA_RST, LORA_DIO0);
 
   int retries = 0;
   while (!LoRa.begin(LORA_FREQUENCY)) {
     Serial.print(".");
     delay(500);
     if (++retries > 5) {
       Serial.println("\n[WARNING] LoRa module not found! Continuing with Bluetooth only.");
       currentMode = MODE_BLUETOOTH;
       return;
     }
   }
 
   // Configure LoRa parameters
   LoRa.setSpreadingFactor(LORA_SPREADING);
   LoRa.setSignalBandwidth(LORA_BANDWIDTH);
   LoRa.setCodingRate4(LORA_CODING_RATE);
   LoRa.setSyncWord(LORA_SYNC_WORD);
   LoRa.enableCrc();
 
   // Start receiving
   LoRa.receive();
 
   Serial.println("OK!");
   Serial.println("Waiting for RC transmitter...");
 }
 
 // ===== PROCESS LORA PACKETS =====
 void processLoRaPackets() {
   int packetSize = LoRa.parsePacket();
 
   if (packetSize == sizeof(ControlPacket)) {
     // Read packet
     LoRa.readBytes((uint8_t*)&rxPacket, sizeof(ControlPacket));
 
     // Get signal quality
     rssi = LoRa.packetRssi();
 
     // Validate packet
     if (rxPacket.header == 0xAA) {
       uint8_t calculated = calculateChecksum(&rxPacket);
 
       if (calculated == rxPacket.checksum) {
         // Valid packet received
         lastPacketTime = millis();
 
         if (!loraConnected) {
           loraConnected = true;
           Serial.println("RC Transmitter connected!");
           if (currentMode == MODE_LORA) {
             digitalWrite(LED_STATUS, HIGH);
           }
         }
 
         if (failsafeActive) {
           failsafeActive = false;
           Serial.println("Signal restored");
         }
 
         // Store data with filtering
         currentData = rxPacket;
 
         // Send acknowledgment
         sendAck(rxPacket.sequence);
       }
     }
   }
 }
 
 // ===== UPDATE LORA CONTROL - WITH ULTRA-SMOOTH SERVO TARGETS =====
void updateLoRaControl() {
  // Slower update interval for ultra-smooth movement
  if (millis() - lastControlUpdate < 40) return;  // 40ms = 25Hz for smooth control
  lastControlUpdate = millis();
 
   // Use raw values for immediate stop detection
   int rawJoy1X = currentData.joy1X;
   int rawJoy1Y = currentData.joy1Y;
   
   // Check for immediate stop condition using raw values
   int xDisp = abs(rawJoy1X - JOY1_X_CENTER);
   int yDisp = abs(rawJoy1Y - JOY1_Y_CENTER);
   
   // If joystick is very close to center, stop immediately
   if (xDisp < JOY_DEADZONE && yDisp < JOY_DEADZONE) {
     // Immediate stop
     if (lastMotorCommand != "STOP") {
       targetMotorSpeed = 0;
       currentMotorSpeed = 0;
       lastMotorCommand = "STOP";
       sendMotorCommand("STOP", 0);
       lastMotorSpeed = 0;
     }
   } else {
     // Get filtered values only when moving
     int joy1X = getFilteredValue(rawJoy1X, joy1XFilter);
     int joy1Y = getFilteredValue(rawJoy1Y, joy1YFilter);
     
     // Process movement with filtered values
     int speedControl = map(currentData.pot2, 0, 4095, 0, maxSpeed);
     processMovement(joy1X, joy1Y, speedControl);
   }
 
     // === ARM CONTROL WITH SMOOTH TARGETS ===
  // Get filtered values for arm control
  int joy2X = getFilteredValue(currentData.joy2X, joy2XFilter);
  int joy2Y = getFilteredValue(currentData.joy2Y, joy2YFilter);

  // === ULTRA-SMOOTH BASE CONTROL WITH POT3 ===
  // Get heavily filtered pot value for ultimate smoothness
  int filteredPot3 = getPotFilteredValue(currentData.pot3, pot3Filter);
  
  if (abs(filteredPot3 - POT_CENTER) > POT_DEADZONE) {
    // If first control touch after homing, sync smooth target to current position
    if (baseHoming) {
      baseSmooth = base_pos;
      baseHoming = false;  // Disable base homing when base control is touched
    }
    
    float baseChange = 0;
    
    if (filteredPot3 > POT_CENTER + POT_DEADZONE) {
      // Smooth mapping with exponential curve for natural feel
      float normalizedInput = (float)(filteredPot3 - POT_CENTER - POT_DEADZONE) / (4095 - POT_CENTER - POT_DEADZONE);
      baseChange = POT_MIN_SPEED + (POT_MAX_SPEED - POT_MIN_SPEED) * normalizedInput * normalizedInput;
    } else if (filteredPot3 < POT_CENTER - POT_DEADZONE) {
      // Smooth mapping with exponential curve for natural feel
      float normalizedInput = (float)(POT_CENTER - POT_DEADZONE - filteredPot3) / (POT_CENTER - POT_DEADZONE);
      baseChange = -(POT_MIN_SPEED + (POT_MAX_SPEED - POT_MIN_SPEED) * normalizedInput * normalizedInput);
    }

    // Apply change to smooth target
    baseSmooth = constrain(baseSmooth + baseChange, SERVO_MIN, SERVO_MAX);
  }
  
  // Apply exponential smoothing to final target (always active)
  base_target = exponentialSmooth(base_target, baseSmooth, SMOOTHING_FACTOR);

  // === ULTRA-SMOOTH SHOULDER CONTROL WITH POT1 ===
  // Get heavily filtered pot value for ultimate smoothness
  int filteredPot1 = getPotFilteredValue(currentData.pot1, pot1Filter);
  
  if (abs(filteredPot1 - POT_CENTER) > POT_DEADZONE) {
    // If first control touch after homing, sync smooth target to current position
    if (shoulderHoming) {
      shoulderSmooth = shoulder_pos;
      shoulderHoming = false;  // Disable shoulder homing when shoulder control is touched
    }
    
    float shoulderChange = 0;
    
    if (filteredPot1 > POT_CENTER + POT_DEADZONE) {
      // Smooth mapping with exponential curve for natural feel
      float normalizedInput = (float)(filteredPot1 - POT_CENTER - POT_DEADZONE) / (4095 - POT_CENTER - POT_DEADZONE);
      shoulderChange = POT_MIN_SPEED + (POT_MAX_SPEED - POT_MIN_SPEED) * normalizedInput * normalizedInput;
    } else if (filteredPot1 < POT_CENTER - POT_DEADZONE) {
      // Smooth mapping with exponential curve for natural feel
      float normalizedInput = (float)(POT_CENTER - POT_DEADZONE - filteredPot1) / (POT_CENTER - POT_DEADZONE);
      shoulderChange = -(POT_MIN_SPEED + (POT_MAX_SPEED - POT_MIN_SPEED) * normalizedInput * normalizedInput);
    }

    // Apply change to smooth target, then exponential smoothing
    shoulderSmooth = constrain(shoulderSmooth + shoulderChange, SERVO_MIN, SERVO_MAX);
  }
  
  // Apply exponential smoothing to final target
  shoulder_target = exponentialSmooth(shoulder_target, shoulderSmooth, SMOOTHING_FACTOR);

  // === ULTRA-SMOOTH ELBOW CONTROL WITH POT4 ===
  // Get heavily filtered pot value for ultimate smoothness
  int filteredPot4 = getPotFilteredValue(currentData.pot4, pot4Filter);
  
  if (abs(filteredPot4 - POT_CENTER) > POT_DEADZONE) {
    // If first control touch after homing, sync smooth target to current position
    if (elbowHoming) {
      elbowSmooth = elbow_pos;
      elbowHoming = false;  // Disable elbow homing when elbow control is touched
    }
    
    float elbowChange = 0;
    
    if (filteredPot4 > POT_CENTER + POT_DEADZONE) {
      // Smooth mapping with exponential curve for natural feel
      float normalizedInput = (float)(filteredPot4 - POT_CENTER - POT_DEADZONE) / (4095 - POT_CENTER - POT_DEADZONE);
      elbowChange = POT_MIN_SPEED + (POT_MAX_SPEED - POT_MIN_SPEED) * normalizedInput * normalizedInput;
    } else if (filteredPot4 < POT_CENTER - POT_DEADZONE) {
      // Smooth mapping with exponential curve for natural feel
      float normalizedInput = (float)(POT_CENTER - POT_DEADZONE - filteredPot4) / (POT_CENTER - POT_DEADZONE);
      elbowChange = -(POT_MIN_SPEED + (POT_MAX_SPEED - POT_MIN_SPEED) * normalizedInput * normalizedInput);
    }

    // Apply change to smooth target, then exponential smoothing
    elbowSmooth = constrain(elbowSmooth + elbowChange, SERVO_MIN, SERVO_MAX);
  }
  
  // Apply exponential smoothing to final target
  elbow_target = exponentialSmooth(elbow_target, elbowSmooth, SMOOTHING_FACTOR);
 
     // Wrist Pitch control with Joystick2 X-axis - SYMMETRICAL MAPPING
   if (abs(joy2X - JOY2_X_CENTER) > JOY_DEADZONE) {
    float pitchChange = 0;
    
     if (joy2X > JOY2_X_CENTER + JOY_DEADZONE) {
      // Calculate available range in positive direction
      float maxRange = JOY_MAX - (JOY2_X_CENTER + JOY_DEADZONE);
      float normalizedInput = (joy2X - JOY2_X_CENTER - JOY_DEADZONE) / maxRange;
      pitchChange = WRIST_MIN_SPEED + (WRIST_MAX_SPEED - WRIST_MIN_SPEED) * normalizedInput;
      
     } else if (joy2X < JOY2_X_CENTER - JOY_DEADZONE) {
      // Calculate available range in negative direction  
      float maxRange = (JOY2_X_CENTER - JOY_DEADZONE) - JOY_MIN;
      float normalizedInput = (JOY2_X_CENTER - JOY_DEADZONE - joy2X) / maxRange;
      pitchChange = -(WRIST_MIN_SPEED + (WRIST_MAX_SPEED - WRIST_MIN_SPEED) * normalizedInput);
     }
 
     float newPitch = constrain(wrist_pitch_target + pitchChange, SERVO_MIN, SERVO_MAX);
     if (abs(newPitch - wrist_pitch_target) > 0.1) {
       wrist_pitch_target = newPitch;
     }
   }
 
       // Wrist Roll control with Joystick2 Y-axis - SYMMETRICAL MAPPING (disabled during oscillation)
  if (!wristOscillationActive && abs(joy2Y - JOY2_Y_CENTER) > JOY_DEADZONE) {
    float rollChange = 0;
    
    if (joy2Y > JOY2_Y_CENTER + JOY_DEADZONE) {
      // Calculate available range in positive direction
      float maxRange = JOY_MAX - (JOY2_Y_CENTER + JOY_DEADZONE);
      float normalizedInput = (joy2Y - JOY2_Y_CENTER - JOY_DEADZONE) / maxRange;
      rollChange = WRIST_MIN_SPEED + (WRIST_MAX_SPEED - WRIST_MIN_SPEED) * normalizedInput;
      
    } else if (joy2Y < JOY2_Y_CENTER - JOY_DEADZONE) {
      // Calculate available range in negative direction
      float maxRange = (JOY2_Y_CENTER - JOY_DEADZONE) - JOY_MIN;  
      float normalizedInput = (JOY2_Y_CENTER - JOY_DEADZONE - joy2Y) / maxRange;
      rollChange = -(WRIST_MIN_SPEED + (WRIST_MAX_SPEED - WRIST_MIN_SPEED) * normalizedInput);
    }
    
    float newRoll = constrain(wrist_roll_target + rollChange, SERVO_MIN, SERVO_MAX);
    if (abs(newRoll - wrist_roll_target) > 0.1) {
      wrist_roll_target = newRoll;
    }
  }
 
   // Joystick2 button - Home arm smoothly
   bool j2Button = (currentData.switches & 0x08) ? true : false;
   if (j2Button && !prevJ2Button) {
     homeArmSmooth();
     if (!DEBUG_MODE) {
      Serial.println("Homing arm to default positions via J2 button");
     }
   }
   prevJ2Button = j2Button;
 
     // Switch controls are now handled in updateSwitchControls() function
 }
 
 // ===== PROCESS MOVEMENT - OPTIMIZED FOR INSTANT RESPONSE =====
 void processMovement(int joyX, int joyY, int speedPot) {
   // Calculate displacement from center
   int xDisplacement = joyX - JOY1_X_CENTER;
   int yDisplacement = joyY - JOY1_Y_CENTER;
 
   // Calculate magnitude
   float magnitude = sqrt((float)(xDisplacement * xDisplacement + yDisplacement * yDisplacement));
 
   // Double-check deadzone (should already be checked in updateLoRaControl)
   if (magnitude < JOY_DEADZONE) {
     // Immediate stop
     if (lastMotorCommand != "STOP") {
       targetMotorSpeed = 0;
       currentMotorSpeed = 0;
       lastMotorCommand = "STOP";
       sendMotorCommand("STOP", 0);
       lastMotorSpeed = 0;
     }
     return;
   }
 
   // Use speedPot directly for immediate speed response
   targetMotorSpeed = speedPot;
   currentMotorSpeed = targetMotorSpeed;
 
   // Calculate angle for direction
   float angle = atan2((float)-yDisplacement, (float)-xDisplacement);
   float angleDeg = angle * 180.0f / PI;
   if (angleDeg < 0) angleDeg += 360;
 
   // Determine movement direction based on angle
   String newCommand = "";
 
   if (angleDeg >= 337.5 || angleDeg < 22.5) {
     newCommand = "FORWARD";
   }
   else if (angleDeg >= 157.5 && angleDeg < 202.5) {
     newCommand = "BACKWARD";
   }
   else if (angleDeg >= 67.5 && angleDeg < 112.5) {
     newCommand = "ROTATE_RIGHT";
   }
   else if (angleDeg >= 247.5 && angleDeg < 292.5) {
     newCommand = "ROTATE_LEFT";
   }
   else if (angleDeg >= 22.5 && angleDeg < 67.5) {
     newCommand = "RIGHT";
   }
   else if (angleDeg >= 292.5 && angleDeg < 337.5) {
     newCommand = "LEFT";
   }
   else if (angleDeg >= 112.5 && angleDeg < 157.5) {
     newCommand = "RIGHT";
   }
   else if (angleDeg >= 202.5 && angleDeg < 247.5) {
     newCommand = "LEFT";
   }
 
   // Send command immediately
   if (newCommand != lastMotorCommand || currentMotorSpeed != lastMotorSpeed) {
     lastMotorCommand = newCommand;
     sendMotorCommand(newCommand, currentMotorSpeed);
     lastMotorSpeed = currentMotorSpeed;
   }
 }
 
 // ===== UPDATE MOTOR SPEED - SIMPLIFIED =====
 void updateMotorSpeed() {
   // This function is now minimal since we handle everything directly
   // Kept for compatibility
 }
 
 // ===== GET FILTERED VALUE =====
int getFilteredValue(int newValue, int* filterArray) {
  // Add new value to filter
  filterArray[filterIndex] = newValue;
  
  // Calculate average
  int sum = 0;
  for (int i = 0; i < FILTER_SIZE; i++) {
    sum += filterArray[i];
  }
  
  // Update index for next value
  filterIndex = (filterIndex + 1) % FILTER_SIZE;
  
  return sum / FILTER_SIZE;
}

// ===== GET POT FILTERED VALUE WITH ENHANCED SMOOTHING =====
int getPotFilteredValue(int newValue, int* filterArray) {
  // Add new value to filter
  static int potFilterIndex = 0;
  filterArray[potFilterIndex] = newValue;
  
  // Calculate weighted average with emphasis on recent values
  float weightedSum = 0;
  float totalWeight = 0;
  
  for (int i = 0; i < FILTER_SIZE; i++) {
    float weight = 1.0 + (float)i * 0.2; // More weight to recent values
    int arrayIndex = (potFilterIndex - i + FILTER_SIZE) % FILTER_SIZE;
    weightedSum += filterArray[arrayIndex] * weight;
    totalWeight += weight;
  }
  
  // Update index for next value
  potFilterIndex = (potFilterIndex + 1) % FILTER_SIZE;
  
  return (int)(weightedSum / totalWeight);
}

// ===== EXPONENTIAL SMOOTHING FOR ULTRA-SMOOTH MOVEMENT =====
float exponentialSmooth(float current, float target, float factor) {
  // Exponential smoothing: output = current + factor * (target - current)
  // Higher factor = faster response, lower factor = smoother
  return current + factor * (target - current);
}
 
 // ===== CHECK FAILSAFE =====
 void checkFailsafe() {
   if (currentMode == MODE_LORA && loraConnected) {
     if (millis() - lastPacketTime > FAILSAFE_TIMEOUT) {
       if (!failsafeActive) {
         failsafeActive = true;
         Serial.println("FAILSAFE ACTIVATED!");
 
         // Stop robot immediately
         sendMotorCommand("STOP", 0);
         currentMotorSpeed = 0;
         targetMotorSpeed = 0;
         lastMotorCommand = "STOP";
         lastMotorSpeed = 0;
 
         // Flash LED
         for (int i = 0; i < 3; i++) {
           digitalWrite(LED_STATUS, LOW);
           delay(100);
           digitalWrite(LED_STATUS, HIGH);
           delay(100);
         }
       }
     }
 
     // Complete connection loss
     if (millis() - lastPacketTime > 2000 && loraConnected) {
       loraConnected = false;
       Serial.println("RC Transmitter disconnected!");
       digitalWrite(LED_STATUS, LOW);
     }
   }
 }
 
 // ===== CALCULATE CHECKSUM =====
 uint8_t calculateChecksum(ControlPacket* packet) {
   uint8_t checksum = 0;
   uint8_t* data = (uint8_t*)packet;
   for (uint8_t i = 0; i < sizeof(ControlPacket) - 1; i++) {
     checksum ^= data[i];
   }
   return checksum;
 }
 
 // ===== SEND ACK =====
 void sendAck(uint8_t sequence) {
   uint8_t ackPacket[3];
   ackPacket[0] = 0xAC;  // ACK header
   ackPacket[1] = sequence;
   ackPacket[2] = constrain(map(rssi, -120, -30, 40, 120), 40, 120);
 
   LoRa.beginPacket();
   LoRa.write(ackPacket, 3);
   LoRa.endPacket();
   LoRa.receive();  // Back to receive mode
 }
 
 // ===== SWITCH CONTROL MODE =====
 void switchControlMode(ControlMode newMode) {
   currentMode = newMode;
 
   // Stop robot when switching modes
   sendMotorCommand("STOP", 0);
   currentMotorSpeed = 0;
   targetMotorSpeed = 0;
   lastMotorCommand = "STOP";
   lastMotorSpeed = 0;
 
   String modeStr = (currentMode == MODE_LORA) ? "LoRa" : "Bluetooth";
   Serial.println("Control mode switched to: " + modeStr);
 
   // Update LED status
   if (currentMode == MODE_LORA && loraConnected) {
     digitalWrite(LED_STATUS, HIGH);
   } else if (currentMode == MODE_BLUETOOTH) {
     digitalWrite(LED_STATUS, HIGH);
   } else {
     digitalWrite(LED_STATUS, LOW);
   }
 }
 
 // ===== PROCESS BLUETOOTH COMMAND - WITH SMOOTH TARGETS =====
 void processBluetoothCommand(String command, String source) {
   String response = "";
 
   // ===== MOVEMENT COMMANDS =====
   if (command == "FORWARD" || command == "F") {
     sendMotorCommand("FORWARD", robotSpeed);
     response = "Moving Forward";
   }
   else if (command == "BACKWARD" || command == "B") {
     sendMotorCommand("BACKWARD", robotSpeed);
     response = "Moving Backward";
   }
   else if (command == "LEFT" || command == "L") {
     sendMotorCommand("LEFT", robotSpeed);
     response = "Turning Left";
   }
   else if (command == "RIGHT" || command == "R") {
     sendMotorCommand("RIGHT", robotSpeed);
     response = "Turning Right";
   }
   else if (command == "ROTATE_LEFT" || command == "RL") {
     sendMotorCommand("ROTATE_LEFT", robotSpeed);
     response = "Rotating Left";
   }
   else if (command == "ROTATE_RIGHT" || command == "RR") {
     sendMotorCommand("ROTATE_RIGHT", robotSpeed);
     response = "Rotating Right";
   }
   else if (command == "STOP" || command == "S") {
     sendMotorCommand("STOP", 0);
     currentMotorSpeed = 0;
     targetMotorSpeed = 0;
     lastMotorCommand = "STOP";
     lastMotorSpeed = 0;
     response = "Stopped";
   }
 
   // ===== ARM CONTROL COMMANDS - SET SMOOTH TARGETS =====
   else if (command.startsWith("BASE")) {
     int angle = command.substring(4).toInt();
     angle = constrainAngle(angle);
     setServoTarget(base_target, angle, SERVO_MIN, SERVO_MAX);
     response = "Base moving to: " + String(angle) + " degrees";
   }
   else if (command.startsWith("SHOULDER")) {
     int angle = command.substring(8).toInt();
     angle = constrainAngle(angle);
     setServoTarget(shoulder_target, angle, SERVO_MIN, SERVO_MAX);
     response = "Shoulder moving to: " + String(angle) + " degrees";
   }
   else if (command.startsWith("ELBOW")) {
     int angle = command.substring(5).toInt();
     angle = constrainAngle(angle);
     setServoTarget(elbow_target, angle, SERVO_MIN, SERVO_MAX);
     response = "Elbow moving to: " + String(angle) + " degrees";
   }
   else if (command.startsWith("WPITCH")) {
     int angle = command.substring(6).toInt();
     angle = constrainAngle(angle);
     setServoTarget(wrist_pitch_target, angle, SERVO_MIN, SERVO_MAX);
     response = "Wrist pitch moving to: " + String(angle) + " degrees";
   }
   else if (command.startsWith("WROLL")) {
     int angle = command.substring(5).toInt();
     angle = constrainAngle(angle);
     setServoTarget(wrist_roll_target, angle, SERVO_MIN, SERVO_MAX);
     response = "Wrist roll moving to: " + String(angle) + " degrees";
   }
   else if (command.startsWith("GRIP")) {
     int angle = command.substring(4).toInt();
     angle = constrain(angle, GRIPPER_MIN, GRIPPER_MAX);
     setServoTarget(gripper_target, angle, GRIPPER_MIN, GRIPPER_MAX);
     response = "Gripper moving to: " + String(angle) + " degrees";
   }
   else if (command == "OPEN") {
     setServoTarget(gripper_target, GRIPPER_MAX, GRIPPER_MIN, GRIPPER_MAX);
     gripperOpen = true;
     response = "Gripper opening";
   }
   else if (command == "CLOSE") {
     setServoTarget(gripper_target, GRIPPER_MIN, GRIPPER_MIN, GRIPPER_MAX);
     gripperOpen = false;
     response = "Gripper closing";
   }
   else if (command == "HOME") {
     homeArmSmooth();
    response = "Arm homing to default positions smoothly";
   }
   else if (command == "ARM_STATUS") {
     response = "Arm Positions:\n";
     response += "Base: " + String((int)base_pos) + "° (target: " + String((int)base_target) + "°)\n";
     response += "Shoulder: " + String((int)shoulder_pos) + "° (target: " + String((int)shoulder_target) + "°)\n";
     response += "Elbow: " + String((int)elbow_pos) + "° (target: " + String((int)elbow_target) + "°)\n";
     response += "Wrist Pitch: " + String((int)wrist_pitch_pos) + "° (target: " + String((int)wrist_pitch_target) + "°)\n";
     response += "Wrist Roll: " + String((int)wrist_roll_pos) + "° (target: " + String((int)wrist_roll_target) + "°)\n";
     response += "Gripper: " + String((int)gripper_pos) + "° (target: " + String((int)gripper_target) + "°)";
   }
 
   // ===== SPEED CONTROL =====
   else if (command.startsWith("SPEED")) {
     int newSpeed = command.substring(5).toInt();
     if (newSpeed >= 0 && newSpeed <= maxSpeed) {
       robotSpeed = newSpeed;
       response = "Speed set to: " + String(robotSpeed);
     } else {
       response = "Invalid speed! Use 0-" + String(maxSpeed);
     }
   }
 
   // ===== SERVO SPEED CONTROL =====
   else if (command.startsWith("SERVO_SPEED")) {
     float newSpeed = command.substring(11).toFloat();
     if (newSpeed >= 0.5 && newSpeed <= 10.0) {
       base_speed = newSpeed;
       shoulder_speed = newSpeed;
       elbow_speed = newSpeed;
       wrist_pitch_speed = newSpeed;
       wrist_roll_speed = newSpeed;
       response = "Servo speed set to: " + String(newSpeed);
     } else {
       response = "Invalid servo speed! Use 0.5-10.0";
     }
   }
 
   // ===== STATUS COMMANDS =====
   else if (command == "STATUS") {
     String modeStr = (currentMode == MODE_LORA) ? "LoRa" : "Bluetooth";
     String loraStatus = loraConnected ? "Connected" : "Disconnected";
     response = "Robot Status:\n";
     response += "Control Mode: " + modeStr + "\n";
     response += "LoRa Status: " + loraStatus + "\n";
     response += "Speed: " + String(robotSpeed) + "\n";
     response += "Max Speed: " + String(maxSpeed) + "\n";
     response += "Servo Speed: " + String(base_speed) + "\n";
     response += "RSSI: " + String(rssi) + " dBm\n";
     response += "Failsafe: " + String(failsafeActive ? "Active" : "Inactive") + "\n";
     response += "Debug Mode: " + String(DEBUG_MODE ? "ON" : "OFF");
   }
 
     // ===== HELP COMMAND =====
  else if (command == "HELP") {
    response = "=== CONTROL MODES ===\n";
    response += "MODE_LORA/ML\n";
    response += "MODE_BLUETOOTH/MB\n";
    response += "MODE_STATUS\n";
    response += "DEBUG_ON/DEBUG_OFF\n";
    response += "=== MOVEMENT ===\n";
    response += "F/B/L/R/RL/RR/S\n";
    response += "SPEED[0-255]\n";
    response += "=== ARM CONTROL ===\n";
    response += "LoRa Mode:\n";
    response += " Base: Pot3 (incremental)\n";
    response += " Shoulder: Pot1 (incremental)\n";
    response += " Elbow: Pot4 (incremental)\n";
    response += " Wrist: Joy2 (incremental)\n";
    response += " SW1: Relay control toggle\n";
    response += " SW2: Wrist oscillation toggle\n";
    response += "Bluetooth Mode:\n";
    response += " BASE[0-180]\n";
    response += " SHOULDER[0-180]\n";
    response += " ELBOW[0-180]\n";
    response += " WPITCH[0-180]\n";
    response += " WROLL[0-180]\n";
    response += " GRIP[30-120]\n";
    response += " OPEN/CLOSE/HOME\n";
    response += " SERVO_SPEED[0.5-10.0]\n";
    response += " ARM_STATUS/STATUS";
  }
 
   // ===== EMERGENCY STOP =====
   else if (command == "EMERGENCY" || command == "E") {
     sendMotorCommand("EMERGENCY_STOP", 0);
     currentMotorSpeed = 0;
     targetMotorSpeed = 0;
     lastMotorCommand = "STOP";
     lastMotorSpeed = 0;
     response = "EMERGENCY STOP!";
 
     // Flash LED
     for (int i = 0; i < 6; i++) {
       digitalWrite(LED_STATUS, !digitalRead(LED_STATUS));
       delay(100);
     }
     digitalWrite(LED_STATUS, HIGH);
   }
 
   else {
     response = "Unknown command: " + command + "\nType HELP for commands";
   }
 
   // Send response to appropriate interface
   if (source == "BT") {
     SerialBT.println(response);
   } else if (source == "USB") {
     Serial.println(response);
   }
 
   // Always log to Serial Monitor for debugging (unless in debug mode to avoid clutter)
   if (!DEBUG_MODE && source == "BT") {
     Serial.println("BT Response: " + response);
   }
 }
 
 void sendMotorCommand(String command, int value) {
   String motorCmd = command + ":" + String(value);
   MotorSerial.println(motorCmd);
   
   // Only print if not in debug mode to avoid clutter
   if (!DEBUG_MODE) {
     Serial.println("Sent to Motors: " + motorCmd);
   }
 }
 
 // ===== SERVO FUNCTIONS =====
 
 void initializeServos() {
   // Allow allocation of all timers
   ESP32PWM::allocateTimer(0);
   ESP32PWM::allocateTimer(1);
   ESP32PWM::allocateTimer(2);
   ESP32PWM::allocateTimer(3);
 
   // Attach servos to pins
   base_servo.setPeriodHertz(50);
   base_servo.attach(BASE_SERVO_PIN, 500, 2400);
 
   shoulder_servo_1.setPeriodHertz(50);
   shoulder_servo_1.attach(SHOULDER_SERVO_1_PIN, 500, 2400);
 
   shoulder_servo_2.setPeriodHertz(50);
   shoulder_servo_2.attach(SHOULDER_SERVO_2_PIN, 500, 2400);
 
   elbow_servo.setPeriodHertz(50);
   elbow_servo.attach(ELBOW_SERVO_PIN, 500, 2400);
 
   wrist_pitch_servo.setPeriodHertz(50);
   wrist_pitch_servo.attach(WRIST_PITCH_SERVO_PIN, 500, 2400);
 
   wrist_roll_servo.setPeriodHertz(50);
   wrist_roll_servo.attach(WRIST_ROLL_SERVO_PIN, 500, 2400);
 
   gripper_servo.setPeriodHertz(50);
   gripper_servo.attach(GRIPPER_SERVO_PIN, 500, 2400);
 
   // Set initial speeds for smooth initial positioning
   float initSpeed = SERVO_SPEED_INIT;
   base_speed = initSpeed;
   shoulder_speed = initSpeed;
   elbow_speed = initSpeed;
   wrist_pitch_speed = initSpeed;
   wrist_roll_speed = initSpeed;
   gripper_speed = initSpeed;
 
     // Move to default positions smoothly - always home on boot
  Serial.println("Moving servos to home positions...");
   homeArmSmooth();
 
  // Wait for servos to reach home position with progress indication
   unsigned long startTime = millis();
  int lastProgress = -1;
  while (millis() - startTime < 5000) {  // Max 5 seconds wait (increased)
     updateServoPositions();
     
    // Calculate progress for user feedback
    float maxError = max({abs(base_pos - base_target), abs(shoulder_pos - shoulder_target), 
                         abs(elbow_pos - elbow_target), abs(wrist_pitch_pos - wrist_pitch_target),
                         abs(wrist_roll_pos - wrist_roll_target), abs(gripper_pos - gripper_target)});
    int progress = map(constrain(maxError, 0, 180), 180, 0, 0, 100);
    
    // Print progress every 20%
    if (progress >= lastProgress + 20) {
      Serial.print("Homing progress: "); Serial.print(progress); Serial.println("%");
      lastProgress = progress;
    }
    
    // Check if all servos have reached their targets (tighter threshold for initial homing)
     if (abs(base_pos - base_target) < SERVO_THRESHOLD &&
         abs(shoulder_pos - shoulder_target) < SERVO_THRESHOLD &&
         abs(elbow_pos - elbow_target) < SERVO_THRESHOLD &&
         abs(wrist_pitch_pos - wrist_pitch_target) < SERVO_THRESHOLD &&
         abs(wrist_roll_pos - wrist_roll_target) < SERVO_THRESHOLD &&
         abs(gripper_pos - gripper_target) < SERVO_THRESHOLD) {
      Serial.println("Homing complete: 100%");
       break;
     }
    delay(20);  // Slightly longer delay for smoother initial movement
   }
 
   // Reset speeds to normal after initialization
   base_speed = SERVO_SPEED;
   shoulder_speed = SERVO_SPEED;
   elbow_speed = SERVO_SPEED;
   wrist_pitch_speed = SERVO_SPEED;
   wrist_roll_speed = SERVO_SPEED;
   gripper_speed = SERVO_SPEED_FAST;
 
   Serial.println("Servos initialized and homed smoothly");
 }
 
 // ===== HOME ARM SMOOTHLY =====
 void homeArmSmooth() {
   if (!DEBUG_MODE) {
     Serial.println("Homing arm smoothly...");
   }
 
  // Set homing flags for incremental control servos
  baseHoming = true;
  shoulderHoming = true;
  elbowHoming = true;
  
  // Set all targets to home positions
  base_target = DEFAULT_BASE_POS;
  shoulder_target = DEFAULT_SHOULDER_POS; 
  elbow_target = DEFAULT_ELBOW_POS;
   setServoTarget(wrist_pitch_target, DEFAULT_WRIST_PITCH_POS, SERVO_MIN, SERVO_MAX);
   setServoTarget(wrist_roll_target, DEFAULT_WRIST_ROLL_POS, SERVO_MIN, SERVO_MAX);
   setServoTarget(gripper_target, DEFAULT_GRIPPER_POS, GRIPPER_MIN, GRIPPER_MAX);
  
  // Sync smooth targets to home positions for clean homing
  baseSmooth = DEFAULT_BASE_POS;
  shoulderSmooth = DEFAULT_SHOULDER_POS;
  elbowSmooth = DEFAULT_ELBOW_POS;
 
   // Temporarily increase speed for homing
   float oldBaseSpeed = base_speed;
   float oldShoulderSpeed = shoulder_speed;
   float oldElbowSpeed = elbow_speed;
   float oldWristPitchSpeed = wrist_pitch_speed;
   float oldWristRollSpeed = wrist_roll_speed;
   float oldGripperSpeed = gripper_speed;
 
   base_speed = SERVO_SPEED_HOMING;
   shoulder_speed = SERVO_SPEED_HOMING;
   elbow_speed = SERVO_SPEED_HOMING;
   wrist_pitch_speed = SERVO_SPEED_HOMING;
   wrist_roll_speed = SERVO_SPEED_HOMING;
   gripper_speed = SERVO_SPEED_HOMING;
 
   // Wait a moment then restore speeds
   delay(100);
 
   base_speed = oldBaseSpeed;
   shoulder_speed = oldShoulderSpeed;
   elbow_speed = oldElbowSpeed;
   wrist_pitch_speed = oldWristPitchSpeed;
   wrist_roll_speed = oldWristRollSpeed;
   gripper_speed = oldGripperSpeed;
 
   if (!DEBUG_MODE) {
     Serial.println("Arm homing to default positions");
   }
 }
 
 // ===== LEGACY HOME ARM (kept for compatibility but now uses smooth movement) =====
 void homeArm() {
   homeArmSmooth();
 }
 
 int constrainAngle(int angle) {
  return constrain(angle, SERVO_MIN, SERVO_MAX);
}

// ===== UPDATE SWITCH CONTROLS =====
void updateSwitchControls() {
  // Only process switch controls if we have valid LoRa data
  if (currentMode != MODE_LORA || !loraConnected || failsafeActive) {
    return;
  }
  
  // === SW1 RELAY CONTROL ===
  bool sw1 = (currentData.switches & 0x01) ? true : false;
  if (sw1 != prevSW1) {
    relayActive = sw1;
    digitalWrite(RELAY_PIN, relayActive ? LOW : HIGH);  // Low-active relay
    if (!DEBUG_MODE) {
      Serial.println(relayActive ? "Relay activated (LOW)" : "Relay deactivated (HIGH)");
    }
  }
  prevSW1 = sw1;
  
  // === SW2 WRIST OSCILLATION CONTROL ===
  bool sw2 = (currentData.switches & 0x02) ? true : false;
  if (sw2 != prevSW2) {
    wristOscillationActive = sw2;
    if (wristOscillationActive) {
      // Start oscillation - move to default position first
      wristOscillationTarget = WRIST_ROLL_DEFAULT;
      setServoTarget(wrist_roll_target, wristOscillationTarget, SERVO_MIN, SERVO_MAX);
      lastOscillationUpdate = millis();
      oscillationDirection = true;  // Start moving positive
      if (!DEBUG_MODE) {
        Serial.println("Wrist oscillation started - moving to default position");
      }
    } else {
      // Stop oscillation - return to default
      setServoTarget(wrist_roll_target, WRIST_ROLL_DEFAULT, SERVO_MIN, SERVO_MAX);
      if (!DEBUG_MODE) {
        Serial.println("Wrist oscillation stopped - returning to default");
      }
    }
  }
  prevSW2 = sw2;
}

// ===== UPDATE WRIST OSCILLATION =====
void updateWristOscillation() {
  if (!wristOscillationActive) {
    return;
  }
  
  // Check if enough time has passed and servo has reached target
  if (millis() - lastOscillationUpdate > OSCILLATION_DELAY) {
    // Check if wrist roll servo is close to current target (within 5 degrees)
    if (abs(wrist_roll_pos - wristOscillationTarget) < 5.0) {
      // Switch direction
      if (oscillationDirection) {
        // Was moving positive, now move negative
        wristOscillationTarget = WRIST_ROLL_NEGATIVE;
        oscillationDirection = false;
        if (!DEBUG_MODE) {
          Serial.println("Wrist oscillation: moving to negative position (41°)");
        }
      } else {
        // Was moving negative, now move positive
        wristOscillationTarget = WRIST_ROLL_POSITIVE;
        oscillationDirection = true;
        if (!DEBUG_MODE) {
          Serial.println("Wrist oscillation: moving to positive position (131°)");
        }
      }
      
      // Set new target and reset timer
      setServoTarget(wrist_roll_target, wristOscillationTarget, SERVO_MIN, SERVO_MAX);
      lastOscillationUpdate = millis();
    }
  }
}