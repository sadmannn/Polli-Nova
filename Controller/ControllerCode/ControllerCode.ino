/*
 * Professional RC Transmitter for ESP32 + LoRa SX1278
 * Optimized for close range (up to 500m) with high reliability
 * Update rate: 50Hz (perfect for RC control)
 */

#include <SPI.h>
#include <LoRa.h>

// ========== PIN DEFINITIONS ==========
// LoRa Module Pins
#define SCK     18    
#define MISO    19    
#define MOSI    23    
#define SS      5     
#define RST     14    
#define DI0     2     

// Analog Inputs
#define POT1_PIN    32    
#define POT2_PIN    33    
#define POT3_PIN    34    
#define POT4_PIN    35    
#define JOY1_X_PIN  36    
#define JOY1_Y_PIN  39    
#define JOY2_X_PIN  26    
#define JOY2_Y_PIN  27    

// Digital Inputs
#define JOY1_BTN_PIN 13   // Joystick 1 button
#define JOY2_BTN_PIN 12   // Joystick 2 button
#define SWITCH1_PIN  15   // Toggle switch 1
#define SWITCH2_PIN  4    // Toggle switch 2

// ========== CONFIGURATION ==========
// Set to true if no controls connected (for testing)
#define TEST_MODE false

// LoRa Settings - Optimized for close range & speed
#define LORA_FREQUENCY 433E6      // 433MHz (change to 868E6 or 915E6 for your region)
#define LORA_BANDWIDTH 250E3      // 250kHz - good balance
#define LORA_SPREADING 7          // SF7 - fast with good reliability  
#define LORA_CODING_RATE 5        // 4/5 coding rate
#define LORA_TX_POWER 17          // 17dBm - good for close range
#define LORA_SYNC_WORD 0x34       // Private network ID



// Timing Configuration
#define SEND_INTERVAL 20          // 20ms = 50Hz update rate
#define CONNECTION_TIMEOUT 500    // Consider disconnected after 500ms

// ========== DATA STRUCTURES ==========
struct ControlPacket {
  uint8_t header;         // 0xAA packet identifier
  uint8_t sequence;       // Packet sequence number
  uint16_t pot1;          // Potentiometer 1 (0-4095)
  uint16_t pot2;          // Potentiometer 2 (0-4095)
  uint16_t pot3;          // Potentiometer 3 (0-4095)
  uint16_t pot4;          // Potentiometer 4 (0-4095)
  uint16_t joy1X;         // Joystick 1 X-axis (0-4095)
  uint16_t joy1Y;         // Joystick 1 Y-axis (0-4095)
  uint16_t joy2X;         // Joystick 2 X-axis (0-4095)
  uint16_t joy2Y;         // Joystick 2 Y-axis (0-4095)
  uint8_t switches;       // Bit 0-1: SW1-2, Bit 2-3: Joy buttons
  uint8_t rssi;           // Signal strength from receiver
  uint8_t checksum;       // XOR checksum
} __attribute__((packed));

// ========== GLOBAL VARIABLES ==========
ControlPacket txPacket;
uint8_t sequenceNumber = 0;
unsigned long lastTransmit = 0;
unsigned long lastReceiverSeen = 0;
bool connectionActive = false;
uint8_t connectionStrength = 0;

// Statistics
uint32_t packetsSent = 0;
uint32_t packetsAcked = 0;

// Simple moving average filter for analog inputs
class AnalogFilter {
private:
  uint16_t buffer[4];
  uint8_t index;
  uint32_t sum;
  
public:
  AnalogFilter() : index(0), sum(0) {
    memset(buffer, 0, sizeof(buffer));
  }
  
  uint16_t filter(uint16_t newVal) {
    sum = sum - buffer[index] + newVal;
    buffer[index] = newVal;
    index = (index + 1) & 3;
    return sum >> 2;  // Divide by 4
  }
};

// Create filter instances
AnalogFilter pot1Filter, pot2Filter, pot3Filter, pot4Filter;
AnalogFilter joy1XFilter, joy1YFilter, joy2XFilter, joy2YFilter;

// ========== SETUP ==========
void setup() {
  Serial.begin(115200);
  delay(100);
  
  Serial.println(F("\n========================================"));
  Serial.println(F("   Professional RC Transmitter v1.0"));
  Serial.println(F("========================================"));
  
  // Configure digital inputs with pullups
  pinMode(JOY1_BTN_PIN, INPUT_PULLUP);
  pinMode(JOY2_BTN_PIN, INPUT_PULLUP);
  pinMode(SWITCH1_PIN, INPUT_PULLUP);
  pinMode(SWITCH2_PIN, INPUT_PULLUP);
  
  // Configure ADC
  analogReadResolution(12);      // 12-bit resolution
  analogSetAttenuation(ADC_11db); // Full 0-3.3V range
  
  // Initialize SPI and LoRa
  SPI.begin(SCK, MISO, MOSI, SS);
  LoRa.setPins(SS, RST, DI0);
  
  Serial.print(F("Initializing LoRa... "));
  
  int retries = 0;
  while (!LoRa.begin(LORA_FREQUENCY)) {
    Serial.print(".");
    delay(500);
    if (++retries > 10) {
      Serial.println(F("\n[ERROR] LoRa module not found!"));
      Serial.println(F("Check wiring: SCK=18, MISO=19, MOSI=23, SS=5, RST=14, DI0=2"));
      while (1) { delay(1000); }
    }
  }
  
  // Configure LoRa parameters
  LoRa.setSpreadingFactor(LORA_SPREADING);
  LoRa.setSignalBandwidth(LORA_BANDWIDTH);
  LoRa.setCodingRate4(LORA_CODING_RATE);
  LoRa.setTxPower(LORA_TX_POWER);
  LoRa.setSyncWord(LORA_SYNC_WORD);
  LoRa.enableCrc();
  
  Serial.println(F("OK!"));
  Serial.print(F("Frequency: ")); Serial.print(LORA_FREQUENCY/1E6); Serial.println(F(" MHz"));
  Serial.print(F("Bandwidth: ")); Serial.print(LORA_BANDWIDTH/1E3); Serial.println(F(" kHz"));
  Serial.print(F("TX Power: ")); Serial.print(LORA_TX_POWER); Serial.println(F(" dBm"));
  
  if (TEST_MODE) {
    Serial.println(F("\n[TEST MODE] Using default values"));
  }
  
  Serial.println(F("\nTransmitter ready!\n"));
  Serial.println(F("Status format: [Time] [Con] [Str] [Rate] [Stats]"));
  Serial.println(F("========================================\n"));
}

// ========== READ CONTROLS ==========
void readControls() {
  if (TEST_MODE) {
    // Test mode - send neutral values
    txPacket.pot1 = 2048;
    txPacket.pot2 = 2048;
    txPacket.pot3 = 0;
    txPacket.pot4 = 0;
    txPacket.joy1X = 2048;
    txPacket.joy1Y = 2048;
    txPacket.joy2X = 2048;
    txPacket.joy2Y = 2048;
    txPacket.switches = 0;
  } else {
    // Read and filter analog inputs
    txPacket.pot1 = pot1Filter.filter(analogRead(POT1_PIN));
    txPacket.pot2 = pot2Filter.filter(analogRead(POT2_PIN));
    txPacket.pot3 = pot3Filter.filter(analogRead(POT3_PIN));
    txPacket.pot4 = pot4Filter.filter(analogRead(POT4_PIN));
    txPacket.joy1X = joy1XFilter.filter(analogRead(JOY1_X_PIN));
    txPacket.joy1Y = joy1YFilter.filter(analogRead(JOY1_Y_PIN));
    txPacket.joy2X = joy2XFilter.filter(analogRead(JOY2_X_PIN));
    txPacket.joy2Y = joy2YFilter.filter(analogRead(JOY2_Y_PIN));
    
    // Read digital inputs (buttons are active LOW with pullup)
    txPacket.switches = 0;
    if (digitalRead(SWITCH1_PIN) == LOW) txPacket.switches |= 0x01;
    if (digitalRead(SWITCH2_PIN) == LOW) txPacket.switches |= 0x02;
    if (digitalRead(JOY1_BTN_PIN) == LOW) txPacket.switches |= 0x04;
    if (digitalRead(JOY2_BTN_PIN) == LOW) txPacket.switches |= 0x08;
  }
}

// ========== CALCULATE CHECKSUM ==========
uint8_t calculateChecksum() {
  uint8_t checksum = 0;
  uint8_t* data = (uint8_t*)&txPacket;
  for (uint8_t i = 0; i < sizeof(ControlPacket) - 1; i++) {
    checksum ^= data[i];
  }
  return checksum;
}

// ========== TRANSMIT PACKET ==========
void transmitPacket() {
  // Prepare packet
  txPacket.header = 0xAA;
  txPacket.sequence = sequenceNumber++;
  txPacket.checksum = calculateChecksum();
  
  // Send packet
  LoRa.beginPacket();
  LoRa.write((uint8_t*)&txPacket, sizeof(ControlPacket));
  LoRa.endPacket();
  
  packetsSent++;
  
  // Quick check for ACK (non-blocking)
  unsigned long ackTimeout = millis() + 10; // 10ms timeout
  while (millis() < ackTimeout) {
    int packetSize = LoRa.parsePacket();
    if (packetSize == 3) {
      uint8_t ackHeader = LoRa.read();
      uint8_t ackSeq = LoRa.read();
      uint8_t rxRssi = LoRa.read();
      
      if (ackHeader == 0xAC && ackSeq == txPacket.sequence) {
        packetsAcked++;
        lastReceiverSeen = millis();
        connectionActive = true;
        txPacket.rssi = rxRssi;
        connectionStrength = map(constrain(rxRssi, 40, 120), 40, 120, 100, 0);
        break;
      }
    }
  }
}

// ========== UPDATE CONNECTION STATUS ==========
void updateConnectionStatus() {
  if (millis() - lastReceiverSeen > CONNECTION_TIMEOUT) {
    if (connectionActive) {
      connectionActive = false;
      connectionStrength = 0;
      Serial.println(F("\n[WARNING] Connection lost! Check receiver..."));
    }
  }
}

// ========== PRINT STATUS ==========
void printStatus() {
  static unsigned long lastPrint = 0;
  static uint32_t lastPacketsSent = 0;
  
  if (millis() - lastPrint >= 1000) {
    unsigned long now = millis();
    uint32_t packetsThisSecond = packetsSent - lastPacketsSent;
    
    Serial.print(F("["));
    Serial.print(now / 1000);
    Serial.print(F("s] "));
    
    // Connection status
    Serial.print(connectionActive ? F("CONNECTED  ") : F("NO SIGNAL  "));
    
    // Signal strength bar
    Serial.print(F("STR["));
    int bars = connectionStrength / 20;
    for (int i = 0; i < 5; i++) {
      Serial.print(i < bars ? "■" : "□");
    }
    Serial.print(F("] "));
    
    // Packet rate
    Serial.print(packetsThisSecond);
    Serial.print(F("Hz "));
    
    // Success rate
    if (packetsSent > 0) {
      Serial.print(F("("));
      Serial.print((packetsAcked * 100) / packetsSent);
      Serial.print(F("%) "));
    }
    
    // Total stats
    Serial.print(F("TX:"));
    Serial.print(packetsSent);
    Serial.print(F(" RX:"));
    Serial.print(packetsAcked);
    
    Serial.println();
    
    lastPrint = now;
    lastPacketsSent = packetsSent;
  }
}

// ========== MAIN LOOP ==========
void loop() {
  unsigned long now = millis();
  
  // Transmit at regular intervals
  if (now - lastTransmit >= SEND_INTERVAL) {
    lastTransmit = now;
    readControls();
    transmitPacket();
  }
  
  // Update connection status
  updateConnectionStatus();
  
  // Print status every second
  printStatus();
}