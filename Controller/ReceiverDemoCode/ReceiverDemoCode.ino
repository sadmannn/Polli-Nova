/*
 * Professional RC Receiver for ESP32 + LoRa SX1278
 * Real-time serial output with failsafe
 * Auto-reconnect and signal monitoring
 */

#include <SPI.h>
#include <LoRa.h>

// ========== PIN DEFINITIONS ==========
// LoRa Module Pins (must match transmitter)
#define SCK     18    
#define MISO    19    
#define MOSI    23    
#define SS      5     
#define RST     14    
#define DI0     2     

// ========== CONFIGURATION ==========
// LoRa Settings (must match transmitter)
#define LORA_FREQUENCY 433E6      
#define LORA_BANDWIDTH 250E3      
#define LORA_SPREADING 7          
#define LORA_CODING_RATE 5        
#define LORA_SYNC_WORD 0x34       

// Timing Configuration
#define FAILSAFE_TIMEOUT 500      // Activate failsafe after 500ms
#define PRINT_INTERVAL 50         // Print data every 50ms

// ========== DATA STRUCTURES ==========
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

// ========== GLOBAL VARIABLES ==========
ControlPacket rxPacket;
ControlPacket safePacket;  // Failsafe values
ControlPacket currentData; // Current output values

unsigned long lastPacketTime = 0;
unsigned long lastPrintTime = 0;
uint8_t lastSequence = 255;
bool connectionActive = false;
bool failsafeActive = false;

// Statistics
uint32_t packetsReceived = 0;
uint32_t packetsCorrupted = 0;
uint32_t packetsMissed = 0;
int16_t rssi = 0;
float snr = 0;

// ========== SETUP ==========
void setup() {
  Serial.begin(500000);  // Fast serial for real-time output
  delay(100);
  
  Serial.println(F("\n========================================"));
  Serial.println(F("   Professional RC Receiver v1.0"));
  Serial.println(F("========================================"));
  
  // Initialize failsafe values
  initFailsafe();
  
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
      while (1) { delay(1000); }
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
  
  Serial.println(F("OK!"));
  Serial.println(F("\nWaiting for transmitter..."));
  Serial.println(F("========================================\n"));
  
  // Print header for data stream
  delay(1000);
  Serial.println(F("P1,P2,P3,P4,J1X,J1Y,J2X,J2Y,SW1,SW2,J1B,J2B,RSSI,STATUS"));
}

// ========== INITIALIZE FAILSAFE ==========
void initFailsafe() {
  safePacket.pot1 = 2048;   // Center
  safePacket.pot2 = 2048;   // Center
  safePacket.pot3 = 0;       // Minimum
  safePacket.pot4 = 0;       // Minimum
  safePacket.joy1X = 2048;   // Center
  safePacket.joy1Y = 2048;   // Center
  safePacket.joy2X = 2048;   // Center
  safePacket.joy2Y = 2048;   // Center
  safePacket.switches = 0;   // All off
  
  currentData = safePacket;
}

// ========== CALCULATE CHECKSUM ==========
uint8_t calculateChecksum(ControlPacket* packet) {
  uint8_t checksum = 0;
  uint8_t* data = (uint8_t*)packet;
  for (uint8_t i = 0; i < sizeof(ControlPacket) - 1; i++) {
    checksum ^= data[i];
  }
  return checksum;
}

// ========== SEND ACKNOWLEDGMENT ==========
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

// ========== PROCESS INCOMING PACKETS ==========
void processPackets() {
  int packetSize = LoRa.parsePacket();
  
  if (packetSize == sizeof(ControlPacket)) {
    // Read packet
    LoRa.readBytes((uint8_t*)&rxPacket, sizeof(ControlPacket));
    
    // Get signal quality
    rssi = LoRa.packetRssi();
    snr = LoRa.packetSnr();
    
    // Validate packet
    if (rxPacket.header == 0xAA) {
      uint8_t calculated = calculateChecksum(&rxPacket);
      
      if (calculated == rxPacket.checksum) {
        // Valid packet
        packetsReceived++;
        lastPacketTime = millis();
        
        // Check sequence
        if (lastSequence != 255) {
          uint8_t expectedSeq = (lastSequence + 1) & 0xFF;
          if (rxPacket.sequence != expectedSeq) {
            uint8_t missed = rxPacket.sequence - expectedSeq;
            if (missed > 0 && missed < 100) {
              packetsMissed += missed;
            }
          }
        }
        lastSequence = rxPacket.sequence;
        
        // Update connection status
        if (!connectionActive) {
          connectionActive = true;
          Serial.println(F("# TRANSMITTER CONNECTED"));
        }
        
        if (failsafeActive) {
          failsafeActive = false;
          Serial.println(F("# SIGNAL RESTORED"));
        }
        
        // Store data
        currentData = rxPacket;
        
        // Send acknowledgment
        sendAck(rxPacket.sequence);
        
      } else {
        packetsCorrupted++;
      }
    }
  }
}

// ========== CHECK FAILSAFE ==========
void checkFailsafe() {
  if (millis() - lastPacketTime > FAILSAFE_TIMEOUT && connectionActive) {
    if (!failsafeActive) {
      failsafeActive = true;
      currentData = safePacket;
      Serial.println(F("# FAILSAFE ACTIVATED"));
    }
  }
  
  // Complete connection loss
  if (millis() - lastPacketTime > 2000 && connectionActive) {
    connectionActive = false;
    Serial.println(F("# CONNECTION LOST"));
  }
}

// ========== OUTPUT DATA ==========
void outputData() {
  if (millis() - lastPrintTime >= PRINT_INTERVAL) {
    lastPrintTime = millis();
    
    // Output format: CSV for easy parsing
    // P1,P2,P3,P4,J1X,J1Y,J2X,J2Y,SW1,SW2,J1B,J2B,RSSI,STATUS
    
    Serial.print(currentData.pot1);
    Serial.print(",");
    Serial.print(currentData.pot2);
    Serial.print(",");
    Serial.print(currentData.pot3);
    Serial.print(",");
    Serial.print(currentData.pot4);
    Serial.print(",");
    Serial.print(currentData.joy1X);
    Serial.print(",");
    Serial.print(currentData.joy1Y);
    Serial.print(",");
    Serial.print(currentData.joy2X);
    Serial.print(",");
    Serial.print(currentData.joy2Y);
    Serial.print(",");
    Serial.print((currentData.switches & 0x01) ? 1 : 0);  // SW1
    Serial.print(",");
    Serial.print((currentData.switches & 0x02) ? 1 : 0);  // SW2
    Serial.print(",");
    Serial.print((currentData.switches & 0x04) ? 1 : 0);  // Joy1 Btn
    Serial.print(",");
    Serial.print((currentData.switches & 0x08) ? 1 : 0);  // Joy2 Btn
    Serial.print(",");
    Serial.print(rssi);
    Serial.print(",");
    
    // Status field
    if (failsafeActive) {
      Serial.println("FAILSAFE");
    } else if (connectionActive) {
      Serial.println("OK");
    } else {
      Serial.println("NO_SIGNAL");
    }
  }
}

// ========== MAIN LOOP ==========
void loop() {
  // Process any incoming packets
  processPackets();
  
  // Check failsafe condition
  checkFailsafe();
  
  // Output data at regular intervals
  outputData();
}