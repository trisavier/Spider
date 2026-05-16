/*
 * NRF24L01 TRANSMITTER - ULTRA STABLE VERSION
 * Maximum reliability with aggressive error handling
 * 
 * CRITICAL HARDWARE REQUIREMENTS:
 * 1. 100uF capacitor between NRF VCC and GND (MANDATORY!)
 * 2. Short wires (<10cm) with good connections
 * 3. 3.3V regulated power (measure = 3.3V +/-0.05V)
 * 4. Keep away from USB cables and WiFi (>20cm)
 * 
 * Pin connections:
 * CE  -> Pin 9
 * CSN -> Pin 10
 * SCK -> Pin 13
 * MOSI -> Pin 11
 * MISO -> Pin 12
 * VCC -> 3.3V (REQUIRED!)
 * GND -> GND
 */

#include <SPI.h>
#include <nRF24L01.h>
#include <RF24.h>

#define CE_PIN 9
#define CSN_PIN 10

RF24 radio(CE_PIN, CSN_PIN);
const byte address[6] = "00001";

struct CommandPackage {
  int command;
  unsigned long timestamp;
  int checksum;
} data;

int lastCommand = -1;
unsigned long lastSendTime = 0;
int failCount = 0;
int successCount = 0;
int consecutiveFails = 0;
unsigned long lastResetTime = 0;

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000);
  
  Serial.println("=================================");
  Serial.println("NRF24L01 TX - ULTRA STABLE");
  Serial.println("=================================");
  
  Serial.println("Checking hardware...");
  delay(200);
  
  if (!radio.begin()) {
    Serial.println("!!! FATAL: NRF24L01 NOT DETECTED !!!");
    Serial.println("CHECKLIST:");
    Serial.println("[ ] VCC connected to 3.3V (NOT 5V!)");
    Serial.println("[ ] 100uF capacitor on VCC-GND");
    Serial.println("[ ] All 8 pins connected properly");
    Serial.println("[ ] Short wires (<10cm)");
    Serial.println("[ ] Try another NRF24L01 module");
    while (1) {
      digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
      delay(200);
    }
  }
  
  if (!radio.isChipConnected()) {
    Serial.println("!!! WARNING: Chip connection unstable");
    Serial.println("Check: Loose wires, bad solder, fake module");
  }
  
  radio.openWritingPipe(address);
  // radio.setPALevel(RF24_PA_MAX);
  radio.setPALevel(RF24_PA_LOW);   // hoặc RF24_PA_MIN nếu vẫn fail

  // radio.setChannel(76);
  radio.setChannel(108);   // hoặc 100 / 110

  radio.setDataRate(RF24_250KBPS);
  // radio.setRetries(15, 15);
  radio.setRetries(5, 10);

  radio.setAutoAck(true);
  radio.enableAckPayload();
  radio.enableDynamicPayloads();
  radio.setCRCLength(RF24_CRC_16);
  radio.stopListening();
  
  radio.flush_tx();
  radio.flush_rx();
  
  delay(100);
  if (radio.isChipConnected()) {
    Serial.println("[OK] NRF24L01 initialized");
    Serial.println("Config: PA_MAX | 250Kbps | Ch76");
    printDiagnostics();
  } else {
    Serial.println("[ERROR] Config verification failed!");
  }
  
  Serial.println("=================================");
  pinMode(LED_BUILTIN, OUTPUT);
}

void loop() {
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    int command = input.toInt();
    
    if (command >= 0 && command <= 5) {
      sendCommand(command);
    }
  }
  
  static unsigned long lastHealthCheck = 0;
  if (millis() - lastHealthCheck > 5000) {
    if (!radio.isChipConnected()) {
      Serial.println("!!! CHIP DISCONNECTED - Reconnecting...");
      resetRadio();
    }
    lastHealthCheck = millis();
  }
  
  static unsigned long lastStats = 0;
  if (millis() - lastStats > 10000 && (successCount + failCount > 0)) {
    int rate = (successCount * 100) / (successCount + failCount);
    Serial.print("Stats: OK=");
    Serial.print(successCount);
    Serial.print(" FAIL=");
    Serial.print(failCount);
    Serial.print(" Rate=");
    Serial.print(rate);
    Serial.println("%");
    
    if (rate < 80) {
      Serial.println("!!! WARNING: Success rate < 80%");
      Serial.println("ACTION: Check capacitor and wiring!");
    }
    lastStats = millis();
  }
}

void sendCommand(int command) {
  data.command = command;
  data.timestamp = millis();
  data.checksum = command + (data.timestamp % 1000);
  
  bool success = false;
  
  for (int attempt = 0; attempt < 7; attempt++) {
    if (attempt > 0) {
      delayMicroseconds(200 + (attempt * 100));
    }
    
    success = radio.write(&data, sizeof(data));
    
    if (success) {
      consecutiveFails = 0;
      digitalWrite(LED_BUILTIN, HIGH);
      break;
    }
    
    if (attempt > 2) {
      radio.flush_tx();
    }
  }
  
  if (success) {
    if (command != lastCommand) {
      Serial.print("[OK] ");
      printCommand(command);
      Serial.println();
    }
    lastCommand = command;
    successCount++;
  } else {
    consecutiveFails++;
    failCount++;
    digitalWrite(LED_BUILTIN, LOW);
    
    Serial.print("[FAIL x");
    Serial.print(consecutiveFails);
    Serial.print("] ");
    printCommand(command);
    
    if (consecutiveFails >= 2 && (millis() - lastResetTime > 2000)) {
      Serial.println();
      Serial.println(">>> AUTO RESET (consecutive fails)");
      resetRadio();
      
      delay(50);
      if (radio.write(&data, sizeof(data))) {
        Serial.println("[OK] Sent after reset");
        successCount++;
        consecutiveFails = 0;
      } else {
        Serial.println("[FAIL] Still failing after reset!");
        Serial.println(">>> HARDWARE PROBLEM <<<");
        printDiagnostics();
      }
    } else {
      Serial.println();
    }
  }
}

void resetRadio() {
  Serial.println("Resetting NRF24L01...");
  lastResetTime = millis();
  
  radio.powerDown();
  delay(150);
  radio.powerUp();
  delay(150);
  
  radio.openWritingPipe(address);
  // radio.setPALevel(RF24_PA_MAX);
  radio.setPALevel(RF24_PA_LOW);   // hoặc RF24_PA_MIN nếu vẫn fail

  radio.setChannel(76);
  radio.setDataRate(RF24_250KBPS);
  radio.setRetries(15, 15);
  radio.setAutoAck(true);
  radio.enableAckPayload();
  radio.enableDynamicPayloads();
  radio.setCRCLength(RF24_CRC_16);
  radio.stopListening();
  
  radio.flush_tx();
  radio.flush_rx();
  
  delay(50);
  
  if (radio.isChipConnected()) {
    Serial.println("[OK] Reset complete");
  } else {
    Serial.println("[ERROR] Reset failed - chip not responding!");
  }
}

void printCommand(int cmd) {
  switch(cmd) {
    case 0: Serial.print("SIT"); break;
    case 1: Serial.print("STAND"); break;
    case 2: Serial.print("R-TURN"); break;
    case 3: Serial.print("L-TURN"); break;
    case 4: Serial.print("FWD"); break;
    case 5: Serial.print("BACK"); break;
  }
}

void printDiagnostics() {
  Serial.println("--- Diagnostics ---");
  Serial.print("Chip connected: ");
  Serial.println(radio.isChipConnected() ? "YES" : "NO");
  Serial.print("PA Level: ");
  Serial.println(radio.getPALevel());
  Serial.print("Data Rate: ");
  Serial.println(radio.getDataRate() == RF24_250KBPS ? "250K" : 
                 radio.getDataRate() == RF24_1MBPS ? "1M" : "2M");
  Serial.print("Channel: ");
  Serial.println(radio.getChannel());
  Serial.println("-------------------");
}