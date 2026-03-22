#include <Arduino.h>
#include <ModbusMaster.h>

// Define Modbus parameters (Page 16, Page 19)
#define BAUD_RATE 9600         // Default baud rate, 8N1 (Page 16)
#define RESPONSE_TIMEOUT 1000  // Timeout in ms (Page 14)
#define T_3_5_MS 4             // Approx 3.5 char time at 9600 baud (Page 18)
#define RS485_DE_PIN 2         // GPIO for RS485 DE/RE (optional, comment out if not used)
#define UART_TX_PIN 4          // Custom TX pin (GP4)
#define UART_RX_PIN 5          // Custom RX pin (GP5)
#define MAX_SLAVE_ID 247       // Max slave ID (Page 19)
#define MAX_PACKET_SIZE 256    // Maximum Modbus packet size

// Instantiate ModbusMaster object
ModbusMaster modbus;

// Global variables for scan results
bool slavesFound[MAX_SLAVE_ID + 1] = { false };  // Track found slaves
uint8_t foundSlaveCount = 0;

// Packet capture variables
uint8_t txPacket[MAX_PACKET_SIZE];
uint8_t rxPacket[MAX_PACKET_SIZE];
uint16_t txPacketLength = 0;
uint16_t rxPacketLength = 0;

void setup() {
  // Initialize USB serial for debugging
  Serial.begin(115200);
  delay(2000);  // Give more time for serial to initialize
  Serial.println("=== MODBUS RTU MASTER WITH PACKET ANALYSIS ===");
  Serial.println("PI-MBUS-300 Rev. J - Enhanced Debug Version");
  Serial.print("Using UART0 with TX: GP");
  Serial.print(UART_TX_PIN);
  Serial.print(", RX: GP");
  Serial.println(UART_RX_PIN);
  Serial.println("===============================================\n");

  // Initialize RS485 direction control (optional, Page 13)
#ifdef RS485_DE_PIN
  pinMode(RS485_DE_PIN, OUTPUT);
  digitalWrite(RS485_DE_PIN, LOW);  // Default to receive mode
  Serial.println("RS485 DE/RE control enabled on pin " + String(RS485_DE_PIN));
#else
  Serial.println("RS485 DE/RE control disabled (auto direction)");
#endif

  // Initialize Modbus on Serial1 (UART0) with custom TX and RX pins
  Serial1.setTX(UART_TX_PIN);            // Set TX pin (GP4)
  Serial1.setRX(UART_RX_PIN);            // Set RX pin (GP5)
  Serial1.begin(BAUD_RATE, SERIAL_8N1);  // 8 data bits, no parity, 1 stop bit (Page 16)

  // Clear any residual data in the buffer
  delay(100);
  while (Serial1.available()) {
    Serial1.read();
  }

  // Configure modbus communication parameters
  modbus.setTimeOut(RESPONSE_TIMEOUT);  // Set response timeout (Page 14)

  // Quick scan for active slaves (reduced range for demo)
  Serial.println("Quick scanning for Modbus slaves (ID 1-10 for demo)...");
  quickScanSlaveIDs();

  // Print summary
  printScanSummary();
}

void loop() {
  // Communicate with found slaves using different function codes
  if (foundSlaveCount > 0) {
    Serial.println("\n=== STARTING COMMUNICATION CYCLE ===");

    for (uint8_t i = 1; i <= 10; i++) {  // Limited range for demo
      if (slavesFound[i]) {
        Serial.println("\n--- Communicating with Slave ID " + String(i) + " ---");

        // Test different Modbus functions
        testDiagnostic(i);
        delay(500);
        testReadHoldingRegisters(i);
        delay(500);
        testReadInputRegisters(i);
        delay(500);
        testReadCoils(i);
        delay(500);
        testWriteSingleRegister(i);
        delay(500);

        Serial.println("--- End communication with Slave " + String(i) + " ---\n");
      }
    }

    Serial.println("=== COMMUNICATION CYCLE COMPLETE ===\n");
  } else {
    Serial.println("No slaves found. Retrying scan...");
    quickScanSlaveIDs();
  }

  delay(5000);  // Wait before next cycle
}

void quickScanSlaveIDs() {
  uint16_t test_data = 0xA537;  // Test data for diagnostic (Page 83)
  foundSlaveCount = 0;

  // Clear found slaves array
  for (uint8_t i = 0; i <= MAX_SLAVE_ID; i++) {
    slavesFound[i] = false;
  }

  Serial.println("Starting quick slave scan (ID 1-10)...");

  for (uint8_t slaveID = 1; slaveID <= 10; slaveID++) {  // Limited range for demo
    Serial.print("Testing slave ID ");
    Serial.print(slaveID);
    Serial.print("... ");

    // Initialize Modbus for current slave ID
    modbus.begin(slaveID, Serial1);

    // Clear buffer and ensure proper timing
    delay(T_3_5_MS);
    while (Serial1.available()) Serial1.read();

    // Capture and send diagnostic packet
    if (sendDiagnosticPacket(slaveID, test_data)) {
      Serial.println("FOUND");
      slavesFound[slaveID] = true;
      foundSlaveCount++;

      // Get additional slave information
      delay(100);
      getSlaveDetails(slaveID);
    } else {
      Serial.println("No response");
    }

    delay(100);  // Short delay between slaves
  }

  Serial.println("Quick scan complete\n");
}

bool sendDiagnosticPacket(uint8_t slaveID, uint16_t testData) {
  // Manually construct diagnostic packet (Function Code 08, Subfunction 00)
  txPacketLength = 0;
  txPacket[txPacketLength++] = slaveID;            // Slave ID
  txPacket[txPacketLength++] = 0x08;               // Function Code 08 (Diagnostic)
  txPacket[txPacketLength++] = 0x00;               // Subfunction MSB (00 00 = Return Query Data)
  txPacket[txPacketLength++] = 0x00;               // Subfunction LSB
  txPacket[txPacketLength++] = (testData >> 8);    // Test data MSB
  txPacket[txPacketLength++] = (testData & 0xFF);  // Test data LSB

  // Calculate and add CRC
  uint16_t crc = calculateCRC(txPacket, txPacketLength);
  txPacket[txPacketLength++] = (crc & 0xFF);  // CRC LSB
  txPacket[txPacketLength++] = (crc >> 8);    // CRC MSB

  // Print TX packet
  printPacket("TX", slaveID, txPacket, txPacketLength);

  // Send packet
#ifdef RS485_DE_PIN
  digitalWrite(RS485_DE_PIN, HIGH);
  delayMicroseconds(10);
#endif

  Serial1.write(txPacket, txPacketLength);
  Serial1.flush();  // Wait for transmission complete

#ifdef RS485_DE_PIN
  delayMicroseconds(10);
  digitalWrite(RS485_DE_PIN, LOW);
#endif

  // Wait for response
  unsigned long startTime = millis();
  rxPacketLength = 0;

  while (millis() - startTime < RESPONSE_TIMEOUT) {
    if (Serial1.available()) {
      if (rxPacketLength < MAX_PACKET_SIZE) {
        rxPacket[rxPacketLength++] = Serial1.read();
      }
      startTime = millis();  // Reset timeout on new data
    } else if (rxPacketLength > 0) {
      // Check if we have a complete packet (minimum 5 bytes for diagnostic response)
      if (rxPacketLength >= 8 && millis() - startTime > 10) {
        break;  // Packet complete
      }
    }
  }

  if (rxPacketLength > 0) {
    // Print RX packet
    printPacket("RX", slaveID, rxPacket, rxPacketLength);

    // Validate response
    if (validateDiagnosticResponse(slaveID, testData)) {
      return true;
    }
  }

  return false;
}

bool validateDiagnosticResponse(uint8_t expectedSlaveID, uint16_t expectedData) {
  if (rxPacketLength < 8) {
    Serial.println("  → Response too short");
    return false;
  }

  if (rxPacket[0] != expectedSlaveID) {
    Serial.print("  → Slave ID mismatch. Expected: ");
    Serial.print(expectedSlaveID);
    Serial.print(", Got: ");
    Serial.println(rxPacket[0]);
    return false;
  }

  if (rxPacket[1] != 0x08) {
    Serial.print("  → Function code mismatch. Expected: 08, Got: ");
    Serial.println(rxPacket[1], HEX);
    return false;
  }

  // Check CRC
  uint16_t receivedCRC = (rxPacket[rxPacketLength - 1] << 8) | rxPacket[rxPacketLength - 2];
  uint16_t calculatedCRC = calculateCRC(rxPacket, rxPacketLength - 2);

  if (receivedCRC != calculatedCRC) {
    Serial.print("  → CRC error. Expected: 0x");
    Serial.print(calculatedCRC, HEX);
    Serial.print(", Got: 0x");
    Serial.println(receivedCRC, HEX);
    return false;
  }

  // Check test data
  uint16_t responseData = (rxPacket[4] << 8) | rxPacket[5];
  if (responseData != expectedData) {
    Serial.print("  → Test data mismatch. Expected: 0x");
    Serial.print(expectedData, HEX);
    Serial.print(", Got: 0x");
    Serial.println(responseData, HEX);
    return false;
  }

  Serial.println("  → Response validated successfully");
  return true;
}

void testDiagnostic(uint8_t slaveID) {
  Serial.println("Testing Diagnostic (FC 08):");
  uint16_t testData = 0x1234;
  sendDiagnosticPacket(slaveID, testData);
}

void testReadHoldingRegisters(uint8_t slaveID) {
  Serial.println("Testing Read Holding Registers (FC 03):");
  modbus.begin(slaveID, Serial1);

  delay(T_3_5_MS);
  while (Serial1.available()) Serial1.read();

  // Manually construct packet
  txPacketLength = 0;
  txPacket[txPacketLength++] = slaveID;  // Slave ID
  txPacket[txPacketLength++] = 0x03;     // Function Code 03
  txPacket[txPacketLength++] = 0x00;     // Starting address MSB
  txPacket[txPacketLength++] = 0x00;     // Starting address LSB
  txPacket[txPacketLength++] = 0x00;     // Quantity MSB
  txPacket[txPacketLength++] = 0x01;     // Quantity LSB (1 register)

  uint16_t crc = calculateCRC(txPacket, txPacketLength);
  txPacket[txPacketLength++] = (crc & 0xFF);
  txPacket[txPacketLength++] = (crc >> 8);

  sendAndReceivePacket(slaveID);
}

void testReadInputRegisters(uint8_t slaveID) {
  Serial.println("Testing Read Input Registers (FC 04):");

  txPacketLength = 0;
  txPacket[txPacketLength++] = slaveID;  // Slave ID
  txPacket[txPacketLength++] = 0x04;     // Function Code 04
  txPacket[txPacketLength++] = 0x00;     // Starting address MSB
  txPacket[txPacketLength++] = 0x00;     // Starting address LSB
  txPacket[txPacketLength++] = 0x00;     // Quantity MSB
  txPacket[txPacketLength++] = 0x01;     // Quantity LSB (1 register)

  uint16_t crc = calculateCRC(txPacket, txPacketLength);
  txPacket[txPacketLength++] = (crc & 0xFF);
  txPacket[txPacketLength++] = (crc >> 8);

  sendAndReceivePacket(slaveID);
}

void testReadCoils(uint8_t slaveID) {
  Serial.println("Testing Read Coils (FC 01):");

  txPacketLength = 0;
  txPacket[txPacketLength++] = slaveID;  // Slave ID
  txPacket[txPacketLength++] = 0x01;     // Function Code 01
  txPacket[txPacketLength++] = 0x00;     // Starting address MSB
  txPacket[txPacketLength++] = 0x00;     // Starting address LSB
  txPacket[txPacketLength++] = 0x00;     // Quantity MSB
  txPacket[txPacketLength++] = 0x08;     // Quantity LSB (8 coils)

  uint16_t crc = calculateCRC(txPacket, txPacketLength);
  txPacket[txPacketLength++] = (crc & 0xFF);
  txPacket[txPacketLength++] = (crc >> 8);

  sendAndReceivePacket(slaveID);
}

void testWriteSingleRegister(uint8_t slaveID) {
  Serial.println("Testing Write Single Register (FC 06):");

  txPacketLength = 0;
  txPacket[txPacketLength++] = slaveID;  // Slave ID
  txPacket[txPacketLength++] = 0x06;     // Function Code 06
  txPacket[txPacketLength++] = 0x00;     // Register address MSB
  txPacket[txPacketLength++] = 0x01;     // Register address LSB
  txPacket[txPacketLength++] = 0x12;     // Value MSB
  txPacket[txPacketLength++] = 0x34;     // Value LSB

  uint16_t crc = calculateCRC(txPacket, txPacketLength);
  txPacket[txPacketLength++] = (crc & 0xFF);
  txPacket[txPacketLength++] = (crc >> 8);

  sendAndReceivePacket(slaveID);
}

void sendAndReceivePacket(uint8_t slaveID) {
  // Print TX packet
  printPacket("TX", slaveID, txPacket, txPacketLength);

  // Clear RX buffer
  while (Serial1.available()) Serial1.read();

    // Send packet
#ifdef RS485_DE_PIN
  digitalWrite(RS485_DE_PIN, HIGH);
  delayMicroseconds(10);
#endif

  Serial1.write(txPacket, txPacketLength);
  Serial1.flush();

#ifdef RS485_DE_PIN
  delayMicroseconds(10);
  digitalWrite(RS485_DE_PIN, LOW);
#endif

  // Receive response
  unsigned long startTime = millis();
  rxPacketLength = 0;

  while (millis() - startTime < RESPONSE_TIMEOUT) {
    if (Serial1.available()) {
      if (rxPacketLength < MAX_PACKET_SIZE) {
        rxPacket[rxPacketLength++] = Serial1.read();
      }
      startTime = millis();
    } else if (rxPacketLength > 0 && millis() - startTime > 10) {
      break;
    }
  }

  if (rxPacketLength > 0) {
    printPacket("RX", slaveID, rxPacket, rxPacketLength);
    analyzeResponse(slaveID);
  } else {
    Serial.println("  → No response received");
  }
}

void printPacket(const char* direction, uint8_t slaveID, uint8_t* packet, uint16_t length) {
  Serial.print("  ");
  Serial.print(direction);
  Serial.print(" [Slave ");
  Serial.print(slaveID);
  Serial.print("] (");
  Serial.print(length);
  Serial.print(" bytes): ");

  for (uint16_t i = 0; i < length; i++) {
    if (packet[i] < 0x10) Serial.print("0");
    Serial.print(packet[i], HEX);
    Serial.print(" ");
  }
  Serial.println();

  // Decode packet structure
  if (length >= 2) {
    Serial.print("    Slave ID: ");
    Serial.print(packet[0]);
    Serial.print(", Function Code: 0x");
    Serial.print(packet[1], HEX);

    // Decode function code
    switch (packet[1]) {
      case 0x01: Serial.print(" (Read Coils)"); break;
      case 0x02: Serial.print(" (Read Discrete Inputs)"); break;
      case 0x03: Serial.print(" (Read Holding Registers)"); break;
      case 0x04: Serial.print(" (Read Input Registers)"); break;
      case 0x05: Serial.print(" (Write Single Coil)"); break;
      case 0x06: Serial.print(" (Write Single Register)"); break;
      case 0x08: Serial.print(" (Diagnostic)"); break;
      case 0x0F: Serial.print(" (Write Multiple Coils)"); break;
      case 0x10: Serial.print(" (Write Multiple Registers)"); break;
      case 0x11: Serial.print(" (Report Slave ID)"); break;
      default:
        if (packet[1] & 0x80) {
          Serial.print(" (Exception Response)");
        } else {
          Serial.print(" (Unknown)");
        }
        break;
    }
    Serial.println();
  }
}

void analyzeResponse(uint8_t slaveID) {
  if (rxPacketLength < 3) {
    Serial.println("    → Response too short for analysis");
    return;
  }

  uint8_t functionCode = rxPacket[1];

  // Check for exception response
  if (functionCode & 0x80) {
    Serial.print("    → Exception Response! Code: 0x");
    Serial.print(rxPacket[2], HEX);
    Serial.print(" (");
    switch (rxPacket[2]) {
      case 0x01: Serial.print("Illegal Function"); break;
      case 0x02: Serial.print("Illegal Data Address"); break;
      case 0x03: Serial.print("Illegal Data Value"); break;
      case 0x04: Serial.print("Slave Device Failure"); break;
      default: Serial.print("Unknown Exception"); break;
    }
    Serial.println(")");
    return;
  }

  // Analyze normal responses
  switch (functionCode) {
    case 0x03:  // Read Holding Registers
    case 0x04:  // Read Input Registers
      if (rxPacketLength >= 5) {
        uint8_t byteCount = rxPacket[2];
        Serial.print("    → Data bytes: ");
        Serial.print(byteCount);
        Serial.print(", Values: ");
        for (uint8_t i = 0; i < byteCount; i += 2) {
          if (i + 4 < rxPacketLength) {
            uint16_t value = (rxPacket[3 + i] << 8) | rxPacket[4 + i];
            Serial.print("0x");
            Serial.print(value, HEX);
            Serial.print(" (");
            Serial.print(value);
            Serial.print(") ");
          }
        }
        Serial.println();
      }
      break;

    case 0x01:  // Read Coils
    case 0x02:  // Read Discrete Inputs
      if (rxPacketLength >= 4) {
        uint8_t byteCount = rxPacket[2];
        Serial.print("    → Coil/Input data: ");
        for (uint8_t i = 0; i < byteCount; i++) {
          if (i + 3 < rxPacketLength) {
            Serial.print("0x");
            Serial.print(rxPacket[3 + i], HEX);
            Serial.print(" ");
          }
        }
        Serial.println();
      }
      break;

    case 0x06:  // Write Single Register
      if (rxPacketLength >= 6) {
        uint16_t address = (rxPacket[2] << 8) | rxPacket[3];
        uint16_t value = (rxPacket[4] << 8) | rxPacket[5];
        Serial.print("    → Written to address ");
        Serial.print(address);
        Serial.print(", value: 0x");
        Serial.print(value, HEX);
        Serial.print(" (");
        Serial.print(value);
        Serial.println(")");
      }
      break;

    case 0x08:  // Diagnostic
      Serial.println("    → Diagnostic response validated");
      break;
  }

  // Check CRC
  if (rxPacketLength >= 4) {
    uint16_t receivedCRC = (rxPacket[rxPacketLength - 1] << 8) | rxPacket[rxPacketLength - 2];
    uint16_t calculatedCRC = calculateCRC(rxPacket, rxPacketLength - 2);

    if (receivedCRC == calculatedCRC) {
      Serial.println("    → CRC: Valid");
    } else {
      Serial.print("    → CRC: Invalid (Expected: 0x");
      Serial.print(calculatedCRC, HEX);
      Serial.print(", Got: 0x");
      Serial.print(receivedCRC, HEX);
      Serial.println(")");
    }
  }
}

void getSlaveDetails(uint8_t slaveID) {
  Serial.println("  Getting slave details (FC 17):");

  txPacketLength = 0;
  txPacket[txPacketLength++] = slaveID;  // Slave ID
  txPacket[txPacketLength++] = 0x11;     // Function Code 17 (Report Slave ID)

  uint16_t crc = calculateCRC(txPacket, txPacketLength);
  txPacket[txPacketLength++] = (crc & 0xFF);
  txPacket[txPacketLength++] = (crc >> 8);

  sendAndReceivePacket(slaveID);
}

void printScanSummary() {
  Serial.println("\n=== SCAN SUMMARY ===");
  if (foundSlaveCount > 0) {
    Serial.print("Found ");
    Serial.print(foundSlaveCount);
    Serial.print(" slave(s) at ID(s): ");
    for (uint8_t i = 1; i <= 10; i++) {
      if (slavesFound[i]) {
        Serial.print(i);
        Serial.print(" ");
      }
    }
    Serial.println();
  } else {
    Serial.println("No slaves found");
  }
  Serial.println("===================\n");
}

// CRC calculation for Modbus RTU
uint16_t calculateCRC(uint8_t* data, uint16_t length) {
  uint16_t crc = 0xFFFF;

  for (uint16_t i = 0; i < length; i++) {
    crc ^= data[i];
    for (uint8_t j = 0; j < 8; j++) {
      if (crc & 0x0001) {
        crc >>= 1;
        crc ^= 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }

  return crc;
}
