#include <Arduino.h>

// --- Hardware and Protocol Configuration ---
#define UART_INSTANCE Serial1
#define TX_PIN 8
#define RX_PIN 9
#define RE_DE_PIN 11
#define BAUD_RATE 9600

// --- Modbus Timing and Limits ---
#define MODBUS_TIMEOUT_MS 1000
#define MODBUS_MAX_BUFFER 128
#define MODBUS_MAX_REGISTERS 50  // Max registers in a single request
// Per Modbus spec, the inter-frame delay is 3.5 character times.
// At 9600 baud, this is ~4ms. We use 5ms for a safe margin.
#define MODBUS_INTERFRAME_DELAY_MS 5

// --- Modbus Function Codes ---
#define FC_READ_HOLDING 0x03
#define FC_READ_INPUT 0x04
#define FC_WRITE_SINGLE 0x06
#define FC_WRITE_MULTIPLE 0x10

// --- Custom Error Codes ---
#define MODBUS_OK 0
#define MODBUS_ERR_TIMEOUT -1
#define MODBUS_ERR_CRC -2
#define MODBUS_ERR_RESPONSE -3     // Incorrect slave, FC, or exception
#define MODBUS_ERR_INVALID_ARG -4  // Invalid arguments to a function
#define MODBUS_ERR_BUFFER_OVERFLOW -5

class ModbusRTU {
private:
  HardwareSerial* uart;
  uint8_t reDePin;

  /**
     * @brief Calculates the CRC16 checksum for a Modbus packet.
     * @param data Pointer to the data buffer.
     * @param len Length of the data.
     * @return The 16-bit CRC value.
     */
  uint16_t crc16(const uint8_t* data, uint8_t len) {
    uint16_t crc = 0xFFFF;
    for (uint8_t i = 0; i < len; i++) {
      crc ^= (uint16_t)data[i];
      for (uint8_t j = 0; j < 8; j++) {
        if (crc & 0x0001) {
          crc >>= 1;
          crc ^= 0xA001;  // Modbus CRC polynomial
        } else {
          crc >>= 1;
        }
      }
    }
    return crc;
  }

  /**
     * @brief Sends a Modbus packet over UART, handling RS485 direction control.
     * @param packet Pointer to the packet buffer.
     * @param len Length of the packet to send.
     */
  void send(const uint8_t* packet, uint8_t len) {
    Serial.println("[DEBUG] Sending packet...");
    while (uart->available()) uart->read();  // Clear any stale data from RX buffer

    digitalWrite(reDePin, HIGH);  // Set RS485 to transmit mode
    delayMicroseconds(500);       // Allow transceiver to switch

    uart->write(packet, len);
    uart->flush();  // Wait for transmission to complete

    delayMicroseconds(500);      // Allow last byte to leave shift register
    digitalWrite(reDePin, LOW);  // Set RS485 back to receive mode

    Serial.print("[DEBUG] Sent: ");
    for (uint8_t i = 0; i < len; i++) {
      Serial.print(packet[i], HEX);
      Serial.print(" ");
    }
    Serial.println();
  }

  /**
     * @brief Receives a Modbus response with strict timeout and inter-frame gap detection.
     * @param buffer Pointer to the buffer to store the response.
     * @param maxLen Maximum length of the buffer.
     * @param slaveId The expected slave ID in the response.
     * @param timeout The total time to wait for a response in milliseconds.
     * @return The length of the received packet, or a negative error code on failure.
     */
  int receive(uint8_t* buffer, uint8_t maxLen, uint8_t slaveId, uint32_t timeout) {
    uint8_t idx = 0;
    uint32_t startTime = millis();
    uint32_t lastByteTime = startTime;

    Serial.println("[DEBUG] Waiting for response...");

    while (millis() - startTime < timeout) {
      if (uart->available()) {
        if (idx >= maxLen) {
          Serial.println("[ERROR] Buffer overflow during receive");
          while (uart->available()) uart->read();  // Clear buffer to prevent future errors
          return MODBUS_ERR_BUFFER_OVERFLOW;
        }
        buffer[idx++] = uart->read();
        lastByteTime = millis();
      } else {
        // If bytes have been received and a frame gap is detected, the packet is complete.
        if (idx > 0 && (millis() - lastByteTime) > MODBUS_INTERFRAME_DELAY_MS) {
          break;  // Packet finished, exit loop to process
        }
      }
    }

    if (idx == 0) {
      Serial.println("[DEBUG] Timeout waiting for response");
      return MODBUS_ERR_TIMEOUT;
    }

    Serial.print("[DEBUG] Received: ");
    for (uint8_t i = 0; i < idx; i++) {
      Serial.print(buffer[i], HEX);
      Serial.print(" ");
    }
    Serial.println();

    // --- Validate Response ---
    // 1. Check for minimum length (SlaveID, FC, CRC_L, CRC_H) and correct Slave ID
    if (idx < 4 || buffer[0] != slaveId) {
      Serial.println("[ERROR] Invalid slave ID or packet too short");
      return MODBUS_ERR_RESPONSE;
    }

    // 2. Check CRC
    uint16_t receivedCrc = (buffer[idx - 1] << 8) | buffer[idx - 2];
    uint16_t calculatedCrc = crc16(buffer, idx - 2);
    if (receivedCrc != calculatedCrc) {
      Serial.println("[ERROR] CRC mismatch");
      return MODBUS_ERR_CRC;
    }

    // 3. Check for Modbus exception response (Function code's MSB is set)
    if (buffer[1] & 0x80) {
      Serial.print("[ERROR] Modbus exception response. Code: ");
      Serial.println(buffer[2], HEX);
      return MODBUS_ERR_RESPONSE;
    }

    return idx;  // Return received length on success
  }

public:
  ModbusRTU(HardwareSerial* serial, uint8_t reDe)
    : uart(serial), reDePin(reDe) {}

  void begin() {
    pinMode(reDePin, OUTPUT);
    digitalWrite(reDePin, LOW);  // Default to receive mode
    uart->begin(BAUD_RATE);
    delay(100);
    Serial.println("[INFO] Modbus Master Initialized");
  }

  /**
     * @brief Reads holding or input registers (FC 03 or 04).
     * @param slaveId The slave device ID (1-247).
     * @param addr The starting register address.
     * @param qty The number of registers to read.
     * @param data Pointer to a buffer to store the read data.
     * @param fc The function code (FC_READ_HOLDING or FC_READ_INPUT).
     * @return The number of registers read, or a negative error code on failure.
     */
  int readRegisters(uint8_t slaveId, uint16_t addr, uint16_t qty, uint16_t* data, uint8_t fc) {
    if (qty == 0 || qty > MODBUS_MAX_REGISTERS) {
      Serial.println("[ERROR] Invalid quantity for read");
      return MODBUS_ERR_INVALID_ARG;
    }

    // Packet: [SlaveID, FC, StartAddr_H, StartAddr_L, Qty_H, Qty_L, CRC_L, CRC_H]
    uint8_t packet[8];
    packet[0] = slaveId;
    packet[1] = fc;
    packet[2] = addr >> 8;
    packet[3] = addr & 0xFF;
    packet[4] = qty >> 8;
    packet[5] = qty & 0xFF;
    uint16_t crc = crc16(packet, 6);
    packet[6] = crc & 0xFF;
    packet[7] = crc >> 8;

    send(packet, 8);

    uint8_t response[MODBUS_MAX_BUFFER];
    int len = receive(response, MODBUS_MAX_BUFFER, slaveId, MODBUS_TIMEOUT_MS);
    if (len <= 0) return len;  // Return error code

    // Validate response: [SlaveID, FC, ByteCount, Data..., CRC_L, CRC_H]
    if (response[1] != fc || response[2] != qty * 2) {
      Serial.println("[ERROR] Invalid response FC or byte count");
      return MODBUS_ERR_RESPONSE;
    }

    for (uint8_t i = 0; i < qty; i++) {
      data[i] = (response[3 + i * 2] << 8) | response[4 + i * 2];
    }
    return qty;  // Success
  }

  /**
     * @brief Writes a single holding register (FC 06).
     * @param slaveId The slave device ID (1-247).
     * @param addr The register address to write to.
     * @param value The 16-bit value to write.
     * @return MODBUS_OK on success, or a negative error code on failure.
     */
  int writeSingle(uint8_t slaveId, uint16_t addr, uint16_t value) {
    // Packet: [SlaveID, FC, Addr_H, Addr_L, Value_H, Value_L, CRC_L, CRC_H]
    uint8_t packet[8];
    packet[0] = slaveId;
    packet[1] = FC_WRITE_SINGLE;
    packet[2] = addr >> 8;
    packet[3] = addr & 0xFF;
    packet[4] = value >> 8;
    packet[5] = value & 0xFF;
    uint16_t crc = crc16(packet, 6);
    packet[6] = crc & 0xFF;
    packet[7] = crc >> 8;

    send(packet, 8);

    uint8_t response[8];
    int len = receive(response, 8, slaveId, MODBUS_TIMEOUT_MS);
    if (len <= 0) return len;  // Return error code

    // A valid response is an exact echo of the request packet.
    for (uint8_t i = 0; i < 8; i++) {
      if (packet[i] != response[i]) {
        Serial.println("[ERROR] Invalid echo response for write single");
        return MODBUS_ERR_RESPONSE;
      }
    }
    return MODBUS_OK;  // Success
  }

  /**
     * @brief Writes multiple holding registers (FC 16).
     * @param slaveId The slave device ID (1-247).
     * @param addr The starting register address.
     * @param qty The number of registers to write.
     * @param data Pointer to the buffer of 16-bit values to write.
     * @return MODBUS_OK on success, or a negative error code on failure.
     */
  int writeMultiple(uint8_t slaveId, uint16_t addr, uint16_t qty, const uint16_t* data) {
    if (qty == 0 || qty > MODBUS_MAX_REGISTERS) {
      Serial.println("[ERROR] Invalid quantity for write multiple");
      return MODBUS_ERR_INVALID_ARG;
    }

    uint8_t byteCount = qty * 2;
    uint8_t packetLen = 7 + byteCount;  // 7 bytes for header + byte count
    uint8_t packet[packetLen + 2];      // +2 for CRC

    // Packet Header: [SlaveID, FC, StartAddr_H, StartAddr_L, Qty_H, Qty_L, ByteCount]
    packet[0] = slaveId;
    packet[1] = FC_WRITE_MULTIPLE;
    packet[2] = addr >> 8;
    packet[3] = addr & 0xFF;
    packet[4] = qty >> 8;
    packet[5] = qty & 0xFF;
    packet[6] = byteCount;

    // Packet Data
    for (uint8_t i = 0; i < qty; i++) {
      packet[7 + i * 2] = data[i] >> 8;
      packet[8 + i * 2] = data[i] & 0xFF;
    }

    // CRC
    uint16_t crc = crc16(packet, packetLen);
    packet[packetLen] = crc & 0xFF;
    // **FIXED**: Corrected off-by-one error here.
    packet[packetLen + 1] = crc >> 8;

    send(packet, packetLen + 2);

    uint8_t response[8];
    int len = receive(response, 8, slaveId, MODBUS_TIMEOUT_MS);
    if (len <= 0) return len;  // Return error code

    // **FIXED**: Added proper validation.
    // Response: [SlaveID, FC, StartAddr_H, StartAddr_L, Qty_H, Qty_L, CRC_L, CRC_H]
    // Check if the core parts of the response match the request.
    if (response[0] != slaveId || response[1] != FC_WRITE_MULTIPLE || (response[2] << 8 | response[3]) != addr || (response[4] << 8 | response[5]) != qty) {
      Serial.println("[ERROR] Invalid response for write multiple");
      return MODBUS_ERR_RESPONSE;
    }

    return MODBUS_OK;  // Success
  }
};

// --- Global Instance ---
ModbusRTU modbus(&UART_INSTANCE, RE_DE_PIN);

// --- Forward Declarations ---
void processCommand(char* cmd);
void printUsage();

// --- Main Application ---
void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);  // Wait for Serial monitor to connect

  UART_INSTANCE.setTX(TX_PIN);
  UART_INSTANCE.setRX(RX_PIN);
  modbus.begin();

  Serial.println("\n--- Modbus RTU Master Ready ---");
  printUsage();
}

void loop() {
  // **FIXED**: Use char array instead of String to process commands
  static char cmdBuffer[MODBUS_MAX_BUFFER];
  static uint8_t cmdIndex = 0;

  if (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdIndex > 0) {
        cmdBuffer[cmdIndex] = '\0';  // Null-terminate the string
        Serial.print("[INFO] Processing command: ");
        Serial.println(cmdBuffer);
        processCommand(cmdBuffer);
      }
      cmdIndex = 0;  // Reset for next command
    } else if (cmdIndex < (MODBUS_MAX_BUFFER - 1)) {
      cmdBuffer[cmdIndex++] = c;
    }
  }

  // Example: Periodic read from slave ID 1, register 0, for 2 registers
  static uint32_t lastRead = 0;
  if (millis() - lastRead > 5000) {
    lastRead = millis();
    Serial.println("\n[INFO] Performing periodic auto-read...");
    uint16_t data[2];
    int result = modbus.readRegisters(1, 0, 2, data, FC_READ_HOLDING);

    if (result > 0) {
      Serial.print("Auto-Read OK: ");
      for (int i = 0; i < result; i++) {
        Serial.print(data[i]);
        if (i < result - 1) Serial.print(",");
      }
      Serial.println();
    } else {
      Serial.print("Auto-Read FAILED. Error code: ");
      Serial.println(result);
    }
  }
}

/**
 * @brief Parses and executes a command received from the Serial monitor.
 * @param cmd A null-terminated C-string containing the command.
 */
void processCommand(char* cmd) {
  // Use strtok to parse the command: cmd,slave,addr,qty/val[,val2...]
  char* part = strtok(cmd, ",");
  if (!part) {
    printUsage();
    return;
  }
  String op = part;

  part = strtok(NULL, ",");
  if (!part) {
    printUsage();
    return;
  }
  int slave = atoi(part);

  part = strtok(NULL, ",");
  if (!part) {
    printUsage();
    return;
  }
  int addr = atoi(part);

  // --- Read Holding / Read Input ---
  if (op == "rh" || op == "ri") {
    part = strtok(NULL, ",");
    if (!part) {
      printUsage();
      return;
    }
    int qty = atoi(part);

    if (qty < 1 || qty > MODBUS_MAX_REGISTERS) {
      Serial.println("[ERROR] Invalid quantity");
      return;
    }
    uint16_t data[MODBUS_MAX_REGISTERS];
    int result = modbus.readRegisters(slave, addr, qty, data, op == "rh" ? FC_READ_HOLDING : FC_READ_INPUT);
    if (result > 0) {
      Serial.print("OK: ");
      for (int i = 0; i < result; i++) {
        Serial.print(data[i]);
        if (i < result - 1) Serial.print(",");
      }
      Serial.println();
    } else {
      Serial.print("Error: ");
      Serial.println(result);
    }
  }
  // --- Write Single ---
  else if (op == "ws") {
    part = strtok(NULL, ",");
    if (!part) {
      printUsage();
      return;
    }
    int val = atoi(part);

    int result = modbus.writeSingle(slave, addr, val);
    if (result == MODBUS_OK) {
      Serial.println("OK");
    } else {
      Serial.print("Error: ");
      Serial.println(result);
    }
  }
  // --- Write Multiple ---
  else if (op == "wm") {
    uint16_t data[MODBUS_MAX_REGISTERS];
    uint8_t qty = 0;
    while ((part = strtok(NULL, ",")) != NULL && qty < MODBUS_MAX_REGISTERS) {
      data[qty++] = atoi(part);
    }

    if (qty == 0) {
      Serial.println("[ERROR] No values provided for write multiple");
      return;
    }
    int result = modbus.writeMultiple(slave, addr, qty, data);
    if (result == MODBUS_OK) {
      Serial.println("OK");
    } else {
      Serial.print("Error: ");
      Serial.println(result);
    }
  }
  // --- Invalid Command ---
  else {
    printUsage();
  }
}

/**
 * @brief Prints the command usage instructions to the Serial monitor.
 */
void printUsage() {
  Serial.println("\nInvalid command or format.");
  Serial.println("Usage: <cmd>,<slave_id>,<address>,<value(s)>");
  Serial.println("Commands:");
  Serial.println("  rh: Read Holding Registers  (eg: rh,1,100,5)");
  Serial.println("  ri: Read Input Registers    (eg: ri,1,20,2)");
  Serial.println("  ws: Write Single Register   (eg: ws,1,100,1234)");
  Serial.println("  wm: Write Multiple Registers(eg: wm,1,100,55,66,77)");
}
