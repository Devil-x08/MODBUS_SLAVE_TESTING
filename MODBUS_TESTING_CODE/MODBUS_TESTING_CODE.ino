#include <Arduino.h>

#define RS485_TX 8        // GPIO 8: TX
#define RS485_RX 9        // GPIO 9: RX
#define RS485_DE_RE 11    // GPIO 11: DE/RE control for RS485

#define SLAVE_ID 0x09     // Modbus slave address
#define FUNC_READ_HOLDING 0x03

uint16_t CRC16(const unsigned char *nData, uint16_t wLength) {
  static const uint16_t wCRCTable[] = {
    0X0000, 0XC0C1, 0XC181, 0X0140, 0XC301, 0X03C0, 0X0280, 0XC241,
    0XC601, 0X06C0, 0X0780, 0XC741, 0X0500, 0XC5C1, 0XC481, 0X0440,
    0XCC01, 0X0CC0, 0X0D80, 0XCD41, 0X0F00, 0XCFC1, 0XCE81, 0X0E40,
    0X0A00, 0XCAC1, 0XCB81, 0X0B40, 0XC901, 0X09C0, 0X0880, 0XC841,
    0XD801, 0X18C0, 0X1980, 0XD941, 0X1B00, 0XDBC1, 0XDA81, 0X1A40,
    0X1E00, 0XDEC1, 0XDF81, 0X1F40, 0XDD01, 0X1DC0, 0X1C80, 0XDC41,
    0X1400, 0XD4C1, 0XD581, 0X1540, 0XD701, 0X17C0, 0X1680, 0XD641,
    0XD201, 0X12C0, 0X1380, 0XD341, 0X1100, 0XD1C1, 0XD081, 0X1040,
    0XF001, 0X30C0, 0X3180, 0XF141, 0X3300, 0XF3C1, 0XF281, 0X3240,
    0X3600, 0XF6C1, 0XF781, 0X3740, 0XF501, 0X35C0, 0X3480, 0XF441,
    0X3C00, 0XFCC1, 0XFD81, 0X3D40, 0XFF01, 0X3FC0, 0X3E80, 0XFE41,
    0XFA01, 0X3AC0, 0X3B80, 0XFB41, 0X3900, 0XF9C1, 0XF881, 0X3840,
    0X2800, 0XE8C1, 0XE981, 0X2940, 0XEB01, 0X2BC0, 0X2A80, 0XEA41,
    0XEE01, 0X2EC0, 0X2F80, 0XEF41, 0X2D00, 0XEDC1, 0XEC81, 0X2C40,
    0XE401, 0X24C0, 0X2580, 0XE541, 0X2700, 0XE7C1, 0XE681, 0X2640,
    0X2200, 0XE2C1, 0XE381, 0X2340, 0XE101, 0X21C0, 0X2080, 0XE041,
    0XA001, 0X60C0, 0X6180, 0XA141, 0X6300, 0XA3C1, 0XA281, 0X6240,
    0X6600, 0XA6C1, 0XA781, 0X6740, 0XA501, 0X65C0, 0X6480, 0XA441,
    0X6C00, 0XACC1, 0XAD81, 0X6D40, 0XAF01, 0X6FC0, 0X6E80, 0XAE41,
    0XAA01, 0X6AC0, 0X6B80, 0XAB41, 0X6900, 0XA9C1, 0XA881, 0X6840,
    0X7800, 0XB8C1, 0XB981, 0X7940, 0XBB01, 0X7BC0, 0X7A80, 0XBA41,
    0XBE01, 0X7EC0, 0X7F80, 0XBF41, 0X7D00, 0XBDC1, 0XBC81, 0X7C40,
    0XB401, 0X74C0, 0X7580, 0XB541, 0X7700, 0XB7C1, 0XB681, 0X7640,
    0X7200, 0XB2C1, 0XB381, 0X7340, 0XB101, 0X71C0, 0X7080, 0XB041,
    0X5000, 0X90C1, 0X9181, 0X5140, 0X9301, 0X53C0, 0X5280, 0X9241,
    0X9601, 0X56C0, 0X5780, 0X9741, 0X5500, 0X95C1, 0X9481, 0X5440,
    0X9C01, 0X5CC0, 0X5D80, 0X9D41, 0X5F00, 0X9FC1, 0X9E81, 0X5E40,
    0X5A00, 0X9AC1, 0X9B81, 0X5B40, 0X9901, 0X59C0, 0X5880, 0X9841,
    0X8801, 0X48C0, 0X4980, 0X8941, 0X4B00, 0X8BC1, 0X8A81, 0X4A40,
    0X4E00, 0X8EC1, 0X8F81, 0X4F40, 0X8D01, 0X4DC0, 0X4C80, 0X8C41,
    0X4400, 0X84C1, 0X8581, 0X4540, 0X8701, 0X47C0, 0X4680, 0X8641,
    0X8201, 0X42C0, 0X4380, 0X8341, 0X4100, 0X81C1, 0X8081, 0X4040
  };

  unsigned char nTemp;
  uint16_t wCRCWord = 0xFFFF;

  while (wLength--) {
    nTemp = *nData++ ^ wCRCWord;
    wCRCWord >>= 8;
    wCRCWord ^= wCRCTable[nTemp];
  }
  return wCRCWord;
}

int receivePacket(uint8_t* buffer, int max_len, unsigned long timeout);
void sendPacket(uint8_t slave_addr, uint8_t* data, uint8_t data_len);
void processResponse(uint8_t* packet, int len);
uint8_t* parsePacket(uint8_t* packet, int len, uint8_t* addr, uint8_t* data_len);

void setup() {
  Serial.begin(9600);  // For debugging on USB
  while (!Serial) {
    ;  // Wait for Serial to initialize
  }

  Serial2.begin(9600, SERIAL_8N1);  // Use Serial2 (UART1, GPIO8 TX, GPIO9 RX)
  Serial.println("Using Serial2 (GPIO8 TX, GPIO9 RX)");

  pinMode(RS485_DE_RE, OUTPUT);
  digitalWrite(RS485_DE_RE, LOW);  // Start in receive mode

  Serial.println("Master Ready");
  
  // Test CRC calculation with known values
  Serial.println("=== CRC Test ===");
  uint8_t test_packet[] = {0x09, 0x03, 0x00, 0x00, 0x00, 0x03};
  uint16_t test_crc = CRC16(test_packet, 6);
  Serial.print("Test packet CRC: 0x");
  Serial.print(test_crc, HEX);
  Serial.print(" (Low: 0x");
  Serial.print(test_crc & 0xFF, HEX);
  Serial.print(", High: 0x");
  Serial.print((test_crc >> 8) & 0xFF, HEX);
  Serial.println(")");
  Serial.println("================");
  
  // Hardware connectivity test
  Serial.println("\n=== Hardware Test ===");
  Serial.println("Testing RS485 loopback...");
  
  // Send test byte and try to receive it (loopback test)
  digitalWrite(RS485_DE_RE, HIGH);
  delayMicroseconds(500);
  Serial2.write(0xAA);  // Test byte
  Serial2.flush();
  delayMicroseconds(1000);
  digitalWrite(RS485_DE_RE, LOW);
  delayMicroseconds(500);
  
  delay(100);
  if (Serial2.available()) {
    uint8_t received = Serial2.read();
    Serial.print("Loopback received: 0x");
    Serial.print(received, HEX);
    if (received == 0xAA) {
      Serial.println(" - LOOPBACK OK (possible wiring issue)");
    } else {
      Serial.println(" - LOOPBACK CORRUPTED");
    }
  } else {
    Serial.println("No loopback - normal for half-duplex RS485");
  }
  Serial.println("=====================");
}

void loop() {
  Serial.println("\n--- Starting new request ---");
  
  // Test different slave addresses if needed
  static uint8_t test_addresses[] = {0x01, 0x02, 0x09, 0x0A, 0x10};
  static uint8_t addr_index = 2; // Start with 0x09
  uint8_t current_slave = test_addresses[addr_index];
  
  uint8_t request[8];
  request[0] = current_slave;         // Try current slave address
  request[1] = FUNC_READ_HOLDING;     // 0x03
  request[2] = 0x00;                  // Starting address high
  request[3] = 0x00;                  // Starting address low (register 0)
  request[4] = 0x00;                  // Number of registers high
  request[5] = 0x01;                  // Number of registers low (try 1 register first)

  // Calculate CRC for the first 6 bytes
  uint16_t crc_val = CRC16(request, 6);
  request[6] = crc_val & 0xFF;        // CRC low byte first
  request[7] = (crc_val >> 8) & 0xFF; // CRC high byte second

  Serial.print("Trying slave address: 0x");
  Serial.println(current_slave, HEX);
  Serial.print("Request packet: ");
  for (int i = 0; i < 8; i++) {
    if (request[i] < 0x10) Serial.print("0");
    Serial.print(request[i], HEX);
    Serial.print(" ");
  }
  Serial.println();
  Serial.print("CRC calculated: 0x");
  Serial.print(crc_val, HEX);
  Serial.println();

  // Clear RX buffer before sending
  int discarded_count = 0;
  while (Serial2.available()) {
    uint8_t discarded = Serial2.read();
    discarded_count++;
  }
  if (discarded_count > 0) {
    Serial.print("Discarded ");
    Serial.print(discarded_count);
    Serial.println(" stale bytes");
  }

  // Modbus RTU silent interval
  delay(50);  

  // Send request with improved timing
  Serial.println("TX ON");
  digitalWrite(RS485_DE_RE, HIGH);
  delayMicroseconds(1000);  // Longer delay for MAX485 switching time
  
  Serial2.write(request, 8);
  Serial2.flush();  // Wait for transmission to complete
  
  // Calculate time to transmit at 9600 baud + safety margin
  delayMicroseconds(10000);  // ~10ms for transmission + margin
  
  Serial.println("RX ON");
  digitalWrite(RS485_DE_RE, LOW);
  delayMicroseconds(1000);  // Allow time to switch

  // Also try listening for any traffic on the bus
  Serial.println("Listening for ANY traffic (10 seconds)...");
  unsigned long listen_start = millis();
  bool any_activity = false;
  
  while (millis() - listen_start < 10000) {  // Listen for 10 seconds
    if (Serial2.available()) {
      if (!any_activity) {
        Serial.println("*** ACTIVITY DETECTED ***");
        any_activity = true;
      }
      uint8_t byte_received = Serial2.read();
      Serial.print("Raw byte: 0x");
      if (byte_received < 0x10) Serial.print("0");
      Serial.print(byte_received, HEX);
      Serial.print(" (");
      Serial.print(byte_received);
      Serial.println(")");
    }
    delay(10);  // Small delay to prevent flooding
  }
  
  if (!any_activity) {
    Serial.println("*** NO ACTIVITY DETECTED ***");
    Serial.println("Possible issues:");
    Serial.println("1. Slave device not powered");
    Serial.println("2. Wrong slave address (trying others next loop)");
    Serial.println("3. Wrong baud rate (slave might be 19200, 38400, etc.)");
    Serial.println("4. RS485 wiring issues (A/B swapped, no termination)");
    Serial.println("5. Slave device not in Modbus RTU mode");
    
    // Cycle through different addresses for testing
    addr_index = (addr_index + 1) % (sizeof(test_addresses) / sizeof(test_addresses[0]));
  }
  
  Serial.println("\n=== Next attempt in 10 seconds ===");
  delay(10000);  // Wait longer between attempts
}

void sendPacket(uint8_t slave_addr, uint8_t* data, uint8_t data_len) {
  digitalWrite(RS485_DE_RE, HIGH);  // Enable transmit
  delayMicroseconds(200);           // Increased delay for stability

  // Create packet
  uint8_t packet[100];
  packet[0] = slave_addr;
  packet[1] = data[0];  // Function code
  for (int i = 0; i < data_len - 1; i++) {
    packet[2 + i] = data[i + 1];
  }

  // Calculate CRC
  uint16_t crc_val = CRC16(packet, 2 + data_len - 1);
  packet[2 + data_len - 1] = crc_val & 0xFF;        // CRC low byte
  packet[2 + data_len] = (crc_val >> 8) & 0xFF;    // CRC high byte

  // Debug: Print packet
  Serial.print("Sending packet: ");
  for (int i = 0; i < 2 + data_len + 1; i++) {
    if (packet[i] < 0x10) Serial.print("0");
    Serial.print(packet[i], HEX);
    Serial.print(" ");
  }
  Serial.println();

  // Send packet
  Serial2.write(packet, 2 + data_len + 1);
  Serial2.flush();
  delayMicroseconds(200);           // Ensure flush completes
  digitalWrite(RS485_DE_RE, LOW);   // Back to receive mode
}

int receivePacket(uint8_t* buffer, int max_len, unsigned long timeout) {
  unsigned long start_time = millis();
  int index = 0;
  unsigned long last_byte_time = millis();
  const unsigned long inter_byte_timeout = 50;  // Reduced to 50ms for faster detection
  bool first_byte_received = false;

  Serial.println("Listening for response...");

  // Ensure we're in receive mode
  digitalWrite(RS485_DE_RE, LOW);
  delayMicroseconds(100);

  while (millis() - start_time < timeout) {
    if (Serial2.available()) {
      if (!first_byte_received) {
        Serial.println("First byte received, starting reception");
        first_byte_received = true;
      }
      
      buffer[index] = Serial2.read();
      Serial.print("Byte[");
      Serial.print(index);
      Serial.print("]: 0x");
      if (buffer[index] < 0x10) Serial.print("0");
      Serial.print(buffer[index], HEX);
      Serial.print(" (");
      Serial.print(buffer[index]);
      Serial.println(")");
      
      index++;
      last_byte_time = millis();

      // Check if we have enough bytes to determine packet length
      if (index >= 3 && buffer[1] == FUNC_READ_HOLDING) {
        uint8_t byte_count = buffer[2];
        int expected_len = 3 + byte_count + 2;  // addr + func + byte_count + data + CRC
        
        Serial.print("Expected packet length: ");
        Serial.print(expected_len);
        Serial.print(", current length: ");
        Serial.println(index);
        
        if (index >= expected_len) {
          Serial.println("Complete packet received");
          return index;  // Full packet received
        }
      }

      if (index >= max_len) {
        Serial.println("Buffer overflow protection");
        break;  // Avoid buffer overflow
      }
    } else {
      // Check for inter-byte timeout if we've started receiving
      if (first_byte_received && (millis() - last_byte_time > inter_byte_timeout)) {
        Serial.print("Inter-byte timeout after ");
        Serial.print(millis() - last_byte_time);
        Serial.println("ms");
        break;
      }
    }
    
    // Small delay to prevent excessive CPU usage
    delayMicroseconds(100);
  }
  
  if (!first_byte_received) {
    Serial.println("No response received - possible wiring/slave issue");
  } else {
    Serial.print("Incomplete response. Received ");
    Serial.print(index);
    Serial.println(" bytes");
  }
  
  return index;  // Return what we got, even if incomplete
}

void processResponse(uint8_t* packet, int len) {
  Serial.print("\nReceived packet (length=");
  Serial.print(len);
  Serial.println("):");
  
  Serial.print("Raw bytes: ");
  for (int i = 0; i < len; i++) {
    if (packet[i] < 0x10) Serial.print("0");
    Serial.print(packet[i], HEX);
    Serial.print(" ");
  }
  Serial.println();

  if (len < 5) {
    Serial.println("Packet too short for valid Modbus response");
    return;
  }

  uint8_t addr, data_len;
  uint8_t* resp_data = parsePacket(packet, len, &addr, &data_len);
  
  if (!resp_data) {
    Serial.println("Failed to parse packet");
    return;
  }
  
  if (addr != SLAVE_ID) {
    Serial.print("Address mismatch. Expected: 0x");
    Serial.print(SLAVE_ID, HEX);
    Serial.print(", Received: 0x");
    Serial.println(addr, HEX);
    return;
  }

  Serial.print("Valid response from slave 0x");
  Serial.print(addr, HEX);
  Serial.print(" with ");
  Serial.print(data_len);
  Serial.println(" data bytes");

  // Print received data as 16-bit registers
  Serial.println("Register values:");
  for (int i = 0; i < data_len; i += 2) {
    if (i + 1 < data_len) {
      uint16_t reg_value = (resp_data[i] << 8) | resp_data[i + 1];  // Big-endian
      Serial.print("Register ");
      Serial.print(i / 2);
      Serial.print(": 0x");
      Serial.print(reg_value, HEX);
      Serial.print(" (");
      Serial.print(reg_value);
      Serial.println(")");
    }
  }
}

uint8_t* parsePacket(uint8_t* packet, int len, uint8_t* addr, uint8_t* data_len) {
  Serial.println("\n--- Parsing packet ---");
  
  if (len < 5) {  // Minimum: addr(1) + func(1) + byte_count(1) + data + CRC(2)
    Serial.println("Invalid packet: Too short");
    return nullptr;
  }

  *addr = packet[0];
  uint8_t function_code = packet[1];
  *data_len = packet[2];  // Byte count for Modbus read holding registers

  Serial.print("Address: 0x");
  Serial.println(*addr, HEX);
  Serial.print("Function: 0x");
  Serial.println(function_code, HEX);
  Serial.print("Data length: ");
  Serial.println(*data_len);

  int expected_len = 3 + *data_len + 2;  // addr + func + byte_count + data + CRC
  if (len != expected_len) {
    Serial.print("Invalid packet: Length mismatch. Expected ");
    Serial.print(expected_len);
    Serial.print(", got ");
    Serial.println(len);
    return nullptr;
  }

  // Extract and verify CRC (Modbus RTU uses little-endian CRC)
  uint16_t received_crc = packet[len - 2] | (packet[len - 1] << 8);  // Low byte first
  uint16_t calculated_crc = CRC16(packet, len - 2);
  
  Serial.print("CRC received: 0x");
  Serial.print(received_crc, HEX);
  Serial.print(" (bytes: 0x");
  Serial.print(packet[len - 2], HEX);
  Serial.print(" 0x");
  Serial.print(packet[len - 1], HEX);
  Serial.println(")");
  
  Serial.print("CRC calculated: 0x");
  Serial.println(calculated_crc, HEX);

  if (calculated_crc != received_crc) {
    Serial.println("CRC MISMATCH - Invalid packet");
    return nullptr;
  }

  Serial.println("CRC OK - Valid packet");
  return &packet[3];  // Return pointer to data
}