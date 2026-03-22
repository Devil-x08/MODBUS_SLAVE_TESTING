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
}

void loop() {
  uint8_t request[8];
  request[0] = SLAVE_ID;
  request[1] = FUNC_READ_HOLDING;  // Read holding registers
  request[2] = 0x00;  // Starting address high
  request[3] = 0x00;  // Starting address low
  request[4] = 0x00;  // Number of registers high
  request[5] = 0x03;  // Number of registers low

  uint16_t crc_val = CRC16(request, 6);
  request[6] = crc_val & 0xFF;        // CRC low byte
  request[7] = (crc_val >> 8) & 0xFF; // CRC high byte

  delay(5);  // Modbus RTU silent interval

  digitalWrite(RS485_DE_RE, HIGH);
  Serial2.write(request, 8);
  Serial2.flush();
  delayMicroseconds(100);
  digitalWrite(RS485_DE_RE, LOW);

  Serial.print("Sent Modbus Request: ");
  for (int i = 0; i < 8; i++) {
    Serial.print(request[i], HEX); Serial.print(" ");
  }
  Serial.println();

  uint8_t response[100];
  int len = receivePacket(response, sizeof(response), 2000);

  if (len > 0) {
    processResponse(response, len);
  } else {
    Serial.println("No response or timeout");
  }

  delay(5000);
}

void sendPacket(uint8_t slave_addr, uint8_t* data, uint8_t data_len) {
  digitalWrite(RS485_DE_RE, HIGH);  // Enable transmit
  delayMicroseconds(100);           // Small delay for stability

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
    Serial.print(packet[i], HEX);
    Serial.print(" ");
  }
  Serial.println();

  // Send packet
  Serial2.write(packet, 2 + data_len + 1);
  Serial2.flush();
  delayMicroseconds(100);           // Ensure flush completes
  digitalWrite(RS485_DE_RE, LOW);  // Back to receive mode
}

int receivePacket(uint8_t* buffer, int max_len, unsigned long timeout) {
  unsigned long start_time = millis();
  int index = 0;

  while (millis() - start_time < timeout) {
    if (Serial2.available()) {
      buffer[index++] = Serial2.read();
      Serial.print("Received byte: ");
      Serial.println(buffer[index - 1], HEX);

      if (index >= 3 && buffer[1] == FUNC_READ_HOLDING) {
        uint8_t byte_count = buffer[2];
        int expected_len = 3 + byte_count + 2;  // addr + func + byte_count + data + CRC
        if (index >= expected_len) {
          return index;  // Full packet received
        }
      }

      if (index >= max_len) break;  // Avoid buffer overflow
    }
  }
  return 0;  // Timeout or incomplete packet
}

void processResponse(uint8_t* packet, int len) {
  Serial.print("Received packet (length=");
  Serial.print(len);
  Serial.println("):");
  for (int i = 0; i < len; i++) {
    Serial.print(packet[i], HEX);
    Serial.print(" ");
  }
  Serial.println();

  uint8_t addr, data_len;
  uint8_t* resp_data = parsePacket(packet, len, &addr, &data_len);
  if (!resp_data || addr != SLAVE_ID) {
    Serial.println("Invalid response or address");
    return;
  }

  Serial.print("Valid response from slave ");
  Serial.print(addr, HEX);
  Serial.print(" with data_len=");
  Serial.println(data_len);

  // Print received data
  for (int i = 0; i < data_len; i++) {
    Serial.print("Data[");
    Serial.print(i);
    Serial.print("] = ");
    Serial.println(resp_data[i], HEX);
  }
}

uint8_t* parsePacket(uint8_t* packet, int len, uint8_t* addr, uint8_t* data_len) {
  if (len < 5) {  // Minimum: addr(1) + func(1) + byte_count(1) + data + CRC(2)
    Serial.println("Invalid packet: Too short");
    return nullptr;
  }

  *addr = packet[0];
  *data_len = packet[2];  // Byte count for Modbus read holding registers

  if (len != 3 + *data_len + 2) {
    Serial.println("Invalid packet: Length mismatch");
    return nullptr;
  }

  // Verify CRC
  uint16_t received_crc = (packet[len - 1] << 8) | packet[len - 2];
  uint16_t calculated_crc = CRC16(packet, len - 2);
  if (calculated_crc != received_crc) {
    Serial.print("CRC error: Calculated=");
    Serial.print(calculated_crc, HEX);
    Serial.print(", Received=");
    Serial.println(received_crc, HEX);
    return nullptr;
  }

  return &packet[3];  // Return pointer to data
}

