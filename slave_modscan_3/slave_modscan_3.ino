#include <Arduino.h>

// --- Modbus & Pin Definitions ---
#define SLAVE_ADDRESS 1

// --- Holding Registers ---
#define REG_COUNT 100
uint16_t holding_registers[REG_COUNT];
int add_map[] = { 19, 29, 39, 44};  // Changed to map to 40020, 40030, 40040, 40045
int total_parameter = 4;

// --- Buffers & Frame Handling ---
uint8_t rx_buffer[256];
uint8_t tx_buffer[256];
uint8_t rx_index = 0;
unsigned long last_rx_time = 0;
const unsigned long T3_5 = 4;  // 4ms timeout for 9600 baud

/**
 * @brief Calculates the CRC-16-Modbus for a given buffer.
 */
uint16_t CRC16(const uint8_t *nData, uint16_t wLength) {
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

  uint8_t nTemp;
  uint16_t wCRCWord = 0xFFFF;
  while (wLength--) {
    nTemp = *nData++ ^ wCRCWord;
    wCRCWord >>= 8;
    wCRCWord ^= wCRCTable[nTemp];
  }
  return wCRCWord;
}

/**
 * @brief Checks if the received CRC in a message is valid.
 */
bool check_crc(uint8_t *buffer, uint8_t length) {
  if (length < 4) {
    return false;
  }

  // Modbus CRC is little-endian (low byte first)
  uint16_t received_crc = buffer[length - 2] | (buffer[length - 1] << 8);
  uint16_t calculated_crc = CRC16(buffer, length - 2);

  return received_crc == calculated_crc;
}

// Fixed function: returns the physical register index (0-based) for a given Modbus register
int getPhyAdd(int reg_add) {
  for (int i = 0; i < total_parameter; i++) {
    if (add_map[i] == reg_add) {
      return i;  // Return the physical index directly (0-based)
    }
  }
  return -1;  // Return -1 if not found instead of 0
}

/**
 * @brief Sends a response packet over Serial.
 */
void send_response(uint8_t length) {
  uint16_t crc = CRC16(tx_buffer, length);
  tx_buffer[length] = crc & 0xFF;             // CRC low byte
  tx_buffer[length + 1] = (crc >> 8) & 0xFF;  // CRC high byte

  Serial.write(tx_buffer, length + 2);
  Serial.flush();
}

/**
 * @brief Sends a Modbus exception response.
 */
void send_exception(uint8_t function_code, uint8_t exception_code) {
  tx_buffer[0] = SLAVE_ADDRESS;
  tx_buffer[1] = function_code | 0x80;  // Set MSB to indicate an error
  tx_buffer[2] = exception_code;
  send_response(3);
}

/**
 * @brief Handles "Read Holding Registers" (0x03) requests.
 */
void handle_read_holding_registers() {
  if (rx_index < 8) {
    return;
  }

  uint16_t start_reg = (rx_buffer[2] << 8) | rx_buffer[3];
  uint16_t reg_count = (rx_buffer[4] << 8) | rx_buffer[5];

  // Handle ModScan's addressing (40001-based or 40000-based)
  if (start_reg >= 40001) {
    start_reg -= 40001;  // Convert 40001-based to 0-based
  } else if (start_reg >= 40000) {
    start_reg -= 40000;  // Convert 40000-based to 0-based
  } else if (start_reg >= 1) {
    start_reg -= 1;  // Convert 1-based to 0-based
  }

  // Find the physical address for the starting register
  int phy_add = getPhyAdd(start_reg);
  if (phy_add < 0) {
    send_exception(0x03, 0x02);  // Illegal Data Address
    return;
  }

  // Check if we can read the requested number of registers sequentially
  // For now, we'll only allow reading from the mapped registers
  if (reg_count == 0 || reg_count > 125) {
    send_exception(0x03, 0x02);  // Illegal Data Address
    return;
  }

  // Verify all requested registers are available
  for (uint16_t i = 0; i < reg_count; i++) {
    if ((phy_add + i) >= REG_COUNT) {
      send_exception(0x03, 0x02);  // Illegal Data Address
      return;
    }
  }

  tx_buffer[0] = SLAVE_ADDRESS;
  tx_buffer[1] = 0x03;
  tx_buffer[2] = reg_count * 2;  // Number of data bytes

  // Read the registers starting from the physical address
  for (uint16_t i = 0; i < reg_count; i++) {
    uint16_t reg_value = holding_registers[phy_add + i];
    tx_buffer[3 + i * 2] = (reg_value >> 8) & 0xFF;  // High byte
    tx_buffer[4 + i * 2] = reg_value & 0xFF;         // Low byte
  }

  send_response(3 + reg_count * 2);
}

/**
 * @brief Handles "Write Single Register" (0x06) requests.
 */
void handle_write_single_register() {
  if (rx_index < 8) {
    return;
  }

  uint16_t reg_addr = (rx_buffer[2] << 8) | rx_buffer[3];
  uint16_t value = (rx_buffer[4] << 8) | rx_buffer[5];

  // Handle addressing conversion
  if (reg_addr >= 40001) {
    reg_addr -= 40001;
  } else if (reg_addr >= 40000) {
    reg_addr -= 40000;
  } else if (reg_addr >= 1) {
    reg_addr -= 1;
  }

  // Find the physical address
  int phy_add = getPhyAdd(reg_addr);
  if (phy_add < 0) {
    send_exception(0x06, 0x02);  // Illegal Data Address
    return;
  }

  holding_registers[phy_add] = value;

  // Echo the original request (standard for function 0x06)
  for (int i = 0; i < 6; i++) {
    tx_buffer[i] = rx_buffer[i];
  }
  send_response(6);
}

/**
 * @brief Handles "Report Slave ID" (0x11) requests.
 */
void handle_report_slave_id() {
  // Report Slave ID request is just: [SlaveAddr][0x11][CRC] = 4 bytes total
  if (rx_index < 4) {
    return;
  }

  const char *device_id = "Arduino Modbus Slave";
  uint8_t id_length = strlen(device_id);

  tx_buffer[0] = SLAVE_ADDRESS;  // Slave Address
  tx_buffer[1] = 0x11;           // Function Code
  tx_buffer[2] = id_length + 2;  // Byte count (device specific data + run status)
  tx_buffer[3] = SLAVE_ADDRESS;  // Device ID (typically same as slave address)
  tx_buffer[4] = 0xFF;           // Run status (0xFF = running, 0x00 = not running)

  // Copy device identification string
  for (uint8_t i = 0; i < id_length; i++) {
    tx_buffer[5 + i] = device_id[i];
  }

  send_response(5 + id_length);
}

/**
 * @brief Processes a complete Modbus request frame.
 */
void process_modbus_request() {
  // Must have minimum frame: addr + func + data + 2-byte CRC
  if (rx_index < 4) {
    return;
  }

  // Check if message is for this slave
  if (rx_buffer[0] != SLAVE_ADDRESS) {
    return;
  }

  // Verify CRC
  if (!check_crc(rx_buffer, rx_index)) {
    return;  // Ignore frame with bad CRC
  }

  // Process the request based on function code
  uint8_t function_code = rx_buffer[1];

  switch (function_code) {
    case 0x03:  // Read Holding Registers
      handle_read_holding_registers();
      break;

    case 0x06:  // Write Single Register
      handle_write_single_register();
      break;

    case 0x11:  // Report Slave ID
      handle_report_slave_id();
      break;

    default:
      send_exception(function_code, 0x01);  // Illegal Function
      break;
  }
}

void setup() {
  // Initialize serial communication
  Serial.begin(9600, SERIAL_8N1);

  // Wait for serial to be ready
  delay(100);

  // Initialize holding registers with test data
  // Based on your add_map, we have 4 physical registers mapped to logical addresses 19,29,39,44
  
  // Physical register 0 (maps to logical address 19 -> 40020 in ModScan)
  holding_registers[0] = 0x1234;  // This should show as 0x1234 when reading 40020
  
  // Physical register 1 (maps to logical address 29 -> 40030 in ModScan)  
  holding_registers[1] = 0x5678;  // This should show as 0x5678 when reading 40030
  
  // Physical register 2 (maps to logical address 39 -> 40040 in ModScan)
  holding_registers[2] = 0xAABB;  // This should show as 0xAABB when reading 40040
  
  // Physical register 3 (maps to logical address 44 -> 40045 in ModScan)
  holding_registers[3] = 0xCCDD;  // This should show as 0xCCDD when reading 40045

  // Initialize remaining registers with a test pattern
  for (int i = 4; i < REG_COUNT; i++) {
    holding_registers[i] = i + 1000;  // Pattern: 1004, 1005, 1006...
  }

  // Clear buffers
  memset(rx_buffer, 0, sizeof(rx_buffer));
  memset(tx_buffer, 0, sizeof(tx_buffer));
}

void loop() {
  // Handle incoming serial data
  while (Serial.available() > 0) {
    if (rx_index < sizeof(rx_buffer) - 1) {
      rx_buffer[rx_index++] = Serial.read();
      last_rx_time = millis();
    } else {
      // Buffer overflow protection
      Serial.read();  // Discard byte
    }
  }

  // Process complete frame after timeout
  if (rx_index > 0 && (millis() - last_rx_time >= T3_5)) {
    process_modbus_request();
    rx_index = 0;  // Reset for next frame
  }
}