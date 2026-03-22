// #include <Arduino.h>
// #include <stdint.h>

// // --- Modbus & Pin Definitions ---
// #define SLAVE_ADDRESS 1

// // --- Holding Registers ---
// #define REG_COUNT 100
// uint16_t holding_registers[REG_COUNT];
// int add_map[] = { 20, 30, 40, 45};
// int total_parameter = 4;

// // --- Buffers & Frame Handling ---
// uint8_t rx_buffer[256];
// uint8_t tx_buffer[256];
// uint8_t rx_index = 0;
// unsigned long last_rx_time = 0;
// const unsigned long T3_5 = 4;  // 4ms timeout for 9600 baud

// // --- Float Array for Testing ---
// float float_array[] = { 3.14159f, -1.0f, 256.0f };
// size_t num_float_elements = sizeof(float_array) / sizeof(float);

// /**
//  * @brief Calculates the CRC-16-Modbus for a given buffer.
//  */
// uint16_t CRC16(const uint8_t *nData, uint16_t wLength) {
//   static const uint16_t wCRCTable[] = {
//     0X0000, 0XC0C1, 0XC181, 0X0140, 0XC301, 0X03C0, 0X0280, 0XC241,
//     0XC601, 0X06C0, 0X0780, 0XC741, 0X0500, 0XC5C1, 0XC481, 0X0440,
//     0XCC01, 0X0CC0, 0X0D80, 0XCD41, 0X0F00, 0XCFC1, 0XCE81, 0X0E40,
//     0X0A00, 0XCAC1, 0XCB81, 0X0B40, 0XC901, 0X09C0, 0X0880, 0XC841,
//     0XD801, 0X18C0, 0X1980, 0XD941, 0X1B00, 0XDBC1, 0XDA81, 0X1A40,
//     0X1E00, 0XDEC1, 0XDF81, 0X1F40, 0XDD01, 0X1DC0, 0X1C80, 0XDC41,
//     0X1400, 0XD4C1, 0XD581, 0X1540, 0XD701, 0X17C0, 0X1680, 0XD641,
//     0XD201, 0X12C0, 0X1380, 0XD341, 0X1100, 0XD1C1, 0XD081, 0X1040,
//     0XF001, 0X30C0, 0X3180, 0XF141, 0X3300, 0XF3C1, 0XF281, 0X3240,
//     0X3600, 0XF6C1, 0XF781, 0X3740, 0XF501, 0X35C0, 0X3480, 0XF441,
//     0X3C00, 0XFCC1, 0XFD81, 0X3D40, 0XFF01, 0X3FC0, 0X3E80, 0XFE41,
//     0XFA01, 0X3AC0, 0X3B80, 0XFB41, 0X3900, 0XF9C1, 0XF881, 0X3840,
//     0X2800, 0XE8C1, 0XE981, 0X2940, 0XEB01, 0X2BC0, 0X2A80, 0XEA41,
//     0XEE01, 0X2EC0, 0X2F80, 0XEF41, 0X2D00, 0XEDC1, 0XEC81, 0X2C40,
//     0XE401, 0X24C0, 0X2580, 0XE541, 0X2700, 0XE7C1, 0XE681, 0X2640,
//     0X2200, 0XE2C1, 0XE381, 0X2340, 0XE101, 0X21C0, 0X2080, 0XE041,
//     0XA001, 0X60C0, 0X6180, 0XA141, 0X6300, 0XA3C1, 0XA281, 0X6240,
//     0X6600, 0XA6C1, 0XA781, 0X6740, 0XA501, 0X65C0, 0X6480, 0XA441,
//     0X6C00, 0XACC1, 0XAD81, 0X6D40, 0XAF01, 0X6FC0, 0X6E80, 0XAE41,
//     0XAA01, 0X6AC0, 0X6B80, 0XAB41, 0X6900, 0XA9C1, 0XA881, 0X6840,
//     0X7800, 0XB8C1, 0XB981, 0X7940, 0XBB01, 0X7BC0, 0X7A80, 0XBA41,
//     0XBE01, 0X7EC0, 0X7F80, 0XBF41, 0X7D00, 0XBDC1, 0XBC81, 0X7C40,
//     0XB401, 0X74C0, 0X7580, 0XB541, 0X7700, 0XB7C1, 0XB681, 0X7640,
//     0X7200, 0XB2C1, 0XB381, 0X7340, 0XB101, 0X71C0, 0X7080, 0XB041,
//     0X5000, 0X90C1, 0X9181, 0X5140, 0X9301, 0X53C0, 0X5280, 0X9241,
//     0X9601, 0X56C0, 0X5780, 0X9741, 0X5500, 0X95C1, 0X9481, 0X5440,
//     0X9C01, 0X5CC0, 0X5D80, 0X9D41, 0X5F00, 0X9FC1, 0X9E81, 0X5E40,
//     0X5A00, 0X9AC1, 0X9B81, 0X5B40, 0X9901, 0X59C0, 0X5880, 0X9841,
//     0X8801, 0X48C0, 0X4980, 0X8941, 0X4B00, 0X8BC1, 0X8A81, 0X4A40,
//     0X4E00, 0X8EC1, 0X8F81, 0X4F40, 0X8D01, 0X4DC0, 0X4C80, 0X8C41,
//     0X4400, 0X84C1, 0X8581, 0X4540, 0X8701, 0X47C0, 0X4680, 0X8641,
//     0X8201, 0X42C0, 0X4380, 0X8341, 0X4100, 0X81C1, 0X8081, 0X4040
//   };

//   uint8_t nTemp;
//   uint16_t wCRCWord = 0xFFFF;
//   while (wLength--) {
//     nTemp = *nData++ ^ wCRCWord;
//     wCRCWord >>= 8;
//     wCRCWord ^= wCRCTable[nTemp];
//   }
//   return wCRCWord;
// }

// /**
//  * @brief Helper function to print the raw bytes of any variable to the Serial Monitor.
//  */
// void printMemory(const void* ptr, size_t size) {
//     const uint8_t* byte_ptr = static_cast<const uint8_t*>(ptr);
//     Serial.print("0x");
//     for (size_t i = 0; i < size; ++i) {
//         if (byte_ptr[i] < 0x10) {
//             Serial.print("0");
//         }
//         Serial.print(byte_ptr[i], HEX);
//         Serial.print(" ");
//     }
//     Serial.println();
// }

// /**
//  * @brief Helper function to print a single byte at a given pointer location and label it.
//  */
// void printByteAt(const uint8_t* ptr, const char* label) {
//     Serial.print(label);
//     Serial.print(" (Address: 0x");
//     Serial.print((unsigned long)ptr, HEX);
//     Serial.print("): 0x");
    
//     uint8_t current_byte = *ptr;
    
//     if (current_byte < 0x10) {
//         Serial.print("0");
//     }
//     Serial.println(current_byte, HEX);
// }

// /**
//  * @brief Converts float to two 16-bit registers (IEEE 754 format)
//  * Uses explicit byte manipulation to ensure correct Modbus byte order
//  */
// void floatToRegisters(float value, uint16_t* high_reg, uint16_t* low_reg) {
//     union {
//         float f;
//         uint8_t bytes[4];
//         uint32_t i;
//     } converter;
    
//     converter.f = value;
    
//     // Modbus typically uses big-endian 16-bit words
//     // Each word is transmitted MSB first
//     *high_reg = (converter.bytes[3] << 8) | converter.bytes[2];  // Bytes 3,2
//     *low_reg = (converter.bytes[1] << 8) | converter.bytes[0];   // Bytes 1,0
    
//     // Debug output
//     Serial.print("    Float ");
//     Serial.print(value, 6);
//     Serial.print(" -> IEEE754: 0x");
//     Serial.print(converter.i, HEX);
//     Serial.print(" -> Bytes: ");
//     for(int i = 0; i < 4; i++) {
//         if(converter.bytes[i] < 0x10) Serial.print("0");
//         Serial.print(converter.bytes[i], HEX);
//         Serial.print(" ");
//     }
//     Serial.println();
// }

// /**
//  * @brief Converts two 16-bit registers back to float
//  */
// float registersToFloat(uint16_t high_reg, uint16_t low_reg) {
//     union {
//         float f;
//         uint8_t bytes[4];
//     } converter;
    
//     // Reconstruct from big-endian 16-bit words
//     converter.bytes[3] = (high_reg >> 8) & 0xFF;
//     converter.bytes[2] = high_reg & 0xFF;
//     converter.bytes[1] = (low_reg >> 8) & 0xFF;
//     converter.bytes[0] = low_reg & 0xFF;
    
//     return converter.f;
// }

// /**
//  * @brief Checks if the received CRC in a message is valid.
//  */
// bool check_crc(uint8_t *buffer, uint8_t length) {
//   if (length < 4) {
//     return false;
//   }

//   uint16_t received_crc = buffer[length - 2] | (buffer[length - 1] << 8);
//   uint16_t calculated_crc = CRC16(buffer, length - 2);

//   return received_crc == calculated_crc;
// }

// int getPhyAdd(int reg_add) {
//   for (int i = 0; i < total_parameter; i++) {
//     if (add_map[i] == reg_add) {
//       return i * 2;  // Each float takes 2 registers
//     }
//   }
//   return -1;  // Return -1 if not found
// }

// /**
//  * @brief Sends a response packet over Serial.
//  */
// void send_response(uint8_t length) {
//   uint16_t crc = CRC16(tx_buffer, length);
//   tx_buffer[length] = crc & 0xFF;
//   tx_buffer[length + 1] = (crc >> 8) & 0xFF;

//   Serial.write(tx_buffer, length + 2);
//   Serial.flush();
// }

// /**
//  * @brief Sends a Modbus exception response.
//  */
// void send_exception(uint8_t function_code, uint8_t exception_code) {
//   tx_buffer[0] = SLAVE_ADDRESS;
//   tx_buffer[1] = function_code | 0x80;
//   tx_buffer[2] = exception_code;
//   send_response(3);
// }

// /**
//  * @brief Handles "Read Holding Registers" (0x03) requests.
//  */
// void handle_read_holding_registers() {
//   if (rx_index < 8) {
//     return;
//   }

//   uint16_t start_reg = (rx_buffer[2] << 8) | rx_buffer[3];
//   uint16_t reg_count = (rx_buffer[4] << 8) | rx_buffer[5];

//   uint16_t orig_start = start_reg;  // Save for debug

//   // Handle ModScan's addressing
//   if (start_reg >= 40001) {
//     start_reg -= 40001;
//   } else if (start_reg >= 40000) {
//     start_reg -= 40000;
//   } else if (start_reg >= 1) {
//     start_reg -= 1;
//   }

//   // Bounds checking
//   if (start_reg >= REG_COUNT || reg_count == 0 || reg_count > 125 || (start_reg + reg_count) > REG_COUNT) {
//     send_exception(0x03, 0x02);
//     return;
//   }

//   tx_buffer[0] = SLAVE_ADDRESS;
//   tx_buffer[1] = 0x03;
//   tx_buffer[2] = reg_count * 2;

//   // Simple direct mapping - just use the converted start_reg as index
//   for (uint16_t i = 0; i < reg_count; i++) {
//     uint16_t reg_value = holding_registers[start_reg + i];
//     tx_buffer[3 + i * 2] = (reg_value >> 8) & 0xFF;
//     tx_buffer[4 + i * 2] = reg_value & 0xFF;
//   }
  
//   send_response(3 + reg_count * 2);
  
//   // Debug output after sending response
//   Serial.print("Read ");
//   Serial.print(orig_start);
//   Serial.print("->");
//   Serial.print(start_reg);
//   Serial.print(": ");
//   for (uint16_t i = 0; i < reg_count; i++) {
//     Serial.print("0x");
//     Serial.print(holding_registers[start_reg + i], HEX);
//     Serial.print(" ");
//   }
//   Serial.println();
// }

// /**
//  * @brief Handles "Write Single Register" (0x06) requests.
//  */
// void handle_write_single_register() {
//   if (rx_index < 8) {
//     return;
//   }

//   uint16_t reg_addr = (rx_buffer[2] << 8) | rx_buffer[3];
//   uint16_t value = (rx_buffer[4] << 8) | rx_buffer[5];

//   if (reg_addr >= 40001) {
//     reg_addr -= 40001;
//   } else if (reg_addr >= 40000) {
//     reg_addr -= 40000;
//   } else if (reg_addr >= 1) {
//     reg_addr -= 1;
//   }

//   if (reg_addr >= REG_COUNT) {
//     send_exception(0x06, 0x02);
//     return;
//   }

//   holding_registers[reg_addr] = value;

//   for (int i = 0; i < 6; i++) {
//     tx_buffer[i] = rx_buffer[i];
//   }
//   send_response(6);
// }

// /**
//  * @brief Handles "Report Slave ID" (0x11) requests.
//  */
// void handle_report_slave_id() {
//   if (rx_index < 4) {
//     return;
//   }

//   const char *device_id = "Arduino Modbus Float Slave";
//   uint8_t id_length = strlen(device_id);

//   tx_buffer[0] = SLAVE_ADDRESS;
//   tx_buffer[1] = 0x11;
//   tx_buffer[2] = id_length + 2;
//   tx_buffer[3] = SLAVE_ADDRESS;
//   tx_buffer[4] = 0xFF;

//   for (uint8_t i = 0; i < id_length; i++) {
//     tx_buffer[5 + i] = device_id[i];
//   }

//   send_response(5 + id_length);
// }

// /**
//  * @brief Processes a complete Modbus request frame.
//  */
// void process_modbus_request() {
//   if (rx_index < 4) {
//     return;
//   }

//   if (rx_buffer[0] != SLAVE_ADDRESS) {
//     return;
//   }

//   if (!check_crc(rx_buffer, rx_index)) {
//     return;
//   }

//   uint8_t function_code = rx_buffer[1];

//   switch (function_code) {
//     case 0x03:
//       handle_read_holding_registers();
//       break;
//     case 0x06:
//       handle_write_single_register();
//       break;
//     case 0x11:
//       handle_report_slave_id();
//       break;
//     default:
//       send_exception(function_code, 0x01);
//       break;
//   }
// }

// /**
//  * @brief Print current register values and their float interpretations
//  */
// void printRegisterValues() {
//   Serial.println("\n=== CURRENT REGISTER VALUES (First 50 registers) ===");
  
//   for (int i = 0; i < 50; i++) {
//     if (i % 10 == 0) Serial.println(); // New line every 10 registers
//     Serial.print("R");
//     if (i < 10) Serial.print("0");
//     Serial.print(i);
//     Serial.print(":0x");
//     if (holding_registers[i] < 0x1000) Serial.print("0");
//     if (holding_registers[i] < 0x100) Serial.print("0");
//     if (holding_registers[i] < 0x10) Serial.print("0");
//     Serial.print(holding_registers[i], HEX);
//     Serial.print(" ");
//   }
  
//   Serial.println("\n\n=== SPECIFIC FLOAT REGISTERS ===");
//   Serial.print("Register 20: 0x");
//   Serial.print(holding_registers[20], HEX);
//   Serial.print(" (");
//   Serial.print(holding_registers[20]);
//   Serial.println(")");
  
//   Serial.print("Register 21: 0x");
//   Serial.print(holding_registers[21], HEX);
//   Serial.print(" (");
//   Serial.print(holding_registers[21]);
//   Serial.println(")");
  
//   Serial.print("Register 30: 0x");
//   Serial.print(holding_registers[30], HEX);
//   Serial.print(" (");
//   Serial.print(holding_registers[30]);
//   Serial.println(")");
  
//   Serial.print("Register 31: 0x");
//   Serial.print(holding_registers[31], HEX);
//   Serial.print(" (");
//   Serial.print(holding_registers[31]);
//   Serial.println(")");
  
//   float pi_reconstructed = registersToFloat(holding_registers[20], holding_registers[21]);
//   Serial.print("Registers 20-21 as float: ");
//   Serial.println(pi_reconstructed, 6);
  
//   float neg_one = registersToFloat(holding_registers[30], holding_registers[31]);
//   Serial.print("Registers 30-31 as float: ");
//   Serial.println(neg_one, 6);
  
//   Serial.println("================================\n");
// }

// void setup() {
//   Serial.begin(9600, SERIAL_8N1);
//   delay(100);

//   Serial.println("--- Arduino Modbus Float Array Explorer ---");

//   // Initialize holding registers with float data at specific addresses
//   for (size_t i = 0; i < num_float_elements && i < total_parameter; i++) {
//     uint16_t high_reg, low_reg;
//     floatToRegisters(float_array[i], &high_reg, &low_reg);
    
//     int reg_addr = add_map[i];  // Use the mapped address directly
//     holding_registers[reg_addr] = high_reg;      // High word
//     holding_registers[reg_addr + 1] = low_reg;   // Low word
    
//     Serial.println();
//     Serial.print("--- Analyzing Float Element ");
//     Serial.print(i);
//     Serial.println(" ---");
//     Serial.print("Float value: ");
//     Serial.println(float_array[i], 6);
//     Serial.print("Full 4-byte representation: ");
//     printMemory(&float_array[i], sizeof(float));
    
//     uint8_t* byte_ptr = reinterpret_cast<uint8_t*>(&float_array[i]);
//     printByteAt(byte_ptr + 0, "First byte (offset 0) ");
//     printByteAt(byte_ptr + 1, "Second byte(offset 1) ");
//     printByteAt(byte_ptr + 2, "Third byte (offset 2) ");
//     printByteAt(byte_ptr + 3, "Fourth byte(offset 3) ");
    
//     Serial.print("Stored in registers: [");
//     Serial.print(reg_addr);
//     Serial.print(",");
//     Serial.print(reg_addr + 1);
//     Serial.print("] = 0x");
//     if(high_reg < 0x1000) Serial.print("0");
//     if(high_reg < 0x100) Serial.print("0");
//     if(high_reg < 0x10) Serial.print("0");
//     Serial.print(high_reg, HEX);
//     Serial.print(", 0x");
//     if(low_reg < 0x1000) Serial.print("0");
//     if(low_reg < 0x100) Serial.print("0");
//     if(low_reg < 0x10) Serial.print("0");
//     Serial.print(low_reg, HEX);
//     Serial.println("----------------------------------------");
//   }

//   // Fill remaining registers with test pattern
//   for (int i = 0; i < REG_COUNT; i++) {
//     // Skip the float registers we just set
//     bool is_float_reg = false;
//     for (int j = 0; j < total_parameter; j++) {
//       if (i == add_map[j] || i == add_map[j] + 1) {
//         is_float_reg = true;
//         break;
//       }
//     }
//     if (!is_float_reg) {
//       holding_registers[i] = i + 1000;  // Pattern: 1000, 1001, 1002...
//     }
//   }

//   // Clear buffers
//   memset(rx_buffer, 0, sizeof(rx_buffer));
//   memset(tx_buffer, 0, sizeof(tx_buffer));

//   Serial.println("\nNote: The byte order depends on the system's endianness (most Arduinos are little-endian).");
  
//   // Print initial register values
//   printRegisterValues();
  
//   Serial.println("Modbus slave ready. Use ModScan or similar tool to read registers:");
//   Serial.println("- Float 0 (3.14159): Registers 20-21 (Address 40020-40021)");
//   Serial.println("- Float 1 (-1.0): Registers 30-31 (Address 40030-40031)"); 
//   Serial.println("- Float 2 (256.0): Registers 40-41 (Address 40040-40041)");
//   Serial.println("- Test data: Registers 0-19, 22-29, 32-39, 42+ (other addresses)");
// }

// void loop() {
//   // Handle incoming serial data
//   while (Serial.available() > 0) {
//     if (rx_index < sizeof(rx_buffer) - 1) {
//       rx_buffer[rx_index++] = Serial.read();
//       last_rx_time = millis();
//     } else {
//       Serial.read();
//     }
//   }

//   // Process complete frame after timeout
//   if (rx_index > 0 && (millis() - last_rx_time >= T3_5)) {
//     process_modbus_request();
//     rx_index = 0;
//   }
  
//   // Print register values every 10 seconds for monitoring
//   static unsigned long last_print = 0;
//   if (millis() - last_print > 10000) {
//     printRegisterValues();
//     last_print = millis();
//   }
// }


#include <Arduino.h>
#include <stdint.h>

// --- Modbus & Hardware Definitions ---
#define SLAVE_ADDRESS 1
#define MAX485_DE_RE  PA8       // Control pin for RS-485
#define ModbusSerial  Serial1   // PA9=TX, PA10=RX on Blue Pill

// --- Registers ---
#define REG_COUNT 100
uint16_t holding_registers[REG_COUNT];

// --- Buffers ---
uint8_t rx_buffer[256];
uint8_t tx_buffer[256];
uint8_t rx_index = 0;
unsigned long last_rx_time = 0;
const unsigned long T3_5 = 4;   // Timeout for packet end

// ---------------------------------------------------------------------------
//   CRC CALCULATION
// ---------------------------------------------------------------------------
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

bool check_crc(uint8_t *buffer, uint8_t length) {
  if (length < 4) return false;
  uint16_t received = buffer[length - 2] | (buffer[length - 1] << 8);
  return received == CRC16(buffer, length - 2);
}

// ---------------------------------------------------------------------------
//   RESPONSE SENDING (RS485 HANDLING)
// ---------------------------------------------------------------------------
void send_response(uint8_t length) {
  uint16_t crc = CRC16(tx_buffer, length);
  tx_buffer[length] = crc & 0xFF;
  tx_buffer[length + 1] = (crc >> 8) & 0xFF;

  digitalWrite(MAX485_DE_RE, HIGH); // Enable TX
  delayMicroseconds(50);
  
  ModbusSerial.write(tx_buffer, length + 2);
  ModbusSerial.flush();             // Wait for data to leave buffer
  
  digitalWrite(MAX485_DE_RE, LOW);  // Enable RX
}

void send_exception(uint8_t func, uint8_t code) {
  tx_buffer[0] = SLAVE_ADDRESS;
  tx_buffer[1] = func | 0x80;
  tx_buffer[2] = code;
  send_response(3);
}

// ---------------------------------------------------------------------------
//   MODBUS COMMAND HANDLERS
// ---------------------------------------------------------------------------
void handle_read_holding_registers() {
  uint16_t start = (rx_buffer[2] << 8) | rx_buffer[3];
  uint16_t count = (rx_buffer[4] << 8) | rx_buffer[5];

  // Address offset correction
  if (start >= 40001) start -= 40001;
  else if (start >= 40000) start -= 40000;
  else if (start >= 1) start -= 1;

  if (start + count > REG_COUNT) {
    send_exception(0x03, 0x02);
    return;
  }

  tx_buffer[0] = SLAVE_ADDRESS;
  tx_buffer[1] = 0x03;
  tx_buffer[2] = count * 2;

  for (uint16_t i = 0; i < count; i++) {
    tx_buffer[3 + i * 2] = (holding_registers[start + i] >> 8) & 0xFF;
    tx_buffer[4 + i * 2] = holding_registers[start + i] & 0xFF;
  }
  send_response(3 + count * 2);
}

void handle_write_single() {
  uint16_t addr = (rx_buffer[2] << 8) | rx_buffer[3];
  uint16_t val  = (rx_buffer[4] << 8) | rx_buffer[5];

  if (addr >= 40001) addr -= 40001;
  else if (addr >= 40000) addr -= 40000;
  else if (addr >= 1) addr -= 1;

  if (addr >= REG_COUNT) {
    send_exception(0x06, 0x02);
    return;
  }

  holding_registers[addr] = val;
  memcpy(tx_buffer, rx_buffer, 6);
  send_response(6);
}

void process_request() {
  if (rx_buffer[0] != SLAVE_ADDRESS || !check_crc(rx_buffer, rx_index)) return;
  
  switch (rx_buffer[1]) {
    case 0x03: handle_read_holding_registers(); break;
    case 0x06: handle_write_single(); break;
    default: send_exception(rx_buffer[1], 0x01);
  }
}

// ---------------------------------------------------------------------------
//   MAIN
// ---------------------------------------------------------------------------
void setup() {
  pinMode(MAX485_DE_RE, OUTPUT);
  digitalWrite(MAX485_DE_RE, LOW); // Start in RX mode

  ModbusSerial.begin(9600);
  
  // Clear all registers
  memset(holding_registers, 0, sizeof(holding_registers));

  // --- SET STATIC VALUE ---
  // Value 4 at Register 20
  holding_registers[20] = 12;
}

void loop() {
  // Only handle Modbus communication (No other logic)
  while (ModbusSerial.available()) {
    if (rx_index < 255) {
      rx_buffer[rx_index++] = ModbusSerial.read();
      last_rx_time = millis();
    }
  }

  if (rx_index > 0 && (millis() - last_rx_time >= T3_5)) {
    process_request();
    rx_index = 0;
  }
}