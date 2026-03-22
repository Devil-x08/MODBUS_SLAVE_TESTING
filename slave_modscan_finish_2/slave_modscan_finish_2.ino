#include <Arduino.h>
#include <stdint.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME280.h>

// --- STM32 Blue Pill Pin Definitions ---
#define RS485_DE_RE_PIN PA8     // Direction control pin (DE/RE combined)
#define RS485_TX_PIN PA9        // UART1 TX
#define RS485_RX_PIN PA10       // UART1 RX
#define LED_PIN PC13            // Built-in LED (active low)

// ==== I2C Pins for STM32 Blue Pill ====
#define SDA_PIN PB7
#define SCL_PIN PB6

// --- RS485 Control Macros ---
#define RS485_TX_MODE() digitalWrite(RS485_DE_RE_PIN, HIGH)
#define RS485_RX_MODE() digitalWrite(RS485_DE_RE_PIN, LOW)

// --- Modbus & Pin Definitions ---
#define SLAVE_ADDRESS 1

// --- Holding Registers ---
#define REG_COUNT 100
uint16_t holding_registers[REG_COUNT];

// Register mapping for sensor data
int sensor_map[] = { 50, 52, 54, 56, 58, 60, 62};  // PM1, PM2.5, PM10, Temp, Hum, Pres, Alt
int total_sensor_params = 7;

// ==== PM Sensor (MPM13AS) ====
#define PM_ADDR   0x4D
#define PM1H      0x26
#define PM1L      0x27
#define PM25H     0x28
#define PM25L     0x29
#define PM10H     0x2A
#define PM10L     0x2B

// ==== BME280 ====
Adafruit_BME280 bme;
bool hasBME = false;

// ==== Sensor Data Variables ====
uint16_t pm1 = 0, pm25 = 0, pm10 = 0;
float temp = NAN, hum = NAN, pres = NAN, alt = NAN;

// --- Buffers & Frame Handling ---
uint8_t rx_buffer[256];
uint8_t tx_buffer[256];
uint8_t rx_index = 0;
unsigned long last_rx_time = 0;
unsigned long last_sensor_read = 0;
const unsigned long T3_5 = 4;  // 4ms timeout for 9600 baud
const unsigned long SENSOR_INTERVAL = 2000;  // Read sensors every 2 seconds

// --- Float Array removed - only sensor data now ---

// --- Status LED control ---
void toggleStatusLED() {
  static bool led_state = false;
  led_state = !led_state;
  digitalWrite(LED_PIN, led_state ? LOW : HIGH);  // Active low LED
}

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
 * @brief Helper function to print the raw bytes of any variable to the Serial Monitor.
 */
void printMemory(const void* ptr, size_t size) {
    const uint8_t* byte_ptr = static_cast<const uint8_t*>(ptr);
    Serial.print("0x");
    for (size_t i = 0; i < size; ++i) {
        if (byte_ptr[i] < 0x10) {
            Serial.print("0");
        }
        Serial.print(byte_ptr[i], HEX);
        Serial.print(" ");
    }
    Serial.println();
}

/**
 * @brief Converts float to two 16-bit registers (IEEE 754 format)
 * Uses explicit byte manipulation to ensure correct Modbus byte order
 */
void floatToRegisters(float value, uint16_t* high_reg, uint16_t* low_reg) {
    union {
        float f;
        uint8_t bytes[4];
        uint32_t i;
    } converter;
    
    converter.f = value;
    
    // Modbus typically uses big-endian 16-bit words
    // Each word is transmitted MSB first
    *high_reg = (converter.bytes[3] << 8) | converter.bytes[2];  // Bytes 3,2
    *low_reg = (converter.bytes[1] << 8) | converter.bytes[0];   // Bytes 1,0
}

/**
 * @brief Converts two 16-bit registers back to float
 */
float registersToFloat(uint16_t high_reg, uint16_t low_reg) {
    union {
        float f;
        uint8_t bytes[4];
    } converter;
    
    // Reconstruct from big-endian 16-bit words
    converter.bytes[3] = (high_reg >> 8) & 0xFF;
    converter.bytes[2] = high_reg & 0xFF;
    converter.bytes[1] = (low_reg >> 8) & 0xFF;
    converter.bytes[0] = low_reg & 0xFF;
    
    return converter.f;
}

// ==== Helper to safely read PM data ====
uint16_t safeReadPM(uint8_t h, uint8_t l) {
  Wire.beginTransmission(PM_ADDR);
  Wire.write(h);
  if (Wire.endTransmission(false) != 0) return 0;
  Wire.requestFrom(PM_ADDR, (uint8_t)2);
  if (Wire.available() < 2) return 0;
  return (Wire.read() << 8) | Wire.read();
}

// ==== Function to read all sensors ====
void readSensors() {
  // MPM13AS PM Sensor
  pm1  = safeReadPM(PM1H, PM1L);
  pm25 = safeReadPM(PM25H, PM25L);
  pm10 = safeReadPM(PM10H, PM10L);

  // BME280 Environmental Sensor
  if (hasBME) {
    temp = bme.readTemperature();
    hum  = bme.readHumidity();
    pres = bme.readPressure() / 100.0;
    alt  = bme.readAltitude(1013.25);  // sea level pressure reference
  } else {
    temp = hum = pres = alt = NAN;
  }

  // Update Modbus registers with sensor data
  updateSensorRegisters();
}

/**
 * @brief Updates Modbus registers with current sensor readings
 */
void updateSensorRegisters() {
  // PM sensor data (as 16-bit integers)
  holding_registers[sensor_map[0]] = pm1;   // PM1.0
  holding_registers[sensor_map[1]] = pm25;  // PM2.5
  holding_registers[sensor_map[2]] = pm10;  // PM10
  
  // Environmental data (as floats - 2 registers each)
  uint16_t high_reg, low_reg;
  
  // Temperature
  floatToRegisters(isnan(temp) ? 0.0f : temp, &high_reg, &low_reg);
  holding_registers[sensor_map[3]] = high_reg;
  holding_registers[sensor_map[3] + 1] = low_reg;
  
  // Humidity
  floatToRegisters(isnan(hum) ? 0.0f : hum, &high_reg, &low_reg);
  holding_registers[sensor_map[4]] = high_reg;
  holding_registers[sensor_map[4] + 1] = low_reg;
  
  // Pressure
  floatToRegisters(isnan(pres) ? 0.0f : pres, &high_reg, &low_reg);
  holding_registers[sensor_map[5]] = high_reg;
  holding_registers[sensor_map[5] + 1] = low_reg;
  
  // Altitude
  floatToRegisters(isnan(alt) ? 0.0f : alt, &high_reg, &low_reg);
  holding_registers[sensor_map[6]] = high_reg;
  holding_registers[sensor_map[6] + 1] = low_reg;
}

/**
 * @brief Checks if the received CRC in a message is valid.
 */
bool check_crc(uint8_t *buffer, uint8_t length) {
  if (length < 4) {
    return false;
  }

  uint16_t received_crc = buffer[length - 2] | (buffer[length - 1] << 8);
  uint16_t calculated_crc = CRC16(buffer, length - 2);

  return received_crc == calculated_crc;
}

/**
 * @brief Sends a response packet over RS485.
 */
void send_response(uint8_t length) {
  uint16_t crc = CRC16(tx_buffer, length);
  tx_buffer[length] = crc & 0xFF;
  tx_buffer[length + 1] = (crc >> 8) & 0xFF;

  // Print transmitted packet details
  printTransmittedPacket(length);

  // Switch to transmit mode
  RS485_TX_MODE();
  delayMicroseconds(50);  // Small delay to ensure mode switch
  
  // Send data
  Serial1.write(tx_buffer, length + 2);
  Serial1.flush();  // Wait for transmission to complete
  
  // Small delay before switching back to receive
  delayMicroseconds(100);
  
  // Switch back to receive mode
  RS485_RX_MODE();
  
  // Toggle status LED to indicate activity
  toggleStatusLED();
}

/**
 * @brief Sends a Modbus exception response.
 */
void send_exception(uint8_t function_code, uint8_t exception_code) {
  tx_buffer[0] = SLAVE_ADDRESS;
  tx_buffer[1] = function_code | 0x80;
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

  uint16_t orig_start = start_reg;  // Save for debug

  // Handle ModScan's addressing
  if (start_reg >= 40001) {
    start_reg -= 40001;
  } else if (start_reg >= 40000) {
    start_reg -= 40000;
  } else if (start_reg >= 1) {
    start_reg -= 1;
  }

  // Bounds checking
  if (start_reg >= REG_COUNT || reg_count == 0 || reg_count > 125 || (start_reg + reg_count) > REG_COUNT) {
    send_exception(0x03, 0x02);
    return;
  }

  tx_buffer[0] = SLAVE_ADDRESS;
  tx_buffer[1] = 0x03;
  tx_buffer[2] = reg_count * 2;

  // Simple direct mapping - just use the converted start_reg as index
  for (uint16_t i = 0; i < reg_count; i++) {
    uint16_t reg_value = holding_registers[start_reg + i];
    tx_buffer[3 + i * 2] = (reg_value >> 8) & 0xFF;
    tx_buffer[4 + i * 2] = reg_value & 0xFF;
  }
  
  send_response(3 + reg_count * 2);
  
  Serial.println("-> Response sent successfully");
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

  if (reg_addr >= 40001) {
    reg_addr -= 40001;
  } else if (reg_addr >= 40000) {
    reg_addr -= 40000;
  } else if (reg_addr >= 1) {
    reg_addr -= 1;
  }

  if (reg_addr >= REG_COUNT) {
    send_exception(0x06, 0x02);
    return;
  }

  holding_registers[reg_addr] = value;

  for (int i = 0; i < 6; i++) {
    tx_buffer[i] = rx_buffer[i];
  }
  send_response(6);
  
  Serial.println("-> Write response sent successfully");
}

/**
 * @brief Handles "Report Slave ID" (0x11) requests.
 */
void handle_report_slave_id() {
  if (rx_index < 4) {
    return;
  }

  const char *device_id = "STM32 Environmental Sensor Modbus RS485 Slave";
  uint8_t id_length = strlen(device_id);

  tx_buffer[0] = SLAVE_ADDRESS;
  tx_buffer[1] = 0x11;
  tx_buffer[2] = id_length + 2;
  tx_buffer[3] = SLAVE_ADDRESS;
  tx_buffer[4] = 0xFF;

  for (uint8_t i = 0; i < id_length; i++) {
    tx_buffer[5 + i] = device_id[i];
  }

  send_response(5 + id_length);
  
  Serial.println("-> Slave ID response sent successfully");
}

/**
 * @brief Print received packet details for debugging
 */
void printReceivedPacket() {
  Serial.print("RX [");
  Serial.print(rx_index);
  Serial.print(" bytes]: ");
  
  for (int i = 0; i < rx_index; i++) {
    if (rx_buffer[i] < 0x10) Serial.print("0");
    Serial.print(rx_buffer[i], HEX);
    Serial.print(" ");
  }
  
  if (rx_index >= 2) {
    Serial.print("| Slave: ");
    Serial.print(rx_buffer[0]);
    Serial.print(", Func: 0x");
    if (rx_buffer[1] < 0x10) Serial.print("0");
    Serial.print(rx_buffer[1], HEX);
    
    // Decode function code
    switch (rx_buffer[1]) {
      case 0x03:
        Serial.print(" (Read Holding Registers)");
        if (rx_index >= 6) {
          uint16_t start_addr = (rx_buffer[2] << 8) | rx_buffer[3];
          uint16_t reg_count = (rx_buffer[4] << 8) | rx_buffer[5];
          Serial.print(" Start: ");
          Serial.print(start_addr);
          Serial.print(", Count: ");
          Serial.print(reg_count);
        }
        break;
      case 0x06:
        Serial.print(" (Write Single Register)");
        if (rx_index >= 6) {
          uint16_t reg_addr = (rx_buffer[2] << 8) | rx_buffer[3];
          uint16_t value = (rx_buffer[4] << 8) | rx_buffer[5];
          Serial.print(" Addr: ");
          Serial.print(reg_addr);
          Serial.print(", Value: ");
          Serial.print(value);
        }
        break;
      case 0x10:
        Serial.print(" (Write Multiple Registers)");
        break;
      case 0x11:
        Serial.print(" (Report Slave ID)");
        break;
      default:
        Serial.print(" (Unknown/Unsupported)");
        break;
    }
  }
  Serial.println();
}

/**
 * @brief Print transmitted packet details for debugging
 */
void printTransmittedPacket(uint8_t length) {
  Serial.print("TX [");
  Serial.print(length + 2);
  Serial.print(" bytes]: ");
  
  for (int i = 0; i < length + 2; i++) {
    if (tx_buffer[i] < 0x10) Serial.print("0");
    Serial.print(tx_buffer[i], HEX);
    Serial.print(" ");
  }
  
  if (length >= 2) {
    Serial.print("| Slave: ");
    Serial.print(tx_buffer[0]);
    Serial.print(", Func: 0x");
    if (tx_buffer[1] < 0x10) Serial.print("0");
    Serial.print(tx_buffer[1], HEX);
    
    if (tx_buffer[1] & 0x80) {
      Serial.print(" (Exception Response)");
      if (length >= 3) {
        Serial.print(" Code: 0x");
        if (tx_buffer[2] < 0x10) Serial.print("0");
        Serial.print(tx_buffer[2], HEX);
        
        switch (tx_buffer[2]) {
          case 0x01: Serial.print(" (Illegal Function)"); break;
          case 0x02: Serial.print(" (Illegal Data Address)"); break;
          case 0x03: Serial.print(" (Illegal Data Value)"); break;
          case 0x04: Serial.print(" (Slave Device Failure)"); break;
          default: Serial.print(" (Unknown Exception)"); break;
        }
      }
    } else {
      switch (tx_buffer[1]) {
        case 0x03:
          Serial.print(" (Read Holding Registers Response)");
          if (length >= 3) {
            Serial.print(" Bytes: ");
            Serial.print(tx_buffer[2]);
          }
          break;
        case 0x06:
          Serial.print(" (Write Single Register Response)");
          break;
        case 0x11:
          Serial.print(" (Report Slave ID Response)");
          break;
        default:
          Serial.print(" (Unknown Response)");
          break;
      }
    }
  }
  Serial.println();
}

/**
 * @brief Processes a complete Modbus request frame.
 */
void process_modbus_request() {
  if (rx_index < 4) {
    return;
  }

  // Print received packet details
  printReceivedPacket();

  if (rx_buffer[0] != SLAVE_ADDRESS) {
    Serial.println("-> Ignored (wrong slave address)");
    return;
  }

  if (!check_crc(rx_buffer, rx_index)) {
    Serial.println("-> CRC Error!");
    return;
  }

  uint8_t function_code = rx_buffer[1];

  switch (function_code) {
    case 0x03:
      handle_read_holding_registers();
      break;
    case 0x06:
      handle_write_single_register();
      break;
    case 0x11:
      handle_report_slave_id();
      break;
    default:
      Serial.println("-> Unsupported function code");
      send_exception(function_code, 0x01);
      break;
  }
}

/**
 * @brief Print current register values and their interpretations
 */
void printRegisterValues() {
  Serial.println("\n=== CURRENT REGISTER VALUES ===");
  
  // Print sensor data
  Serial.println("--- Live Sensor Data ---");
  Serial.print("PM1.0: ");
  Serial.print(holding_registers[sensor_map[0]]);
  Serial.println(" µg/m³");
  
  Serial.print("PM2.5: ");
  Serial.print(holding_registers[sensor_map[1]]);
  Serial.println(" µg/m³");
  
  Serial.print("PM10: ");
  Serial.print(holding_registers[sensor_map[2]]);
  Serial.println(" µg/m³");
  
  if (hasBME) {
    float temp_val = registersToFloat(holding_registers[sensor_map[3]], holding_registers[sensor_map[3] + 1]);
    float hum_val = registersToFloat(holding_registers[sensor_map[4]], holding_registers[sensor_map[4] + 1]);
    float pres_val = registersToFloat(holding_registers[sensor_map[5]], holding_registers[sensor_map[5] + 1]);
    float alt_val = registersToFloat(holding_registers[sensor_map[6]], holding_registers[sensor_map[6] + 1]);
    
    Serial.print("Temperature: ");
    Serial.print(temp_val, 2);
    Serial.println(" °C");
    
    Serial.print("Humidity: ");
    Serial.print(hum_val, 2);
    Serial.println(" %");
    
    Serial.print("Pressure: ");
    Serial.print(pres_val, 2);
    Serial.println(" hPa");
    
    Serial.print("Altitude: ");
    Serial.print(alt_val, 2);
    Serial.println(" m");
  } else {
    Serial.println("BME280 not available");
  }
  
  Serial.println("===============================\n");
}

void setup() {
  // Initialize pins
  pinMode(RS485_DE_RE_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  
  // Start in receive mode
  RS485_RX_MODE();
  
  // Turn off LED initially (active low)
  digitalWrite(LED_PIN, HIGH);
  
  // Initialize serial ports
  Serial.begin(115200);   // Debug serial (USB)
  Serial1.begin(9600, SERIAL_8N1);    // RS485 communication
  
  delay(1000);

  // Initialize I2C with explicit pins
  Wire.setSDA(SDA_PIN);
  Wire.setSCL(SCL_PIN);
  Wire.begin();

  // Initialize BME280
  hasBME = bme.begin(0x76);  // Try 0x77 if not detected
  if (!hasBME) {
    hasBME = bme.begin(0x77);
  }
  
  if (hasBME) {
    Serial.println("BME280 detected!");
  } else {
    Serial.println("BME280 not found - continuing without it");
  }

  Serial.println("--- STM32 Environmental Sensor Modbus RS485 Slave ---");
  Serial.print("RS485 DE/RE Pin: ");
  Serial.println(RS485_DE_RE_PIN);
  Serial.print("RS485 TX Pin: ");
  Serial.println(RS485_TX_PIN);
  Serial.print("RS485 RX Pin: ");
  Serial.println(RS485_RX_PIN);
  Serial.print("I2C SDA Pin: ");
  Serial.println(SDA_PIN);
  Serial.print("I2C SCL Pin: ");
  Serial.println(SCL_PIN);

  // Fill all registers with test pattern initially
  for (int i = 0; i < REG_COUNT; i++) {
    holding_registers[i] = i + 1000;  // Pattern: 1000, 1001, 1002...
  }

  // Clear buffers
  memset(rx_buffer, 0, sizeof(rx_buffer));
  memset(tx_buffer, 0, sizeof(tx_buffer));

  // Read initial sensor data
  readSensors();
  
  // Print initial register values
  printRegisterValues();
  
  Serial.println("STM32 Environmental Sensor Modbus RS485 slave ready.");
  Serial.println("\nHardware connections:");
  Serial.println("RS485 Module:");
  Serial.println("- RS485 A+ to RS485 module A+");
  Serial.println("- RS485 B- to RS485 module B-");
  Serial.println("- PA8 to RS485 module DE/RE");
  Serial.println("- PA9 to RS485 module DI (TX)");
  Serial.println("- PA10 to RS485 module RO (RX)");
  Serial.println("- 3.3V to RS485 module VCC");
  Serial.println("- GND to RS485 module GND");
  
  Serial.println("\nI2C Sensors:");
  Serial.println("- PB6 (SCL) to sensor SCL");
  Serial.println("- PB7 (SDA) to sensor SDA");
  Serial.println("- 3.3V to sensor VCC");
  Serial.println("- GND to sensor GND");
  
  Serial.println("\nModbus Register Map:");
  Serial.println("--- Live Sensor Data ---");
  Serial.println("- PM1.0: Register 50 (Address 40050)");
  Serial.println("- PM2.5: Register 52 (Address 40052)");
  Serial.println("- PM10: Register 54 (Address 40054)");
  Serial.println("- Temperature: Registers 56-57 (Address 40056-40057) [Float]");
  Serial.println("- Humidity: Registers 58-59 (Address 40058-40059) [Float]");
  Serial.println("- Pressure: Registers 60-61 (Address 40060-40061) [Float]");
  Serial.println("- Altitude: Registers 62-63 (Address 40062-40063) [Float]");
  Serial.println("- Other registers: Test pattern data (1000, 1001, 1002...)");
  
  // Blink LED to indicate ready
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_PIN, LOW);
    delay(200);
    digitalWrite(LED_PIN, HIGH);
    delay(200);
  }
}

void loop() {
  // Read sensors at regular intervals
  if (millis() - last_sensor_read >= SENSOR_INTERVAL) {
    readSensors();
    last_sensor_read = millis();
  }

  // Handle incoming RS485 data
  while (Serial1.available() > 0) {
    if (rx_index < sizeof(rx_buffer) - 1) {
      rx_buffer[rx_index++] = Serial1.read();
      last_rx_time = millis();
    } else {
      Serial1.read();  // Discard overflow data
    }
  }

  // Process complete frame after timeout
  if (rx_index > 0 && (millis() - last_rx_time >= T3_5)) {
    process_modbus_request();
    rx_index = 0;
  }
  
  // Print register values every 30 seconds for monitoring
  static unsigned long last_print = 0;
  if (millis() - last_print > 30000) {
    printRegisterValues();
    last_print = millis();
  }
  
  // Handle debug commands from USB serial
  if (Serial.available()) {
    String command = Serial.readStringUntil('\n');
    command.trim();
    
    if (command == "status") {
      printRegisterValues();
    } else if (command == "sensors") {
      Serial.println("--- Raw Sensor Readings ---");
      Serial.print("PM1.0: "); Serial.print(pm1); Serial.println(" µg/m³");
      Serial.print("PM2.5: "); Serial.print(pm25); Serial.println(" µg/m³");
      Serial.print("PM10: "); Serial.print(pm10); Serial.println(" µg/m³");
      
      if (hasBME) {
        Serial.print("Temperature: "); Serial.print(temp, 2); Serial.println(" °C");
        Serial.print("Humidity: "); Serial.print(hum, 2); Serial.println(" %");
        Serial.print("Pressure: "); Serial.print(pres, 2); Serial.println(" hPa");
        Serial.print("Altitude: "); Serial.print(alt, 2); Serial.println(" m");
      } else {
        Serial.println("BME280: Not available");
      }
    } else if (command == "test") {
      Serial.println("Manual sensor reading...");
      readSensors();
      printRegisterValues();
    } else if (command == "i2c") {
      Serial.println("I2C Scanner:");
      byte error, address;
      int devices = 0;
      
      for(address = 1; address < 127; address++ ) {
        Wire.beginTransmission(address);
        error = Wire.endTransmission();
        
        if (error == 0) {
          Serial.print("Device found at 0x");
          if (address < 16) Serial.print("0");
          Serial.print(address, HEX);
          if (address == PM_ADDR) Serial.print(" (MPM13AS PM Sensor)");
          if (address == 0x76 || address == 0x77) Serial.print(" (BME280)");
          Serial.println();
          devices++;
        }
      }
      
      if (devices == 0) {
        Serial.println("No I2C devices found");
      } else {
        Serial.print("Found ");
        Serial.print(devices);
        Serial.println(" device(s)");
      }
    } else if (command.startsWith("slave ")) {
      // Change slave address - format: "slave 2"
      int new_addr = command.substring(6).toInt();
      if (new_addr > 0 && new_addr < 248) {
        Serial.print("Slave address change requested to: ");
        Serial.println(new_addr);
        Serial.println("Note: Restart required for change to take effect");
      }
    } else if (command == "packets") {
      Serial.println("Packet monitoring is always active. All RX/TX packets are logged automatically.");
      Serial.println("Packet format: [length] hex_bytes | decoded_info");
    } else if (command == "help") {
      Serial.println("Available commands:");
      Serial.println("- status: Show register values");
      Serial.println("- sensors: Show raw sensor readings");
      Serial.println("- test: Manual sensor reading");
      Serial.println("- i2c: I2C device scanner");
      Serial.println("- packets: Packet monitoring info");
      Serial.println("- slave N: Request slave address change");
      Serial.println("- help: Show this help");
    }
  }
}
