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

// --- Modbus Configuration ---
#define SLAVE_ADDRESS 1
#define REG_COUNT 100

// --- Timing Constants ---
const unsigned long T3_5 = 4;              // 4ms timeout for 9600 baud
const unsigned long SENSOR_INTERVAL = 2000; // Read sensors every 2 seconds
const unsigned long SENSOR_CHECK_INTERVAL = 5000; // Check sensor presence every 5 seconds

// --- Global Variables ---
uint16_t holding_registers[REG_COUNT];
uint8_t rx_buffer[256];
uint8_t tx_buffer[256];
volatile uint8_t rx_index = 0;
volatile unsigned long last_rx_time = 0;
unsigned long last_sensor_read = 0;
unsigned long last_sensor_check = 0;

// Register mapping for sensor data
const int sensor_map[] = {50, 52, 54, 56, 58, 60, 62}; // PM1, PM2.5, PM10, Temp, Hum, Pres, Alt

// ==== PM Sensor (MPM13AS) Configuration ====
#define PM_ADDR   0x4D
#define PM1_REG   0x26
#define PM25_REG  0x28
#define PM10_REG  0x2A

// ==== Sensor Objects and Status ====
Adafruit_BME280 bme;
bool hasBME = false;
bool hasPM = false;
bool sensor_init_done = false;

// ==== Sensor Data Variables ====
uint16_t pm1_value = 0;
uint16_t pm25_value = 0;
uint16_t pm10_value = 0;
float temp_value = 0.0;
float hum_value = 0.0;
float pres_value = 0.0;
float alt_value = 0.0;

// --- Debug flags ---
bool debug_enabled = true;
bool modbus_debug = true;

// --- Status LED control ---
void toggleStatusLED() {
  static bool led_state = false;
  led_state = !led_state;
  digitalWrite(LED_PIN, led_state ? LOW : HIGH);  // Active low LED
}

void blinkError(int count) {
  for (int i = 0; i < count; i++) {
    digitalWrite(LED_PIN, LOW);
    delay(200);
    digitalWrite(LED_PIN, HIGH);
    delay(200);
  }
}

/**
 * @brief Calculates CRC-16 for Modbus
 */
uint16_t calculateCRC16(const uint8_t *data, uint16_t length) {
  static const uint16_t crcTable[] = {
    0x0000, 0xC0C1, 0xC181, 0x0140, 0xC301, 0x03C0, 0x0280, 0xC241,
    0xC601, 0x06C0, 0x0780, 0xC741, 0x0500, 0xC5C1, 0xC481, 0x0440,
    0xCC01, 0x0CC0, 0x0D80, 0xCD41, 0x0F00, 0xCFC1, 0xCE81, 0x0E40,
    0x0A00, 0xCAC1, 0xCB81, 0x0B40, 0xC901, 0x09C0, 0x0880, 0xC841,
    0xD801, 0x18C0, 0x1980, 0xD941, 0x1B00, 0xDBC1, 0xDA81, 0x1A40,
    0x1E00, 0xDEC1, 0xDF81, 0x1F40, 0xDD01, 0x1DC0, 0x1C80, 0xDC41,
    0x1400, 0xD4C1, 0xD581, 0x1540, 0xD701, 0x17C0, 0x1680, 0xD641,
    0xD201, 0x12C0, 0x1380, 0xD341, 0x1100, 0xD1C1, 0xD081, 0x1040,
    0xF001, 0x30C0, 0x3180, 0xF141, 0x3300, 0xF3C1, 0xF281, 0x3240,
    0x3600, 0xF6C1, 0xF781, 0x3740, 0xF501, 0x35C0, 0x3480, 0xF441,
    0x3C00, 0xFCC1, 0xFD81, 0x3D40, 0xFF01, 0x3FC0, 0x3E80, 0xFE41,
    0xFA01, 0x3AC0, 0x3B80, 0xFB41, 0x3900, 0xF9C1, 0xF881, 0x3840,
    0x2800, 0xE8C1, 0xE981, 0x2940, 0xEB01, 0x2BC0, 0x2A80, 0xEA41,
    0xEE01, 0x2EC0, 0x2F80, 0xEF41, 0x2D00, 0xEDC1, 0xEC81, 0x2C40,
    0xE401, 0x24C0, 0x2580, 0xE541, 0x2700, 0xE7C1, 0xE681, 0x2640,
    0x2200, 0xE2C1, 0xE381, 0x2340, 0xE101, 0x21C0, 0x2080, 0xE041,
    0xA001, 0x60C0, 0x6180, 0xA141, 0x6300, 0xA3C1, 0xA281, 0x6240,
    0x6600, 0xA6C1, 0xA781, 0x6740, 0xA501, 0x65C0, 0x6480, 0xA441,
    0x6C00, 0xACC1, 0xAD81, 0x6D40, 0xAF01, 0x6FC0, 0x6E80, 0xAE41,
    0xAA01, 0x6AC0, 0x6B80, 0xAB41, 0x6900, 0xA9C1, 0xA881, 0x6840,
    0x7800, 0xB8C1, 0xB981, 0x7940, 0xBB01, 0x7BC0, 0x7A80, 0xBA41,
    0xBE01, 0x7EC0, 0x7F80, 0xBF41, 0x7D00, 0xBDC1, 0xBC81, 0x7C40,
    0xB401, 0x74C0, 0x7580, 0xB541, 0x7700, 0xB7C1, 0xB681, 0x7640,
    0x7200, 0xB2C1, 0xB381, 0x7340, 0xB101, 0x71C0, 0x7080, 0xB041,
    0x5000, 0x90C1, 0x9181, 0x5140, 0x9301, 0x53C0, 0x5280, 0x9241,
    0x9601, 0x56C0, 0x5780, 0x9741, 0x5500, 0x95C1, 0x9481, 0x5440,
    0x9C01, 0x5CC0, 0x5D80, 0x9D41, 0x5F00, 0x9FC1, 0x9E81, 0x5E40,
    0x5A00, 0x9AC1, 0x9B81, 0x5B40, 0x9901, 0x59C0, 0x5880, 0x9841,
    0x8801, 0x48C0, 0x4980, 0x8941, 0x4B00, 0x8BC1, 0x8A81, 0x4A40,
    0x4E00, 0x8EC1, 0x8F81, 0x4F40, 0x8D01, 0x4DC0, 0x4C80, 0x8C41,
    0x4400, 0x84C1, 0x8581, 0x4540, 0x8701, 0x47C0, 0x4680, 0x8641,
    0x8201, 0x42C0, 0x4380, 0x8341, 0x4100, 0x81C1, 0x8081, 0x4040
  };

  uint16_t crc = 0xFFFF;
  for (uint16_t i = 0; i < length; i++) {
    crc = (crc >> 8) ^ crcTable[(crc ^ data[i]) & 0xFF];
  }
  return crc;
}

/**
 * @brief Float to Modbus registers conversion
 */
void floatToRegisters(float value, uint16_t* high_reg, uint16_t* low_reg) {
    union {
        float f;
        uint32_t i;
        uint8_t bytes[4];
    } converter;
    
    converter.f = value;
    
    // Big-endian format for Modbus
    *high_reg = (converter.bytes[3] << 8) | converter.bytes[2];
    *low_reg = (converter.bytes[1] << 8) | converter.bytes[0];
}

/**
 * @brief Modbus registers to float conversion
 */
float registersToFloat(uint16_t high_reg, uint16_t low_reg) {
    union {
        float f;
        uint8_t bytes[4];
    } converter;
    
    converter.bytes[3] = (high_reg >> 8) & 0xFF;
    converter.bytes[2] = high_reg & 0xFF;
    converter.bytes[1] = (low_reg >> 8) & 0xFF;
    converter.bytes[0] = low_reg & 0xFF;
    
    return converter.f;
}

/**
 * @brief Check if BME280 sensor is present and working
 */
bool checkBMESensor() {
  // Try both common I2C addresses
  bool sensor_found = false;
  
  if (bme.begin(0x76)) {
    sensor_found = true;
    if (debug_enabled) Serial.println("BME280 found at 0x76");
  } else if (bme.begin(0x77)) {
    sensor_found = true;
    if (debug_enabled) Serial.println("BME280 found at 0x77");
  }
  
  if (!sensor_found) {
    if (debug_enabled) Serial.println("BME280 not found at 0x76 or 0x77");
    return false;
  }
  
  // Test read with more lenient validation
  delay(50); // Give sensor time to initialize
  float test_temp = bme.readTemperature();
  
  if (isnan(test_temp)) {
    if (debug_enabled) Serial.println("BME280 test read returned NaN");
    return false;
  }
  
  // Very basic sanity check - just make sure it's not completely unreasonable
  if (test_temp < -100 || test_temp > 150) {
    if (debug_enabled) {
      Serial.print("BME280 test temperature out of range: ");
      Serial.println(test_temp);
    }
    return false;
  }
  
  if (debug_enabled) {
    Serial.print("BME280 test read successful: ");
    Serial.print(test_temp);
    Serial.println("°C");
  }
  
  return true;
}

/**
 * @brief Check if PM sensor is present
 */
bool checkPMSensor() {
  // Clear any previous I2C errors
  Wire.end();
  delay(10);
  Wire.begin();
  delay(10);
  
  Wire.beginTransmission(PM_ADDR);
  uint8_t error = Wire.endTransmission();
  
  if (error == 0) {
    if (debug_enabled) Serial.println("MPM13AS PM sensor found");
    
    // Try a test read to make sure it's really working
    delay(20);
    Wire.beginTransmission(PM_ADDR);
    Wire.write(PM1_REG); // Try to read PM1 register
    error = Wire.endTransmission(false);
    
    if (error == 0) {
      // Try to get some data
      delay(10);
      uint8_t bytes_received = Wire.requestFrom(PM_ADDR, (uint8_t)2);
      if (bytes_received == 2) {
        Wire.read(); // Discard test data
        Wire.read();
        if (debug_enabled) Serial.println("MPM13AS PM sensor communication test successful");
        return true;
      } else {
        if (debug_enabled) {
          Serial.print("MPM13AS test read failed, got ");
          Serial.print(bytes_received);
          Serial.println(" bytes");
        }
      }
    } else {
      if (debug_enabled) {
        Serial.print("MPM13AS test transmission failed, error: ");
        Serial.println(error);
      }
    }
  } else {
    if (debug_enabled) {
      Serial.print("MPM13AS PM sensor not found, I2C error: ");
      Serial.println(error);
    }
  }
  
  return false;
}

/**
 * @brief Read PM sensor value safely
 */
uint16_t readPMValue(uint8_t reg_addr) {
  if (!hasPM) return 0;
  
  // Add delay before reading
  delay(10);
  
  Wire.beginTransmission(PM_ADDR);
  Wire.write(reg_addr);
  
  uint8_t result = Wire.endTransmission(false); // Keep connection alive
  if (result != 0) {
    if (debug_enabled) {
      Serial.print("PM sensor I2C transmission failed, error: ");
      Serial.println(result);
    }
    // Don't immediately mark as failed, try a few times
    static uint8_t pm_fail_count = 0;
    pm_fail_count++;
    if (pm_fail_count > 3) {
      hasPM = false;
      pm_fail_count = 0;
    }
    return 0;
  }
  
  delay(5); // Small delay before request
  
  uint8_t bytes_received = Wire.requestFrom(PM_ADDR, (uint8_t)2);
  if (bytes_received != 2) {
    if (debug_enabled) {
      Serial.print("PM sensor I2C request failed, got ");
      Serial.print(bytes_received);
      Serial.println(" bytes");
    }
    // Don't immediately mark as failed
    static uint8_t pm_req_fail_count = 0;
    pm_req_fail_count++;
    if (pm_req_fail_count > 3) {
      hasPM = false;
      pm_req_fail_count = 0;
    }
    return 0;
  }
  
  // Reset fail counters on successful read
  static uint8_t pm_fail_count = 0;
  static uint8_t pm_req_fail_count = 0;
  pm_fail_count = 0;
  pm_req_fail_count = 0;
  
  uint16_t value = (Wire.read() << 8) | Wire.read();
  return value;
}

/**
 * @brief Read BME280 sensor values safely
 */
void readBMEValues() {
  if (!hasBME) {
    temp_value = hum_value = pres_value = alt_value = 0.0;
    return;
  }
  
  // Add delay before reading
  delay(10);
  
  temp_value = bme.readTemperature();
  hum_value = bme.readHumidity();
  pres_value = bme.readPressure() / 100.0;  // Convert Pa to hPa
  alt_value = bme.readAltitude(1013.25);    // Standard sea level pressure
  
  // More lenient validation - don't immediately fail
  static uint8_t bme_fail_count = 0;
  bool readings_valid = true;
  
  if (isnan(temp_value) || temp_value < -50 || temp_value > 100) {
    temp_value = 0.0;
    readings_valid = false;
    if (debug_enabled) Serial.println("BME280 temperature reading invalid");
  }
  if (isnan(hum_value) || hum_value < 0 || hum_value > 105) {
    hum_value = 0.0;
    readings_valid = false;
    if (debug_enabled) Serial.println("BME280 humidity reading invalid");
  }
  if (isnan(pres_value) || pres_value < 200 || pres_value > 1300) {
    pres_value = 0.0;
    readings_valid = false;
    if (debug_enabled) Serial.println("BME280 pressure reading invalid");
  }
  if (isnan(alt_value) || alt_value < -1000 || alt_value > 10000) {
    alt_value = 0.0;
    // Don't fail on altitude - it's calculated
  }
  
  if (!readings_valid) {
    bme_fail_count++;
    if (bme_fail_count > 3) {
      hasBME = false;
      bme_fail_count = 0;
      if (debug_enabled) Serial.println("BME280 marked as failed after multiple invalid readings");
    }
  } else {
    bme_fail_count = 0; // Reset on successful read
  }
}

/**
 * @brief Read all sensors and update registers
 */
void readAllSensors() {
  // Check sensor presence periodically, but less aggressively
  if (millis() - last_sensor_check >= SENSOR_CHECK_INTERVAL) {
    if (debug_enabled) Serial.println("Periodic sensor check...");
    
    if (!hasPM) {
      hasPM = checkPMSensor();
    }
    if (!hasBME) {
      hasBME = checkBMESensor();
    }
    last_sensor_check = millis();
    sensor_init_done = true;
    
    if (debug_enabled) {
      Serial.print("Sensor status after check - PM: ");
      Serial.print(hasPM ? "OK" : "FAIL");
      Serial.print(", BME: ");
      Serial.println(hasBME ? "OK" : "FAIL");
    }
  }
  
  // Read PM sensor with error recovery
  if (hasPM) {
    pm1_value = readPMValue(PM1_REG);
    delay(5);
    pm25_value = readPMValue(PM25_REG);
    delay(5);
    pm10_value = readPMValue(PM10_REG);
    
    if (debug_enabled && (pm1_value > 0 || pm25_value > 0 || pm10_value > 0)) {
      Serial.print("PM readings: ");
      Serial.print(pm1_value);
      Serial.print(", ");
      Serial.print(pm25_value);
      Serial.print(", ");
      Serial.println(pm10_value);
    }
  } else {
    pm1_value = pm25_value = pm10_value = 0;
  }
  
  // Read BME280 sensor with error recovery
  readBMEValues();
  
  if (debug_enabled && hasBME) {
    Serial.print("BME readings: T=");
    Serial.print(temp_value, 1);
    Serial.print("°C, H=");
    Serial.print(hum_value, 1);
    Serial.print("%, P=");
    Serial.print(pres_value, 1);
    Serial.println("hPa");
  }
  
  // Update Modbus registers
  updateModbusRegisters();
}

/**
 * @brief Update Modbus registers with sensor data
 */
void updateModbusRegisters() {
  // PM sensor data (16-bit integers)
  holding_registers[sensor_map[0]] = pm1_value;   // PM1.0
  holding_registers[sensor_map[1]] = pm25_value;  // PM2.5
  holding_registers[sensor_map[2]] = pm10_value;  // PM10
  
  // Environmental data (32-bit floats, 2 registers each)
  uint16_t high_reg, low_reg;
  
  floatToRegisters(temp_value, &high_reg, &low_reg);
  holding_registers[sensor_map[3]] = high_reg;
  holding_registers[sensor_map[3] + 1] = low_reg;
  
  floatToRegisters(hum_value, &high_reg, &low_reg);
  holding_registers[sensor_map[4]] = high_reg;
  holding_registers[sensor_map[4] + 1] = low_reg;
  
  floatToRegisters(pres_value, &high_reg, &low_reg);
  holding_registers[sensor_map[5]] = high_reg;
  holding_registers[sensor_map[5] + 1] = low_reg;
  
  floatToRegisters(alt_value, &high_reg, &low_reg);
  holding_registers[sensor_map[6]] = high_reg;
  holding_registers[sensor_map[6] + 1] = low_reg;
}

/**
 * @brief Check CRC of received message
 */
bool checkCRC(uint8_t *buffer, uint8_t length) {
  if (length < 4) return false;
  
  uint16_t received_crc = buffer[length - 2] | (buffer[length - 1] << 8);
  uint16_t calculated_crc = calculateCRC16(buffer, length - 2);
  
  return received_crc == calculated_crc;
}

/**
 * @brief Send Modbus response
 */
void sendModbusResponse(uint8_t length) {
  // Calculate and append CRC
  uint16_t crc = calculateCRC16(tx_buffer, length);
  tx_buffer[length] = crc & 0xFF;
  tx_buffer[length + 1] = (crc >> 8) & 0xFF;
  
  if (modbus_debug) {
    Serial.print("TX [");
    Serial.print(length + 2);
    Serial.print("]: ");
    for (int i = 0; i < length + 2; i++) {
      if (tx_buffer[i] < 0x10) Serial.print("0");
      Serial.print(tx_buffer[i], HEX);
      Serial.print(" ");
    }
    Serial.println();
  }
  
  // Switch to transmit mode
  RS485_TX_MODE();
  delayMicroseconds(200);  // Ensure mode switch
  
  // Send data
  Serial1.write(tx_buffer, length + 2);
  Serial1.flush();  // Wait for complete transmission
  
  // Switch back to receive mode
  delayMicroseconds(300);  // Allow time for transmission
  RS485_RX_MODE();
  
  toggleStatusLED();
}

/**
 * @brief Send Modbus exception response
 */
void sendException(uint8_t function_code, uint8_t exception_code) {
  tx_buffer[0] = SLAVE_ADDRESS;
  tx_buffer[1] = function_code | 0x80;  // Set MSB for exception
  tx_buffer[2] = exception_code;
  
  if (modbus_debug) {
    Serial.print("Exception: Func=0x");
    Serial.print(function_code, HEX);
    Serial.print(", Code=0x");
    Serial.println(exception_code, HEX);
  }
  
  sendModbusResponse(3);
}

/**
 * @brief Handle Read Holding Registers (0x03)
 */
void handleReadHoldingRegisters() {
  if (rx_index < 8) {
    sendException(0x03, 0x03);  // Illegal data value
    return;
  }
  
  uint16_t start_addr = (rx_buffer[2] << 8) | rx_buffer[3];
  uint16_t reg_count = (rx_buffer[4] << 8) | rx_buffer[5];
  
  // Convert addressing (handle 40001+ addressing)
  if (start_addr >= 40001) {
    start_addr -= 40001;
  } else if (start_addr >= 1) {
    start_addr -= 1;
  }
  
  // Validate request
  if (start_addr >= REG_COUNT || reg_count == 0 || reg_count > 125 || 
      (start_addr + reg_count) > REG_COUNT) {
    sendException(0x03, 0x02);  // Illegal data address
    return;
  }
  
  // Build response
  tx_buffer[0] = SLAVE_ADDRESS;
  tx_buffer[1] = 0x03;
  tx_buffer[2] = reg_count * 2;  // Byte count
  
  for (uint16_t i = 0; i < reg_count; i++) {
    uint16_t reg_value = holding_registers[start_addr + i];
    tx_buffer[3 + i * 2] = (reg_value >> 8) & 0xFF;     // High byte
    tx_buffer[4 + i * 2] = reg_value & 0xFF;            // Low byte
  }
  
  sendModbusResponse(3 + reg_count * 2);
  
  if (modbus_debug) {
    Serial.print("Read Regs: Start=");
    Serial.print(start_addr);
    Serial.print(", Count=");
    Serial.println(reg_count);
  }
}

/**
 * @brief Handle Write Single Register (0x06)
 */
void handleWriteSingleRegister() {
  if (rx_index < 8) {
    sendException(0x06, 0x03);  // Illegal data value
    return;
  }
  
  uint16_t reg_addr = (rx_buffer[2] << 8) | rx_buffer[3];
  uint16_t value = (rx_buffer[4] << 8) | rx_buffer[5];
  
  // Convert addressing
  if (reg_addr >= 40001) {
    reg_addr -= 40001;
  } else if (reg_addr >= 1) {
    reg_addr -= 1;
  }
  
  if (reg_addr >= REG_COUNT) {
    sendException(0x06, 0x02);  // Illegal data address
    return;
  }
  
  // Check if trying to write to sensor registers (read-only)
  for (int i = 0; i < 7; i++) {
    if (reg_addr == sensor_map[i] || (i >= 3 && reg_addr == sensor_map[i] + 1)) {
      sendException(0x06, 0x02);  // Illegal data address (read-only)
      return;
    }
  }
  
  // Write the value
  holding_registers[reg_addr] = value;
  
  // Echo back the request
  memcpy(tx_buffer, rx_buffer, 6);
  sendModbusResponse(6);
  
  if (modbus_debug) {
    Serial.print("Write Reg: Addr=");
    Serial.print(reg_addr);
    Serial.print(", Value=");
    Serial.println(value);
  }
}

/**
 * @brief Handle Report Slave ID (0x11)
 */
void handleReportSlaveID() {
  const char* device_id = "STM32 Environmental Sensor v2.0";
  uint8_t id_length = strlen(device_id);
  
  tx_buffer[0] = SLAVE_ADDRESS;
  tx_buffer[1] = 0x11;
  tx_buffer[2] = id_length + 2;  // Byte count
  tx_buffer[3] = SLAVE_ADDRESS;  // Slave ID
  tx_buffer[4] = 0xFF;          // Run indicator (0xFF = running)
  
  memcpy(&tx_buffer[5], device_id, id_length);
  
  sendModbusResponse(5 + id_length);
  
  if (modbus_debug) {
    Serial.println("Report Slave ID");
  }
}

/**
 * @brief Process received Modbus frame
 */
void processModbusFrame() {
  if (rx_index < 4) {
    if (debug_enabled) Serial.println("Frame too short");
    return;
  }
  
  if (modbus_debug) {
    Serial.print("RX [");
    Serial.print(rx_index);
    Serial.print("]: ");
    for (int i = 0; i < rx_index; i++) {
      if (rx_buffer[i] < 0x10) Serial.print("0");
      Serial.print(rx_buffer[i], HEX);
      Serial.print(" ");
    }
    Serial.println();
  }
  
  // Check slave address
  if (rx_buffer[0] != SLAVE_ADDRESS) {
    if (debug_enabled) Serial.println("Wrong slave address");
    return;
  }
  
  // Check CRC
  if (!checkCRC(rx_buffer, rx_index)) {
    if (debug_enabled) Serial.println("CRC error");
    blinkError(2);
    return;
  }
  
  uint8_t function_code = rx_buffer[1];
  
  switch (function_code) {
    case 0x03:  // Read Holding Registers
      handleReadHoldingRegisters();
      break;
    case 0x06:  // Write Single Register
      handleWriteSingleRegister();
      break;
    case 0x11:  // Report Slave ID
      handleReportSlaveID();
      break;
    default:
      if (debug_enabled) {
        Serial.print("Unsupported function: 0x");
        Serial.println(function_code, HEX);
      }
      sendException(function_code, 0x01);  // Illegal function
      break;
  }
}

/**
 * @brief Print sensor status and register values
 */
void printSensorStatus() {
  Serial.println("\n=== SENSOR STATUS ===");
  Serial.print("PM Sensor: ");
  Serial.println(hasPM ? "CONNECTED" : "DISCONNECTED");
  Serial.print("BME280: ");
  Serial.println(hasBME ? "CONNECTED" : "DISCONNECTED");
  
  Serial.println("\n=== SENSOR VALUES ===");
  Serial.print("PM1.0: ");
  Serial.print(pm1_value);
  Serial.println(" µg/m³");
  Serial.print("PM2.5: ");
  Serial.print(pm25_value);
  Serial.println(" µg/m³");
  Serial.print("PM10: ");
  Serial.print(pm10_value);
  Serial.println(" µg/m³");
  Serial.print("Temperature: ");
  Serial.print(temp_value, 2);
  Serial.println(" °C");
  Serial.print("Humidity: ");
  Serial.print(hum_value, 2);
  Serial.println(" %");
  Serial.print("Pressure: ");
  Serial.print(pres_value, 2);
  Serial.println(" hPa");
  Serial.print("Altitude: ");
  Serial.print(alt_value, 2);
  Serial.println(" m");
  
  Serial.println("\n=== REGISTER MAP ===");
  Serial.println("PM1.0:       Reg 50  (40051)");
  Serial.println("PM2.5:       Reg 52  (40053)");
  Serial.println("PM10:        Reg 54  (40055)");
  Serial.println("Temperature: Reg 56-57 (40057-40058) [Float]");
  Serial.println("Humidity:    Reg 58-59 (40059-40060) [Float]");
  Serial.println("Pressure:    Reg 60-61 (40061-40062) [Float]");
  Serial.println("Altitude:    Reg 62-63 (40063-40064) [Float]");
  Serial.println("========================\n");
}

/**
 * @brief I2C scanner
 */
void scanI2C() {
  Serial.println("I2C Scanner:");
  int devices = 0;
  
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    uint8_t error = Wire.endTransmission();
    
    if (error == 0) {
      Serial.print("Device at 0x");
      if (addr < 16) Serial.print("0");
      Serial.print(addr, HEX);
      
      if (addr == PM_ADDR) Serial.print(" (MPM13AS PM Sensor)");
      else if (addr == 0x76 || addr == 0x77) Serial.print(" (BME280)");
      
      Serial.println();
      devices++;
    }
  }
  
  Serial.print("Found ");
  Serial.print(devices);
  Serial.println(" devices");
}

void setup() {
  // Initialize pins
  pinMode(RS485_DE_RE_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  RS485_RX_MODE();
  digitalWrite(LED_PIN, HIGH);  // LED off initially
  
  // Initialize serial communication
  Serial.begin(115200);
  Serial1.begin(9600, SERIAL_8N1);
  
  delay(2000);  // Allow time for serial initialization
  
  Serial.println("=== STM32 Environmental Sensor Modbus Slave v2.0 ===");
  Serial.println("Initializing...");
  
  // Initialize I2C
  Wire.setSDA(SDA_PIN);
  Wire.setSCL(SCL_PIN);
  Wire.begin();
  Wire.setClock(100000);  // 100kHz for stability
  
  // Initialize registers to zero
  memset(holding_registers, 0, sizeof(holding_registers));
  memset(rx_buffer, 0, sizeof(rx_buffer));
  memset(tx_buffer, 0, sizeof(tx_buffer));
  
  Serial.println("Hardware Configuration:");
  Serial.println("- RS485 DE/RE: PA8");
  Serial.println("- RS485 TX: PA9");
  Serial.println("- RS485 RX: PA10");
  Serial.println("- I2C SDA: PB7");
  Serial.println("- I2C SCL: PB6");
  Serial.println("- Status LED: PC13");
  
  Serial.print("Slave Address: ");
  Serial.println(SLAVE_ADDRESS);
  
  // Scan for I2C devices
  delay(500);
  scanI2C();
  
  // Initialize sensors
  Serial.println("\nInitializing sensors...");
  hasBME = checkBMESensor();
  hasPM = checkPMSensor();
  
  if (hasBME) {
    // Configure BME280 for optimal performance
    bme.setSampling(Adafruit_BME280::MODE_NORMAL,
                    Adafruit_BME280::SAMPLING_X2,
                    Adafruit_BME280::SAMPLING_X16,
                    Adafruit_BME280::SAMPLING_X1,
                    Adafruit_BME280::FILTER_X16,
                    Adafruit_BME280::STANDBY_MS_500);
    Serial.println("BME280 configured successfully");
  }
  
  // Read initial sensor data
  readAllSensors();
  printSensorStatus();
  
  Serial.println("System ready!");
  Serial.println("Commands: status, sensors, scan, debug, help");
  
  // Startup sequence - blink LED
  for (int i = 0; i < 3; i++) {
    digitalWrite(LED_PIN, LOW);
    delay(300);
    digitalWrite(LED_PIN, HIGH);
    delay(300);
  }
}

void loop() {
  unsigned long current_time = millis();
  
  // Read sensors periodically
  if (current_time - last_sensor_read >= SENSOR_INTERVAL) {
    readAllSensors();
    last_sensor_read = current_time;
  }
  
  // Handle incoming RS485 data
  while (Serial1.available() > 0) {
    if (rx_index < sizeof(rx_buffer) - 1) {
      rx_buffer[rx_index++] = Serial1.read();
      last_rx_time = current_time;
    } else {
      // Buffer overflow protection
      Serial.println("RX Buffer overflow!");
      rx_index = 0;
      while (Serial1.available()) Serial1.read(); // Clear buffer
      blinkError(3);
      break;
    }
  }
  
  // Process complete frame after timeout
  if (rx_index > 0 && (current_time - last_rx_time >= T3_5)) {
    processModbusFrame();
    rx_index = 0;
    memset(rx_buffer, 0, sizeof(rx_buffer));
  }
  
  // Periodic status update
  static unsigned long last_status = 0;
  if (current_time - last_status >= 60000) { // Every minute
    if (debug_enabled) {
      Serial.print("Status: PM=");
      Serial.print(hasPM ? "OK" : "FAIL");
      Serial.print(", BME=");
      Serial.print(hasBME ? "OK" : "FAIL");
      Serial.print(", Uptime=");
      Serial.print(current_time / 1000);
      Serial.println("s");
    }
    last_status = current_time;
  }
  
  // Handle debug commands
  if (Serial.available()) {
    String command = Serial.readStringUntil('\n');
    command.trim();
    command.toLowerCase();
    
    if (command == "status") {
      printSensorStatus();
    } 
    else if (command == "sensors") {
      Serial.println("\n=== RAW SENSOR DATA ===");
      Serial.print("PM Sensor Status: ");
      Serial.println(hasPM ? "ONLINE" : "OFFLINE");
      if (hasPM) {
        Serial.print("  PM1.0: ");
        Serial.println(pm1_value);
        Serial.print("  PM2.5: ");
        Serial.println(pm25_value);
        Serial.print("  PM10:  ");
        Serial.println(pm10_value);
      }
      
      Serial.print("BME280 Status: ");
      Serial.println(hasBME ? "ONLINE" : "OFFLINE");
      if (hasBME) {
        Serial.print("  Temp: ");
        Serial.println(temp_value, 2);
        Serial.print("  Hum:  ");
        Serial.println(hum_value, 2);
        Serial.print("  Pres: ");
        Serial.println(pres_value, 2);
        Serial.print("  Alt:  ");
        Serial.println(alt_value, 2);
      }
    }
    else if (command == "scan") {
      scanI2C();
    }
    else if (command == "reset") {
      Serial.println("Resetting sensor detection...");
      sensor_init_done = false;
      hasPM = false;
      hasBME = false;
      readAllSensors();
      printSensorStatus();
    }
    else if (command == "debug") {
      debug_enabled = !debug_enabled;
      modbus_debug = debug_enabled;
      Serial.print("Debug mode: ");
      Serial.println(debug_enabled ? "ON" : "OFF");
    }
    else if (command == "test") {
      Serial.println("Manual test reading...");
      
      // Test PM sensor
      Serial.print("Testing PM sensor... ");
      hasPM = checkPMSensor();
      if (hasPM) {
        uint16_t test_pm1 = readPMValue(PM1_REG);
        uint16_t test_pm25 = readPMValue(PM25_REG);
        uint16_t test_pm10 = readPMValue(PM10_REG);
        Serial.print("OK - PM1:");
        Serial.print(test_pm1);
        Serial.print(", PM2.5:");
        Serial.print(test_pm25);
        Serial.print(", PM10:");
        Serial.println(test_pm10);
      } else {
        Serial.println("FAILED");
      }
      
      // Test BME280
      Serial.print("Testing BME280... ");
      hasBME = checkBMESensor();
      if (hasBME) {
        float test_temp = bme.readTemperature();
        float test_hum = bme.readHumidity();
        Serial.print("OK - Temp:");
        Serial.print(test_temp, 1);
        Serial.print("°C, Hum:");
        Serial.print(test_hum, 1);
        Serial.println("%");
      } else {
        Serial.println("FAILED");
      }
      
      readAllSensors();
    }
    else if (command == "regs") {
      Serial.println("\n=== REGISTER DUMP ===");
      for (int i = 0; i < REG_COUNT; i += 8) {
        Serial.print("Regs ");
        Serial.print(i);
        Serial.print("-");
        Serial.print(i + 7);
        Serial.print(": ");
        
        for (int j = 0; j < 8 && (i + j) < REG_COUNT; j++) {
          Serial.print(holding_registers[i + j]);
          Serial.print(" ");
        }
        Serial.println();
      }
    }
    else if (command.startsWith("write ")) {
      // Command format: write <reg> <value>
      int space1 = command.indexOf(' ');
      int space2 = command.indexOf(' ', space1 + 1);
      
      if (space1 > 0 && space2 > 0) {
        int reg = command.substring(space1 + 1, space2).toInt();
        int value = command.substring(space2 + 1).toInt();
        
        if (reg >= 0 && reg < REG_COUNT && value >= 0 && value <= 65535) {
          holding_registers[reg] = value;
          Serial.print("Written ");
          Serial.print(value);
          Serial.print(" to register ");
          Serial.println(reg);
        } else {
          Serial.println("Invalid register or value");
        }
      } else {
        Serial.println("Usage: write <register> <value>");
      }
    }
    else if (command == "help") {
      Serial.println("\n=== AVAILABLE COMMANDS ===");
      Serial.println("status  - Show sensor status and register map");
      Serial.println("sensors - Show raw sensor readings");
      Serial.println("scan    - Scan I2C bus for devices");
      Serial.println("reset   - Reset sensor detection");
      Serial.println("test    - Manual sensor test");
      Serial.println("debug   - Toggle debug output");
      Serial.println("regs    - Dump all register values");
      Serial.println("write <reg> <val> - Write value to register");
      Serial.println("help    - Show this help");
      Serial.println("========================");
    }
    else if (command.length() > 0) {
      Serial.print("Unknown command: ");
      Serial.print(command);
      Serial.println(" (type 'help' for commands)");
    }
  }
  
  // Watchdog - reset if system seems stuck
  static unsigned long last_watchdog = 0;
  if (current_time - last_watchdog > 10000) { // 10 seconds
    last_watchdog = current_time;
    // System is running fine if we get here
  }
}
