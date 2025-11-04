#ifndef SENSORS_H
#define SENSORS_H

#include <Arduino.h>
#include <Wire.h>
#include <memory>
#include <string>
#include <map>
#include <Adafruit_Sensor.h>
#include "Adafruit_BMP3XX.h"
#include "ClosedCube_HDC1080.h"
#include <MPU9250_WE.h>
#include "PMIC_BQ25896.h"
#include "bq27220.h"
#include "DHT12.h"
#include <SHT85.h>
#include "Adafruit_BMP280.h"
#include <Adafruit_BMP085.h>
#include "Arduino_BMI270_BMM150.h"
#include "I2C_MPU6886.h"
#include <DFRobot_ENS160.h>

#include <algorithm>
#include <cmath>
#include "LogHelper.h"
#include "../../include/IP5306.h"

// Base class for all sensors
class SensorBase {
public:
    SensorBase(uint8_t address) : _address(address), available(false) {}
    virtual ~SensorBase() {}
    
    virtual bool init() = 0;
    virtual std::map<std::string, float> readValues() = 0;
    virtual uint8_t getAddress() const { return _address; }
    virtual bool isAvailable() const { return available; }

protected:
    uint8_t _address;
    bool available;
};
#define SEALEVELPRESSURE_HPA (1013.25)
#define MPU9250_ADDR 0x69
#define BQ27220_ADDR 0x55
#define VEML6040_ADDR 0x10
#define REG_CONTROL 0x00
#define REG_RED     0x08
#define REG_GREEN   0x09
#define REG_BLUE    0x0A
#define REG_WHITE   0x0B

/**
 * @brief Sensor class for VEML6040 RGBW ambient light sensor
 * adress 0x10
 */
class SensorVEML6040 : public SensorBase {
private:
    LogHelper& logHelper = LogHelper::getInstance(Serial, LogHelper::DEBUG_VERBOSE);
    // Removed duplicate available variable - using base class version
    
    // Function to configure the VEML6040 sensor
bool configureVEML6040() {
    // Configuration register settings:
    // Bit 1-0: Integration time (00 = 40ms, 01 = 80ms, 10 = 160ms, 11 = 320ms)
    // Bit 2: Trigger (0 = Auto mode, 1 = Force mode)
    // Bit 3: Shutdown (0 = Power on, 1 = Shutdown)
    // Other bits: Reserved
    uint16_t config = 0x00; // 40ms integration time, auto mode, power on
    
    uint8_t res = writeRegister16(REG_CONTROL, config);
    if(res != 0){
        logHelper.error("Error setting VEML6040 configuration, I2C error: %d", res);
        return false;
    }
    
    // Verify configuration was written
    delay(10); // Small delay after setting configuration
    uint16_t readback = readRegister16(REG_CONTROL);
    if(readback == 0xFFFF) {
        logHelper.error("Error reading back VEML6040 configuration");
        return false;
    }
    
    logHelper.verbose("VEML6040 config set to: 0x%04X, readback: 0x%04X", config, readback);
    return true;
}

// Function to read 16-bit data from a register
uint16_t readRegister16(uint8_t reg) {
    uint16_t data = 0;
    Wire.beginTransmission(VEML6040_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) {
        Serial.println("I2C Read Error!");
        return 0xFFFF;
    }

    Wire.requestFrom(VEML6040_ADDR, 2);
    if (Wire.available() >= 2) {
        uint8_t lowByte = Wire.read();   // Read low byte first
        uint8_t highByte = Wire.read();  // Read high byte second
        data = (highByte << 8) | lowByte; // Combine bytes (little-endian)
    }

    return data;
}

// Function to write 16-bit data to a register
uint8_t writeRegister16(uint8_t reg, uint16_t value) {
    Wire.beginTransmission(VEML6040_ADDR);
    Wire.write(reg);
    Wire.write(value & 0xFF);      // Low byte
    Wire.write((value >> 8) & 0xFF); // High byte
    return Wire.endTransmission();
}
public:
    SensorVEML6040(uint8_t address = VEML6040_ADDR) : SensorBase(address) { 
        Wire.begin();
        if(configureVEML6040()){//set control mode for normal operation
            available=true;
                logHelper.info("VEML6040 found and initialized");
                
        }
        else{
            available=false;
        }
    }

    bool init() override {
        Wire.begin();
        if(configureVEML6040()){
            available=true;
            logHelper.info("VEML6040 found and initialized");
            return true;
        }
        else{
            available=false;
            return false;
        }
    }
    std::map<std::string, float> readValues() override { 
        if(!available){
            return {};
        }
        std::map<std::string, float> values;
        uint16_t red   = readRegister16(REG_RED);
        uint16_t green = readRegister16(REG_GREEN);
        uint16_t blue  = readRegister16(REG_BLUE);
        uint16_t white = readRegister16(REG_WHITE);
        
        // Calculate ambient light in lux using green channel and integration time sensitivity
        // Default to 40ms integration time and corresponding sensitivity if not configurable
        // You may want to read the actual integration time from the sensor if possible
        constexpr float VEML6040_GSENS_40MS = 0.25168f; // as per config 0x00
        float ambientLightInLux = green * VEML6040_GSENS_40MS;
        values["brightness"] = ambientLightInLux;
        
        // For Home Assistant RGBW values, we need 8-bit values (0-255)
        // Convert 16-bit VEML6040 values to 8-bit values using different approaches
        
        // Method 1: Simple bit-shift (take upper 8 bits)
        // This gives good dynamic range but may be too sensitive for low light
        uint8_t r_bitshift = red >> 8;
        uint8_t g_bitshift = green >> 8;
        uint8_t b_bitshift = blue >> 8;
        uint8_t w_bitshift = white >> 8;
        
        // Method 2: Square root scaling (more sensitive to low values)
        // Good for preserving color differences in low light conditions
        uint8_t r_sqrt = (uint8_t)(255.0f * sqrt(red / 65535.0f));
        uint8_t g_sqrt = (uint8_t)(255.0f * sqrt(green / 65535.0f));
        uint8_t b_sqrt = (uint8_t)(255.0f * sqrt(blue / 65535.0f));
        uint8_t w_sqrt = (uint8_t)(255.0f * sqrt(white / 65535.0f));
        
        // Method 3: Adaptive scaling based on the maximum value
        // This ensures the brightest color always uses the full 0-255 range
        uint16_t max_raw = std::max({red, green, blue, white});
        uint8_t r_adaptive = 0, g_adaptive = 0, b_adaptive = 0, w_adaptive = 0;
        if (max_raw > 0) {
            r_adaptive = (uint8_t)((red * 255UL) / max_raw);
            g_adaptive = (uint8_t)((green * 255UL) / max_raw);
            b_adaptive = (uint8_t)((blue * 255UL) / max_raw);
            w_adaptive = (uint8_t)((white * 255UL) / max_raw);
        }
        
        // Method 4: Fixed scaling with gamma correction
        // Good for typical indoor lighting conditions
        constexpr float GAMMA = 2.2f;
        constexpr float MAX_EXPECTED = 40000.0f; // Adjust based on your environment
        uint8_t r_gamma = (uint8_t)(255.0f * pow(std::min(red / MAX_EXPECTED, 1.0f), 1.0f / GAMMA));
        uint8_t g_gamma = (uint8_t)(255.0f * pow(std::min(green / MAX_EXPECTED, 1.0f), 1.0f / GAMMA));
        uint8_t b_gamma = (uint8_t)(255.0f * pow(std::min(blue / MAX_EXPECTED, 1.0f), 1.0f / GAMMA));
        uint8_t w_gamma = (uint8_t)(255.0f * pow(std::min(white / MAX_EXPECTED, 1.0f), 1.0f / GAMMA));
        
        // Choose which method to use for Home Assistant (I recommend adaptive for best color representation)
        values["r"] = r_adaptive;
        values["g"] = g_adaptive;
        values["b"] = b_adaptive;
        values["w"] = w_adaptive;
        
        /*
        // Provide all scaling methods for comparison/debugging
        values["r_bitshift"] = r_bitshift;
        values["g_bitshift"] = g_bitshift;
        values["b_bitshift"] = b_bitshift;
        values["w_bitshift"] = w_bitshift;
        
        values["r_sqrt"] = r_sqrt;
        values["g_sqrt"] = g_sqrt;
        values["b_sqrt"] = b_sqrt;
        values["w_sqrt"] = w_sqrt;
        
        values["r_gamma"] = r_gamma;
        values["g_gamma"] = g_gamma;
        values["b_gamma"] = b_gamma;
        values["w_gamma"] = w_gamma;
        */
        // Store raw values for debugging
        /*
        values["red_raw"] = red;
        values["green_raw"] = green;
        values["blue_raw"] = blue;
        values["white_raw"] = white;
        */
        return values;

    }


};

/**
 * @brief Sensor class for BMP388 barometric pressure sensor
 * adress 0x76 or 0x77
 */
class SensorBmp388 : public SensorBase {
private:
    LogHelper& logHelper = LogHelper::getInstance(Serial, LogHelper::DEBUG_VERBOSE);
    Adafruit_BMP3XX bmp;
   
public:
    SensorBmp388(uint8_t address = 0x77) : SensorBase(address) { 
        if (!bmp.begin_I2C() && bmp.chipID() != 0x50) {
            available = false;
        }
        else {
            available = true;
            logHelper.info("BMP388 found and initialized");
            bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_8X);
            bmp.setPressureOversampling(BMP3_OVERSAMPLING_4X);
            bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
            bmp.setOutputDataRate(BMP3_ODR_50_HZ); 
        }
       
        }

    bool init() override {
        if (!bmp.begin_I2C() && bmp.chipID() != 0x50) {
            available = false;
            return false;
        }
        else {
            available = true;
            logHelper.info("BMP388 found and initialized");
            bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_8X);
            bmp.setPressureOversampling(BMP3_OVERSAMPLING_4X);
            bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
            bmp.setOutputDataRate(BMP3_ODR_50_HZ);
            return true;
        }
    }
    std::map<std::string, float> readValues() override { 
        if(!available){
            return {};
        }
        
        std::map<std::string, float> values;
        bmp.performReading(); 

        values["temperature_aux"] = bmp.temperature;
        values["pressure"] = bmp.pressure / 100.0;
        values["altitude"] = bmp.readAltitude(SEALEVELPRESSURE_HPA);
        return values;
        }
};

/**
 * @brief Sensor class for HDC1080 temperature and humidity sensor
 * adress 0x40
 */
class SensorHDC1080 : public SensorBase {
private:
    LogHelper& logHelper = LogHelper::getInstance(Serial, LogHelper::DEBUG_VERBOSE);
    ClosedCube_HDC1080 hdc1080;
   
public:
    SensorHDC1080(uint8_t address = 0x40) : SensorBase(address) {
        hdc1080.begin(0x40);
        if(hdc1080.readManufacturerId() != 0x5449){
            available=false;
        }
        else{
            available=true;
            logHelper.info("HDC1080 found and initialized");
      
        }
        }

    bool init() override {
        hdc1080.begin(0x40);
        if(hdc1080.readManufacturerId() != 0x5449){
            available=false;
            return false;
        }
        else{
            available=true;
            logHelper.info("HDC1080 found and initialized");
            return true;
        }
    }
    std::map<std::string, float> readValues() override { 
        if(!available){
            return {};
        }
        std::map<std::string, float> values;
       
        values["temperature"] = hdc1080.readTemperature();
        values["humidity"] = hdc1080.readHumidity();

        return values;
        }
};
/**
 * @brief Sensor class for MPU9250 IMU sensor
 * adress 0x68 or 0x69
 */

class SensorMPU9250 : public SensorBase {
private:
    LogHelper& logHelper = LogHelper::getInstance(Serial, LogHelper::DEBUG_VERBOSE);
    MPU9250_WE myMPU9250 = MPU9250_WE(MPU9250_ADDR);
public:
    SensorMPU9250(uint8_t address = MPU9250_ADDR) : SensorBase(address) {
        if(!myMPU9250.init()){
            available=false;
        }
        else{
            available=true;
            logHelper.info("MPU9250 found and initialized");
        myMPU9250.enableGyrDLPF();
        myMPU9250.setGyrDLPF(MPU9250_DLPF_6);
        myMPU9250.setSampleRateDivider(5);
        myMPU9250.setGyrRange(MPU9250_GYRO_RANGE_250);
        myMPU9250.setAccRange(MPU9250_ACC_RANGE_2G);
        myMPU9250.enableAccDLPF(true);
        myMPU9250.setAccDLPF(MPU9250_DLPF_6);
        }
        }
    
    bool init() override { 
        return available; 
    }
    
    std::map<std::string, float> readValues() override { 
        if(!available){
            return {};
        }
        std::map<std::string, float> values;
        xyzFloat gValue = myMPU9250.getGValues();
        xyzFloat gyr = myMPU9250.getGyrValues();
 
        values["ax"] = gValue.x;
        values["ay"] = gValue.y;
        values["az"] = gValue.z;
        values["gx"] = gyr.x;
        values["gy"] = gyr.y;
        values["gz"] = gyr.z;
        return values;
    }
};

/**
 * @brief Sensor class for PMIC BQ25896
 * adress 0x6B
 */
class SensorBQ25896 : public SensorBase {
private:
    LogHelper& logHelper = LogHelper::getInstance(Serial, LogHelper::DEBUG_VERBOSE);
    PMIC_BQ25896 bq25896;
public:

    SensorBQ25896(uint8_t address = 0x6B) : SensorBase(address) {
        bq25896.begin();
        if(!bq25896.isConnected()){
            available=false;
        }
        else{
            available=true;
            bq25896.setCONV_START(true);
            logHelper.info("BQ25896 found and initialized");
        }
    }
    
    bool init() override { 
        return available; 
    }
    
    std::map<std::string, float> readValues() override { 
        if(!available){
            return {};
        }
        std::map<std::string, float> values;
    
        values["IINLIM"]=bq25896.getIINLIM();
        //values["VINDPM_OS"]=bq25896.getVINDPM_OS();
        //values["SYS_MIN"]=bq25896.getSYS_MIN();
        values["ICHG"]=bq25896.getICHG();
        //values["IPRE"]=bq25896.getIPRECHG();
        //values["ITERM"]=bq25896.getITERM();
        values["VREG"]=bq25896.getVREG();
        //values["BAT_COMP"]=bq25896.getBAT_COMP();
        //values["BOOSTV"]=bq25896.getBOOSTV();
        //values["BOOST_LIM"]=bq25896.getBOOST_LIM();
        //values["VINDPM"]=bq25896.getVINDPM();
        values["BATV"]=bq25896.getBATV();
        values["SYSV"]=bq25896.getSYSV();
        //values["TSPCT"]=bq25896.getTSPCT();
        values["VBUSV"]=bq25896.getVBUSV();
        values["ICHGR"]=bq25896.getICHGR();
        
        /*
        values["NTC"]=bq25896.getFAULT_reg().ntc_fault;
        values["BAT"]=bq25896.getFAULT_reg().bat_fault;
        values["CHGR"]=bq25896.getFAULT_reg().chrg_fault;
        values["BOOST"]=bq25896.getFAULT_reg().boost_fault;
        */
        values["CHG_EN"]=bq25896.getSYS_CTRL_reg().chg_config;
        values["BATFET DIS"]=bq25896.getCTRL1_reg().batfet_dis;
        values["BATLOAD_EN"]=bq25896.getSYS_CTRL_reg().bat_loaden;
        values["PG STAT"]=bq25896.get_VBUS_STAT_reg().pg_stat;
        values["VBUS STAT"]=bq25896.get_VBUS_STAT_reg().vbus_stat;
        values["CHRG STAT"]=bq25896.get_VBUS_STAT_reg().chrg_stat;
        values["VSYS STAT"]=bq25896.get_VBUS_STAT_reg().vsys_stat;

        return values;
    }
};

/**
 * @brief Sensor class for BQ27220 battery fuel gauge
 * adress 0x55
 */
class SensorBQ27220 : public SensorBase {
private:
    LogHelper& logHelper = LogHelper::getInstance(Serial, LogHelper::DEBUG_VERBOSE);
    BQ27220 batteryGauge;

public:
    SensorBQ27220(uint8_t address = BQ27220_ADDR) : SensorBase(address) {
        
        if (batteryGauge.begin()){//(readRegister(0x00) == 0x0420) { // Device ID register
            available = true;
            logHelper.info("BQ27220 found and initialized");
        } else {
            available = false;
        }
    }

    bool init() override { 
        return available; 
    }

    std::map<std::string, float> readValues() override {
        if (!available) {
            return {};
        }
        std::map<std::string, float> values;
        values["voltage"] = batteryGauge.getVoltage(); // Voltage register
        values["current"] = batteryGauge.getCurrent(); // Current register
        values["capacity"] = batteryGauge.getRemainingCapacity(); // Remaining capacity register
    
        values["soc"] = batteryGauge.getStateOfCharge(); // State of charge register
        values["temperature"] = batteryGauge.getTemperature(); // Temperature register
        return values;
    }
};

/**
 * @brief Sensor class for BMP180 temperature and pressure sensor
 * address 0x77 (default)
 */
class SensorBmp180 : public SensorBase {
private:
    LogHelper& logHelper = LogHelper::getInstance(Serial, LogHelper::DEBUG_VERBOSE);
    Adafruit_BMP085 bmp180;
public:
    SensorBmp180(uint8_t address = 0x77) : SensorBase(address) {
        if (!bmp180.begin()) {
            available = false;
        } else {
            available = true;
            logHelper.info("BMP180 found and initialized");
        }
    }

    bool init() override { 
        return available; 
    }

    std::map<std::string, float> readValues() override {
        if (!available) {
            return {};
        }
        std::map<std::string, float> values;
        values["temperature_aux"] = bmp180.readTemperature();
        values["pressure"] = bmp180.readPressure() / 100.0f;
        values["altitude"] = bmp180.readAltitude(SEALEVELPRESSURE_HPA);
        return values;
    }
};



/**
 * @brief Sensor class for BMP280 temperature and pressure sensor
 * address 0x76 or 0x77
 */
class SensorBmp280 : public SensorBase {
private:
    LogHelper& logHelper = LogHelper::getInstance(Serial, LogHelper::DEBUG_VERBOSE);
    Adafruit_BMP280 bmp280;
public:
    SensorBmp280(uint8_t address = 0x76) : SensorBase(address) {
        // Try both possible I2C addresses
        bool found = false;
        if (bmp280.begin(0x76)) {
            found = true;
        } else if (bmp280.begin(0x77)) {
            found = true;
        }
        if (!found) {
            available = false;
        } else {
            
            available = true;
            logHelper.info("BMP280 found and initialized");
            bmp280.setSampling(
                Adafruit_BMP280::MODE_NORMAL,
                Adafruit_BMP280::SAMPLING_X4,   // temperature oversampling
                Adafruit_BMP280::SAMPLING_X4,   // pressure oversampling
                Adafruit_BMP280::FILTER_X16,
                Adafruit_BMP280::STANDBY_MS_63
            );
        }
    }

    bool init() override { 
        return available; 
    }
    std::map<std::string, float> readValues() override {
        if (!available) {
            return {};
        }
        std::map<std::string, float> values;
        values["temperature_aux"] = bmp280.readTemperature();
        values["pressure"] = bmp280.readPressure() / 100.0f;
        values["altitude"] = bmp280.readAltitude(SEALEVELPRESSURE_HPA);
        return values;
    }
};

/**
 * @brief Sensor class for DHT12 temperature and humidity sensor
 * address 0x5C
 */
class SensorDHT12 : public SensorBase {
private:
    LogHelper& logHelper = LogHelper::getInstance(Serial, LogHelper::DEBUG_VERBOSE);
    DHT12 dht12;
public:
    SensorDHT12(uint8_t address = 0x5C) : SensorBase(address), dht12(&Wire) {
        if (dht12.begin() && dht12.isConnected()) {
            if (dht12.read() == DHT12_OK) {
                available = true;
                logHelper.info("DHT12 found and initialized");
            } else {
                available = false;
            }
        } else {
            available = false;
        }
    }

    bool init() override { 
        return available; 
    }

    std::map<std::string, float> readValues() override {
        if (!available) {
            return {};
        }
        std::map<std::string, float> values;
        if (dht12.read() == DHT12_OK) {
            values["temperature"] = dht12.getTemperature();
            values["humidity"] = dht12.getHumidity();
        }
        return values;
    }
};

/**
 * @brief Sensor class for SHT30/SHT85 temperature and humidity sensor
 * address 0x44 (default)
 */
class SensorSHT30 : public SensorBase {
private:
    LogHelper& logHelper = LogHelper::getInstance(Serial, LogHelper::DEBUG_VERBOSE);
    SHT85 sht;
public:
    SensorSHT30(uint8_t address = 0x44) : SensorBase(address), sht() {  // Default I2C address for SHT30/SHT85
        sht.begin(address, &Wire); 
        if (sht.isConnected()) {
            available = true;
            logHelper.info("SHT30/SHT85 found and initialized");
        } else {
            available = false;
        }
    }

    bool init() override { 
        return available; 
    }

    std::map<std::string, float> readValues() override {
        if (!available) {
            return {};
        }
        std::map<std::string, float> values;
        if (sht.read()) {
            values["temperature"] = sht.getTemperature();
            values["humidity"] = sht.getHumidity();
        }
        return values;
    }
};

/**
 * @brief Sensor class for IP5306 Power Management IC (M5Stack Core)
 * address 0x75
 * Provides battery status, charging information, and power management
 */
class SensorIP5306 : public SensorBase {
private:
    LogHelper& logHelper = LogHelper::getInstance(Serial, LogHelper::DEBUG_VERBOSE);
    
    // Helper function to read a register from IP5306
    uint8_t readRegister(uint8_t reg) {
        Wire.beginTransmission(IP5306_ADDR);
        Wire.write(reg);
        if (Wire.endTransmission(false) != 0) {
            return 0xFF; // Return error value
        }
        
        Wire.requestFrom(IP5306_ADDR, 1);
        if (Wire.available()) {
            return Wire.read();
        }
        return 0xFF;
    }
    
    // Helper function to write a register to IP5306
    bool writeRegister(uint8_t reg, uint8_t value) {
        Wire.beginTransmission(IP5306_ADDR);
        Wire.write(reg);
        Wire.write(value);
        return Wire.endTransmission() == 0;
    }
    
    // Calculate battery level from register values with improved SoC calculation
    uint8_t calculateBatteryLevel() {
        uint8_t read1 = readRegister(IP5306_REG_READ1);
        uint8_t read0 = readRegister(IP5306_REG_READ0);
        
        if (read1 == 0xFF || read0 == 0xFF) {
            return 0; // Error reading registers
        }
        
        // Enhanced SoC calculation based on multiple indicators
        uint8_t level = 0;
        
        // Method 1: LED-based calculation (standard method)
        if (read1 & IP5306_READ1_LED1) level += 25;  // 25% indicator
        if (read1 & IP5306_READ1_LED2) level += 25;  // 50% indicator  
        if (read1 & IP5306_READ1_LED3) level += 25;  // 75% indicator
        if (read1 & IP5306_READ1_LED4) level += 25;  // 100% indicator
        
        // Method 2: Fine-tuned calculation using additional status bits
        // Check if fully charged first
        if (read1 & IP5306_READ1_FULLY_CHARGED) {
            return 100; // Override with 100% if fully charged
        }
        
        // Check charging status for intermediate levels
        bool isCharging = (read0 & IP5306_READ0_CHARGING) != 0;
        bool usbPower = (read0 & IP5306_READ0_USB_POWER) != 0;
        
        // Fine-tune based on charging state
        if (isCharging && level > 0) {
            // When charging, add small increment to show progress
            if (level < 100) {
                level += 2; // Small boost during charging
                if (level > 100) level = 100;
            }
        } else if (!usbPower && level > 0) {
            // When on battery power, slightly reduce to show discharge
            if (level > 25) {
                level -= 2; // Small reduction when discharging
            }
        }
        
        // Ensure level is within valid range
        if (level > 100) level = 100;
        
        return level;
    }
    
    // Calculate more detailed SoC with voltage estimation
    float calculateDetailedSoC() {
        uint8_t read1 = readRegister(IP5306_REG_READ1);
        uint8_t read0 = readRegister(IP5306_REG_READ0);
        uint8_t read2 = readRegister(IP5306_REG_READ2);
        
        if (read1 == 0xFF || read0 == 0xFF || read2 == 0xFF) {
            return 0.0f; // Error reading registers
        }
        
        // Base calculation from LEDs
        float soc = 0.0f;
        uint8_t ledCount = 0;
        
        if (read1 & IP5306_READ1_LED1) { soc += 25.0f; ledCount++; }
        if (read1 & IP5306_READ1_LED2) { soc += 25.0f; ledCount++; }
        if (read1 & IP5306_READ1_LED3) { soc += 25.0f; ledCount++; }
        if (read1 & IP5306_READ1_LED4) { soc += 25.0f; ledCount++; }
        
        // If fully charged, return 100%
        if (read1 & IP5306_READ1_FULLY_CHARGED) {
            return 100.0f;
        }
        
        // Fine-tune based on intermediate states
        bool isCharging = (read0 & IP5306_READ0_CHARGING) != 0;
        bool usbPower = (read0 & IP5306_READ0_USB_POWER) != 0;
        uint8_t currentLevel = read2 & IP5306_READ2_CURRENT_MASK;
        
        // Add sub-level precision based on charging current and status
        if (ledCount > 0) {
            float subLevel = 0.0f;
            
            if (isCharging) {
                // During charging, estimate progress within current 25% band
                subLevel = (currentLevel / 15.0f) * 12.5f; // Scale current to sub-level
                soc += subLevel;
            } else if (usbPower && !isCharging) {
                // On USB but not charging (maintenance mode)
                subLevel = 10.0f; // Add 10% when in maintenance
                soc += subLevel;
            } else {
                // On battery, subtract based on usage
                subLevel = -(currentLevel / 15.0f) * 5.0f; // Small reduction
                soc += subLevel;
            }
        }
        
        // Ensure SoC is within valid range
        if (soc > 100.0f) soc = 100.0f;
        if (soc < 0.0f) soc = 0.0f;
        
        return soc;
    }
    
    // Calculate battery health percentage based on charging behavior
    float calculateBatteryHealth(uint8_t read0, uint8_t read1, uint8_t read2) {
        float health = 100.0f; // Start with perfect health
        
        // Check for signs of battery degradation
        bool isCharging = (read0 & IP5306_READ0_CHARGING) != 0;
        bool isFullyCharged = (read1 & IP5306_READ1_FULLY_CHARGED) != 0;
        bool usbConnected = (read0 & IP5306_READ0_USB_POWER) != 0;
        bool tempWarning = (read2 & IP5306_READ3_TEMP_WARNING) != 0; // Assuming temp warning affects health
        
        // Temperature issues reduce health
        if (tempWarning) {
            health -= 15.0f; // Temperature problems indicate aging
        }
        
        // Charging behavior analysis
        uint8_t ledCount = 0;
        if (read1 & IP5306_READ1_LED1) ledCount++;
        if (read1 & IP5306_READ1_LED2) ledCount++;
        if (read1 & IP5306_READ1_LED3) ledCount++;
        if (read1 & IP5306_READ1_LED4) ledCount++;
        
        // If connected to USB but not charging and not full, battery may be degraded
        if (usbConnected && !isCharging && !isFullyCharged && ledCount < 4) {
            health -= 10.0f; // Possible charging circuit issues
        }
        
        // Very low battery levels frequently may indicate capacity loss
        if (ledCount <= 1) {
            health -= 5.0f; // Frequent deep discharge affects health
        }
        
        // Ensure health is within valid range
        if (health > 100.0f) health = 100.0f;
        if (health < 0.0f) health = 0.0f;
        
        return health;
    }

public:
    SensorIP5306(uint8_t address = IP5306_ADDR) : SensorBase(address) {
        Wire.begin();
        
        // Try to detect IP5306 by reading a known register
        uint8_t testRead = readRegister(IP5306_REG_SYS_CTL0);
        if (testRead != 0xFF) {
            available = true;
            logHelper.info("IP5306 Power Management IC found and initialized");
            
            // Optional: Configure IP5306 for optimal operation
            // Enable battery level monitoring
            uint8_t sysCtl0 = readRegister(IP5306_REG_SYS_CTL0);
            if (sysCtl0 != 0xFF) {
                // Set battery level display enable bit (bit 1)
                writeRegister(IP5306_REG_SYS_CTL0, sysCtl0 | 0x02);
            }
        } else {
            available = false;
            logHelper.info("IP5306 not detected at address 0x%02X", IP5306_ADDR);
        }
    }

    bool init() override {
        return available;
    }

    std::map<std::string, float> readValues() override {
        if (!available) {
            return {};
        }
        
        std::map<std::string, float> values;
        
        // Read all relevant registers
        uint8_t sysCtl0 = readRegister(IP5306_REG_SYS_CTL0);
        uint8_t sysCtl1 = readRegister(IP5306_REG_SYS_CTL1);
        uint8_t sysCtl2 = readRegister(IP5306_REG_SYS_CTL2);
        uint8_t read0 = readRegister(IP5306_REG_READ0);
        uint8_t read1 = readRegister(IP5306_REG_READ1);
        uint8_t read2 = readRegister(IP5306_REG_READ2);
        uint8_t read3 = readRegister(IP5306_REG_READ3);
        uint8_t read4 = readRegister(IP5306_REG_READ4);
        
        // Battery level (0-100%) - Standard calculation
        values["battery_level"] = calculateBatteryLevel();
        
        // Detailed SoC with sub-level precision
        values["soc"] = calculateDetailedSoC();
        
        // Battery health estimation based on charging patterns
        float batteryHealth = calculateBatteryHealth(read0, read1, read2);
        values["soh"] = batteryHealth;
        
        // Charging status - use bit definitions from IP5306.h
        bool isCharging = IP5306_IS_CHARGING(read0);
        values["charging"] = isCharging ? 1.0f : 0.0f;
        
        // Power source detection
        bool usbConnected = IP5306_IS_USB_CONNECTED(read0);
        values["usb_power"] = usbConnected ? 1.0f : 0.0f;
        
        // Battery voltage level indicators (4 LEDs worth) - using bit definitions
        bool led1 = (read1 & IP5306_READ1_LED1) != 0;
        bool led2 = (read1 & IP5306_READ1_LED2) != 0;
        bool led3 = (read1 & IP5306_READ1_LED3) != 0;
        bool led4 = (read1 & IP5306_READ1_LED4) != 0;
        
        //values["battery_led1"] = led1 ? 1.0f : 0.0f;
        //values["battery_led2"] = led2 ? 1.0f : 0.0f;
        //values["battery_led3"] = led3 ? 1.0f : 0.0f;
        //values["battery_led4"] = led4 ? 1.0f : 0.0f;
        
        // Full charge status
        bool isFullyCharged = IP5306_IS_FULLY_CHARGED(read1);
        //values["fully_charged"] = isFullyCharged ? 1.0f : 0.0f;
        
        // Output enable status
        bool outputEnabled = (sysCtl0 & IP5306_SYS_CTL0_OUTPUT_EN) != 0;
        //values["output_enabled"] = outputEnabled ? 1.0f : 0.0f;
        
        // Charging current level - Enhanced calculation with actual mA estimation
        uint8_t chargingCurrentRaw = IP5306_GET_CHARGE_CURRENT_LEVEL(read2);
        //values["charging_current_level"] = chargingCurrentRaw;
        
        // Convert to approximate mA based on IP5306 specifications
        float chargingCurrentMa = 0.0f;
        switch(chargingCurrentRaw) {
            case 0: chargingCurrentMa = 200.0f; break;
            case 1: chargingCurrentMa = 400.0f; break;
            case 2: chargingCurrentMa = 600.0f; break;
            case 3: chargingCurrentMa = 800.0f; break;
            case 4: chargingCurrentMa = 1000.0f; break;
            case 5: chargingCurrentMa = 1200.0f; break;
            case 6: chargingCurrentMa = 1400.0f; break;
            case 7: chargingCurrentMa = 1600.0f; break;
            default: chargingCurrentMa = 0.0f; break;
        }
        values["charging_current_ma"] = chargingCurrentMa;
        
        // Power key pressed
        bool powerKeyPressed = IP5306_IS_POWER_KEY_PRESSED(read2);
        //values["power_key_pressed"] = powerKeyPressed ? 1.0f : 0.0f;
        
        // Temperature warning
        bool tempWarning = (read3 & IP5306_READ3_TEMP_WARNING) != 0;
        values["temperature_warning"] = tempWarning ? 1.0f : 0.0f;
        
        // Raw register values for debugging/advanced usage
        /*
        values["reg_sys_ctl0"] = sysCtl0;
        values["reg_sys_ctl1"] = sysCtl1;
        values["reg_sys_ctl2"] = sysCtl2;
        values["reg_read0"] = read0;
        values["reg_read1"] = read1;
        values["reg_read2"] = read2;
        values["reg_read3"] = read3;
        values["reg_read4"] = read4;
        */
        return values;
    }
    
    // Additional utility methods for IP5306 control
    
    /**
     * @brief Enable or disable the power output
     * @param enable true to enable output, false to disable
     * @return true if successful
     */
    bool setPowerOutput(bool enable) {
        if (!available) return false;
        
        uint8_t sysCtl0 = readRegister(IP5306_REG_SYS_CTL0);
        if (sysCtl0 == 0xFF) return false;
        
        if (enable) {
            sysCtl0 |= IP5306_SYS_CTL0_OUTPUT_EN;  // Set output enable bit
        } else {
            sysCtl0 &= ~IP5306_SYS_CTL0_OUTPUT_EN; // Clear output enable bit
        }
        
        return writeRegister(IP5306_REG_SYS_CTL0, sysCtl0);
    }
    
    /**
     * @brief Set the charging enable state
     * @param enable true to enable charging, false to disable
     * @return true if successful
     */
    bool setChargingEnable(bool enable) {
        if (!available) return false;
        
        uint8_t sysCtl0 = readRegister(IP5306_REG_SYS_CTL0);
        if (sysCtl0 == 0xFF) return false;
        
        if (enable) {
            sysCtl0 |= IP5306_SYS_CTL0_CHARGE_EN;  // Set charge enable bit
        } else {
            sysCtl0 &= ~IP5306_SYS_CTL0_CHARGE_EN; // Clear charge enable bit
        }
        
        return writeRegister(IP5306_REG_SYS_CTL0, sysCtl0);
    }
    
    /**
     * @brief Get a human-readable battery status string with detailed SoC
     * @return Battery status description
     */
    std::string getBatteryStatusString() {
        if (!available) return "IP5306 not available";
        
        float detailedSoc = calculateDetailedSoC();
        uint8_t basicLevel = calculateBatteryLevel();
        uint8_t read0 = readRegister(IP5306_REG_READ0);
        uint8_t read1 = readRegister(IP5306_REG_READ1);
        uint8_t read2 = readRegister(IP5306_REG_READ2);
        
        // Use utility macros from IP5306.h
        bool isCharging = IP5306_IS_CHARGING(read0);
        bool isFullyCharged = IP5306_IS_FULLY_CHARGED(read1);
        bool usbConnected = IP5306_IS_USB_CONNECTED(read0);
        
        // Format with decimal precision
        char socStr[16];
        sprintf(socStr, "%.1f%%", detailedSoc);
        
        std::string status = "Battery: " + std::string(socStr);
        
        if (isFullyCharged) {
            status += " (Full)";
        } else if (isCharging) {
            // Add charging current info
            uint8_t currentLevel = IP5306_GET_CHARGE_CURRENT_LEVEL(read2);
            float currentMa = 0.0f;
            switch(currentLevel) {
                case 0: currentMa = 200.0f; break;
                case 1: currentMa = 400.0f; break;
                case 2: currentMa = 600.0f; break;
                case 3: currentMa = 800.0f; break;
                case 4: currentMa = 1000.0f; break;
                case 5: currentMa = 1200.0f; break;
                case 6: currentMa = 1400.0f; break;
                case 7: currentMa = 1600.0f; break;
                default: currentMa = 0.0f; break;
            }
            
            char currentStr[32];
            sprintf(currentStr, " (Charging @%.0fmA)", currentMa);
            status += std::string(currentStr);
        }
        
        if (usbConnected) {
            status += " [USB Power]";
        } else {
            status += " [Battery Power]";
        }
        
        // Add basic level for comparison
        if (abs(detailedSoc - basicLevel) > 2.0f) {
            char basicStr[16];
            sprintf(basicStr, " [Basic: %d%%]", basicLevel);
            status += std::string(basicStr);
        }
        
        return status;
    }
};

/**
 * @brief Base class for Bosch BMI270/BMM150 sensors
 * Provides common functionality for both IMU sensors using the Arduino_BMI270_BMM150 library
 */
class SensorBoschBase : public SensorBase {
protected:
    LogHelper& logHelper = LogHelper::getInstance(Serial, LogHelper::DEBUG_VERBOSE);
    BoschSensorClass* imu;
    bool useExternalIMU;
    
public:
    SensorBoschBase(uint8_t address = 0x68, BoschSensorClass* externalIMU = nullptr) 
        : SensorBase(address), imu(externalIMU), useExternalIMU(externalIMU != nullptr) {
        
        // Use external IMU instance if provided, otherwise use the global instance
        if (!useExternalIMU) {
            imu = &IMU_BMI270_BMM150;
        }
        
        // Try to initialize the IMU
        if (imu->begin()) {
            available = true;
            logHelper.info("Bosch BMI270/BMM150 sensors initialized successfully");
        } else {
            available = false;
            logHelper.error("Failed to initialize Bosch BMI270/BMM150 sensors");
        }
    }

    bool init() override {
        if (imu->begin()) {
            available = true;
            logHelper.info("Bosch BMI270/BMM150 sensors initialized successfully");
            return true;
        } else {
            available = false;
            logHelper.error("Failed to initialize Bosch BMI270/BMM150 sensors");
            return false;
        }
    }
};

/**
 * @brief Sensor class for BMI270 accelerometer and gyroscope
 * Uses the Arduino_BMI270_BMM150 library
 * Default I2C address: 0x68 (can also be 0x69)
 */
class SensorBMI270 : public SensorBoschBase {
public:
    SensorBMI270(uint8_t address = 0x68, BoschSensorClass* externalIMU = nullptr) 
        : SensorBoschBase(address, externalIMU) {
        if (available) {
            logHelper.info("BMI270 accelerometer/gyroscope ready - sample rate: %.2f Hz", 
                          imu->accelerationSampleRate());
        }
    }

    std::map<std::string, float> readValues() override {
        if (!available) {
            return {};
        }
        
        std::map<std::string, float> values;
        float x, y, z;
        
        // Read accelerometer data (in G units)
        if (imu->accelerationAvailable() && imu->readAcceleration(x, y, z) == 1) {
            values["accel_x"] = x;
            values["accel_y"] = y;
            values["accel_z"] = z;
            
            // Calculate magnitude of acceleration vector
            float accel_magnitude = sqrt(x*x + y*y + z*z);
            values["accel_magnitude"] = accel_magnitude;
        }
        
        // Read gyroscope data (in degrees/second)
        if (imu->gyroscopeAvailable() && imu->readGyroscope(x, y, z) == 1) {
            values["gyro_x"] = x;
            values["gyro_y"] = y;
            values["gyro_z"] = z;
            
            // Calculate magnitude of angular velocity vector
            float gyro_magnitude = sqrt(x*x + y*y + z*z);
            values["gyro_magnitude"] = gyro_magnitude;
        }
        
        // Additional calculated values
        if (values.count("accel_x") && values.count("accel_y") && values.count("accel_z")) {
            // Calculate pitch and roll from accelerometer (in degrees)
            float accel_x = values["accel_x"];
            float accel_y = values["accel_y"];
            float accel_z = values["accel_z"];
            
            // Pitch (rotation around Y-axis)
            float pitch = atan2(-accel_x, sqrt(accel_y*accel_y + accel_z*accel_z)) * 180.0 / M_PI;
            values["pitch"] = pitch;
            
            // Roll (rotation around X-axis)
            float roll = atan2(accel_y, accel_z) * 180.0 / M_PI;
            values["roll"] = roll;
        }
        
        return values;
    }
    
    /**
     * @brief Get the accelerometer sample rate
     * @return Sample rate in Hz
     */
    float getAccelerometerSampleRate() {
        return available ? imu->accelerationSampleRate() : 0.0f;
    }
    
    /**
     * @brief Get the gyroscope sample rate
     * @return Sample rate in Hz
     */
    float getGyroscopeSampleRate() {
        return available ? imu->gyroscopeSampleRate() : 0.0f;
    }
};

/**
 * @brief Sensor class for BMM150 magnetometer
 * Uses the Arduino_BMI270_BMM150 library
 * Default I2C address: 0x10 (internal to the BMM150 chip)
 */
class SensorBMM150 : public SensorBoschBase {
public:
    SensorBMM150(uint8_t address = 0x10, BoschSensorClass* externalIMU = nullptr) 
        : SensorBoschBase(address, externalIMU) {
        if (available) {
            logHelper.info("BMM150 magnetometer ready - sample rate: %.2f Hz", 
                          imu->magneticFieldSampleRate());
        }
    }

    std::map<std::string, float> readValues() override {
        if (!available) {
            return {};
        }
        
        std::map<std::string, float> values;
        float x, y, z;
        
        // Read magnetometer data (in uT - microTesla)
        if (imu->magneticFieldAvailable() && imu->readMagneticField(x, y, z) == 1) {
            values["mag_x"] = x;
            values["mag_y"] = y;
            values["mag_z"] = z;
            
            // Calculate magnitude of magnetic field vector
            float mag_magnitude = sqrt(x*x + y*y + z*z);
            values["mag_magnitude"] = mag_magnitude;
            
            // Calculate heading (compass bearing) in degrees
            // Note: This assumes the sensor is level (pitch = roll = 0)
            // For tilt-compensated heading, accelerometer data would be needed
            float heading = atan2(y, x) * 180.0 / M_PI;
            if (heading < 0) {
                heading += 360.0; // Convert to 0-360 degree range
            }
            values["heading"] = heading;
            
            // Convert to compass directions
            // North: 0°, East: 90°, South: 180°, West: 270°
            values["compass_north"] = cos(heading * M_PI / 180.0) * mag_magnitude;
            values["compass_east"] = sin(heading * M_PI / 180.0) * mag_magnitude;
        }
        
        return values;
    }
    
    /**
     * @brief Get the magnetometer sample rate
     * @return Sample rate in Hz
     */
    float getMagnetometerSampleRate() {
        return available ? imu->magneticFieldSampleRate() : 0.0f;
    }
    
    /**
     * @brief Calculate tilt-compensated heading using accelerometer data
     * @param accel_x Accelerometer X reading in G
     * @param accel_y Accelerometer Y reading in G  
     * @param accel_z Accelerometer Z reading in G
     * @return Tilt-compensated heading in degrees (0-360)
     */
    float getTiltCompensatedHeading(float accel_x, float accel_y, float accel_z) {
        if (!available) {
            return 0.0f;
        }
        
        float mag_x, mag_y, mag_z;
        if (imu->magneticFieldAvailable() && imu->readMagneticField(mag_x, mag_y, mag_z) == 1) {
            // Calculate pitch and roll from accelerometer
            float pitch = atan2(-accel_x, sqrt(accel_y*accel_y + accel_z*accel_z));
            float roll = atan2(accel_y, accel_z);
            
            // Tilt compensation calculations
            float mag_x_comp = mag_x * cos(pitch) + mag_z * sin(pitch);
            float mag_y_comp = mag_x * sin(roll) * sin(pitch) + mag_y * cos(roll) - mag_z * sin(roll) * cos(pitch);
            
            // Calculate tilt-compensated heading
            float heading = atan2(mag_y_comp, mag_x_comp) * 180.0 / M_PI;
            if (heading < 0) {
                heading += 360.0;
            }
            return heading;
        }
        
        return 0.0f;
    }
};

/**
 * @brief Combined sensor class for both BMI270 and BMM150
 * Provides all IMU sensor readings in a single sensor instance
 * This is useful when you want all IMU data together
 */
class SensorBMI270_BMM150_Combined : public SensorBoschBase {
public:
    SensorBMI270_BMM150_Combined(uint8_t address = 0x68, BoschSensorClass* externalIMU = nullptr) 
        : SensorBoschBase(address, externalIMU) {
        if (available) {
            logHelper.info("Combined BMI270/BMM150 IMU ready");
            logHelper.info("  - Accelerometer sample rate: %.2f Hz", imu->accelerationSampleRate());
            logHelper.info("  - Gyroscope sample rate: %.2f Hz", imu->gyroscopeSampleRate());
            logHelper.info("  - Magnetometer sample rate: %.2f Hz", imu->magneticFieldSampleRate());
        }
    }

    std::map<std::string, float> readValues() override {
        if (!available) {
            return {};
        }
        
        std::map<std::string, float> values;
        float x, y, z;
        
        // Read accelerometer data (in G units)
        if (imu->accelerationAvailable() && imu->readAcceleration(x, y, z) == 1) {
            values["accel_x"] = x;
            values["accel_y"] = y;
            values["accel_z"] = z;
            values["accel_magnitude"] = sqrt(x*x + y*y + z*z);
            
            // Store for tilt compensation calculation
            float accel_x_temp = x, accel_y_temp = y, accel_z_temp = z;
            
            // Calculate pitch and roll from accelerometer (in degrees)
            float pitch = atan2(-x, sqrt(y*y + z*z)) * 180.0 / M_PI;
            float roll = atan2(y, z) * 180.0 / M_PI;
            values["pitch"] = pitch;
            values["roll"] = roll;
        }
        
        // Read gyroscope data (in degrees/second)
        if (imu->gyroscopeAvailable() && imu->readGyroscope(x, y, z) == 1) {
            values["gyro_x"] = x;
            values["gyro_y"] = y;
            values["gyro_z"] = z;
            values["gyro_magnitude"] = sqrt(x*x + y*y + z*z);
        }
        
        // Read magnetometer data (in uT - microTesla)
        if (imu->magneticFieldAvailable() && imu->readMagneticField(x, y, z) == 1) {
            values["mag_x"] = x;
            values["mag_y"] = y;
            values["mag_z"] = z;
            values["mag_magnitude"] = sqrt(x*x + y*y + z*z);
            
            // Basic heading calculation
            float heading = atan2(y, x) * 180.0 / M_PI;
            if (heading < 0) {
                heading += 360.0;
            }
            values["heading"] = heading;
            
            // Tilt-compensated heading if accelerometer data is available
            if (values.count("accel_x") && values.count("accel_y") && values.count("accel_z")) {
                float accel_x_comp = values["accel_x"];
                float accel_y_comp = values["accel_y"];
                float accel_z_comp = values["accel_z"];
                
                float pitch = atan2(-accel_x_comp, sqrt(accel_y_comp*accel_y_comp + accel_z_comp*accel_z_comp));
                float roll = atan2(accel_y_comp, accel_z_comp);
                
                float mag_x_comp = x * cos(pitch) + z * sin(pitch);
                float mag_y_comp = x * sin(roll) * sin(pitch) + y * cos(roll) - z * sin(roll) * cos(pitch);
                
                float tilt_comp_heading = atan2(mag_y_comp, mag_x_comp) * 180.0 / M_PI;
                if (tilt_comp_heading < 0) {
                    tilt_comp_heading += 360.0;
                }
                values["heading_tilt_compensated"] = tilt_comp_heading;
            }
        }
        
        return values;
    }
};

/**
 * @brief Sensor class for MPU6886 IMU (accelerometer, gyroscope, temperature)
 * Uses the I2C_MPU6886 library
 * Default I2C address: 0x68 
 * Commonly used in M5StickC and similar devices
 */
class SensorMPU6886 : public SensorBase {
private:
    LogHelper& logHelper = LogHelper::getInstance(Serial, LogHelper::DEBUG_VERBOSE);
    I2C_MPU6886 mpu;
    
public:
    SensorMPU6886(uint8_t address = I2C_MPU6886_DEFAULT_ADDRESS, TwoWire& wire = Wire) 
        : SensorBase(address), mpu(address, wire) {
        
        // Try to initialize the MPU6886
        if (mpu.begin() == 0) {
            // Check WHO_AM_I register to verify the device
            uint8_t whoAmI = mpu.whoAmI();
            logHelper.info("MPU6886 WHO_AM_I: 0x%02X", whoAmI);
            
            // MPU6886 WHO_AM_I should return 0x19
            if (whoAmI == 0x19) {
                available = true;
                logHelper.info("MPU6886 IMU initialized successfully at address 0x%02X", address);
            } else {
                available = false;
                logHelper.error("MPU6886 WHO_AM_I mismatch. Expected: 0x19, Got: 0x%02X", whoAmI);
            }
        } else {
            available = false;
            logHelper.error("Failed to initialize MPU6886 at address 0x%02X", address);
        }
    }

    bool init() override {
        if (mpu.begin() == 0) {
            uint8_t whoAmI = mpu.whoAmI();
            logHelper.info("MPU6886 WHO_AM_I: 0x%02X", whoAmI);
            
            if (whoAmI == 0x19) {
                available = true;
                logHelper.info("MPU6886 IMU initialized successfully");
                return true;
            } else {
                available = false;
                logHelper.error("MPU6886 WHO_AM_I mismatch. Expected: 0x19, Got: 0x%02X", whoAmI);
                return false;
            }
        } else {
            available = false;
            logHelper.error("Failed to initialize MPU6886");
            return false;
        }
    }

    std::map<std::string, float> readValues() override {
        if (!available) {
            return {};
        }
        
        std::map<std::string, float> values;
        float ax, ay, az;  // Accelerometer values in g
        float gx, gy, gz;  // Gyroscope values in dps (degrees per second)
        float temp;        // Temperature in Celsius
        
        // Read accelerometer data
        mpu.getAccel(&ax, &ay, &az);
        values["accel_x"] = ax;
        values["accel_y"] = ay;
        values["accel_z"] = az;
        
        // Calculate acceleration magnitude
        float accel_magnitude = sqrt(ax*ax + ay*ay + az*az);
        values["accel_magnitude"] = accel_magnitude;
        
        // Read gyroscope data
        mpu.getGyro(&gx, &gy, &gz);
        values["gyro_x"] = gx;
        values["gyro_y"] = gy;
        values["gyro_z"] = gz;
        
        // Calculate gyroscope magnitude
        float gyro_magnitude = sqrt(gx*gx + gy*gy + gz*gz);
        values["gyro_magnitude"] = gyro_magnitude;
        
        // Read temperature
        mpu.getTemp(&temp);
        values["temperature"] = temp;
        
        // Calculate pitch and roll from accelerometer (in degrees)
        // Note: These calculations assume the sensor is relatively stationary
        float pitch = atan2(-ax, sqrt(ay*ay + az*az)) * 180.0 / M_PI;
        float roll = atan2(ay, az) * 180.0 / M_PI;
        values["pitch"] = pitch;
        values["roll"] = roll;
        
        // Calculate tilt angle (deviation from vertical)
        float tilt_angle = acos(az / accel_magnitude) * 180.0 / M_PI;
        values["tilt_angle"] = tilt_angle;
        
        return values;
    }
    
    /**
     * @brief Get WHO_AM_I register value for device identification
     * @return WHO_AM_I register value (should be 0x19 for MPU6886)
     */
    uint8_t getWhoAmI() {
        return available ? mpu.whoAmI() : 0x00;
    }
    
    /**
     * @brief Get individual accelerometer readings
     * @param ax Reference to store X-axis acceleration (g)
     * @param ay Reference to store Y-axis acceleration (g) 
     * @param az Reference to store Z-axis acceleration (g)
     * @return true if read successful, false otherwise
     */
    bool getAcceleration(float& ax, float& ay, float& az) {
        if (!available) return false;
        mpu.getAccel(&ax, &ay, &az);
        return true;
    }
    
    /**
     * @brief Get individual gyroscope readings
     * @param gx Reference to store X-axis angular velocity (dps)
     * @param gy Reference to store Y-axis angular velocity (dps)
     * @param gz Reference to store Z-axis angular velocity (dps)
     * @return true if read successful, false otherwise
     */
    bool getGyroscope(float& gx, float& gy, float& gz) {
        if (!available) return false;
        mpu.getGyro(&gx, &gy, &gz);
        return true;
    }
    
    /**
     * @brief Get temperature reading
     * @param temp Reference to store temperature (Celsius)
     * @return true if read successful, false otherwise
     */
    bool getTemperature(float& temp) {
        if (!available) return false;
        mpu.getTemp(&temp);
        return true;
    }
};

/**
 * @brief Sensor class for ENS160 air quality sensor (CO2, TVOC, AQI)
 * Address: 0x53 (default)
 * Uses DFRobot_ENS160 library
 */
class SensorENS160 : public SensorBase {
private:
    LogHelper& logHelper = LogHelper::getInstance(Serial, LogHelper::DEBUG_VERBOSE);
    DFRobot_ENS160_I2C ens160;
public:
    SensorENS160(uint8_t address = 0x53) 
        : SensorBase(address), ens160(&Wire, address) {
        Wire.begin();
        if (ens160.begin() == 0) {
            available = true;
            logHelper.info("ENS160 (DFRobot) found and initialized");
        } else {
            available = false;
            logHelper.error("ENS160 (DFRobot) not detected");
        }
    }

    bool init() override {
        if (ens160.begin() == 0) {
            available = true;
            logHelper.info("ENS160 (DFRobot) found and initialized");
            return true;
        } else {
            available = false;
            logHelper.error("ENS160 (DFRobot) not detected");
            return false;
        }
    }

    std::map<std::string, float> readValues() override {
        if (!available) {
            return {};
        }
        std::map<std::string, float> values;
       
            values["co2"] = ens160.getECO2();
            values["tvoc"] = ens160.getTVOC();
            values["aqi"] = ens160.getAQI();
        
        return values;
    }
};

/**
 * @brief Minimal AHT10 temperature/humidity sensor class (no official library)
 * Address: 0x38 (default)
 */
class SensorAHT10 : public SensorBase {
private:
    LogHelper& logHelper = LogHelper::getInstance(Serial, LogHelper::DEBUG_VERBOSE);

    bool aht10Init() {
        Wire.beginTransmission(_address);
        Wire.write(0xBE); // Soft reset
        if (Wire.endTransmission() != 0) return false;
        delay(20);
        return true;
    }

    bool triggerMeasurement() {
        Wire.beginTransmission(_address);
        Wire.write(0xAC); // Trigger measurement
        Wire.write(0x33);
        Wire.write(0x00);
        return Wire.endTransmission() == 0;
    }

    bool readRaw(uint8_t* data, size_t len) {
        Wire.requestFrom(_address, (uint8_t)len);
        for (size_t i = 0; i < len; ++i) {
            if (!Wire.available()) return false;
            data[i] = Wire.read();
        }
        return true;
    }

public:
    SensorAHT10(uint8_t address = 0x38) : SensorBase(address) {
        Wire.begin();
        available = aht10Init();
        if (available) {
            logHelper.info("AHT10 found and initialized");
        } else {
            logHelper.error("AHT10 not detected");
        }
    }

    bool init() override {
        available = aht10Init();
        if (available) {
            logHelper.info("AHT10 found and initialized");
        }
        return available;
    }

    std::map<std::string, float> readValues() override {
        if (!available) {
            return {};
        }
        std::map<std::string, float> values;
        if (!triggerMeasurement()) return values;
        delay(120); // Wait for measurement

        uint8_t data[6];
        if (!readRaw(data, 6)) return values;

        // Parse temperature (20 bits: bits 20-39)
        uint32_t temp_raw = ((uint32_t)(data[3] & 0x0F) << 16) | ((uint32_t)data[4] << 8) | data[5];
        float temperature = ((float)temp_raw / 1048576.0f) * 200.0f - 50.0f;
        values["temperature"] = temperature;

        // Parse humidity (20 bits: bits 4-23)
        uint32_t hum_raw = ((uint32_t)(data[1] << 12)) | ((uint32_t)(data[2] << 4)) | ((data[3] & 0xF0) >> 4);
        float humidity = ((float)hum_raw / 1048576.0f) * 100.0f;
        values["humidity"] = humidity;

        return values;  
    }
};



#endif
