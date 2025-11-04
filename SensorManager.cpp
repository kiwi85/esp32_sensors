#include "SensorManager.h"
#include <Arduino.h>
#include <memory>
#include <string>
#include <ArduinoJson.h>

// Static wrapper for the callback
static SensorManager* sensorManagerInstance = nullptr;

void SensorManager::staticI2CScannerCallback(uint8_t addr, const char* name, uint16_t id) {
    if (sensorManagerInstance) {
        sensorManagerInstance->I2CScannerCallback(addr, name, id);
    }
}

void SensorManager::I2CScannerCallback(uint8_t addr, const char* name, uint16_t id) {
    LogHelper& logHelper = LogHelper::getInstance();
    logHelper.info("I2C Scanner found: %s at address 0x%02X with ID 0x%04X", name, addr, id);

    // Create sensor instances based on detected sensors
    if (strcmp(name, "BMP280") == 0) {
        logHelper.info("Creating BMP280 sensor...");
        auto sensor = std::unique_ptr<SensorBase>(new SensorBmp280(addr));
        if (sensor->isAvailable()) {
            addSensor("bmp280", std::move(sensor));
            logHelper.info("BMP280 sensor added successfully");
        } else {
            logHelper.error("BMP280 sensor failed to initialize at address 0x%02X", addr);
        }
    }
    else if (strcmp(name, "DHT12") == 0) {
        logHelper.info("Creating DHT12 sensor...");
        auto sensor = std::unique_ptr<SensorBase>(new SensorDHT12(addr));
        if (sensor->isAvailable()) {
            addSensor("dht12", std::move(sensor));
            logHelper.info("DHT12 sensor added successfully");
        } else {
            logHelper.error("DHT12 sensor failed to initialize at address 0x%02X", addr);
        }
    }
    else if (strcmp(name, "SHT85") == 0) {
        logHelper.info("Creating SHT30/SHT85 sensor...");
        auto sensor = std::unique_ptr<SensorBase>(new SensorSHT30(addr));
        if (sensor->isAvailable()) {
            addSensor("sht30", std::move(sensor));
            logHelper.info("SHT30/SHT85 sensor added successfully");
        } else {
            logHelper.error("SHT30/SHT85 sensor failed to initialize at address 0x%02X", addr);
        }
    }
    else if (strcmp(name, "BMP388") == 0) {
        logHelper.info("Creating BMP388 sensor...");
        auto sensor = std::unique_ptr<SensorBase>(new SensorBmp388(addr));
        if (sensor->isAvailable()) {
            addSensor("bmp388", std::move(sensor));
            logHelper.info("BMP388 sensor added successfully");
        } else {
            logHelper.error("BMP388 sensor failed to initialize at address 0x%02X", addr);
        }
    }
    else if (strcmp(name, "BMP180") == 0) {
        logHelper.info("Creating BMP180 sensor...");
        auto sensor = std::unique_ptr<SensorBase>(new SensorBmp180(addr));
        if (sensor->isAvailable()) {
            addSensor("bmp180", std::move(sensor));
            logHelper.info("BMP180 sensor added successfully");
        } else {
            logHelper.error("BMP180 sensor failed to initialize at address 0x%02X", addr);
        }
    }
    else if (strcmp(name, "HDC1080") == 0) {
        logHelper.info("Creating HDC1080 sensor...");
        auto sensor = std::unique_ptr<SensorBase>(new SensorHDC1080(addr));
        if (sensor->isAvailable()) {
            addSensor("hdc1080", std::move(sensor));
            logHelper.info("HDC1080 sensor added successfully");
        } else {
            logHelper.error("HDC1080 sensor failed to initialize at address 0x%02X", addr);
        }
    }
    else if (strcmp(name, "VEML6040") == 0) {
        logHelper.info("Creating VEML6040 sensor...");
        auto sensor = std::unique_ptr<SensorBase>(new SensorVEML6040(addr));
        if (sensor->isAvailable()) {
            addSensor("veml6040", std::move(sensor));
            logHelper.info("VEML6040 sensor added successfully");
        } else {
            logHelper.error("VEML6040 sensor failed to initialize at address 0x%02X", addr);
        }
    }
    else if (strcmp(name, "BQ25896") == 0) {
        logHelper.info("Creating BQ25896 sensor...");
        auto sensor = std::unique_ptr<SensorBase>(new SensorBQ25896(addr));
        if (sensor->isAvailable()) {
            addSensor("bq25896", std::move(sensor));
            logHelper.info("BQ25896 sensor added successfully");
        } else {
            logHelper.error("BQ25896 sensor failed to initialize at address 0x%02X", addr);
        }
    }
    else if (strcmp(name, "BQ27220") == 0) {
        logHelper.info("Creating BQ27220 sensor...");
        auto sensor = std::unique_ptr<SensorBase>(new SensorBQ27220(addr));
        if (sensor->isAvailable()) {
            addSensor("bq27220", std::move(sensor));
            logHelper.info("BQ27220 sensor added successfully");
        } else {
            logHelper.error("BQ27220 sensor failed to initialize");
        }
    }
    else if (strcmp(name, "MPU9250") == 0) {
        logHelper.info("Creating MPU9250 sensor...");
        auto sensor = std::unique_ptr<SensorBase>(new SensorMPU9250(addr));
        if (sensor->isAvailable()) {
            addSensor("mpu9250", std::move(sensor));
            logHelper.info("MPU9250 sensor added successfully");
        } else {
            logHelper.error("MPU9250 sensor failed to initialize at address 0x%02X", addr);
        }
    }
    else if (strcmp(name, "BMI270") == 0) {
        logHelper.info("Creating BMI270 sensor...");
        auto sensor = std::unique_ptr<SensorBase>(new SensorBMI270(addr));
        if (sensor->isAvailable()) {
            addSensor("bmi270", std::move(sensor));
            logHelper.info("BMI270 sensor added successfully");
        } else {
            logHelper.error("BMI270 sensor failed to initialize at address 0x%02X", addr);
        }
    }
    else if (strcmp(name, "BMM150") == 0) {
        logHelper.info("Creating BMM150 sensor...");
        auto sensor = std::unique_ptr<SensorBase>(new SensorBMM150(addr));
        if (sensor->isAvailable()) {
            addSensor("bmm150", std::move(sensor));
            logHelper.info("BMM150 sensor added successfully");
        } else {
            logHelper.error("BMM150 sensor failed to initialize at address 0x%02X", addr);
        }
    }
    else if (strcmp(name, "MPU6886") == 0) {
        logHelper.info("Creating MPU6886 sensor...");
        auto sensor = std::unique_ptr<SensorBase>(new SensorMPU6886(addr));
        if (sensor->isAvailable()) {
            addSensor("mpu6886", std::move(sensor));
            logHelper.info("MPU6886 sensor added successfully");
        } else {
            logHelper.error("MPU6886 sensor failed to initialize at address 0x%02X", addr);
        }
    }
    else if (strcmp(name, "IP5306") == 0) {
        logHelper.info("Creating IP5306 sensor...");
        auto sensor = std::unique_ptr<SensorBase>(new SensorIP5306(addr));
        if (sensor->isAvailable()) {
            addSensor("ip5306", std::move(sensor));
            logHelper.info("IP5306 sensor added successfully");
        } else {
            logHelper.error("IP5306 sensor failed to initialize at address 0x%02X", addr);
        }
    }
    else if (strcmp(name, "ENS160") == 0) {
        logHelper.info("Creating ENS160 sensor...");
        auto sensor = std::unique_ptr<SensorBase>(new SensorENS160(addr));
        if (sensor->isAvailable()) {
            addSensor("ens160", std::move(sensor));
            logHelper.info("ENS160 sensor added successfully");
        } else {
            logHelper.error("ENS160 sensor failed to initialize at address 0x%02X", addr);
        }
    }
    else if (strcmp(name, "AHT10") == 0) {
        logHelper.info("Creating AHT10 sensor...");
        auto sensor = std::unique_ptr<SensorBase>(new SensorAHT10(addr));
        if (sensor->isAvailable()) {
            addSensor("aht10", std::move(sensor));
            logHelper.info("AHT10 sensor added successfully");
        } else {
            logHelper.error("AHT10 sensor failed to initialize at address 0x%02X", addr);
        }
    }
    else {
        logHelper.warning("Unknown sensor type: %s - not creating sensor instance", name);
    }
}

void SensorManager::init() {
    LogHelper& logHelper = LogHelper::getInstance();
    logHelper.info("=== Initializing Sensor Manager ===");
    
    sensorManagerInstance = this; // Set the global instance pointer
    
    logHelper.info("Starting I2C scanner initialization...");
    i2cScanner.begin();
    i2cScanner.onFound(staticI2CScannerCallback);
    
    logHelper.info("Starting I2C device scan...");
    i2cScanner.scan();
    logHelper.info("I2C scan completed");
}

void SensorManager::scanForSensors() {
    LogHelper& logHelper = LogHelper::getInstance();
    logHelper.info("Starting manual sensor scan...");
    i2cScanner.scan();
    logHelper.info("Manual sensor scan completed");
}

void SensorManager::addSensor(const std::string& name, std::unique_ptr<SensorBase> sensor) {
    LogHelper& logHelper = LogHelper::getInstance();
    
    if (!sensor) {
        logHelper.error("Attempted to add null sensor with name: %s", name.c_str());
        return;
    }
    
    if (!sensor->isAvailable()) {
        logHelper.warning("Adding unavailable sensor: %s (sensor failed initialization)", name.c_str());
    } else {
        logHelper.info("Successfully adding available sensor: %s", name.c_str());
    }
    
    sensors[name] = std::move(sensor);
    logHelper.info("Total sensors registered: %d", sensors.size());
}

void SensorManager::updateSensors() {
    LogHelper& logHelper = LogHelper::getInstance();
    
    if (sensors.empty()) {
        logHelper.warning("No sensors registered! Sensor map is empty.");
        logHelper.info("This means either:");
        logHelper.info("  1. No I2C devices were detected during initialization");
        logHelper.info("  2. Detected devices failed to initialize properly");
        logHelper.info("  3. SensorManager::init() was never called");
        return;
    }
    
    logHelper.verbose("Updating %d registered sensors...", sensors.size());
    
    for (auto& sensorPair : sensors) {
        auto& name = sensorPair.first;
        auto& sensor = sensorPair.second;
        
        logHelper.verbose("Reading sensor: %s", name.c_str());
        
        if (!sensor) {
            logHelper.error("Sensor '%s' is null pointer!", name.c_str());
            continue;
        }
        
        if (!sensor->isAvailable()) {
            logHelper.warning("Sensor '%s' is not available - skipping", name.c_str());
            continue;
        }
        
        logHelper.info("📊 Reading values from sensor: %s", name.c_str());
        auto result = sensor->readValues();
        
        if (result.empty()) {
            logHelper.warning("❌ Sensor '%s' returned NO VALUES - check I2C connection or initialization", name.c_str());
            continue;
        }
        
        logHelper.info("✅ Sensor '%s' returned %d values:", name.c_str(), result.size());
        
        for (auto& valuePair : result) {
            const std::string& key = valuePair.first;
            float value = valuePair.second;
            jsonDoc[name][key] = value; // Store in JSON document
            logHelper.info("   📈 %s: %.3f", key.c_str(), value);
        }
    }
    
    logHelper.verbose("Sensor update completed");
}

void SensorManager::printSensorData() {
    LogHelper& logHelper = LogHelper::getInstance();
    
    if (jsonDoc.isNull() || jsonDoc.size() == 0) {
        logHelper.warning("No sensor data available to print");
        Serial.println("{}"); // Print empty JSON object
        return;
    }
    
    logHelper.verbose("Printing sensor data...");
    serializeJson(jsonDoc, Serial); // Print sensor data as JSON
    Serial.println();
}

JsonDocument& SensorManager::getJsonData() {
    return jsonDoc;
}