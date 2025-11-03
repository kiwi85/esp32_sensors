#ifndef SENSOR_MANAGER_H
#define SENSOR_MANAGER_H

#include <map>
#include <string>
#include <memory>
#include <ArduinoJson.h>
#include "LogHelper.h"
#include "I2CScanner.h"
#include <Wire.h>

// Forward declarations to avoid circular dependency
class SensorBase;
class SensorVEML6040;
class SensorHDC1080;
class SensorMPU9250;
class SensorBQ25896;
class SensorBQ27220;
class SensorBmp180;
class SensorBmp280;
class SensorDHT12;
class SensorSHT30;
class SensorIP5306;
class SensorBoschBase;
class SensorBMI270;
class SensorBMM150;
class SensorBMI270_BMM150_Combined;
class SensorMPU6886;

// Sensor Manager
class SensorManager {

public:
    SensorManager() {}
    // Delete copy constructor and assignment operator to prevent copying
    SensorManager(const SensorManager&) = delete;
    SensorManager& operator=(const SensorManager&) = delete;

    // Static method to get the singleton instance
    static SensorManager& getInstance() {
        static SensorManager instance;
        return instance;
    }
    void init();
    void addSensor(const std::string& name, std::unique_ptr<SensorBase> sensor);
    void updateSensors();
    void printSensorData();
    void scanForSensors();
    void I2CScannerCallback(uint8_t addr, const char* name, uint16_t id);
    static void staticI2CScannerCallback(uint8_t addr, const char* name, uint16_t id);
    JsonDocument& getJsonData();
private:
    std::map<std::string, std::unique_ptr<SensorBase>> sensors; // Sensor instances
    JsonDocument jsonDoc; // ArduinoJson storage

    I2CScanner i2cScanner;

};

// Include sensor implementations after the base class is defined
#include "Sensors.h"

#endif
