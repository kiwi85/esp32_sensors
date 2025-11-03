# ESP32 Sensor Library

A comprehensive sensor library for ESP32 projects supporting various I2C sensors.

## Supported Sensors

- **Environmental Sensors**:
  - HDC1080 (Temperature & Humidity)
  - BMP280/BMP3XX (Pressure & Temperature)
  - SHT85 (Temperature & Humidity)
  - DHT12 (Temperature & Humidity)

- **Motion Sensors**:
  - MPU9250 (9-axis IMU)
  - MPU6886 (6-axis IMU)
  - BMI270_BMM150 (9-axis IMU)

- **Power Management**:
  - BQ27220 (Battery Gauge)
  - BQ25896 (PMIC)
  - IP5306 (Power Management)

- **Air Quality**:
  - ENS160 (Air Quality)

- **Current Sensing**:
  - SCT013 (Current Transformer)

## Features

- Automatic I2C sensor detection and initialization
- Unified sensor interface with standardized data output
- Built-in sensor manager for handling multiple sensors
- Support for sensor groups and data aggregation
- Comprehensive logging with LogHelper integration

## Usage

```cpp
#include "SensorManager.h"

SensorManager& manager = SensorManager::getInstance();
manager.init();

// Get sensor readings
auto sensorData = manager.getAllSensorValues();
```

## Dependencies

- Arduino framework
- Wire library (I2C)
- Various sensor-specific libraries (see library.json)

## License

MIT License