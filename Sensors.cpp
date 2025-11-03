#include <Arduino.h>
#include <memory>
#include <string>
#include <ArduinoJson.h>
#include "SensorManager.h"
#include "Sensors.h"

void SensorManager::addSensor(const std::string& name, std::unique_ptr<SensorBase> sensor) {
    sensors[name] = std::move(sensor);
}

void SensorManager::updateSensors() {
    for (auto& sensorPair : sensors) {
        const std::string& name = sensorPair.first;
        std::unique_ptr<SensorBase>& sensor = sensorPair.second;
        std::map<std::string, float> values = sensor->readValues();
        for (auto& valuePair : values) {
            const std::string& key = valuePair.first;
            float value = valuePair.second;
            jsonDoc[name][key] = value; // Store in JSON document
        }
    }
}

void SensorManager::printSensorData() {
    serializeJson(jsonDoc, Serial); // Print sensor data as JSON
    Serial.println();
}

JsonDocument& SensorManager::getJsonData() {
    return jsonDoc;
}