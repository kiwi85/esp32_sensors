#include "sct013Current.h"
// --- Model-specific calibration constants for ESP32 3.3V ADC ---
// These values are adjusted for a 3.3V reference voltage.
// You may need to further calibrate based on your burden resistor and wiring.
static const float SCT_CALIBRATION_TABLE[] = {
    40.0f,  // SCT013-000 (100A : 50mA, external burden 33Ω, 3.3V ADC)
    6.6f,   // SCT013-010 (10A : 1V, 3.3V ADC)
    10.0f,  // SCT013-015 (15A : 1V, 3.3V ADC)
    13.3f,  // SCT013-020 (20A : 1V, 3.3V ADC)
    16.6f,  // SCT013-025 (25A : 1V, 3.3V ADC)
    20.0f,  // SCT013-030 (30A : 1V, 3.3V ADC)
    33.3f,  // SCT013-050 (50A : 1V, 3.3V ADC)
    66.6f   // SCT013-100 (100A : 1V, 3.3V ADC)
};

SCT013::SCT013(uint8_t pin, Model model, float vRef, uint8_t adcBits)
    : _pin(pin), _vRef(vRef)
{
    _adcMax = (1 << adcBits) - 1;
    setupCalibration(model);
    _irms = _frequency = _iPeak = _iAvg = 0.0;
    
    // Calibrate zero offset by averaging many samples
    //pinMode(_pin, INPUT);
    analogReadResolution(adcBits);
    analogSetAttenuation(ADC_11db); // Set attenuation for full 3.3V range on ESP32
    pinMode(_pin, INPUT);

    float sum = 0;
    const int calibrationSamples = 3000; // More samples for voltage divider circuits
    
    // Extended wait for voltage divider and filter capacitor to stabilize
    delay(500);
    
    Serial.print("SCT013 Calibrating zero offset on pin ");
    Serial.print(_pin);
    Serial.print(" (voltage divider circuit)... ");
    
    // Take throwaway samples to ensure ADC and circuit are stable
    for (int i = 0; i < 100; i++) {
        analogRead(_pin);
        delayMicroseconds(300);
    }
    
    delay(100); // Additional settling time
    
    for (int i = 0; i < calibrationSamples; i++) {
        sum += analogRead(_pin);
        delayMicroseconds(300); // Slower sampling for stability
    }
    
    _zeroOffset = sum / calibrationSamples;
    
    Serial.print("Zero offset: ");
    Serial.print(_zeroOffset);
    Serial.print(" (");
    Serial.print(_zeroOffset * _vRef / _adcMax, 3);
    Serial.println("V)");
    
    // Check if zero offset is reasonable (should be around ADC_MAX/2)
    float expectedZero = _adcMax / 2.0;
    float deviation = abs(_zeroOffset - expectedZero);
    if (deviation > (_adcMax * 0.1)) { // More than 10% deviation
        Serial.print("WARNING: Zero offset deviation: ");
        Serial.print(deviation);
        Serial.print(" (expected ~");
        Serial.print(expectedZero);
        Serial.println(")");
    }
}

SCT013::SCT013(uint8_t pin, float calibration, float vRef, uint8_t adcBits)
    : _pin(pin), _calibration(calibration), _vRef(vRef)
{
    _adcMax = (1 << adcBits) - 1;
    _irms = _frequency = _iPeak = _iAvg = 0.0;
    
    // Calibrate zero offset by averaging many samples
    pinMode(_pin, INPUT);
    analogReadResolution(adcBits);
    analogSetAttenuation(ADC_11db); // Set attenuation for full 3.3V range on ESP32
    float sum = 0;
    const int calibrationSamples = 3000; // More samples for voltage divider circuits
    
    // Extended wait for voltage divider and filter capacitor to stabilize
    delay(500);
    
    Serial.print("SCT013 Calibrating zero offset on pin ");
    Serial.print(_pin);
    Serial.print(" (voltage divider circuit)... ");
    
    // Take throwaway samples to ensure ADC and circuit are stable
    for (int i = 0; i < 100; i++) {
        analogRead(_pin);
        delayMicroseconds(300);
    }
    
    delay(100); // Additional settling time
    
    for (int i = 0; i < calibrationSamples; i++) {
        sum += analogRead(_pin);
        delayMicroseconds(300); // Slower sampling for stability
    }
    
    _zeroOffset = sum / calibrationSamples;
    
    Serial.print("Zero offset: ");
    Serial.print(_zeroOffset);
    Serial.print(" (");
    Serial.print(_zeroOffset * _vRef / _adcMax, 3);
    Serial.println("V)");
    
    // Check if zero offset is reasonable (should be around ADC_MAX/2)
    float expectedZero = _adcMax / 2.0;
    float deviation = abs(_zeroOffset - expectedZero);
    if (deviation > (_adcMax * 0.1)) { // More than 10% deviation
        Serial.print("WARNING: Zero offset deviation: ");
        Serial.print(deviation);
        Serial.print(" (expected ~");
        Serial.print(expectedZero);
        Serial.println(")");
    }
}
    
void SCT013::begin() {
    pinMode(_pin, INPUT);
}

void SCT013::setupCalibration(Model model) {
    _calibration = SCT_CALIBRATION_TABLE[model];
}

void SCT013::setCalibration(float calibration) {
    _calibration = calibration;
}

float SCT013::getCalibration() const {
    return _calibration;
}

void SCT013::sample(unsigned long durationMs) {
    unsigned long startTime = millis();
    unsigned long endTime = startTime + durationMs;

    float sumSq = 0;
    float sumAbs = 0;
    uint32_t samples = 0;
    float maxSample = 0;
    float minSample = 999999;
    float sumRaw = 0; // Debug: track raw values

    // Improved zero crossing detection
    float lastCurrent = 0;
    int zeroCrossCount = 0;
    unsigned long lastCrossTime = 0;
    unsigned long periodSum = 0;
    
    // Use a small threshold to avoid noise triggering false crossings
    const float crossingThreshold = 0.01; // 10mA threshold

    Serial.print("SCT013 sampling for ");
    Serial.print(durationMs);
    Serial.print("ms, zero offset: ");
    Serial.println(_zeroOffset);

    while (millis() < endTime) {
        float sampleV = analogRead(_pin);
        sumRaw += sampleV; // Debug: accumulate raw values
        
        sampleV -= _zeroOffset;
        float current = (sampleV * _vRef / _adcMax) * _calibration;

        sumSq += current * current;
        sumAbs += fabs(current);
        if (fabs(current) > maxSample) maxSample = fabs(current);
        if (fabs(current) < minSample) minSample = fabs(current);
        samples++;

        // Improved zero crossing detection
        if ((lastCurrent <= -crossingThreshold && current >= crossingThreshold)) {
            unsigned long now = micros();
            if (lastCrossTime > 0) {
                unsigned long period = now - lastCrossTime;
                // Filter for 40-70Hz range (common power line frequencies)
                if (period >= 14285 && period <= 25000) { // 70Hz to 40Hz in microseconds
                    periodSum += period;
                    zeroCrossCount++;
                }
            }
            lastCrossTime = now;
        }
        lastCurrent = current;
        
        // Control sampling rate - sample every ~200us for good resolution
        delayMicroseconds(200);
    }

    if (samples > 0) {
        _irms = sqrt(sumSq / samples);
        _iAvg = sumAbs / samples;
        _iPeak = maxSample;
        
        // Debug output
        float avgRaw = sumRaw / samples;
        Serial.print("Raw ADC avg: ");
        Serial.print(avgRaw);
        Serial.print(", offset-corrected avg: ");
        Serial.print(avgRaw - _zeroOffset);
        Serial.print(", min current: ");
        Serial.print(minSample, 4);
        Serial.print("A, max current: ");
        Serial.print(maxSample, 4);
        Serial.println("A");
    }

    if (zeroCrossCount > 1) { // Need at least 2 crossings to calculate frequency
        float avgPeriod = (float)periodSum / zeroCrossCount;
        _frequency = 1e6 / avgPeriod; // Convert microseconds to Hz
    } else {
        _frequency = 0;
    }
}

float SCT013::getIrms() const { return _irms; }
float SCT013::getIAvg() const { return _iAvg; }
float SCT013::getIPeak() const { return _iPeak; }
float SCT013::getFrequency() const { return _frequency; }
float SCT013::getPeakCurrent() const { return _iPeak; }
float SCT013::getAvgCurrent() const { return _iAvg; }

float SCT013::readCurrentSample() {
    float sampleV = analogRead(_pin);
    sampleV -= _zeroOffset;
    return (sampleV * _vRef / _adcMax) * _calibration;
}

void SCT013::recalibrate() {
    Serial.println("SCT013: Starting manual recalibration for voltage divider circuit...");
    
    // Same calibration logic as constructor, optimized for voltage divider
    float sum = 0;
    const int calibrationSamples = 3000;
    
    Serial.print("Taking ");
    Serial.print(calibrationSamples);
    Serial.println(" calibration samples with extended settling...");
    
    // Extended settling for filter capacitor
    delay(500);
    
    // Take throwaway samples to ensure circuit stability
    for (int i = 0; i < 100; i++) {
        analogRead(_pin);
        delayMicroseconds(300);
    }
    
    delay(100); // Additional settling
    
    for (int i = 0; i < calibrationSamples; i++) {
        sum += analogRead(_pin);
        delayMicroseconds(300);
    }
    
    float oldOffset = _zeroOffset;
    _zeroOffset = sum / calibrationSamples;
    
    Serial.print("Recalibration complete. Old offset: ");
    Serial.print(oldOffset);
    Serial.print(" (");
    Serial.print(oldOffset * _vRef / _adcMax, 4);
    Serial.print("V), New offset: ");
    Serial.print(_zeroOffset);
    Serial.print(" (");
    Serial.print(_zeroOffset * _vRef / _adcMax, 4);
    Serial.println("V)");
    
    // Check if offset is reasonable for voltage divider circuit
    float expectedOffset = _adcMax / 2.0; // Should be ~1.65V for 3.3V system
    float deviation = fabs(_zeroOffset - expectedOffset) / expectedOffset;
    
    Serial.print("Expected center: ");
    Serial.print(expectedOffset);
    Serial.print(" (");
    Serial.print(expectedOffset * _vRef / _adcMax, 3);
    Serial.print("V), Deviation: ");
    Serial.print(deviation * 100, 1);
    Serial.println("%");
    
    if (deviation > 0.05) { // Tighter tolerance for voltage divider circuits
        Serial.print("WARNING: Zero offset deviates ");
        Serial.print(deviation * 100, 1);
        Serial.println("% from expected center (check voltage divider resistors)");
    }
}

void SCT013::checkCircuitHealth() {
    Serial.println("=== SCT013 Circuit Health Check ===");
    
    // Take multiple readings over time to check stability
    const int numReadings = 10;
    const int delayBetween = 100; // ms
    
    Serial.println("Taking stability readings...");
    float readings[numReadings];
    float sum = 0;
    
    for (int i = 0; i < numReadings; i++) {
        readings[i] = analogRead(_pin);
        sum += readings[i];
        Serial.print("Reading ");
        Serial.print(i+1);
        Serial.print(": ");
        Serial.print(readings[i]);
        Serial.print(" (");
        Serial.print(readings[i] * _vRef / _adcMax, 3);
        Serial.println("V)");
        delay(delayBetween);
    }
    
    float average = sum / numReadings;
    float variance = 0;
    
    // Calculate variance
    for (int i = 0; i < numReadings; i++) {
        float diff = readings[i] - average;
        variance += diff * diff;
    }
    variance /= numReadings;
    float stdDev = sqrt(variance);
    
    Serial.print("Average: ");
    Serial.print(average);
    Serial.print(" (");
    Serial.print(average * _vRef / _adcMax, 3);
    Serial.println("V)");
    
    Serial.print("Standard Deviation: ");
    Serial.print(stdDev);
    Serial.print(" (");
    Serial.print(stdDev * _vRef / _adcMax, 4);
    Serial.println("V)");
    
    // Expected values for voltage divider circuit
    float expectedADC = _adcMax / 2.0;
    float expectedVoltage = _vRef / 2.0;
    
    Serial.print("Expected center: ");
    Serial.print(expectedADC);
    Serial.print(" (");
    Serial.print(expectedVoltage, 3);
    Serial.println("V)");
    
    float offsetError = fabs(average - expectedADC);
    float offsetErrorPercent = (offsetError / expectedADC) * 100;
    
    Serial.print("Offset error: ");
    Serial.print(offsetError);
    Serial.print(" (");
    Serial.print(offsetErrorPercent, 2);
    Serial.println("%)");
    
    // Analysis
    if (stdDev > 5.0) {
        Serial.println("WARNING: High noise detected - check power supply and grounding");
    }
    
    if (offsetErrorPercent > 5.0) {
        Serial.println("WARNING: Large offset error - check voltage divider resistors");
    }
    
    if (offsetErrorPercent > 2.0 && stdDev < 2.0) {
        Serial.println("INFO: Stable but offset - resistor tolerance or temperature drift");
    }
    
    if (offsetErrorPercent < 2.0 && stdDev < 2.0) {
        Serial.println("GOOD: Circuit appears healthy");
    }
    
    Serial.println("=== End Health Check ===");
}