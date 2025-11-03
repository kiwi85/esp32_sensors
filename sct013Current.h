#ifndef SCT013CURRENT_H
#define SCT013CURRENT_H
#include <Arduino.h>

class SCT013 {
public:
    enum Model {
        SCT013_000,  // 100A : 50mA (no internal burden)
        SCT013_010,  // 10A : 1V
        SCT013_015,  // 15A : 1V
        SCT013_020,  // 20A : 1V
        SCT013_025,  // 25A : 1V
        SCT013_030,  // 30A : 1V
        SCT013_050,  // 50A : 1V
        SCT013_100   // 100A : 1V
    };

    SCT013(uint8_t pin, Model model, float vRef = 5.0, uint8_t adcBits = 10);
    SCT013(uint8_t pin, float calibration, float vRef = 5.0, uint8_t adcBits = 10);

    void begin();

    void sample(unsigned long durationMs = 1000);

    float getIrms() const;
    float getIAvg() const;
    float getIPeak() const;
    
    // Force recalibration of zero offset
    void recalibrate();
    
    // Check voltage divider circuit health
    void checkCircuitHealth();
    float getFrequency() const;
    float getPeakCurrent() const;
    float getAvgCurrent() const;

    float getCalibration() const;
    void setCalibration(float calibration);
    float readCurrentSample();
private:
    uint8_t _pin;
    float _calibration;
    float _vRef;
    uint16_t _adcMax;

    float _irms;
    float _frequency;
    float _iPeak;
    float _iAvg;

    float _zeroOffset;

    
    void setupCalibration(Model model);
};

#endif
