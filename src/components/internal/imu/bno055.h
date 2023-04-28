#ifndef BNO055_H
#define BNO055_H

#include <stdint.h>

class BNO055 {
public:
    // Two valid I2C addresses depending on state of pin
    static constexpr uint8_t s_i2cAddr1 = 0x28, s_i2cAddr2 = 0x29;

    BNO055(const char* deviceName, uint8_t i2cAddress);
    ~BNO055();

    bool initDevice(bool useExternalClock=false);
    bool resetDevice(bool useExternalClock=false);
    void getQuat(double* quat);
    void getEuler(double* euler);

private:
    int i2cPort_;
    uint8_t deviceAddr_;  // I2C address, one of two possible values

    uint8_t mode_;    // Operating mode of the device
    uint8_t pageId_;  // Current page of register map (zero or one)

    // Read-only values identifying the device's components
    uint8_t chipId_;
    uint8_t accelRevId_;
    uint8_t magRevId_;
    uint8_t gyroRevId_;
    uint8_t bootloaderRevId_;
    uint16_t softwareRevId_;

};

#endif // BNO055_H
