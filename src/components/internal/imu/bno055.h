#ifndef BNO055_H
#define BNO055_H

#include <stdint.h>

class BNO055 {
public:
    static constexpr uint8_t i2cAddr1 = 0x28, i2cAddr2 = 0x29;  // Two valid I2C addresses

    BNO055(const char* deviceName, uint8_t i2cAddress);
    ~BNO055();

    bool initDevice();
    void getQuat(double* quat);

private:
    int i2cPort_;
    uint8_t deviceAddr_;  // I2C address, one of two possible values

    uint8_t chipId_;
    uint8_t pageId_;
    uint8_t bootloaderRevId_;
    uint16_t softwareRevId_;

    uint8_t mode_;
};

#endif // BNO055_H
