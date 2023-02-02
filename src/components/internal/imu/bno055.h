#ifndef BNO055_H
#define BNO055_H

#include <stdint.h>

class BNO055 {

public:
    BNO055(const char* deviceName, uint8_t i2cAddress);
    ~BNO055();

    void getQuat(double* quat);

private:
    int i2cPort_;
    uint8_t _dev_address;
    uint8_t _deviceID;
};

#endif // BNO055_H
