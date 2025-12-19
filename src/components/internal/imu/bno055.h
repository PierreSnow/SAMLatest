#ifndef BNO055_H
#define BNO055_H

#include <stdint.h>
#include <string>

class BNO055 {
public:
    // Two valid I2C addresses depending on state of pin
    static const uint8_t c_i2cAddr1 = 0x28, c_i2cAddr2 = 0x29;
    // Max number of attempts to configure axes
    static const int c_maxAttempts = 3;

    BNO055(const char* deviceName, uint8_t i2cAddress);
    ~BNO055();

    bool initDevice(bool useExternalClock=false, uint8_t axesMapVal=0x24, uint8_t axesSignsVal=0x03);
    bool resetDevice(std::string args);
    bool setAxesTransform(uint8_t mapVal, uint8_t signsVal);
    void parseAxesArgs(std::string args, uint8_t values[]);

    void showDeviceIds();
    void showCalibStatus();
    void showUnits();

    void getQuat(double* quat);
    void getEuler(double* euler);
    void getGyr(double* gyr);
    void getMag(double* mag);
    void getAcc(double* acc);

    void readRegister(std::string arg);

private:
    int i2cPort_;
    uint8_t deviceAddr_;  // I2C address, one of two possible values

    // Read-only values identifying the device's components
    uint8_t chipId_;
    uint8_t accelRevId_;
    uint8_t magRevId_;
    uint8_t gyroRevId_;
    uint8_t bootloaderRevId_;
    uint16_t softwareRevId_;

};

#endif // BNO055_H
