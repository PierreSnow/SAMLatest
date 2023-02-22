#include "bno055.h"
#include "utils/log/log.h"
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
//#include <termios.h>
#include <unistd.h>
#include <cstring>

extern "C" {
#include <i2c/smbus.h>
}

inline uint8_t lowByte(uint16_t word)
{
    return static_cast<uint8_t>(word & 0xFF);
}
inline uint8_t highByte(uint16_t word)
{
    return static_cast<uint8_t>(word >> 8);
}
inline uint16_t word(uint8_t highB, uint8_t lowB)
{
    return static_cast<uint16_t>((highB << 8) | lowB);
}

BNO055::BNO055(const char* deviceName, uint8_t i2cAddress)
{
    i2cPort_ = open(deviceName, O_RDWR);
    if (i2cPort_ == -1) {
        critical() << "BNO055 ERROR : Failed to open I2C device " << deviceName << ". Error " << errno << ": " << strerror(errno);
    } else {
        debug() << "### BNO055 : Open device " << deviceName;
    }
    if (ioctl(i2cPort_, I2C_SLAVE, i2cAddress) == -1) {
        critical() << "BNO055 ERROR : Failed to set address " << i2cAddress << ". Error " << errno << ": " << strerror(errno);
    }
}

BNO055::~BNO055()
{
    if (i2cPort_ != -1) {
        close(i2cPort_);
    }
}

bool BNO055::initDevice()
{
    // SET PAGE ZERO - Register at 0x07
    int comRes = i2c_smbus_write_byte_data(i2cPort_, 0x07, 0);
    if (comRes < 0)
        return false;
    // All the registers we need to access here are on page zero

    // READ ID - Page zero, registers spanning the 0x00 - 0x06 range
    chipId_ = i2c_smbus_read_byte_data(i2cPort_, 0x00);           // Chip id
    accelRevId_ = i2c_smbus_read_byte_data(i2cPort_, 0x01);       // Accelerometer revision id
    magRevId_ = i2c_smbus_read_byte_data(i2cPort_, 0x02);         // Magnetometer revision id
    gyroRevId_ = i2c_smbus_read_byte_data(i2cPort_, 0x03);        // Gyroscope revision id
    softwareRevId_ = i2c_smbus_read_word_data(i2cPort_, 0x04);    // Software revision id (2 bytes)
    bootloaderRevId_ = i2c_smbus_read_byte_data(i2cPort_, 0x06);  // Boot loader revision id
    // Check page id (should be zero, as previously written)
    pageId_ = i2c_smbus_read_byte_data(i2cPort_, 0x07);

    // SET MODE - Page zero, register at 0x3D
    // Read current mode (config mode is default at power on)
    uint8_t regVal = i2c_smbus_read_byte_data(i2cPort_, 0x3D);
    mode_ = regVal & 0x0F;            // Value is stored on four least significant bits of register
    uint8_t restReg = regVal & 0xF0;  // Save other four bits of register to avoid overwriting
    // Check if current mode is IMU (value 0x08)
    if (mode_ != 0x08)
    {
        // To set device to IMU mode, first switch to config mode (0x00) if needed
        if (mode_ != 0x00)
        {
            comRes = i2c_smbus_write_byte_data(i2cPort_, 0x3D, restReg);  // Preserve other four bits
            if (comRes < 0)
                return false;
            // Switching to config mode requires a delay of 25ms
            std::this_thread::sleep_for(std::chrono::milliseconds(25));
            mode_ = 0x00;
        }
        // Then change to IMU mode
        regVal = restReg | 0x08;  // Preserve other four bits
        comRes = i2c_smbus_write_byte_data(i2cPort_, 0x3D, regVal);
        if (comRes < 0)
            return false;
        // Switching from config mode to IMU mode requires a delay of 600ms
        std::this_thread::sleep_for(std::chrono::milliseconds(600));
        mode_ = 0x08;
    }
    // IMU mode performs sensor fusion on accelerometer and gyroscope outputs
    // to compute relative orientation

    // By default at power on, the device should
    // - run in normal power mode
    // - output fusion data following Android orientation definition
    //   (relevant for Euler angles)

    return ((pageId_ == 0x00) && (mode_ = 0x08));
}

void BNO055::getQuat(double* quat)
{
    // Quaternion values are stored in registers spanning the 0x20 - 0x27 range
    const int quatRegStart = 0x20;
    // Scale factor to convert values into coordinates of a unitary quaternion
    const double unitFactor = 1. / 16384.;  // 2^-14
    // Coordinates are stored as double for inter-operability with other IMU devices

    uint8_t quatReg;
    uint16_t quatValUnsigned;
    int16_t quatValSigned;

    for (int i = 0; i < 4; i++) {
        // Bytes are read 2 by 2
        quatReg = quatRegStart + 2 * i;
        // A word (2 bytes) is read from registers as an unsigned value
        quatValUnsigned = i2c_smbus_read_word_data(i2cPort_, quatReg);
        // But a quaternion coordinate is signed
        quatValSigned = static_cast<int16_t>(quatValUnsigned);
        // Rescale coordinate value into unitary range
        quat[i] = quatValSigned * unitFactor;
        // Additionally, normalization of coordinates is performed later,
        // after the Eigen Quaternion object is created
    }
}
