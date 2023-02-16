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
    // READ ID
    // Write default page as zero
    int comRes = i2c_smbus_write_byte_data(i2cPort_, 0x07, 0);
    if (comRes < 0)
        return false;

    // Read various values from page zero registers
    chipId_ = i2c_smbus_read_byte_data(i2cPort_, 0x00);           // Chip id
    // Skip ids for magneto-, gyro- and accelerometer revisions (0x01 through 0x03)
    softwareRevId_ = i2c_smbus_read_word_data(i2cPort_, 0x04);    // Software revision id (2 bytes)
    bootloaderRevId_ = i2c_smbus_read_byte_data(i2cPort_, 0x06);  // Boot loader revision id
    pageId_ = i2c_smbus_read_byte_data(i2cPort_, 0x07);           // Page id
    // Should be zero, as previously written

    // SET MODE
    // Read current mode from page zero register
    uint8_t regVal = i2c_smbus_read_byte_data(i2cPort_, 0x3D);
    mode_ = regVal & 0x0F;            // Value is stored on four least significant bits of register
    uint8_t restReg = regVal & 0xF0;  // Save other four bits of register to avoid overwriting
    // Check if device is already in IMU mode (0x08)
    if (mode_ != 0x08)
    {
        // To set device to IMU mode, first switch to config mode (0x00) if needed
        if (mode_ != 0x00)
        {
            comRes = i2c_smbus_write_byte_data(i2cPort_, 0x3D, restReg);
            // Switching to config mode requires a delay of 25ms
            std::this_thread::sleep_for(std::chrono::milliseconds(25));
            if (comRes < 0)
                return false;
        }
        // Then change to IMU mode
        regVal = restReg | 0x08;  // Preserve other four bits of register
        comRes = i2c_smbus_write_byte_data(i2cPort_, 0x3D, regVal);
        // Switching from config mode to IMU mode requires a delay of 600ms
        std::this_thread::sleep_for(std::chrono::milliseconds(600));
    }

    // By default at power on, the device should
    // - run in normal power mode
    // - output fusion data following Android orientation definition
    // (relevant for Euler angles)

    return (comRes >= 0);
}

void BNO055::getQuat(double* quat)
{
    // Quaternion values are stored in registers spanning the 0x20 - 0x27 range
    const int quatRegister = 0x20;
    uint8_t regAddr;
    uint16_t quatValUnsigned;
    int16_t quatValSigned;

    for (int i = 0; i < 4; i++) {
        // Bytes are read 2 by 2
         regAddr = quatRegister + 2 * i;
        // A word read from registers is an unsigned value
        quatValUnsigned = i2c_smbus_read_word_data(i2cPort_, regAddr);
        // But a quaternion coordinate is signed
        quatValSigned = static_cast<int16_t>(quatValUnsigned);
        // Store it as double for inter-operability with other IMU devices
        quat[i] = quatValSigned;
        // Normalization of coordinates in the [-1, 1] range is done later,
        // after the Eigen Quaternion object is created
    }
}
