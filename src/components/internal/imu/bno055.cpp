#include "bno055.h"
#include "utils/log/log.h"
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
//#include <termios.h>
#include <unistd.h>
#include <cstring>
#include <iostream>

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

bool BNO055::initDevice(bool useExternalClock)
{
    // SET PAGE ZERO - Register at 0x07
    int comRes = i2c_smbus_write_byte_data(i2cPort_, 0x07, 0x00);
    if (comRes < 0) {
        std::cout << "BNO - Failed to set page" << std::endl;
        return false; }
    // All the registers we need to access are on page zero

    // READ ID - Registers spanning the 0x00 - 0x06 range
    chipId_ = i2c_smbus_read_byte_data(i2cPort_, 0x00);           // Chip id
    accelRevId_ = i2c_smbus_read_byte_data(i2cPort_, 0x01);       // Accelerometer revision id
    magRevId_ = i2c_smbus_read_byte_data(i2cPort_, 0x02);         // Magnetometer revision id
    gyroRevId_ = i2c_smbus_read_byte_data(i2cPort_, 0x03);        // Gyroscope revision id
    softwareRevId_ = i2c_smbus_read_word_data(i2cPort_, 0x04);    // Software revision id (2 bytes)
    bootloaderRevId_ = i2c_smbus_read_byte_data(i2cPort_, 0x06);  // Boot loader revision id
    // Check page id (should be zero, as previously written)
    pageId_ = i2c_smbus_read_byte_data(i2cPort_, 0x07);
    /*if (pageId_ != 0x00) { @SM
        return false; }*/

    // SET CONFIG MODE - Register at Ox3D
    uint8_t regVal = i2c_smbus_read_byte_data(i2cPort_, 0x3D);
    mode_ = regVal & 0x0F;                // Value is stored on the four least significant bits
    uint8_t restModeReg = regVal & 0xF0;  // Save other four bits of register to avoid overwriting
    if (mode_ != 0x00)
    {
        comRes = i2c_smbus_write_byte_data(i2cPort_, 0x3D, restModeReg);  // Preserve other four bits
        if (comRes < 0) {
            std::cout << "BNO - Failed to set config mode" << std::endl;
            return false; }
        // Switching to config mode takes 25ms
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
        mode_ = 0x00;
    }

    // SET AXES MAPPING - Register at 0x41
    regVal = i2c_smbus_read_byte_data(i2cPort_, 0x41);
    // Values of six least significant bits determine axes mapping
    regVal = 0x24 | (regVal & 0xC0);  // Preserve other two bits
    // The setting 0x24 is the default axes mapping
    comRes = i2c_smbus_write_byte_data(i2cPort_, 0x41, regVal);
    if (comRes < 0) {
        std::cout << "BNO - Failed to set axes mapping" << std::endl;
        return false; }

    // SET AXES SIGNS - Register at 0x42
    regVal = i2c_smbus_read_byte_data(i2cPort_, 0x42);
    // Values of three least significant bits determine axes signs
    regVal = 0x04 | (regVal & 0xF8);  // Preserve other five bits
    // The setting 0x04 (invert sign of X only) was empirically found to
    // produce quaternions similar to those returned by the yellow xImu
    comRes = i2c_smbus_write_byte_data(i2cPort_, 0x42, regVal);
    if (comRes < 0) {
        std::cout << "BNO - Failed to set axes signs" << std::endl;
        return false; }

    // @SM Debug
    regVal = i2c_smbus_read_byte_data(i2cPort_, 0x41);
    std::cout << "After " << (int) (regVal & 0x3F);
    regVal = i2c_smbus_read_byte_data(i2cPort_, 0x42);
    std::cout << " " << (int) (regVal & 0x07) << std::endl;


    // SET CLOCK - Register at 0x3F
    if (useExternalClock)
    {
        regVal = i2c_smbus_read_byte_data(i2cPort_, 0x3F);
        regVal = 0x80 | (regVal & 0x7F);  // Preserve other seven bits
        comRes = i2c_smbus_write_byte_data(i2cPort_, 0x3F, regVal);
        if (comRes < 0) {
            std::cout << "BNO - Failed to set clock" << std::endl;
            return false; }
        // External clock configuration takes at least 600ms
        std::this_thread::sleep_for(std::chrono::milliseconds(600));
        // After this delay, periodically read status bit until it is cleared
        bool isStatusBitCleared = false;
        while (!isStatusBitCleared)
        {
            uint8_t regVal = i2c_smbus_read_byte_data(i2cPort_, 0x38);
            isStatusBitCleared = (regVal & 0x01) == 0;  // Check least significant bit only
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        // When clock configuration is over, check if it succeeded
        regVal = i2c_smbus_read_byte_data(i2cPort_, 0x3F);
        if ((regVal & 0x80) >> 7 != 1) {  // Check most significant bit only
            std::cout << "BNO - Failed to configure clock" << std::endl;
            return false; }
    }

    // CHANGE MODE - Register at 0x3D
    // As device is already in config mode, set it directly to IMU mode
    regVal = 0x08 | restModeReg;  // Preserve other four bits
    comRes = i2c_smbus_write_byte_data(i2cPort_, 0x3D, regVal);
    if (comRes < 0) {
        std::cout << "BNO - Failed to switch to IMU mode" << std::endl;
        return false; }
    // Switching from config mode to IMU mode takes 600ms
    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    mode_ = 0x08;
    // IMU mode performs sensor fusion on accelerometer and gyroscope outputs
    // to compute relative orientation

    // By default at power on, the device should
    // - run in normal power mode
    // - output Euler angles in degrees
    // - follow Android orientation definition

    // @SM Debug
    for (int i = 0; i < 3; i++) {
        uint8_t val = i2c_smbus_read_byte_data(i2cPort_, 0x07);
        std::cout << (int) val << std::endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    std::cout << std::endl;

    return (mode_ = 0x08);  // && (pageId_ == 0x00) @SM
}

bool BNO055::resetDevice(bool useExternalClock)
{
    // SYSTEM TRIGGERS - Register at 0x3F
    uint8_t regVal = i2c_smbus_read_byte_data(i2cPort_, 0x3F);
    regVal = 0x20 | (regVal & 0xDF);  // Preserve other seven bits
    int comRes = i2c_smbus_write_byte_data(i2cPort_, 0x3F, regVal);
    if (comRes < 0) {
        std::cout << "BNO - Failed to reset device" << std::endl;
        return false; }

    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    return initDevice(useExternalClock);
}

void BNO055::getQuat(double* quat)
{
    // Values are stored in registers spanning the 0x20 - 0x27 range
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
        // Additionally, normalization of coordinates is performed later
        // when an Eigen::Quaternion object is created
    }
}

void BNO055::getEuler(double* euler)
{
    // Euler angles are stored in registers spanning the 0x1A - 0x1F range
    const int eulerRegStart = 0x1A;
    // Scale factor to convert integer values into degrees (default unit)
    const double unitFactor = 1. / 16.;

    uint8_t eulerReg;
    uint16_t eulerValUnsigned;
    int16_t eulerValSigned;

    for (int i = 0; i < 3; i++) {
        // Bytes are read 2 by 2
        eulerReg = eulerRegStart + 2 * i;
        // A word (2 bytes) is read from registers as an unsigned value
        eulerValUnsigned = i2c_smbus_read_word_data(i2cPort_, eulerReg);
        // But an Euler angle is signed
        eulerValSigned = static_cast<int16_t>(eulerValUnsigned);
        // Rescale integer value into correct range
        euler[i] = eulerValSigned * unitFactor;
    }
}
