#include "bno055.h"
#include "utils/log/log.h"
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <cstring>
#include <iostream>

extern "C" {
#include <i2c/smbus.h>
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

bool BNO055::initDevice(bool useExternalClock, uint8_t axesMapVal, uint8_t axesSignsVal)
{
    // Bytes to either read from or write into a register
    uint8_t regRead, regWrite;
    int comRes;  // Result of reading operation (-1 means communication failed)

    // CHECK PAGE ZERO - Register at 0x07
    regRead = i2c_smbus_read_byte_data(i2cPort_, 0x07);
    // All the registers we need to access are on page zero
    if ((regRead & 0x01) != 0x00) {
        comRes = i2c_smbus_write_byte_data(i2cPort_, 0x07, 0x00);
        if (comRes < 0) {
            printf("BNO - Failed to set page. Previous value: %u\n", regRead);
            return false; }
    }

    // READ ID - Registers spanning the 0x00 - 0x06 range
    chipId_ = i2c_smbus_read_byte_data(i2cPort_, 0x00);           // Chip id
    accelRevId_ = i2c_smbus_read_byte_data(i2cPort_, 0x01);       // Accelerometer revision id
    magRevId_ = i2c_smbus_read_byte_data(i2cPort_, 0x02);         // Magnetometer revision id
    gyroRevId_ = i2c_smbus_read_byte_data(i2cPort_, 0x03);        // Gyroscope revision id
    softwareRevId_ = i2c_smbus_read_word_data(i2cPort_, 0x04);    // Software revision id (2 bytes)
    bootloaderRevId_ = i2c_smbus_read_byte_data(i2cPort_, 0x06);  // Boot loader revision id

    // SET CONFIG MODE - Register at Ox3D
    regRead = i2c_smbus_read_byte_data(i2cPort_, 0x3D);
    // Mode is stored in four least significant bits, save rest of register to avoid overwriting
    uint8_t restModeReg = regRead & 0xF0;
    if ((regRead & 0x0F) != 0x00) {
        comRes = i2c_smbus_write_byte_data(i2cPort_, 0x3D, restModeReg);  // Preserve other four bits
        if (comRes < 0) {
            std::cout << "BNO - Failed to switch to config mode" << std::endl;
            return false; }
        // Switching to config mode takes 25ms
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }

    // SET AXES MAPPING - Register at 0x41
    regRead = i2c_smbus_read_byte_data(i2cPort_, 0x41);
    // Values of six least significant bits determine axes mapping
    regWrite = (axesMapVal & 0x3F) | (regRead & 0xC0);  // Preserve other two bits
    // Default value is 0x24
    bool isAxesConfigOk = false;
    int nAttempts = 0;
    while (!isAxesConfigOk && nAttempts < c_maxAttempts) {
        comRes = i2c_smbus_write_byte_data(i2cPort_, 0x41, regWrite);
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
        // Check if write operation was successful
        regRead = i2c_smbus_read_byte_data(i2cPort_, 0x41);
        isAxesConfigOk = (comRes >= 0 && (regRead & 0x3F) == (axesMapVal & 0x3F));
        nAttempts++;
    }
    if (!isAxesConfigOk) {
        printf("BNO - Failed to set axes mapping. Previous value: %u\n", regRead & 0x3F);
        return false; }

    // SET AXES SIGNS - Register at 0x42
    regRead = i2c_smbus_read_byte_data(i2cPort_, 0x42);
    // Values of three least significant bits determine axes signs
    regWrite = (axesSignsVal & 0x07) | (regRead & 0xF8);  // Preserve other five bits
    // Default value is 0x00
    isAxesConfigOk = false;
    nAttempts = 0;
    while (!isAxesConfigOk && nAttempts < c_maxAttempts) {
        comRes = i2c_smbus_write_byte_data(i2cPort_, 0x42, regWrite);
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
        regRead = i2c_smbus_read_byte_data(i2cPort_, 0x42);
        isAxesConfigOk = (comRes >= 0 && (regRead & 0x07) == (axesSignsVal & 0x07));
        nAttempts++;
    }
    if (!isAxesConfigOk) {
        printf("BNO - Failed to set axes signs. Previous value: %u\n", regRead & 0x07);
        return false; }

    // SET CLOCK - Register at 0x3F
    if (useExternalClock)
    {
        regRead = i2c_smbus_read_byte_data(i2cPort_, 0x3F);
        regWrite = 0x80 | (regRead & 0x7F);  // Preserve other seven bits
        comRes = i2c_smbus_write_byte_data(i2cPort_, 0x3F, regWrite);
        if (comRes < 0) {
            std::cout << "BNO - Failed to set clock" << std::endl;
            return false; }
        // External clock configuration takes at least 600ms
        std::this_thread::sleep_for(std::chrono::milliseconds(600));
        // After this delay, periodically read status bit until it is cleared
        bool isStatusBitCleared = false;
        nAttempts = 0;
        while (!isStatusBitCleared && nAttempts < c_maxAttempts) {
            regRead = i2c_smbus_read_byte_data(i2cPort_, 0x38);
            isStatusBitCleared = (regRead & 0x01) == 0;  // Check least significant bit only
            nAttempts++;
            std::this_thread::sleep_for(std::chrono::milliseconds(75));
        }
        // When clock configuration is over, check if it succeeded
        regRead = i2c_smbus_read_byte_data(i2cPort_, 0x3F);
        if ((regRead & 0x80) >> 7 != 1) {  // Check most significant bit only
            std::cout << "BNO - Failed to configure clock" << std::endl;
            return false; }
    }

    // CHANGE MODE - Register at 0x3D
    // As device is already in config mode, set it directly to IMU mode
    regWrite = 0x08 | restModeReg;  // Preserve other four bits
    comRes = i2c_smbus_write_byte_data(i2cPort_, 0x3D, regWrite);
    if (comRes < 0) {
        std::cout << "BNO - Failed to switch to IMU mode" << std::endl;
        return false; }
    // Switching from config mode to IMU mode takes 600ms
    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    // IMU mode performs sensor fusion on accelerometer and gyroscope outputs
    // to compute relative orientation

    // By default at power on, the device should
    // - run in normal power mode
    // - output Euler angles in degrees, acceleration in m/s²,
    //   rotation velocity in °/s, magnetic field intensity in microTesla
    // - follow Android orientation definition

    // Debug info
    std::cout << "BNO - Debug: ";
    for (int i = 0; i < 3; i++) {
        regRead = i2c_smbus_read_byte_data(i2cPort_, 0x07);
        std::cout << (int) regRead << " ";
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    std::cout << std::endl;

    return true;
}

bool BNO055::resetDevice(std::string args)
{
    // READ SYSTEM TRIGGERS - Register at 0x3F
    uint8_t regRead = i2c_smbus_read_byte_data(i2cPort_, 0x3F);
    uint8_t regWrite = 0x20 | (regRead & 0xDF);  // Preserve other seven bits
    int comRes = i2c_smbus_write_byte_data(i2cPort_, 0x3F, regWrite);
    if (comRes < 0) {
        std::cout << "BNO - Failed to trigger system reset" << std::endl;
        return false; }

    std::this_thread::sleep_for(std::chrono::milliseconds(700));

    // Parse command line arguments
    bool keepParsing = true;
    int argIndex = 0;
    uint8_t argValues[2] = {0x24, 0x03};  // Default values
    std::string substring = args;
    while (keepParsing) {
        uint32_t nextPos = substring.find_first_of(' ');  // Arguments are separated by spaces
        try {
            argValues[argIndex] = stoi(substring.substr(0, nextPos));
        } catch (std::invalid_argument&) {
            nextPos = std::string::npos;
        }
        // Keep parsing until the third argument or an invalid argument is found
        if ((++argIndex < 2) && (nextPos < substring.size())) {
            substring = substring.substr(nextPos + 1, std::string::npos);
        } else {
            keepParsing = false;
        }
    }

    return initDevice(true, argValues[0], argValues[1]);
}

void BNO055::showDeviceIds()
{
    printf("Chip: %u\tBL: %u\tSW: %u\n",
           chipId_,
           bootloaderRevId_,
           softwareRevId_);
    printf("Gyr: %u\tAcc: %u\tMag: %u\n",
           gyroRevId_,
           accelRevId_,
           magRevId_);
}

void BNO055::showCalibStatus()
{
    // READ CALIBRATION STATUS - Register at 0x35
    uint8_t regVal = i2c_smbus_read_byte_data(i2cPort_, 0x35);
    printf("Sys: %u\tGyr: %u\tAcc: %u\tMag: %u\n",
           (regVal & 0xC0) >> 6,
           (regVal & 0x30) >> 4,
           (regVal & 0x0C) >> 2,
           regVal & 0x03);
}

void BNO055::showUnits()
{
    // READ UNIT SELECTION - Register at 0x3B
    uint8_t regVal = i2c_smbus_read_byte_data(i2cPort_, 0x3B);
    printf("Ori: %u\tEul: %u\tGyr: %u\tAcc: %u\n",
           (regVal & 0x80) >> 7,
           (regVal & 0x04) >> 2,
           (regVal & 0x02) >> 1,
           regVal & 0x01);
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
        eulerReg = eulerRegStart + 2 * i;
        eulerValUnsigned = i2c_smbus_read_word_data(i2cPort_, eulerReg);
        eulerValSigned = static_cast<int16_t>(eulerValUnsigned);
        euler[i] = eulerValSigned * unitFactor;
    }
}

void BNO055::getGyr(double* gyr)
{
    // Gyroscope measurements are stored in registers spanning the 0x14 - 0x19 range
    const int gyrRegStart = 0x14;
    // Scale factor to convert integer values into degrees per second (default unit)
    const double unitFactor = 1. / 16.;

    uint8_t gyrReg;
    uint16_t gyrValUnsigned;
    int16_t gyrValSigned;

    for (int i = 0; i < 3; i++) {
        gyrReg = gyrRegStart + 2 * i;
        gyrValUnsigned = i2c_smbus_read_word_data(i2cPort_, gyrReg);
        gyrValSigned = static_cast<int16_t>(gyrValUnsigned);
        gyr[i] = gyrValSigned * unitFactor;
    }
}

void BNO055::getMag(double* mag)
{
    // Magnetometer measurements are stored in registers spanning the 0x0E - 0x13 range
    const int magRegStart = 0x0E;
    // Scale factor to convert integer values to microTesla (default unit)
    const double unitFactor = 1. / 16.;

    uint8_t magReg;
    uint16_t magValUnsigned;
    int16_t magValSigned;

    for (int i = 0; i < 3; i++) {
        magReg = magRegStart + 2 * i;
        magValUnsigned = i2c_smbus_read_word_data(i2cPort_, magReg);
        magValSigned = static_cast<int16_t>(magValUnsigned);
        mag[i] = magValSigned * unitFactor;
    }
}

void BNO055::getAcc(double* acc)
{
    // Accelerometer measurements are stored in registers spanning the 0x08 - 0x0D range
    const int accRegStart = 0x08;
    // Scale factor to convert integer values to m/s² (default unit)
    const double unitFactor = 0.01;

    uint8_t accReg;
    uint16_t accValUnsigned;
    int16_t accValSigned;

    for (int i = 0; i < 3; i++) {
        accReg = accRegStart + 2 * i;
        accValUnsigned = i2c_smbus_read_word_data(i2cPort_, accReg);
        accValSigned = static_cast<int16_t>(accValUnsigned);
        acc[i] = accValSigned * unitFactor;
    }
}

void BNO055::readRegister(std::string arg)
{
    uint8_t reg;
    try {
        reg = std::stoi(arg);
    } catch (std::invalid_argument&) {
        reg = 0x07;
    }
    uint8_t regVal = i2c_smbus_read_byte_data(i2cPort_, reg);
    printf("Register 0x%X: %u\n", reg, regVal);
}
/////////////////////////////////////
///////// NEW OWN FUNCTIONS /////////
/////////////////////////////////////

void BNO055::tare()
{
    double sum_w = 0.0, sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
    const int num_samples = 50; // 50 samples at 20ms = 1 second of data
    double q_first[4];

    printf("BNO055: Taring... Please hold still.\n");

    for (int i = 0; i < num_samples; ++i) {
        double q_current[4];
        getQuat(q_current);

        // Store the very first sample to compare against
        if (i == 0) {
            q_first[0] = q_current[0];
            q_first[1] = q_current[1];
            q_first[2] = q_current[2];
            q_first[3] = q_current[3];
        } 
        else {
            // Check for quaternion hemisphere flip to prevent averaging to zero
            double dot = q_first[0]*q_current[0] + q_first[1]*q_current[1] + 
                         q_first[2]*q_current[2] + q_first[3]*q_current[3];
            
            // If dot product is negative, they are on opposite hemispheres. 
            // Negate the current quaternion to align it before summing.
            if (dot < 0.0) {
                q_current[0] = -q_current[0];
                q_current[1] = -q_current[1];
                q_current[2] = -q_current[2];
                q_current[3] = -q_current[3];
            }
        }

        // Add to the running total
        sum_w += q_current[0];
        sum_x += q_current[1];
        sum_y += q_current[2];
        sum_z += q_current[3];

        // Wait 20ms to poll at 50Hz
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    // Calculate the arithmetic mean
    sum_w /= num_samples;
    sum_x /= num_samples;
    sum_y /= num_samples;
    sum_z /= num_samples;

    // The averaged quaternion MUST be normalized to return it to the unit sphere
    double norm = std::sqrt(sum_w*sum_w + sum_x*sum_x + sum_y*sum_y + sum_z*sum_z);
    
    if (norm > 0.0) {
        sum_w /= norm;
        sum_x /= norm;
        sum_y /= norm;
        sum_z /= norm;
    } else {
        // Fallback safety in case of bizarre sensor failure during tare
        sum_w = 1.0; sum_x = 0.0; sum_y = 0.0; sum_z = 0.0; 
    }

    // Finally, store the conjugate (inverse) of the averaged baseline
    q_calib_inv_[0] =  sum_w; 
    q_calib_inv_[1] = -sum_x; 
    q_calib_inv_[2] = -sum_y; 
    q_calib_inv_[3] = -sum_z;

    printf("BNO055: Tare complete.\n");
}
void BNO055::getQuat_Tared(double* quat)
{
    double quat_raw[4];
    getQuat(quat_raw);
    
    // Create local variables for readability and slight memory access speedup
    double aw = q_calib_inv_[0];
    double ax = q_calib_inv_[1];
    double ay = q_calib_inv_[2];
    double az = q_calib_inv_[3];
    
    double bw = quat_raw[0];
    double bx = quat_raw[1];
    double by = quat_raw[2];
    double bz = quat_raw[3];
    
    // Multiply: q_tared = q_calib_inv_ * quat_raw
    quat[0] = aw*bw - ax*bx - ay*by - az*bz; // w
    quat[1] = aw*bx + ax*bw + ay*bz - az*by; // x
    quat[2] = aw*by - ax*bz + ay*bw + az*bx; // y
    quat[3] = aw*bz + ax*by - ay*bx + az*bw; // z
}