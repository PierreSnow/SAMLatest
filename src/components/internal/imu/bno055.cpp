#include "bno055.h"
#include "utils/log/log.h"
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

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
}

BNO055::~BNO055()
{

}

void BNO055::getQuat(double* quat)
{

}