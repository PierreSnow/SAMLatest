#include "LKTechWithBrake.h"
#include "utils/log/log.h"
#include <iostream>
#include <algorithm>
#include <cmath>

LKTechWithBrake::LKTechWithBrake(std::string name,
                               std::string socketName,
                               uint8_t motorId,
                               bool brakeInitStatus)
    : LKTechActuator(name, socketName, motorId)
{
    _menu->add_item("b", "Toggle brake", [this](std::string) { setBrake(!b_isBrakeOn_); });
    _menu->add_item("rb", "Read brake status", [this](std::string) { std::cout << readBrakeStatus() << std::endl; });

    readBrakeStatus();
    if (b_isBrakeOn_ != brakeInitStatus) {
        setBrake(!b_isBrakeOn_);
    }
}

void LKTechWithBrake::setBrake(bool on)
{
    uint8_t byteSeq[8] = {0x8C, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    if (on) {
        byteSeq[1] = 0x00;
    }
    sendCommand(byteSeq);
    b_isBrakeOn_ = on;
}

bool LKTechWithBrake::readBrakeStatus()
{
    bool res = false;

    uint8_t byteSeq[8] = {0x8C, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    int ans = sendCommand(byteSeq);
    res = (ans % 2 == 0);
    b_isBrakeOn_ = res;

    return res;
}
