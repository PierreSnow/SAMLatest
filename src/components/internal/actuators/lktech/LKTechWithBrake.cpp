#include "LKTechWithBrake.h"
#include <iostream>

LKTechWithBrake::LKTechWithBrake(std::string socketName,
                                 uint8_t motorId,
                                 bool brakeInitStatus)
    : LKTechActuator(socketName, motorId)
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
    res = (sendCommand(byteSeq) % 2 == 0);
    b_isBrakeOn_ = res;

    return res;
}

void LKTechWithBrake::setVelocity(double vel)
{
    if (b_isBrakeOn_ && vel != 0.) {
        setBrake(false);
    }
    LKTechActuator::setVelocity(vel);
}

void LKTechWithBrake::setCurrent(double curr)
{
    if (b_isBrakeOn_ && curr != 0.) {
        setBrake(false);
    }
    LKTechActuator::setCurrent(curr);
}

void LKTechWithBrake::setGoal(double goal, double vel)
{
    if (b_isBrakeOn_) {
        setBrake(false);
    }
    LKTechActuator::setGoal(goal, vel);
}
