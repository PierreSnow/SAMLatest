#include "LKTechActuator.h"
#include <iostream>
#include <sstream>
#include <algorithm>
#include <cmath>

LKTechActuator::LKTechActuator(std::string socketName,
                               uint8_t motorId)  // ID is set with 3 switches on back of motor
    : MenuUser("", "", [this]() { stopActuator(); })
    , cobId_(0x140 + motorId)
    , sockName_(socketName)
{
    sock_ = CanFactory::getSocket(socketName);

    _menu->add_item("ra", "Read angular position", [this](std::string) { updateSensorData(); std::cout << pos_ << "°" << std::endl; });
    _menu->add_item("re", "Read encoder", [this](std::string) { updateSensorData(); std::cout << enc_ << std::endl; });
    _menu->add_item("rv", "Read velocity", [this](std::string) { updateSensorData(); std::cout << vel_ << "°/s" << std::endl; });
    _menu->add_item("rc", "Read current", [this](std::string) { updateSensorData(); std::cout << curr_ << "mA" << std::endl; });

    _menu->add_item("z", "Set zero", [this](std::string) { setZero(); });
    _menu->add_item("s", "Stop", [this](std::string) { stopActuator(); });
    _menu->add_item("r", "Release", [this](std::string) { release(); });
    _menu->add_item("c", "Set current (mA)",
                    [this](std::string arg) { if (arg.length() == 0) arg = "0"; setCurrent(std::stod(arg)); });
    _menu->add_item("v", "Set velocity (°/s)",
                    [this](std::string arg) { if (arg.length() == 0) arg = "0"; setVelSafe(std::stod(arg)); });
    _menu->add_item("vu", "Set velocity UNSAFE (°/s)",
                    [this](std::string arg) { if (arg.length() == 0) arg = "0"; setVelocity(std::stod(arg)); });

    std::shared_ptr<MenuBackend> debugSubmenu = std::make_shared<MenuBackend>("debug", "Debug features");
    debugSubmenu->add_item("reset", "Reset internal controller", [this](std::string) { resetDevice(); });
    debugSubmenu->add_item("cmd", "Send CAN command", [this](std::string arg) { sendCmdRaw(arg); });
    debugSubmenu->add_item("rcnt", "Reset rev counter", [this](std::string) { resetRevCounter(); });
    debugSubmenu->add_item("mla", "Read multi loop angle", [this](std::string) { std::cout << getMultiLoopAngle() << std::endl; });
    _menu->add_item(debugSubmenu);
}

LKTechActuator::~LKTechActuator()
{
}

double LKTechActuator::getPosFromEnc(int enc)
{
    int delta = (enc - encMinPos_) * encSign_;
    if (delta < 0) {
        delta += encResolution_;
    }

    return delta / incsPerDeg_ + minPos_;
}

void LKTechActuator::setVelocity(double vel)  // [°/s]
{
    uint8_t byteSeq[8] = {0xA2, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    double absVel = std::min(fabs(vel), maxVel_);
    // Velocity must be expressed as absolute angular
    // velocity of motor shaft (before gearhead)
    // Conversion: 100 LSB = 1°/s
    int cmdVel = static_cast<int>(round(100. * gearRatio_ * copysign(absVel, vel * encSign_)));
    byteSeq[4] = cmdVel & 0xFF;
    byteSeq[5] = (cmdVel >> 8) & 0xFF;
    byteSeq[6] = (cmdVel >> 16) & 0xFF;
    byteSeq[7] = (cmdVel >> 24) & 0xFF;

    sendCommand(byteSeq);
}

void LKTechActuator::setCurrent(double curr)  // [mA] ?
{
    uint8_t byteSeq[8] = {0xA1, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    double absCurr = std::min(fabs(curr), 2048.);
    // Conversion: 2048 LSB = 33000 mA
    int16_t cmdCurr = static_cast<int16_t>(round(2048. / 33000. * copysign(absCurr, curr * encSign_)));
    byteSeq[4] = cmdCurr & 0xFF;
    byteSeq[5] = (cmdCurr >> 8) & 0xFF;

    /*int absCurr = abs(static_cast<int>(round(curr)));
    uint8_t highByte = (absCurr >> 8) & 0xFF;
    uint8_t lowByte = absCurr & 0xFF;

    if (curr * encSign_ >= 0) {
        byteSeq[4] = lowByte;
        byteSeq[5] = highByte;
    } else {
        byteSeq[4] = 0xFF - lowByte;
        byteSeq[5] = 0xFF - highByte;
    }*/

    sendCommand(byteSeq);
}

void LKTechActuator::setGoal(double goal, double vel)
{
    double boundedVel = std::min(fabs(vel), maxVel_);

    // "Multi loop angle control 2"
    uint8_t byteSeq[8] = {0xA4, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    // Speed limit must be expressed as absolute angular
    // velocity of motor shaft (before gearhead)
    // Conversion: 1 LSB = 1°/s
    uint16_t velLimit = static_cast<uint16_t>(round(gearRatio_ * boundedVel));
    byteSeq[2] = velLimit & 0xFF;
    byteSeq[3] = (velLimit >> 8) & 0xFF;
    // Angular goal must be expressed as signed incremental (multi-loop)
    // angular position of motor shaft (before gearhead)
    // Conversion: 100 LSB = 1°
    int cmdGoal = static_cast<int>(round(100. * goal));
    byteSeq[4] = cmdGoal & 0xFF;
    byteSeq[5] = (cmdGoal >> 8) & 0xFF;
    byteSeq[6] = (cmdGoal >> 16) & 0xFF;
    byteSeq[7] = (cmdGoal >> 24) & 0xFF;

    sendCommand(byteSeq);
}

void LKTechActuator::setVelSafe(double vel)  // [°/s]
{
    if (vel == 0.) {
        setVelocity(0.);
    } else {
        // Cancel command if not calibrated
        if (!b_isCalibrated_) {
            return;
        }
        double goal = vel > 0 ? goalMaxPos_ : goalMinPos_;
        setGoal(goal, vel);
    }
}

void LKTechActuator::moveToPos(double pos, double vel)  // [°], [°/s]
{
    // Restrict actual command to angular bounds
    double boundedPos = std::min(std::max(minPos_, pos), maxPos_);
    // Translate to corresponding goal
    double goal = gearRatio_ * encSign_ * (boundedPos - minPos_) + goalMinPos_;
    setGoal(goal, vel);
}

void LKTechActuator::release()
{
    uint8_t byteSeq[8] = {0x81, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    sendCommand(byteSeq);
}

void LKTechActuator::stopActuator()
{
    setVelocity(0.);
}

void LKTechActuator::updateSensorData()
{
    uint8_t byteSeq[8] = {0x9C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    sendCommand(byteSeq);
}

void LKTechActuator::setZero()
{
    // Set current encoder value as offset
    updateSensorData();
    encMinPos_ = static_cast<int>(enc_ + encSign_ * minPos_ * incsPerDeg_);
    if (encMinPos_ < 0) {
        encMinPos_ += encResolution_;
    }
    pos_ = 0.;
    computeGoalLimits();

    b_isCalibrated_ = true;
}

void LKTechActuator::calibrate(double vel, double finalPos, double velThresh, double currThresh)
{
    setVelocity(vel);  // Will update sensor data "in the background"
    do {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        updateSensorData();
    } while (abs(vel_) > velThresh && abs(curr_) < currThresh);

    stopActuator();

    encMinPos_ = static_cast<int>(enc_ + encSign_ * (minPos_ - finalPos) * incsPerDeg_);
    if (encMinPos_ < 0) {
        encMinPos_ += encResolution_;
    }
    computeGoalLimits();

    b_isCalibrated_ = true;
}

void LKTechActuator::setParams(int resolution, bool invert, int gearRatio)
{
    if (resolution > 1) {
        encResolution_ = resolution;
        incsPerDeg_ = resolution / 360.;
    } else {
        throw std::runtime_error("LK - Invalid value for encoder resolution");
    }

    encSign_ = invert ? -1 : 1;

    if (gearRatio > 0) {
        gearRatio_ = gearRatio;
    } else {
        throw std::runtime_error("LK - Invalid value for gear ratio");
    }
}

void LKTechActuator::setLimits(double minPos, double maxPos, int encMinPos)
{
    if (minPos < maxPos &&
        maxPos - minPos <= 360.)
    {
        minPos_ = minPos;
        maxPos_ = maxPos;
    } else {
        throw std::runtime_error("LK - Invalid values for position range");
    }

    if (encMinPos != 0) {
        if (encMinPos > 0 && encMinPos < encResolution_) {
            encMinPos_ = encMinPos;
            computeGoalLimits();
            b_isCalibrated_ = true;
        }
    } else {
        b_isCalibrated_ = false;
    }

}

void LKTechActuator::setMaxVelocity(double maxVel)
{
    if (maxVel > 0.) {
        maxVel_ = maxVel;
    } else {
        throw std::runtime_error("LK - Invalid value for max velocity");
    }
}

void LKTechActuator::computeGoalLimits()
{
    goalMinPos_ = gearRatio_ * encMinPos_ / incsPerDeg_;
    goalMaxPos_ = goalMinPos_ + encSign_ * gearRatio_ * (maxPos_ - minPos_);
}

double LKTechActuator::getMultiLoopAngle()
{
    uint8_t byteSeq[8] = {0x92, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    int ans = sendCommand(byteSeq);
    // Conversion: 100 LSB = 1°

    return 0.01 * ans;
}

void LKTechActuator::resetRevCounter()
{
    uint8_t byteSeq[8] = {0x93, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    sendCommand(byteSeq);
    // After resetting revolution counter, multi loop angle should lie in
    // [-180 * gearRatio_ ; 180 * gearRatio_] range
}

void LKTechActuator::resetDevice()
{
    uint8_t byteSeq[8] = {0x88, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    sendCommand(byteSeq);
    updateSensorData();
}

int LKTechActuator::sendCommand(uint8_t frame[])
{
    CANopen::Message canMsg(cobId_, frame, 8),  // Message to send
                     canRep;                    // Reply message

    canMsg.can_dlc = 8;
    bool res = sock_->send(canMsg);
    int ans = static_cast<int>(res);

    // This short pause between sending the message and reading the reply
    // seems to solve most cases of reply mismatch when multiple LKTech
    // actuators are communicating through the same CAN socket
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    sock_->read(canRep);
    // Extra safety: check CAN ID to ensure message is coming from right device
    if (canRep.can_id != cobId_) {
        std::cout << "CAN - Device 0x" << std::hex << cobId_ << " received message with ID 0x";
        std::cout << std::hex << canRep.can_id << " instead" << std::endl;
    }

    if (frame[0] == 0x9C || (frame[0] >= 0xA0 && frame[0] <= 0xA8)) {
        // Reply from these command codes contain all sensor data
        ans = unpackSensorData(canRep.data);
    } else if (frame[0] == 0x92) {
        ans = unpackMultiLoopAngle(canRep.data);
    } else if (frame[0] == 0x8C) {  // Reading brake status requires
        ans = canRep.data[1];       // only one byte from reply
    }

    return ans;
}

void LKTechActuator::sendCmdRaw(std::string byteSeqStr)
{
    const std::string cmdBase = std::string("cansend ") + sockName_ + " ";

    std::ostringstream cmd(cmdBase);
    cmd << std::hex << cobId_ << "#" << byteSeqStr;
    system(cmd.str().c_str());
}

int LKTechActuator::unpackSensorData(uint8_t frame[])
{
    // Current
    int16_t rawCurr = (frame[3] << 8) | frame[2];
    curr_ = static_cast<double>(rawCurr) * 33000. / 2048. * encSign_;
    // Velocity
    int16_t rawVel = (frame[5] << 8) | frame[4];
    vel_ = static_cast<double>(rawVel) / gearRatio_ * encSign_;
    // Raw encoder value
    enc_ = (frame[7] << 8) | frame[6];
    // Update angular position accordingly
    if (b_isCalibrated_) {
        pos_ = getPosFromEnc(enc_);
    } else {
        pos_ = 0;
    }

    return enc_;
}

int LKTechActuator::unpackMultiLoopAngle(uint8_t frame[])
{
    int res = (frame[1] |
               (frame[2] << 8) |
               (frame[3] << 16) |
               (frame[4] << 24) |
               (frame[5] << 32) |
               (frame[6] << 40) |
               (frame[7] << 48));

    return res;
}
