#include "LKTechActuator.h"
#include "utils/log/log.h"
#include <iostream>
#include <algorithm>
#include <cmath>

LKTechActuator::LKTechActuator(std::string name,
                               std::string socketName,
                               uint8_t motorId)
    : ThreadedLoop(name, c_period / 1000.)
    , cobId_(0x140 + motorId)
    , sockName_(socketName)
{
    sock_ = getSocket(socketName);

    _menu->add_item("cmd", "Send command", [this](std::string arg) { sendCmdRaw(arg); });
    _menu->add_item("s", "Stop", [this](std::string) { stopActuator(); });
    _menu->add_item("r", "Release", [this](std::string) { release(); });
    _menu->add_item("z", "Set encoder zero", [this](std::string) { setEncoderZero(); });
    _menu->add_item("a", "Read angle",
                    [this](std::string) { std::cout << getPosition() << "°" << std::endl; });
    _menu->add_item("v", "Set velocity (°/s)",
                    [this](std::string arg) { if (arg.length() == 0) arg = "0"; setVelocity(std::stod(arg)); });
    _menu->add_item("c", "Set current (mA)",
                    [this](std::string arg) { if (arg.length() == 0) arg = "0"; setCurrent(std::stoi(arg)); });
    // Loop should always be running in the background, with no ability to start or stop it manually
    _menu->removeItem("start");
    _menu->removeItem("stop");
    // Loop should not even be stopped when exiting menu
    _menu->clearExitCallback();
}

LKTechActuator::~LKTechActuator()
{
    stop_and_join();
}

bool LKTechActuator::setup()
{
    setEncoderZero();
    return true;
}

void LKTechActuator::cleanup()
{
}

void LKTechActuator::loop(double dt, clock::time_point time)
{
    updatePosition();
    if (!b_isReleased_ &&
        ((pos_ <= minAngle_ && dirVel_ < 0.) ||
         (pos_ >= maxAngle_ && dirVel_ > 0.))) {
        stopActuator();
    }
}

void LKTechActuator::turnOn()
{
    uint8_t byteSeq[8] = {0x88, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    sendCommand(byteSeq);
}

void LKTechActuator::setEncoderZero()
{
    pos_ = 0.;
    revCounter_ = 0.;
    // Read current encoder value
    uint8_t byteSeq[8] = {0x9C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    int ans = sendCommand(byteSeq);
    // Set it as offset
    encOffset_ = (ans >> 16) & 0xFFFF;;
    prevEncVal_ = encOffset_;

    b_isCalibrated_ = true;
}

void LKTechActuator::updatePosition()
{
    if (b_isCalibrated_) {
        uint8_t byteSeq[8] = {0x9C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        int ans = sendCommand(byteSeq);
        int encVal = (ans >> 16) & 0xFFFF;
        int encDiff = encVal - prevEncVal_;
        prevEncVal_ = encVal;

        // Internal encoder resets after each revolution of its shaft.
        // So computing actual angular position requires to count how many
        // such complete revolutions occurred since latest calibration.
        // A complete revolution is detected when a value jump happens
        // between current and previous encoder measurements.
        // The jump threshold is set as half the encoder's resolution,
        // which offers the best compromise to avoid both false positives
        // and false negatives.
        // Revolution counter is incremented or decremented depending
        // on sign of value jump.
        if (abs(encDiff) > halfResolution_) {
            revCounter_ += (encDiff > 0 ? -1 : 1);
        }

        pos_ = revCounter_ * degsPerRev_ + (encVal - encOffset_) / incsPerDeg_;
    }
}

void LKTechActuator::setVelocity(double vel)  // [°/s]
{
    uint8_t byteSeq[8] = {0xA2, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    double absVel = std::min(fabs(vel), maxVel_);
    int velAsInt = static_cast<int>(round(1000. * absVel));
    uint8_t highByte = (velAsInt >> 8) & 0xFF;
    uint8_t lowByte = velAsInt & 0xFF;
    if (vel >= 0.) {
        byteSeq[4] = lowByte;
        byteSeq[5] = highByte;
    } else {
        byteSeq[4] = 0xFF - lowByte;
        byteSeq[5] = 0xFF - highByte;
        byteSeq[6] = 0xFF;
        byteSeq[7] = 0xFF;
    }

    dirVel_ = vel == 0. ? 0. : copysign(1., vel);
    b_isReleased_ = false;
    sendCommand(byteSeq);
}

void LKTechActuator::setCurrent(double curr)
{
    uint8_t byteSeq[8] = {0xA1, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    int absCurr = abs(static_cast<int>(round(curr)));  // [mA]
    uint8_t highByte = (absCurr >> 8) & 0xFF;
    uint8_t lowByte = absCurr & 0xFF;

    if (curr >= 0) {
        byteSeq[4] = lowByte;
        byteSeq[5] = highByte;
    } else {
        byteSeq[4] = 0xFF - lowByte;
        byteSeq[5] = 0xFF - highByte;
    }

    dirVel_ = curr == 0. ? 0. : copysign(1., curr);
    b_isReleased_ = false;
    sendCommand(byteSeq);
}

void LKTechActuator::release()
{
    uint8_t byteSeq[8] = {0x81, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    b_isReleased_ = true;
    sendCommand(byteSeq);
}

void LKTechActuator::stopActuator()
{
    setVelocity(0.);
}

void LKTechActuator::setParamsEncoder(int resolution, double encoderRatio)
{
    // On certain models, the encoder is not mounted on the output shaft,
    // (most likely on the motor shaft instead). In this case, the encoder
    // resets more than once per output shaft revolution.
    // To account for this case in the calculations, encoderRatio is the
    // gear ratio between the encoder's shaft and output shaft (equals to
    // 1 if encoder is mounted on output shaft).
    halfResolution_ = resolution / 2;
    incsPerDeg_ = resolution * encoderRatio / 360.;
    degsPerRev_ = 360. / encoderRatio;
}

void LKTechActuator::setMaxVelocity(double maxVel)
{
    if (maxVel == 0.) {
        // Maximum velocity to ensure background loop does
        // not miss any encoder reset (with 5% margin)
        maxVel_ = degsPerRev_ / c_period * 1000. / 2. * 0.95;
    } else {
        maxVel_ = maxVel;
    }
}

int LKTechActuator::sendCommand(uint8_t frame[])
{
    CANopen::Message canMsg(cobId_, frame, 8);
    canMsg.can_dlc = 8;
    bool res = sock_->send(canMsg);
    sock_->read(canMsg);
    if (frame[0] == 0x9C) {
        int ans = (canMsg.data[7] << 24 |
                   canMsg.data[6] << 16 |
                   canMsg.data[5] <<  8 |
                   canMsg.data[4]       |
                   canMsg.data[1]);
        return ans;
    } else {
        return static_cast<int>(res);
    }
}

void LKTechActuator::sendCmdRaw(std::string byteSeqStr)
{
    const std::string cmdBase = std::string("cansend ") + sockName_ + " ";

    std::ostringstream cmd(cmdBase);
    cmd << std::hex << cobId_ << "#" << byteSeqStr;
    system(cmd.str().c_str());
}


// Static method managing a class-wide map of open CAN sockets
std::shared_ptr<CANopen::Socket> LKTechActuator::getSocket(std::string name)
{
    // Check if socket with given name is already open
    if (openSocketsMap.find(name) == openSocketsMap.end()) {
        // First, close CAN interface at given name
        std::string cmdBase = std::string("ip link set ") + name;
        if (system((cmdBase + " down").c_str()) != 0) {
            throw std::runtime_error("Failed to close CAN interface " + name);
        }
        // Then, re-open CAN interface
        if (system((cmdBase + " up type can bitrate 1000000").c_str()) != 0) {
            throw std::runtime_error("Failed to open CAN interface " + name);
        }
        // Finally, bind CAN socket
        std::shared_ptr<CANopen::Socket> sock = std::make_shared<CANopen::Socket>(name);
        if (sock->bind() != 0) {
            throw std::runtime_error("Failed to bind CAN socket to " + name);
        } else {
            // Add newly opened socket to shared map
            openSocketsMap.emplace(name, sock);
            std::cout << "CAN - Socket bound to " << name << std::endl;
            return sock;
        }
    } else {
        std::cout << "CAN - Reusing " << name << std::endl;
        return openSocketsMap.at(name);
    }
}
