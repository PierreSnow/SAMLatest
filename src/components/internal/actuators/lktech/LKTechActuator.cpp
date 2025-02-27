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
{
    sock_ = getSocket(socketName);

    _menu->add_exit([this](std::string) { onExit(); });
    _menu->add_item("s", "Stop", [this](std::string) { stopActuator(); });
    _menu->add_item("r", "Release", [this](std::string) { release(); });
    _menu->add_item("z", "Set encoder zero", [this](std::string) { setEncoderZero(); });
    _menu->add_item("a", "Read angle",
                    [this](std::string) { std::cout << getPosition() << "°" << std::endl; });
    _menu->add_item("v", "Set velocity (°/s)",
                    [this](std::string arg) { if (arg.length() == 0) arg = "0"; setVelocity(std::stod(arg)); });
    _menu->add_item("c", "Set current (mA)",
                    [this](std::string arg) { if (arg.length() == 0) arg = "0"; setCurrent(std::stoi(arg)); });
    _menu->removeItem("start");
    _menu->removeItem("stop");
}

bool LKTechActuator::setup()
{
    isLoopActive_ = true;
    return true;
}

void LKTechActuator::cleanup()
{
    isLoopActive_ = false;
}

void LKTechActuator::loop(double dt, clock::time_point time)
{
    updatePosition();
    if ((pos_ <= minAngle_) || (pos_ >= maxAngle_)) {
        stopActuator();
    }
}

void LKTechActuator::setParamsEncoder(double resolution, double gearRatio)
{
    incsPerDeg_ = resolution * gearRatio / 360.;
    degsPerRev_ = 360. / gearRatio;
}

void LKTechActuator::setEncoderZero()
{
    if (isLoopActive_) {
        stopActuator();
    }
    pos_ = 0.;
    revCounter_ = 0.;
    // Read current encoder value
    uint8_t byteSeq[8] = {0x9C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    CANopen::Message canMsg(cobId_, byteSeq, sizeof(byteSeq));
    sock_->send(canMsg);
    int ans = sock_->read(canMsg);
    uint8_t lowByte = (ans >> 16) & 0xFF;
    uint8_t highByte = (ans >> 24) & 0xFF;
    // Set it as offset
    encOffset_ = (highByte << 8) | lowByte;

    isCalibrated_ = true;
}

void LKTechActuator::updatePosition()
{
    uint8_t byteSeq[8] = {0x9C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    CANopen::Message canMsg(cobId_, byteSeq, sizeof(byteSeq));
    sock_->send(canMsg);
    int ans = sock_->read(canMsg);
    uint8_t lowByte = (ans >> 16) & 0xFF;
    uint8_t highByte = (ans >> 24) & 0xFF;
    int encoderVal = (highByte << 8) | lowByte;
    double rawPos = static_cast<double>(encoderVal - encOffset_) / incsPerDeg_;
    double newPos = revCounter_ * degsPerRev_ + rawPos;
    double posDiff = newPos - pos_;

    // Internal encoder resets after each motor shaft revolution.
    // So computing actual angular position requires to count
    // complete revolutions (since latest calibration).
    // A complete revolution is detected when a value jump happens
    // between current and previous angular positions.
    // Revolution counter is incremented or decremented depending
    // on sign of value jump.
    if (abs(posDiff) > degsPerRev_ / 2.) {
        revCounter_ += (posDiff > 0 ? 1 : -1);
        pos_ = revCounter_ * degsPerRev_ + rawPos;
    }
}

void LKTechActuator::setVelocity(double vel)  // [°/s]
{
    uint8_t byteSeq[8] = {0xA2, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    int absVel = abs(static_cast<int>(round(1000. * vel)));
    uint8_t highByte = (absVel >> 8) & 0xFF;
    uint8_t lowByte = absVel & 0xFF;
    if (vel >= 0.) {
        byteSeq[4] = lowByte;
        byteSeq[5] = highByte;
    } else {
        byteSeq[4] = 0xFF - lowByte;
        byteSeq[5] = 0xFF - highByte;
        byteSeq[6] = 0xFF;
        byteSeq[7] = 0xFF;
    }

    CANopen::Message canMsg(cobId_, byteSeq, sizeof(byteSeq));
    sock_->send(canMsg);

    if (!isLoopActive_ && vel != 0.) {
        start();
    }
}

void LKTechActuator::setCurrent(int curr)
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

    // send the velocity control command to the motor
    CANopen::Message canMsg(cobId_, byteSeq, sizeof(byteSeq));
    sock_->send(canMsg);

    if (!isLoopActive_ && curr != 0.) {
        start();
    }
}

void LKTechActuator::stopActuator()  // @SM TODO
{
    uint8_t byteSeq[8] = {0xFF, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    CANopen::Message canMsg(cobId_, byteSeq, sizeof(byteSeq));
    sock_->send(canMsg);
    if (isLoopActive_) {
        stop_and_join();
    }
}

void LKTechActuator::release()
{
    uint8_t byteSeq[8] = {0x81, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    CANopen::Message canMsg(cobId_, byteSeq, sizeof(byteSeq));
    sock_->send(canMsg);
}

void LKTechActuator::onExit()  // @SM check
{
    release();
    std::cerr << "STOP" << std::endl;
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
            throw std::runtime_error("Failed to bind CAN socket at " + name);
        } else {
            // Add newly opened socket to shared map
            openSocketsMap.emplace(name, sock);
            return sock;
        }
    } else {
        return openSocketsMap.at(name);
    }
}
