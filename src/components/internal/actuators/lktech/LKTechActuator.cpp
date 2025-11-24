#include "LKTechActuator.h"
#include "utils/log/log.h"
#include <iostream>
#include <algorithm>
#include <cmath>

LKTechActuator::LKTechActuator(std::string name,
                               std::string socketName,
                               uint8_t motorId)  // ID is set with 3 switches on back of motor
    : ThreadedLoop(name, c_period / 1000.)
    , cobId_(0x140 + motorId)
    , sockName_(socketName)
{
    sock_ = CanFactory::getSocket(socketName);
    CanFactory::makeMsgQueue(cobId_);

    // Loop should always be running in the background, with no ability to start or stop it manually
    _menu->removeItem("start");
    _menu->removeItem("stop");
    // Loop should not even be stopped when exiting menu
    _menu->clearExitCallback();

    _menu->add_item("cmd", "Send command", [this](std::string arg) { sendCmdRaw(arg); });
    _menu->add_item("s", "Stop", [this](std::string) { stopActuator(); });
    _menu->add_item("r", "Release", [this](std::string) { release(); });
    _menu->add_item("z", "Set encoder zero", [this](std::string) { setEncoderZero(); });
    _menu->add_item("a", "Read angle", [this](std::string) { std::cout << getPosition() << "°" << std::endl; });
    _menu->add_item("rv","Read velocity", [this](std::string) { std::cout << getVelocity() << "°/s" << std::endl; });
    _menu->add_item("e", "Read encoder", [this](std::string) { std::cout << getEncoderRaw() << std::endl; });
    _menu->add_item("v", "Set velocity (°/s)",
                    [this](std::string arg) { if (arg.length() == 0) arg = "0"; setVelocity(std::stod(arg)); });
    _menu->add_item("c", "Set current (mA)",
                    [this](std::string arg) { if (arg.length() == 0) arg = "0"; setCurrent(std::stoi(arg)); });
    _menu->add_item("reset", "Reset internal controller", [this](std::string) { turnOn(); });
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
    printf("Velocity: %.2f, Position %.2f\n",getVelocity(),getPosition());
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

void LKTechActuator::updatePosition()
{
    if (b_isCalibrated_) {
        int encVal = getEncoderRaw();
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
    // Return actual velocity if return_vel is true, otherwise return encoder position

    uint8_t byteSeq[8] = {0xA2, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    double absVel = std::min(fabs(vel), maxVel_);
    printf("Max velocity: %.2f deg/s",maxVel_);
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

void LKTechActuator::setVelocitySafe(double vel)  // [°/s]
{
    // Return actual velocity if return_vel is true, otherwise return encoder position

    uint8_t byteSeq[8] = {0xA2, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    double absVel = std::min(fabs(vel), maxVel_);
    if (pos_ <= minAngle_ || pos_>= maxAngle_ ) absVel = 0.;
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

void LKTechActuator::setCurrent(double curr)  // [mA]
{
    uint8_t byteSeq[8] = {0xA1, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    int absCurr = abs(static_cast<int>(round(curr)));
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

void LKTechActuator::setEncoderZero()
{
    // Set current encoder value as offset
    encOffset_ = getEncoderRaw();
    prevEncVal_ = encOffset_;
    pos_ = 0.;
    revCounter_ = 0;

    b_isCalibrated_ = true;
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
        // Default max velocity ensures background loop does
        // not miss any encoder reset (with 5% margin)
        maxVel_ = degsPerRev_ / 0.5 * 1000. / 2. * 0.95;
    } else {
        maxVel_ = maxVel;
    }
}

int LKTechActuator::getEncoderRaw()
{
    uint8_t byteSeq[8] = {0x9C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    int res = sendCommand(byteSeq);

    return res;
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
        // If it comes from another device, "redirect" it by
        // putting it in corresponding pending message queue
        CanFactory::pushMessage(canRep);
        // Then, a second short pause to let another device
        // receive and redirect actual reply in a similar way
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        // Finally, actual reply is pulled from right device's queue
        canRep = CanFactory::pullMessage(cobId_);
        std::cout << "CAN - 0x" << std::hex << cobId_ << " Reply pulled from queue" << std::endl;
    }
    // Pause durations were determined empirically, and there is no
    // guarantee that this every case of reply mismatch is properly
    // handled with this safety measure. For the moment, in case of
    // unresolved mismatch, CanFactory will throw a runtime error.

    if (frame[0] == 0x9C) {                             // Reply will contain all sensor data
        ans = (canRep.data[7] << 8 | canRep.data[6]);   // but we only keep encoder data
        int16_t rawVel = (canRep.data[5] << 8) | canRep.data[4];
        vel_ = static_cast<double>(rawVel) / 1000.0;
    } else if (frame[0] == 0x8C) {                      // Reading brake status
        ans = canRep.data[1];                           // only requires one byte from reply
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

void LKTechActuator::calibrate(double velocity_deg_s, double final_pos, double velocity_threshold_deg_s)
{
    // setVelocity(velocity_deg_s);
    // if (std::abs(getVelocity()) > velocity_threshold_deg_s) {
    //     std::this_thread::sleep_for(std::chrono::milliseconds(100));
    //     setEncoderZero();
    //     setCurrent(0);
    //     b_isCalibrated_ = true;
    // }
    // move_to(final_pos, 10);

}
