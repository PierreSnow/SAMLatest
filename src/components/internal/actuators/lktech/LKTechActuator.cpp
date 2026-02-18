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
    _menu->add_item("a", "Read angle", [this](std::string) { updateCANPosVel(), std::cout << getPosition() << "°" << std::endl; });
    _menu->add_item("rv","Read velocity", [this](std::string) { updateCANPosVel(), std::cout << getVelocity() << "°/s" << std::endl; });
    _menu->add_item("e", "Read encoder", [this](std::string) { std::cout << getEncoderRaw() << std::endl; });
    _menu->add_item("v", "Set velocity (°/s) (ATTENTION: IGNORES LIMITS!)",
                    [this](std::string arg) { if (arg.length() == 0) arg = "0"; setVelocitySafe(std::stod(arg)); });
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
    printf("LKTechActuator Loop running for %s\n", _name.c_str());
    // updatePosition();
    if (safety_fault_) {
        stopActuator();
        return;
    }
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

// void LKTechActuator::updatePosition()
// {
//     if (b_isCalibrated_) {
//         int encVal = getEncoderRaw();
//         int encDiff = encVal - prevEncVal_;
//         prevEncVal_ = encVal;

//         // Internal encoder resets after each revolution of its shaft.
//         // So computing actual angular position requires to count how many
//         // such complete revolutions occurred since latest calibration.
//         // A complete revolution is detected when a value jump happens
//         // between current and previous encoder measurements.
//         // The jump threshold is set as half the encoder's resolution,
//         // which offers the best compromise to avoid both false positives
//         // and false negatives.
//         // Revolution counter is incremented or decremented depending
//         // on sign of value jump.
//         if (abs(encDiff) > halfResolution_) {
//             revCounter_ += (encDiff > 0 ? -1 : 1);
//         }

//         pos_ = revCounter_ * degsPerRev_ + (encVal - encOffset_) / incsPerDeg_;
//     }
// }

void LKTechActuator::setVelocity(double vel)  // [°/s]
{
    // Return actual velocity if return_vel is true, otherwise return encoder position

    uint8_t byteSeq[8] = {0xA2, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    double absVel = std::min(fabs(vel), maxVel_);
    // printf("Max velocity: %.2f deg/s\n",maxVel_);
    
    // Use signed 32-bit integer to handle values > 65.535 deg/s and negative numbers correctly (2's complement)
    double clampedVel = (vel >= 0) ? absVel : -absVel;
    int32_t velAsInt = static_cast<int32_t>(round(1000.*3.6* clampedVel));

    byteSeq[4] = velAsInt & 0xFF;
    byteSeq[5] = (velAsInt >> 8) & 0xFF;
    byteSeq[6] = (velAsInt >> 16) & 0xFF;
    byteSeq[7] = (velAsInt >> 24) & 0xFF;

    dirVel_ = vel == 0. ? 0. : copysign(1., vel);
    b_isReleased_ = false;
    sendCommand(byteSeq);
}

void LKTechActuator::setVelocitySafe(double vel)  // [°/s]
{
    // Return actual velocity if return_vel is true, otherwise return encoder position

    if (safety_fault_) {
        stopActuator();
        return;
    }

    uint8_t byteSeq[8] = {0xA2, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    double absVel = std::min(fabs(vel), maxVel_);
    // Check both current position limits and predicted position after dt (important at high velocities near limits)
    if ((pos_ <= minAngle_ && vel < 0) || (pos_ >= maxAngle_ && vel > 0))
    {
        absVel = 0.;
    }
    else if (vel < 0 && pos_ + c_period/1000.0 * vel <= minAngle_) {
        // Half the velocity magnitude that would reach the limit within one sampling period.
        absVel = abs((pos_ - minAngle_) * (1000.0/c_period) * 0.5);
    }
    else if (vel > 0 && pos_ + (c_period/1000.0) * vel >= maxAngle_) {
        absVel = abs((maxAngle_ - pos_) * (1000.0/c_period) * 0.5);
    }

    
    // Use signed 32-bit integer to handle values > 65.535 deg/s and negative numbers correctly (2's complement)
    double clampedVel = (vel >= 0) ? absVel : -absVel;
    int32_t velAsInt = static_cast<int32_t>(round(1000. *3.6* clampedVel));

    byteSeq[4] = velAsInt & 0xFF;
    byteSeq[5] = (velAsInt >> 8) & 0xFF;
    byteSeq[6] = (velAsInt >> 16) & 0xFF;
    byteSeq[7] = (velAsInt >> 24) & 0xFF;

    dirVel_ = clampedVel == 0. ? 0. : copysign(1., clampedVel);
    b_isReleased_ = false;
    if (b_isCalibrated_) sendCommand(byteSeq);
    else std::cout << "Actuator not calibrated, won't use set velocity safe!" << std::endl;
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
    if (abs(curr_mA_) > 10000) {
        setCurrent(0.);
    }
    else {
        setVelocity(0.);
    }

}

void LKTechActuator::setEncoderZero()
{
    // Set current encoder value as offset
    encOffset_ = getEncoderRaw();
    prevEncVal_ = encOffset_;
    pos_ = 0.;
    revCounter_ = 0;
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
    CANopen::Message canMsg(cobId_, frame, 8), canRep;
    canMsg.can_dlc = 8;
    bool res = sock_->send(canMsg);
    int ans = static_cast<int>(res);

    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    sock_->read(canRep);

    if (canRep.can_id != cobId_) {
        CanFactory::pushMessage(canRep);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        canRep = CanFactory::pullMessage(cobId_);
        std::cout << "CAN - 0x" << std::hex << cobId_
                  << " Reply pulled from queue" << std::endl;
    }

    const uint8_t cmd = frame[0];

    // Commands that return temp, iq, speed, encoder in the standard A0/A1/A2 layout
    if (cmd == 0xA0 || cmd == 0xA1 || cmd == 0xA2
        || cmd == 0xA3 || cmd == 0xA4 || cmd == 0xA5
        || cmd == 0xA6 || cmd == 0xA7 || cmd == 0xA8
        || cmd == 0x9C)   // 0x9C has the same speed/encoder fields
    {
        int16_t rawIq = (canRep.data[3] << 8) | canRep.data[2];
        curr_mA_  = static_cast<double>(rawIq) * 33000.0 / 2048.0;
        // speed
        int16_t rawSpeed = (canRep.data[5] << 8) | canRep.data[4];
        // adjust scale factor to what you measured (your 0x9C code uses /10.0)
        vel_ = static_cast<double>(rawSpeed) / 36.0;

        // encoder
        uint16_t enc = (canRep.data[7] << 8) | canRep.data[6];
        ans = enc;

        // optionally update your multi-turn position here instead of via 0x9C:
        int encDiff = static_cast<int>(enc) - prevEncVal_;
        prevEncVal_ = enc;
        if (std::abs(encDiff) > halfResolution_) {
            revCounter_ += (encDiff > 0 ? -1 : 1);
        }
        double new_pos = revCounter_ * degsPerRev_
                + (enc - encOffset_) / incsPerDeg_;
        if (b_isCalibrated_) {
            const double max_jump = maxVel_ * (c_period / 1000.0) * pos_jump_factor_;
            if (std::abs(new_pos - pos_) > max_jump) {
                safety_fault_ = true;
                new_pos = pos_;
            }
            if (new_pos < (minAngle_ - pos_sanity_margin_deg_)
                || new_pos > (maxAngle_ + pos_sanity_margin_deg_)) {
                safety_fault_ = true;
                new_pos = pos_;
            }
            if (safety_fault_) {
                vel_ = 0.0;
                dirVel_ = 0.0;
            }
        }
        pos_ = new_pos;
    }
    else if (cmd == 0x8C) {
        ans = canRep.data[1];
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

void LKTechActuator::calibrate(double vel, double final_pos, double velocity_threshold_deg_s, double curr_limit_mA)
{

    setVelocity(vel);
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    vel_=velocity_threshold_deg_s+5;
    while ((std::abs(vel_) > velocity_threshold_deg_s) && (std::abs(curr_mA_)<curr_limit_mA)) {
        updateCANPosVel();
        printf("Current %.1f (%.1f), Position: %.1f, Velocity: %.1f (%.1f)\n",curr_mA_, curr_limit_mA, pos_,std::abs(vel_),velocity_threshold_deg_s);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    setEncoderZero();
    printf("Hit physical limit\n");
    setVelocity(0);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    setVelocity(-3*vel);
    while (pos_ <= final_pos) {
        updateCANPosVel();
        printf("Current %.1f (%.1f), Position: %.1f, Velocity: %.1f (%.1f)\n",curr_mA_, curr_limit_mA, pos_,std::abs(vel_),velocity_threshold_deg_s);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    setVelocity(0);
    setEncoderZero();
    printf("Calibration done\n");
    printf("Current %.1f (%.1f), Position: %.1f, Velocity: %.1f (%.1f)\n",curr_mA_, curr_limit_mA, pos_,std::abs(vel_),velocity_threshold_deg_s);
    b_isCalibrated_ = true;
}
void LKTechActuator::updateCANPosVel()
{
    uint8_t byteSeq[8] = {0x9C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    // sendCommand will:
    //  - read the reply
    //  - update vel_
    //  - update pos_ if b_isCalibrated_ is true
    //  - return encoder value, which we ignore here
    (void)sendCommand(byteSeq);
}