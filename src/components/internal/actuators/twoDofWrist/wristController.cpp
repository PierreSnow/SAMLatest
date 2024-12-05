#include "wristActuators.h"
#include "wristController.h"
#include "utils/log/log.h"
#include <iostream>

TwoDofWristController::TwoDofWristController(std::shared_ptr<TwoDofWrist::Pronosup> pronosup,
                                             std::shared_ptr<TwoDofWrist::Flexor> flexor)
    : ThreadedLoop("Two-DoF wrist controller", c_period / 1000.)
    , calibSwitch(c_pinGpio, GPIO::DIR_INPUT, GPIO::PULL_UP)
    , pronosup_(pronosup)
    , flexor_(flexor)
{
    _menu->set_description("Two-DoF wrist controller");
    _menu->set_code("wrist");

    //_menu->add_item("calib", "Calibrate", [this](std::string arg) { calibrateBoth(arg != "0"); });
    _menu->add_item("s", "Stop joints", [this](std::string) { stopBoth(); });
    _menu->add_item("r", "Release", [this](std::string) { releaseActuators(); });
    _menu->add_item("fw", "Send feed-forward commands", [this](std::string args) { sendCommands(args, false); });
    _menu->add_item("vel", "Send velocity commands", [this](std::string args) { sendCommands(args, true); });
    _menu->add_item("setz", "Set encoders zero", [this](std::string) { setEncodersZero(); });
    _menu->add_item("enc", "Get encoder positions", [this](std::string) { getPositions(false); });
    _menu->add_item("ang", "Get joint angles", [this](std::string) { getPositions(true); });
    // Remove these commands so that controller has exclusive management of loop based on joint states
    _menu->removeItem("start");
    _menu->removeItem("stop");
}

TwoDofWristController::~TwoDofWristController()
{
    stop_and_join();
    // Release actuator load
    pronosup_->forward(0);
    flexor_->forward(0);
}

bool TwoDofWristController::setup()
{
    isLoopActive_ = true;
    return true;
}

void TwoDofWristController::cleanup()
{
    // Actuators cannot move safely if loop is stopped
    if (pronosupVel_ != 0. || flexorVel_ != 0.) {
        pronosup_->stopHere();
        flexor_->stopHere();
        pronosupVel_ = 0.;
        flexorVel_ = 0.;
    }
    isLoopActive_ = false;
    isFeedForwardActive = false;
}

void TwoDofWristController::loop(double dt, clock::time_point time)
{
    // Loop is not involved in coupled control but performs angular limit checks
    updateJointPos();
    bool updateVels = false;

    // With feed-forward commands, joint coupling is not managed
    // so stop both actuators regardless of direction of motion
    if (isFeedForwardActive &&
        (fabs(pronosupPos_) >= TwoDofWrist::Pronosup::c_maxAbsAngle ||
         fabs(flexorPos_) >= TwoDofWrist::Flexor::c_maxAbsAngle)) {
        pronosupVel_ = 0.;
        flexorVel_ = 0.;
    } else {
        if (!checkLimitDirection(pronosupVel_, true)) {
            pronosupVel_ = 0.;
            updateVels = true;
        }
        if (!checkLimitDirection(flexorVel_, false)) {
            flexorVel_ = 0.;
            updateVels = true;
        }
    }

    if (pronosupVel_ == 0. && flexorVel_ == 0.) {
        pronosup_->stopHere();
        flexor_->stopHere();
        stop();
    } else if (updateVels && !isFeedForwardActive) {
        // If one actuator should stop but the other remains active, update velocities
        setVelocities(pronosupVel_, flexorVel_, true);
    }
}

bool TwoDofWristController::calibrateBoth(bool moveToZero)  // Reference position: vertical hand, bevel gear at the top
{
    // @SM rework
    isCalibrated_ = true;
    return true;
}

bool TwoDofWristController::setEncodersZero()
{
    stopBoth();

    pronosup_->set_encoder_position(0);
    pronosup_->set_calibrated(true);
    flexor_->set_encoder_position(0);
    flexor_->set_calibrated(true);

    pronosupPos_ = 0;
    flexorPos_ = 0;

    isCalibrated_ = true;
    return true;
}

void TwoDofWristController::updateJointPos()
{
    // Update encoder positions' memory in file
    int pronEncPos = pronosup_->read_encoder_position(),
        flexEncPos = flexor_->read_encoder_position();

    // Compute joint positions from raw encoder values
    // Sign changes are applied because encoders' orientations are opposite to joints' senses of rotation
    // Positive value = supination
    pronosupPos_ = - static_cast<double>(pronEncPos) / TwoDofWrist::Pronosup::c_incsPerDeg;
    // Positive value = flexion
    flexorPos_ = static_cast<double>(flexEncPos) / TwoDofWrist::Flexor::c_incsPerDeg - pronosupPos_ / c_gearCoupling;
}

void TwoDofWristController::setVelocities(double velPronosup, double velFlexor, bool fromLoop)
{
    if (isCalibrated_) {
        if (isLoopActive_) {
            if (fromLoop) {
                stop();
            } else {
                stop_and_join();
            }
        } else if (_thread.joinable()) {
            _thread.join();
        }
        updateJointPos();
        // Check if direction of motion is compatible with current joint positions
        if (checkLimitDirection(velPronosup, true) &&
            checkLimitDirection(velFlexor, false))
        {
            // Update memory with argument values, which express desired joint speeds
            pronosupVel_ = velPronosup;
            flexorVel_ = velFlexor;
            // Sign change accounts for orientation difference between encoder and DoF
            // Small non-zero velocity value makes actuator stay stiff in place
            pronosup_->set_velocity(velPronosup == 0. ? 0.01 : - velPronosup);
            // Operation accounts for mechanical coupling between joints
            double cmdFlexor = velFlexor + velPronosup / c_gearCoupling;
            flexor_->set_velocity(cmdFlexor == 0. ? 0.01 : cmdFlexor);
            isFeedForwardActive = false;
            // If not already running, start background loop checking angular limits
            if ((pronosupVel_ != 0. || flexorVel_ != 0.) && !isLoopActive_) {
                start();
            }
        }
    // If not calibrated or motion is invalid, skip without stopping actuators. In case joints
    // were already moving, background loop will stop them when an angular limit is reached.
    } else {
        std::cout << "Two-DoF wrist not calibrated!" << std::endl;
    }
}

void TwoDofWristController::setFeedForward(int cmdPronosup, int cmdFlexor)
{
    if (isCalibrated_) {
        if (isLoopActive_) {
            stop_and_join();
        } else if (_thread.joinable()) {
            _thread.join();
        }
        updateJointPos();
        // Check if direction of motion is compatible with current joint positions
        if (checkLimitDirection(cmdPronosup, true) &&
            checkLimitDirection(cmdFlexor, false))
        {
            // Apply sign changes so that feed-forward commands and
            // velocity commands share the same orientation
            if (cmdPronosup > 0) {
                pronosup_->backward(static_cast<uint8_t>(cmdPronosup));   // Supination + flexion
            } else {
                pronosup_->forward(static_cast<uint8_t>(- cmdPronosup));  // Pronation + extension
            }
            if (cmdFlexor > 0) {
                flexor_->forward(static_cast<uint8_t>(cmdFlexor));     // Flexion
            } else {
                flexor_->backward(static_cast<uint8_t>(- cmdFlexor));  // Extension
            }
            pronosupVel_ = copysign(1., cmdPronosup);
            flexorVel_ = copysign(1., cmdFlexor);
            isFeedForwardActive = true;
            if ((cmdPronosup != 0 || cmdFlexor != 0) && !isLoopActive_) {
                // If at least one motor is put in motion, start limit-checking loop
                start();
            }
        }
    } else {
        std::cout << "Two-DoF wrist not calibrated!" << std::endl;
    }
}

void TwoDofWristController::stopBoth()
{
    // Stopping background loop will stop actuators if needed
    if (isLoopActive_) {
        stop_and_join();
    }
}

void TwoDofWristController::releaseActuators()
{
    if (isLoopActive_) {
        stop_and_join();
    } else if (_thread.joinable()) {
        _thread.join();
        pronosupVel_ = 0.;
        flexorVel_ = 0.;
        isFeedForwardActive = false;
    }
    pronosup_->forward(0);
    flexor_->forward(0);
}

void TwoDofWristController::sendCommands(std::string args, bool useVelocity)
{
    // Parse command-line arguments
    double motorCmd[2] = {0., 0.};  // Initialized with default values
    std::string substring = args;
    int argIndex = 0;
    bool keepParsing = true;
    while (keepParsing) {
        uint32_t nextPos = substring.find_first_of(' ');  // Arguments are separated by spaces
        try {
            motorCmd[argIndex] = stod(substring.substr(0, nextPos));
        } catch (std::invalid_argument&) {
            nextPos = std::string::npos;
        }
        // Keep parsing until second argument or invalid argument is found
        if ((++argIndex < 2) && (nextPos < substring.size())) {
            substring = substring.substr(nextPos + 1, std::string::npos);
        } else {
            keepParsing = false;
        }
    }

    // Send commands to both motors
    if (useVelocity) {
        setVelocities(motorCmd[0], motorCmd[1]);
    } else {
        int cmdPron = std::max(-127, std::min(127, static_cast<int>(motorCmd[0]))),
            cmdFlex = std::max(-127, std::min(127, static_cast<int>(motorCmd[1])));
        setFeedForward(cmdPron, cmdFlex);
    }
}

void TwoDofWristController::getPositions(bool asJoints)
{
    if (asJoints) {
        updateJointPos();
        std::cout << pronosupPos_ << "° | " << flexorPos_ << "°\n";
    } else {
        std::cout << pronosup_->read_encoder_position() << " | ";
        std::cout << flexor_->read_encoder_position() << std::endl;
    }
}

bool TwoDofWristController::checkLimitDirection(double vel, bool forPronosup)
{
    double pos = (forPronosup ? pronosupPos_ : flexorPos_),
           lim = (forPronosup ? TwoDofWrist::Pronosup::c_maxAbsAngle :
                                TwoDofWrist::Flexor::c_maxAbsAngle);
    // Compare velocity sign and position sign to determine if
    // direction of motion would bring joint further beyond limit
    return !(fabs(pos) >= lim && pos * vel > 0.);
}
