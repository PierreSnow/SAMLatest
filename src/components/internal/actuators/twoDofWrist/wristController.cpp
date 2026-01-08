#include "wristActuators.h"
#include "wristController.h"
#include "utils/log/log.h"
#include <iostream>

using namespace TwoDofWrist;

TwoDofWristController::TwoDofWristController(std::shared_ptr<Pronosup> pronosup,
                                             std::shared_ptr<Flexor> flexor)
    : ThreadedLoop("Two-DoF wrist controller", c_period / 1000.)
    , calibSwitch(c_pinGpio, GPIO::DIR_INPUT, GPIO::PULL_UP)
    , pronosup_(pronosup)
    , flexor_(flexor)
{
    _menu->set_description("Two-DoF wrist controller");
    _menu->set_code("wrist");

    //_menu->add_item("calib", "Calibrate", [this](std::string arg) { calibrateBoth(arg != "0"); });
    _menu->add_item("s", "Stop joints", [this](std::string) { stopActuators(); });
    _menu->add_item("r", "Release", [this](std::string) { releaseActuators(); });
    _menu->add_item("fw", "Send feed-forward commands", [this](std::string args) { sendCommands(args, false); });
    _menu->add_item("vel", "Send velocity commands", [this](std::string args) { sendCommands(args, true); });
    _menu->add_item("setz", "Set encoders zero", [this](std::string) { setEncodersZero(); });
    _menu->add_item("enc", "Get encoder positions", [this](std::string) { printPositions(false); });
    _menu->add_item("ang", "Get joint angles", [this](std::string) { printPositions(true); });
    // Remove these generic commands so that controller has exclusive management of loop based on joint states
    _menu->removeItem("start");
    _menu->removeItem("stop");
    // Prevent loop from stopping when exiting menu
    _menu->clearExitCallback();
}

TwoDofWristController::~TwoDofWristController()
{
    stop_and_join();
    // Release actuator stiffness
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
}

void TwoDofWristController::loop(double dt, clock::time_point time)
{
    // Loop is not involved in motor commands but performs angular limit checks
    updateJointPos();
    bool updateVels = false;

    // With feed-forward commands, joint coupling is not managed
    // so stop both actuators regardless of direction of motion
    if (isFeedForwardActive &&
        (fabs(pronosupPos_) >= Pronosup::c_maxAbsAngle ||
         fabs(flexorPos_) >= Flexor::c_maxAbsAngle)) {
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
        isLoopActive_ = false;
        isFeedForwardActive = false;
        pronosup_->stopHere();
        flexor_->stopHere();
        stop();
    } else if (updateVels) {
        // If one actuator must stop but the other can remain active, update velocities
        setVelocities(pronosupVel_, flexorVel_, true);
    }
}

void TwoDofWristController::stopActuators()
{
    isLoopActive_ = false;
    isFeedForwardActive = false;
    stop_and_join();
    pronosup_->stopHere();
    flexor_->stopHere();
    pronosupVel_ = 0.;
    flexorVel_ = 0.;
}

void TwoDofWristController::releaseActuators()
{
    isLoopActive_ = false;
    isFeedForwardActive = false;
    stop_and_join();
    // With a zero speed command, actuators become (somewhat) compliant
    pronosup_->forward(0);
    flexor_->forward(0);
    pronosupVel_ = 0.;
    flexorVel_ = 0.;
}

void TwoDofWristController::setVelocities(double velPronosup, double velFlexor, bool fromLoop)
{
    if (isCalibrated_) {
        bool restartLoop = isLoopActive_ && !fromLoop;
        // If called from outside the loop, thread must be joined
        if (!fromLoop) {
            isLoopActive_ = false;
            stop_and_join();
        }
        // If called from loop, thread is already joined and loop can keep running

        updateJointPos();
        // Check if direction of motion is compatible with current joint positions
        if (checkLimitDirection(velPronosup, true) &&
            checkLimitDirection(velFlexor, false))
        {
            isFeedForwardActive = false;
            // Update memory with argument values, expressing desired joint speeds
            pronosupVel_ = velPronosup;
            flexorVel_ = velFlexor;
            // Change sign to account for orientation difference between encoder and DoF
            // Small non-zero velocity value makes actuator stay stiff in place
            pronosup_->set_velocity(velPronosup == 0. ? 0.01 : - velPronosup);
            // Get flexor motor command to account for mechanical coupling between joints
            double cmdFlexor = velFlexor + velPronosup / c_gearCoupling;
            flexor_->set_velocity(cmdFlexor == 0. ? 0.01 : cmdFlexor);
            // If not already running, start background loop checking angular limits
            if ((pronosupVel_ != 0. || flexorVel_ != 0.) && !isLoopActive_) {
                start();
            }
        } else if (restartLoop) {
            // If loop was previously active but motor
            // commands were not updated, restart loop
            start();
        }
    } else {
        std::cout << "Two-DoF wrist not calibrated!" << std::endl;
    }
}

void TwoDofWristController::setFeedForward(int cmdPronosup, int cmdFlexor)
{
    if (isCalibrated_) {
        bool restartLoop = isLoopActive_;
        // Method is never called from loop so thread should always be joined
        isLoopActive_ = false;
        stop_and_join();

        updateJointPos();
        // Check if direction of motion is compatible with current joint positions
        // even though actual flexor velocity cannot be determined in feed-forward control
        if (checkLimitDirection(cmdPronosup, true) &&
            checkLimitDirection(cmdFlexor, false))
        {
            isFeedForwardActive = true;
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
            // Store signs of motor commands in memory for angular limit checks
            pronosupVel_ = copysign(1., cmdPronosup);
            flexorVel_ = copysign(1., cmdFlexor);
            if ((cmdPronosup != 0 || cmdFlexor != 0) && !isLoopActive_) {
                start();
            }
        } else if (restartLoop) {
            start();
        }
    } else {
        std::cout << "Two-DoF wrist not calibrated!" << std::endl;
    }
}

bool TwoDofWristController::calibrateBoth(bool moveToZero)
{
    // Reference position: vertical hand, bevel gear at the top
    // @SM rework with Hall effect sensor
    isCalibrated_ = true;
    return true;
}

bool TwoDofWristController::setEncodersZero()
{
    stopActuators();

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
    // To avoid conflicts of ownership on serial port to RoboClaw,
    // make sure that this method is called from an appropriate thread
    pronEncPos_ = pronosup_->read_encoder_position(),
    flexEncPos_ = flexor_->read_encoder_position();

    // Compute joint positions from raw encoder values
    // Sign changes are applied when encoder's orientation is opposite to joint's direction of rotation
    // Positive value = supination
    pronosupPos_ = - static_cast<double>(pronEncPos_) / Pronosup::c_incsPerDeg;
    // Positive value = flexion
    flexorPos_ = static_cast<double>(flexEncPos_) / Flexor::c_incsPerDeg - pronosupPos_ / c_gearCoupling;
}

bool TwoDofWristController::checkLimitDirection(double vel, bool forPronosup)
{
    double pos = (forPronosup ? pronosupPos_ : flexorPos_),
           lim = (forPronosup ? Pronosup::c_maxAbsAngle :
                                Flexor::c_maxAbsAngle);
    // Compare velocity sign and position sign to determine if
    // direction of motion would bring joint further beyond limit
    return !(fabs(pos) >= lim && pos * vel > 0.);
}

void TwoDofWristController::sendCommands(std::string args, bool useVelocity)
{
    // Parse command-line arguments
    double motorCmd[2] = {0., 0.};  // Initialized with default values

    bool isArgumentInvalid = false;
    std::string substring = args;
    int argIndex = 0;
    bool keepParsing = true;
    while (keepParsing) {
        uint32_t nextPos = substring.find_first_of(' ');  // Arguments are separated by spaces
        try {
            motorCmd[argIndex] = stod(substring.substr(0, nextPos));
        } catch (std::invalid_argument&) {
            nextPos = std::string::npos;
            isArgumentInvalid = true;
        }
        // Keep parsing until second argument or invalid argument is found
        if ((++argIndex < 2) && (nextPos < substring.size())) {
            substring = substring.substr(nextPos + 1, std::string::npos);
        } else {
            keepParsing = false;
        }
    }
    if (isArgumentInvalid) {
        std::cout << "WRIST - One or more invalid arguments in: " << args << std::endl;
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

void TwoDofWristController::printPositions(bool asJoints)
{
    // Avoid crashing SAM program if called while background loop is running
    if (!isLoopActive_) {
        updateJointPos();
    }
    if (asJoints) {
        std::cout << pronosupPos_ << "° | " << flexorPos_ << "°\n";
    } else {
        std::cout << pronEncPos_ << " | " << flexEncPos_ << std::endl;
    }
}
