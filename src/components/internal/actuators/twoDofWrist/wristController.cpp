#include "wristActuators.h"
#include "wristController.h"
#include <iostream>

TwoDofWristController::TwoDofWristController(std::shared_ptr<Actuator> pronosup,
                                             std::shared_ptr<Actuator> flexor)
    : ThreadedLoop("Two-DoF wrist controller", c_period / 1000.)
    , pronosup_(pronosup)
    , flexor_(flexor)
{
    _menu->set_description("Two-DoF wrist controller");
    _menu->set_code("tdwrist");
    _menu->add_item("s", "Stop actuators", [this](std::string) { stopBoth(); });
    _menu->add_item("ffw", "Send feed-forward commands", [this](std::string args) { sendCommands(args, false); });
    _menu->add_item("vel", "Send velocity commands", [this](std::string args) { sendCommands(args, true); });
}

TwoDofWristController::~TwoDofWristController()
{
    stop_and_join();
}

bool TwoDofWristController::setup()
{
    // Do not start loop if not calibrated
    return isCalibrated_;
}

void TwoDofWristController::cleanup()
{
    stopBoth();
}

void TwoDofWristController::loop(double dt, clock::time_point time)
{
    // Loop is not involved in control but performs angular limit checks on flexor
    if (abs(getActualFlexorPos()) >= TwoDofWrist::Flexor::c_maxAbsAngle) {
        isLoopActive_ = false;
        stop();  // Stopping loop will also stop actuators
    }
}

void TwoDofWristController::stopBoth()
{
    // Stop actuators
    pronosup_->forward(0);
    flexor_->forward(0);
    // Update memory
    pronosupVel_ = 0.;
    flexorVel_ = 0.;
    // Stop background loop if needed
    if (isLoopActive_) {
        stop();
    }
}

void TwoDofWristController::calibrateBoth()
{
    // Reference position: vertical hand, bevel gear at the bottom
    // @SM TODO
    //flexor_->calibSafe();

    isCalibrated_ = true;
}

double TwoDofWristController::getActualFlexorPos()
{
    // Manually compute flexor's angular contribution because of non-integer encoder ratio
    double flexContrib = flexor_->read_encoder_position() * TwoDofWrist::Flexor::c_incsPerDeg;
    // Compute angular contribution from other actuator through joint coupling
    double pronosupContrib = pronosup_->pos() * c_gearCoupling;  
    
    return flexContrib + pronosupContrib;  // @SM Check encoder signs
}

void TwoDofWristController::setVelocities(double velPronosup, double velFlexor)
{
    // Do not put in motion if not calibrated
    if (!isCalibrated_) {
        // Check if direction of motion is compatible with current flexor position
        bool isMotionOk = false;  // @SM TODO with signs
        if (isMotionOk) {
            // Update memory with argument values, which express desired joint speeds
            pronosupVel_ = velPronosup;
            flexorVel_ = velFlexor;
            // Put in motion, accounting for coupling as well as
            // orientation difference between encoder and DoF @SM check encoder signs
            pronosup_->set_velocity(velPronosup);
            flexor_->set_velocity(velFlexor - velPronosup * c_gearCoupling);
            // If not already running, start background loop checking angular limits
            if (!isLoopActive_) {
                start();
            }
        }
        // If motion is invalid, skip without stopping actuators. In the case where the joints were
        // already moving, the background loop will stop them when an angular limit is reached.
    }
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
        if (abs(motorCmd[0]) <= 127 && abs(motorCmd[1]) <= 127) {
            if (motorCmd[0] >= 0) {
                pronosup_->forward(static_cast<uint8_t>(motorCmd[0]));  // @SM indicate motion
            } else {
                pronosup_->backward(static_cast<uint8_t>(- motorCmd[0]));
            }
            if (motorCmd[1] >= 0) {
                flexor_->forward(static_cast<uint8_t>(motorCmd[1]));
            } else {
                flexor_->backward(static_cast<uint8_t>(- motorCmd[1]));
            }
        }
        if (motorCmd[0] != 0 && motorCmd[1] != 0 && !isLoopActive_) {
            // If at least one motor is put in motion,
            // start limit-checking loop
            start();
        }
    }
}
