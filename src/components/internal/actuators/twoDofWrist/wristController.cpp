#include "wristActuators.h"
#include "wristController.h"
#include "utils/log/log.h"
#include <iostream>

const std::string TwoDofWristController::c_encoderMemoryPath = "/opt/twoDofWristEncoderValues.txt";

TwoDofWristController::TwoDofWristController(std::shared_ptr<Actuator> pronosup,
                                             std::shared_ptr<Actuator> flexor)
    : ThreadedLoop("Two-DoF wrist controller", c_period / 1000.)
    , pronosup_(pronosup)
    , flexor_(flexor)
{
    _menu->set_description("Two-DoF wrist controller");
    _menu->set_code("wrist");
    _menu->add_item("s", "Stop joints", [this](std::string) { stopBoth(); });
    _menu->add_item("fw", "Send feed-forward commands", [this](std::string args) { sendCommands(args, false); });
    _menu->add_item("vel", "Send velocity commands", [this](std::string args) { sendCommands(args, true); });
    _menu->add_item("calib", "Calibrate", [this](std::string arg) { calibrateBoth(arg != "0"); });
    _menu->add_item("setz", "Set encoders zero", [this](std::string) { setEncodersZero(); });
    _menu->add_item("enc", "Get encoder positions", [this](std::string) { getPositions(false); });
    _menu->add_item("ang", "Get joint angles", [this](std::string) { getPositions(true); });
}

TwoDofWristController::~TwoDofWristController()
{
    encoderMemoryFile_.close();
    stop_and_join();
}

bool TwoDofWristController::setup()
{
    isLoopActive_ = true;
    return true;
}

void TwoDofWristController::cleanup()
{
    isLoopActive_ = false;
}

void TwoDofWristController::loop(double dt, clock::time_point time)
{
    // Loop is not involved in control but performs angular limit checks
    updateJointPos();
    if (abs(pronosupPos_) >= TwoDofWrist::Pronosup::c_maxAbsAngle ||
        abs(flexorPos_) >= TwoDofWrist::Flexor::c_maxAbsAngle)
    {
        stopBoth();  // Stopping actuators will also stop loop
    }
}

void TwoDofWristController::stopBoth()
{
    // Stop actuators
    pronosup_->forward(0);
    flexor_->forward(0);
    // Stop background loop if needed
    if (isLoopActive_) {
        stop();
    }
    // Update encoder memory and joint speeds
    updateJointPos();
    pronosupVel_ = 0.;
    flexorVel_ = 0.;
}

void TwoDofWristController::updateJointPos()
{
    // Update encoder positions' memory in file
    int pronEncPos = pronosup_->read_encoder_position(),
        flexEncPos = flexor_->read_encoder_position();
    // Set output indicator at beginning of stream to overwrite previous content
    encoderMemoryFile_.seekp(0);
    // Pad with zeros to the left so that file size remains constant (6 characters per line)
    encoderMemoryFile_ << pad(pronEncPos) << std::endl << pad(flexEncPos) << std::endl << std::flush;
    // This guarantees that every character from previous content is overwritten

    // Update joint positions
    pronosupPos_ = static_cast<double>(pronEncPos) / TwoDofWrist::Pronosup::c_incsPerDeg;
    flexorPos_ = static_cast<double>(flexEncPos) / TwoDofWrist::Flexor::c_incsPerDeg + pronosupPos_ / c_gearCoupling;
    // @SM Check encoder signs
}

bool TwoDofWristController::calibrateBoth(bool moveToZero)  // Reference position: vertical hand, bevel gear at the bottom
{
    // Open stream to persistent file to read previous encoder positions
    if (!encoderMemoryFile_.is_open()) {
        encoderMemoryFile_ = std::fstream(c_encoderMemoryPath,
                                          std::ios::in | std::ios::out);
        if (!encoderMemoryFile_.good()) {
            critical() << "Failed to write encoder positions at path " << c_encoderMemoryPath;
            return false;
        }
    }

    std::string pronosupLine, flexorLine;
    // File should contain exactly two lines
    std::getline(encoderMemoryFile_, pronosupLine);
    std::getline(encoderMemoryFile_, flexorLine);
    int pronEncPos = std::stoi(pronosupLine),
        flexEncPos = std::stoi(flexorLine);

    pronosup_->set_encoder_position(pronEncPos);
    pronosup_->set_calibrated(true);
    flexor_->set_encoder_position(flexEncPos);
    flexor_->set_calibrated(true);

    if (moveToZero) {
        // Bring joints back to previous zero
        pronosup_->move_to(0., 15., false);
        flexor_->move_to(0., 15. * c_gearCoupling, true);
        // Wait for movement to be finished before updating encoder memory
        // This poses an issue if program crashes while motors are zeroing
        updateJointPos();
    } else {
        pronosupPos_ = static_cast<double>(pronEncPos) / TwoDofWrist::Pronosup::c_incsPerDeg;
        flexorPos_ = static_cast<double>(flexEncPos) / TwoDofWrist::Flexor::c_incsPerDeg + pronosupPos_ / c_gearCoupling;
    }

    isCalibrated_ = true;
    return true;
}

bool TwoDofWristController::setEncodersZero()
{
    stopBoth();

    // Open stream to persistent file to read previous encoder positions
    if (!encoderMemoryFile_.is_open()) {
        encoderMemoryFile_ = std::fstream(c_encoderMemoryPath,
                                          std::ios::in | std::ios::out);
        if (!encoderMemoryFile_.good()) {
            critical() << "Failed to write encoder positions at path " << c_encoderMemoryPath;
            return false;
        }
    }

    encoderMemoryFile_.seekp(0);
    encoderMemoryFile_ << pad(0) << std::endl << pad(0) << std::endl << std::flush;

    pronosupPos_ = 0;
    flexorPos_ = 0;

    pronosup_->set_encoder_position(0);
    pronosup_->set_calibrated(true);
    flexor_->set_encoder_position(0);
    flexor_->set_calibrated(true);

    isCalibrated_ = true;
    return true;
}

void TwoDofWristController::setVelocities(double velPronosup, double velFlexor)
{
    if (isCalibrated_) {
        // Check if direction of motion is compatible with current joint positions
        if (!(velPronosup > 0. && pronosupPos_ >= TwoDofWrist::Pronosup::c_maxAbsAngle) &&
            !(velPronosup < 0. && pronosupPos_ <= - TwoDofWrist::Pronosup::c_maxAbsAngle) &&
            !(velFlexor > 0. && flexorPos_ >= TwoDofWrist::Flexor::c_maxAbsAngle) &&
            !(velFlexor < 0. && flexorPos_ <= - TwoDofWrist::Flexor::c_maxAbsAngle))
        {
            // Update memory with argument values, which express desired joint speeds
            pronosupVel_ = velPronosup;
            flexorVel_ = velFlexor;
            // Put in motion, accounting for coupling as well as
            // orientation difference between encoder and DoF @SM check encoder signs
            pronosup_->set_velocity(velPronosup);
            flexor_->set_velocity(velFlexor - velPronosup / c_gearCoupling);
            // If not already running, start background loop checking angular limits
            if (!isLoopActive_) {
                start();
            }
        }
        // If not calibrated or motion is invalid, skip without stopping actuators. In case joints
        // were already moving, background loop will stop them when an angular limit is reached.
    } else {
        std::cout << "Two-DoF wrist not calibrated!" << std::endl;
    }
}

void TwoDofWristController::sendCommands(std::string args, bool useVelocity)
{
    if (isCalibrated_) {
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
            int cmdPronat = std::max(-127, std::min(127, static_cast<int>(motorCmd[0]))),
                cmdFlexor = std::max(-127, std::min(127, static_cast<int>(motorCmd[1])));
            if (cmdPronat >= 0) {
                pronosup_->forward(static_cast<uint8_t>(cmdPronat));  // @SM indicate motion
            } else {
                pronosup_->backward(static_cast<uint8_t>(- cmdPronat));
            }
            if (cmdFlexor >= 0) {
                flexor_->forward(static_cast<uint8_t>(cmdFlexor));
            } else {
                flexor_->backward(static_cast<uint8_t>(- cmdFlexor));
            }
            if ((cmdPronat != 0 || cmdFlexor != 0) && !isLoopActive_) {
                // If at least one motor is put in motion, start limit-checking loop
                start();
            }
        }
    } else {
        std::cout << "Two-DoF wrist not calibrated!" << std::endl;
    }
}

void TwoDofWristController::getPositions(bool asJoints)
{
    if (asJoints) {
        std::cout << pronosupPos_ << "° | " << flexorPos_ << "°\n";
    } else {
        std::cout << pronosup_->read_encoder_position() << " | ";
        std::cout << flexor_->read_encoder_position() << std::endl;
    }
}

std::string TwoDofWristController::pad(int val)
{
    // Pad with zeros to the left to return a 6-character string
    std::string valStr = std::to_string(val);
    return std::string(6 - valStr.size(), '0') + valStr;
}
