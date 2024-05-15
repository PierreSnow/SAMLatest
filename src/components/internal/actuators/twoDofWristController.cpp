#include "twoDofWristController.h"
#include "utils/check_ptr.h"

TwoDofWristController::TwoDofWristController(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Two-DoF wrist controller", c_period / 1000.)
    , robot_(robot)
{
    if (!check_ptr(robot_->joints.wrist_flexion) &&
        robot_->joints.wrist_flexion->address() == 0x85) {
        throw std::runtime_error("Two-dof wrist controller is missing components");
    }

    _menu->set_description("Two-DoF wrist controller");
    _menu->set_code("tdwrist");
    _menu->add_item("ffw", "Send feed-forward commands", [this](std::string args) { setFeedforward(args); });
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
    // Stop both actuators
    robot_->joints.wrist_pronation->forward(0);
    robot_->joints.wrist_flexion->forward(0);
}

void TwoDofWristController::loop(double dt, clock::time_point time)
{
    // Loop is not involved in control but performs angular limit checks on flexor
    if (abs(getActualFlexorPos()) >= TwoDofWrist::Flexor::c_maxAbsAngle) {
        MenuBackend::broker.handle_input("stop");  // Stopping loop will also stop actuators
    }
}

void TwoDofWristController::setVelocities(double velPronosup, double velFlexor)
{
    // Do not put in motion if not calibrated
    if (!isCalibrated_) {
        // Check if direction of motion is compatible with current flexor position
        bool isMotionOk = false;  // @SM TODO
        if (isMotionOk) {
            robot_->joints.wrist_pronation->set_velocity(velPronosup);
            robot_->joints.wrist_flexion->set_velocity(velFlexor - velPronosup / c_gearCoupling);
        }
    }
}

void TwoDofWristController::calibrateBoth()
{
    // Pronosup DoF is capable of continuous rotation, so current position is set as zero
    robot_->joints.wrist_pronation->set_encoder_position(0);
    robot_->joints.wrist_pronation->set_calibrated(true);
    // Flexor DoF's angular range depends on pronosup DoF
    robot_->joints.wrist_pronation->calibSafe();

    isCalibrated_ = true;
}

double TwoDofWristController::getActualFlexorPos()
{
    return robot_->joints.wrist_flexion->pos() + robot_->joints.wrist_pronation->pos() / c_gearCoupling;
}

void TwoDofWristController::setFeedforward(std::string args)
{
    // Parse command-line arguments
    int motorCmd[2] = {0, 0};  // Initialized with default values
    std::string substring = args;
    int argIndex = 0;
    bool keepParsing = true;
    while (keepParsing) {
        uint32_t nextPos = substring.find_first_of(' ');  // Arguments are separated by spaces
        try {
            motorCmd[argIndex] = stoi(substring.substr(0, nextPos));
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

    // Send feed-forward commands to both motors involved in 2-DoF wrist
    if (abs(motorCmd[0]) <= 127 && abs(motorCmd[1]) <= 127) {
        if (motorCmd[0] >= 0) {
            robot_->joints.wrist_pronation->forward(motorCmd[0]);
        } else {
            robot_->joints.wrist_pronation->backward(- motorCmd[0]);
        }
        if (motorCmd[1] >= 0) {
            robot_->joints.wrist_flexion->forward(motorCmd[1]);
        } else {
            robot_->joints.wrist_flexion->backward(- motorCmd[1]);
        }
    }
}
