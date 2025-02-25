#include "relayWrist.h"
#include "utils/check_ptr.h"

RelayWrist::RelayWrist(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("RelayWrist", c_period / 1000.)
    , robot_(robot)
{
    if (!check_ptr(robot_->joints.twoDofWrist)) {
        throw std::runtime_error("RelayWrist is missing components");
    }

    _menu->set_description("RelayWrist");
    _menu->set_code("rw");
    _menu->add_item(robot_->joints.twoDofWrist->menu());
}

RelayWrist::~RelayWrist()
{
    stop_and_join();
}

bool RelayWrist::setup()
{
    if (!robot_->joints.twoDofWrist->isCalibrated()) {
        robot_->joints.twoDofWrist->setEncodersZero();
    }
    return true;
}

void RelayWrist::cleanup()
{
    robot_->joints.twoDofWrist->stopActuators();
}

void RelayWrist::loop(double dt, clock::time_point time)
{
    // Read command signals from analog inputs
    adcValues_[0] = robot_->sensors.adc0->readADC_SingleEnded(2);
    adcValues_[1] = robot_->sensors.adc0->readADC_SingleEnded(3);

    std::cout << adcValues_[0] << "\t" << adcValues_[1] << std::endl;

    // EMG6
    if (adcValues_[0] > 4000 && adcValues_[0] < 9000) {
        if (pronosupState_ != Cybathlon::SUPIN_FLEX_OPEN) {  // Supination
            robot_->joints.twoDofWrist->setVelPronosup(20.);
            pronosupState_ = Cybathlon::SUPIN_FLEX_OPEN;
        }
    }
    // EMG4
    else if (adcValues_[0] > 9000) {
        if (pronosupState_ != Cybathlon::PRONAT_EXTEND_CLOSE) {  // Pronation
            robot_->joints.twoDofWrist->setVelPronosup(-20.);
            pronosupState_ = Cybathlon::PRONAT_EXTEND_CLOSE;
        }
    }
    // Stop prono-supination
    else if (pronosupState_ != Cybathlon::STOP) {
        robot_->joints.twoDofWrist->setVelPronosup(0.);
        pronosupState_ = Cybathlon::STOP;
    }

    // EMG7
    if (adcValues_[1] > 4000 && adcValues_[1] < 9000) {
        if (flexorState_ != Cybathlon::SUPIN_FLEX_OPEN) {  // Flexion
            robot_->joints.twoDofWrist->setVelFlexor(10.);
            flexorState_ = Cybathlon::SUPIN_FLEX_OPEN;
        }
    }
    // EMG8
    else if (adcValues_[1] > 9000) {
        if (flexorState_ != Cybathlon::PRONAT_EXTEND_CLOSE) {  // Extension
            robot_->joints.twoDofWrist->setVelFlexor(-10.);
            flexorState_ = Cybathlon::PRONAT_EXTEND_CLOSE;
        }
    }
    // Stop flexion-extension
    else if (flexorState_ != Cybathlon::STOP) {
        robot_->joints.twoDofWrist->setVelFlexor(0.);
        flexorState_ = Cybathlon::STOP;
    }
}