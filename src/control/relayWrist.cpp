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

void RelayWrist::cleanup()
{
    robot_->joints.twoDofWrist->stopBoth();
}

bool RelayWrist::setup()
{
    return true;
}

void RelayWrist::loop(double dt, clock::time_point time)
{
    static ActuatorState flexorState;

    // Read command signals from analog inputs
    adcValues_[0] = robot_->sensors.adc0->readADC_SingleEnded(2);
    adcValues_[1] = robot_->sensors.adc0->readADC_SingleEnded(3);

    std::cout << adcValues_[0] << "\t" << adcValues_[1] << std::endl;

    // EMG7
    if (adcValues_[0] > 9000 &&
        adcValues_[0] > adcValues_[1] + 2000) {
        if (flexorState != POS) {  // Flexion
            robot_->joints.twoDofWrist->setVelFlexor(10.);
            flexorState = POS;
        }
    }
    // EMG8
    else if (adcValues_[1] > 9000 &&
             adcValues_[1] > adcValues_[0] + 2000) {
        if (flexorState != NEG) {  // Extension
            robot_->joints.twoDofWrist->setVelFlexor(-10.);
            flexorState = NEG;
        }
    }
    // Stop flexion-extension
    else if (flexorState != STOP) {
        robot_->joints.twoDofWrist->setVelFlexor(0.);
        flexorState = STOP;
    }
}