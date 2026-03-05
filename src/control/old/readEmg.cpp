#include "../readEmg.h"
#include "../algo/myocontrol.h"
#include "ui/visual/ledstrip.h"
#include "utils/check_ptr.h"

ReadEmg::ReadEmg(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Read EMG", .025)
    , robot_(robot)
{
    _menu->set_description("Read EMG");
    _menu->set_code("emg");
}

ReadEmg::~ReadEmg()
{
    stop_and_join();
}

bool ReadEmg::setup()
{
    robot_->user_feedback.leds->setBracelet(LedStrip::white);

    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        adcValues_[i] = 0;
    }
    myoValues_ = {0, 0, 0, 0, 0, 0, 0, 0};

    _start_time = clock::now();

    return true;
}

void ReadEmg::cleanup()
{
}

void ReadEmg::loop(double, clock::time_point time)
{
    if (robot_->sensors.myoband) {
        if (robot_->sensors.myoband->connected()) {
            loopMyoBand();
        } else {
            loopAdc();
        }
    }  else {
        loopAdc();
    }
}

void ReadEmg::loopMyoBand()
{
    myoValues_ = robot_->sensors.myoband->get_emgs_rms();
    if (myoValues_.size() < 8)
        return;

    std::string payload = "";
    for (int i = 0; i < 8; i++) {
        payload += std::to_string(myoValues_[i]) + ",";
        std::cout << myoValues_[i] << "\t";
    }
    _mqtt.publish("sam/emg/myoband1to8", payload);
    std::cout << std::endl;
}

void ReadEmg::loopAdc()
{
    robot_->sensors.readEmgChannels(adcValues_);

    std::string payload = "";
    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        payload += std::to_string(adcValues_[i]) + ",";
        std::cout << adcValues_[i] << "\t";
    }
    _mqtt.publish("sam/emg/values1to8", payload);
    std::cout << std::endl;
}
