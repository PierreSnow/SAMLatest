#include "readAdc.h"
#include "algo/myocontrol.h"
#include "ui/visual/ledstrip.h"
#include <iostream>
#include "utils/check_ptr.h"

ReadADC::ReadADC(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Read ADC", .025)
    , robot_(robot)
{
    _menu->set_description("Read ADC");
    _menu->set_code("adc");
}

ReadADC::~ReadADC()
{
    stop_and_join();
}

bool ReadADC::setup()
{
    robot_->user_feedback.leds->setBracelet(LedStrip::white);

    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        adcValues_[i] = 0;
    }

    _start_time = clock::now();

    return true;
}

void ReadADC::cleanup()
{
}

void ReadADC::loop(double, clock::time_point time)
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

void ReadADC::loopMyoBand()
{
    std::vector<int32_t> rms = robot_->sensors.myoband->get_emgs_rms();
    if (rms.size() < 8)
        return;
    for (int i = 0; i < 8; i++) {
        _mqtt.publish("sam/emg/myo/" + std::to_string(i), std::to_string(rms[i]));
        std::cout << rms[i] << "\t";
    }
    std::cout << std::endl;
}

void ReadADC::loopAdc()
{
    robot_->sensors.readEmgChannels(adcValues_);
    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        _mqtt.publish("sam/emg/time/" + std::to_string(i), std::to_string(adcValues_[i]));
        std::cout << adcValues_[i] << "\t";
    }
    std::cout << std::endl;
}
