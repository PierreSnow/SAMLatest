#include "testAdc.h"
#include "ui/visual/ledstrip.h"
#include "utils/check_ptr.h"

TestAdc::TestAdc(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Test ADC", .025)
    , robot_(robot)
{
    _menu->set_description("Test ADC & Myo band");
    _menu->set_code("adc");
}

TestAdc::~TestAdc()
{
    stop_and_join();
}

bool TestAdc::setup()
{
    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        adcValues_[i] = 0;
    }
    myoValues_ = {0, 0, 0, 0, 0, 0, 0, 0};

    return true;
}

void TestAdc::cleanup()
{
}

void TestAdc::loop(double, clock::time_point time)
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

void TestAdc::loopMyoBand()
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

void TestAdc::loopAdc()
{
    robot_->sensors.readEmgChannels(adcValues_);

    std::string payload = "";
    for (int i = 0; i < SAM::Sensors::c_nElectrodes; i++) {
        payload += std::to_string(adcValues_[i]) + ",";
    }
    _mqtt.publish("sam/emg/values1to8", payload);
    std::replace(payload.begin(), payload.end(), ',', '\t');
    std::cout << payload << std::endl;
}
