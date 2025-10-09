#include "rsl_hand.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <iostream>

RSLHand::RSLHand()
    : ThreadedLoop("rsl_hand", 0.)
{
    dac_ = std::make_unique<MCP4728>("/dev/i2c-1", 0x61);

    _menu->set_description("RSL Steeper Hand ");
    _menu->set_code("rsl");
    _menu->add_item("s", "Stop", [this](std::string) { makeContraction(STOP); });
    _menu->add_item("o", "Open", [this](std::string arg) { if (arg.length() != 1) arg = "9"; makeContraction(CONTRACTION, 1, std::stoi(arg)); });
    _menu->add_item("c", "Close", [this](std::string arg) { if (arg.length() != 1) arg = "9"; makeContraction(CONTRACTION, 2, std::stoi(arg)); });
    _menu->add_item("dc", "Output on DAC channel", [this](std::string arg) { if (arg.length() != 1) arg = "0"; dac_->analogWrite(stoi(arg), 1000); });
    _menu->add_item("sa", "Stop all channels", [this](std::string) { dac_->analogWrite(0, 0, 0, 0);} );
    _menu->add_item("dz", "Switch to DAC0", [this](std::string) { dac_ = std::make_unique<MCP4728>("/dev/i2c-1", 0x60); });
    _menu->add_item("cl", "cl strong", [this](std::string) { dac_->analogWrite(3, 2000); });

}

RSLHand::~RSLHand()
{
    stop_and_join();
}

bool RSLHand::setup()
{
    return true;
}

void RSLHand::cleanup()
{
}

void RSLHand::loop(double, clock::time_point)
{
    uint16_t contractIntensity = cfg_.intensity * c_analogSlope + c_analogIntercept;
    if (cfg_.emg1_activated && !cfg_.emg2_activated) {
        dac_->analogWrite(2, contractIntensity);
        dac_->analogWrite(3, 0);
    } else if (!cfg_.emg1_activated && cfg_.emg2_activated) {
        dac_->analogWrite(2, 0);
        dac_->analogWrite(3, contractIntensity);
    } else {
        dac_->analogWrite(2, 0);
        dac_->analogWrite(3, 0);
    }

    stop();
}

void RSLHand::makeContraction(CONTRACTION_TYPE contraction_type, int emg, uint16_t intensity)
{
    if (_thread.joinable()) {
        _thread.join();
    }

    cfg_ = {};

    if (contraction_type == CONTRACTION) {
        cfg_.intensity = intensity;
        if (intensity > 9) {
            cfg_.intensity = 9;
        } else if (intensity < 1) {
            cfg_.intensity = 1;
        }
        if (emg == 1) {
            cfg_.emg1_activated = true;
        } else {
            cfg_.emg2_activated = true;
        }
    }

    start();
}
