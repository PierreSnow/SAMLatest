#include "rsl_hand.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <iostream>

RSLHand::RSLHand()
    : ThreadedLoop("rsl_hand", 0.)
{
    _dac = std::make_unique<MCP4728>("/dev/i2c-1", 0x61);

    _menu->set_description("RSL Hand ");
    _menu->set_code("rsl");

    _menu->add_item("s", "Stop", [this](std::string) { makeContraction(STOP); });
    _menu->add_item("c", "Contraction (1-2)", [this](std::string args) { if(args.length() != 1) args = "1"; makeContraction(CONTRACTION, std::stoi(args)); });
}

RSLHand::~RSLHand()
{
    stop_and_join();
}

bool RSLHand::setup()
{
    return true;
}

void RSLHand::loop(double, clock::time_point)
{
    if (_cfg.emg1_activated && !_cfg.emg2_activated) {
        _dac->analogWrite(2, _cfg.intensity * 250);
        _dac->analogWrite(3, 0);
    } else if (!_cfg.emg1_activated && _cfg.emg2_activated) {
        _dac->analogWrite(2, 0);
        _dac->analogWrite(3, _cfg.intensity * 250);
    } else {
        _dac->analogWrite(2, 0);
        _dac->analogWrite(3, 0);
    }

    stop();
}

void RSLHand::cleanup()
{
}

void RSLHand::makeContraction(CONTRACTION_TYPE contraction_type, int emg, uint16_t intensity)
{
    if (_thread.joinable()) {
        _thread.join();
    }

    _cfg = {};

    if (contraction_type == CONTRACTION) {
        _cfg.intensity = intensity;
        if (intensity > 9) {
            _cfg.intensity = 9;
        } else if (intensity < 1) {
            _cfg.intensity = 1;
        }
        if (emg == 1) {
            _cfg.emg1_activated = true;
        } else {
            _cfg.emg2_activated = true;
        }
    }

    start();
}
