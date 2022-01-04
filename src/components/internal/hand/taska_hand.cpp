#include "taska_hand.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <iostream>

TaskaHand::TaskaHand()
    : ThreadedLoop("taska_hand", 0.)
{
    _dac = std::make_unique<MCP4728>("/dev/i2c-1", 0x61);

    _menu->set_description("Taska Hand ");
    _menu->set_code("taska");

    _menu->add_item("s", "Stop", [this](std::string) { makeContraction(STOP); });
    _menu->add_item("c", "Contraction (1-2)", [this](std::string args) { if(args.length() == 0) args = "1"; makeContraction(CONTRACTION, std::stoi(args)); });
    _menu->add_item("dc", "Double Contraction", [this](std::string) { makeContraction(DOUBLE_CONTRACTION); });
    _menu->add_item("h", "Hold", [this](std::string) { makeContraction(HOLD); });
    _menu->add_item("lh", "Long Hold", [this](std::string) { makeContraction(LONG_HOLD); });
    _menu->add_item("cc", "Co Contraction", [this](std::string) { makeContraction(CO_CONTRACTION); });
    _menu->add_item("lcc", "Long Co Contraction", [this](std::string) { makeContraction(LONG_CO_CONTRACTION); });
}

TaskaHand::~TaskaHand()
{
    stop_and_join();
}

bool TaskaHand::setup()
{
    return true;
}

void TaskaHand::loop(double, clock::time_point)
{
    for (; _cfg.n_contractions > 0; --_cfg.n_contractions) {
        if (_cfg.emg1_activated && !_cfg.emg2_activated) {
            _dac->analogWrite(2,_cfg.intensity*250);
            _dac->analogWrite(3,0);
        } else if (!_cfg.emg1_activated && _cfg.emg2_activated){
            _dac->analogWrite(2,0);
            _dac->analogWrite(3,_cfg.intensity*250);
        } else if (_cfg.emg1_activated && _cfg.emg2_activated) {
            _dac->analogWrite(0, 0, _cfg.intensity*250, _cfg.intensity*250);
        } else {
            _dac->analogWrite(2,0);
            _dac->analogWrite(3,0);
        }

        if (_cfg.time_limited) {

            std::this_thread::sleep_for(std::chrono::microseconds(_cfg.time_contraction_us));

            _dac->analogWrite(2,0);
            _dac->analogWrite(3,0);

            if (_cfg.n_contractions > 1)
                std::this_thread::sleep_for(std::chrono::microseconds(_cfg.time_between_contractions_us));
        }
    }

    stop();
}

void TaskaHand::cleanup()
{
}

void TaskaHand::makeContraction(CONTRACTION_TYPE contraction_type, int emg, uint16_t intensity)
{
    if (_thread.joinable()) {
        _thread.join();
    }

    _cfg.time_contraction_us = 300000;
    _cfg.time_between_contractions_us = 200000;

    _cfg.intensity = intensity;
    if (intensity > 9) {
        _cfg.intensity = 9;
    } else if (intensity < 1) {
        _cfg.intensity = 1;
    }

    if (emg == 1) {
        _cfg.emg1_activated = true;
        _cfg.emg2_activated = false;
    } else {
        _cfg.emg2_activated = true;
        _cfg.emg1_activated = false;
    }

    _cfg.n_contractions = 1;

    _cfg.time_limited = true;

    switch (contraction_type) {
    case CONTRACTION:
        _cfg.time_contraction_us = 100000;
        _cfg.time_limited = false;
        break;
    case HOLD:
        _cfg.time_contraction_us = 2000000;
        _cfg.emg1_activated = true;
        _cfg.emg2_activated = false;
        _cfg.intensity = 6;
        break;
    case LONG_HOLD:
        _cfg.time_contraction_us = 3000000;
        _cfg.emg1_activated = true;
        _cfg.emg2_activated = false;
        _cfg.intensity = 6;
        break;
    case DOUBLE_CONTRACTION:
        _cfg.n_contractions = 2;
        _cfg.emg1_activated = true;
        _cfg.emg2_activated = false;
        _cfg.intensity = 6;
        break;
    case CO_CONTRACTION:
        _cfg.time_contraction_us = 250000;
        _cfg.emg1_activated = true;
        _cfg.emg2_activated = true;
        _cfg.intensity = 6;
        break;
    case LONG_CO_CONTRACTION:
        _cfg.time_contraction_us = 1500000;
        _cfg.emg1_activated = true;
        _cfg.emg2_activated = true;
        _cfg.intensity = 6;
        break;
    case STOP:
        _cfg.emg1_activated = false;
        _cfg.emg2_activated = false;
        _cfg.time_limited = false;
    }

    start();
}

