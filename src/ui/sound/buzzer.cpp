#include "buzzer.h"

Buzzer::Buzzer(int pin)
    : ThreadedLoop("buzzer", 0.)
    , _gpio(pin, GPIO::DIR_OUTPUT, GPIO::PULL_NONE)
{
    _gpio = 0;
}

Buzzer::~Buzzer()
{
    stop_and_join();
}

void Buzzer::setPin(int pin) {
    _gpio.setPin(pin);
}

bool Buzzer::setup()
{
    return true;
}

void Buzzer::loop(double, clock::time_point)
{
    for (; _cfg.n_buzzes > 0; --_cfg.n_buzzes) {
        for (int i = 0; i < _cfg.n_pulses; i++) {
            _gpio = 1;
            std::this_thread::sleep_for(std::chrono::microseconds(_cfg.half_period_us));
            _gpio = 0;
            std::this_thread::sleep_for(std::chrono::microseconds(_cfg.half_period_us));
        }
        if (_cfg.n_buzzes > 0)
            std::this_thread::sleep_for(std::chrono::microseconds(_cfg.time_between_buzzes_us));
    }
    stop();
}

void Buzzer::cleanup()
{
}

void Buzzer::makeNoise(BUZZ_TYPE buzz_type, int freq)
{
    if (_thread.joinable()) {
        _thread.join();
    }

    //_cfg.n_pulses = 500;
    _cfg.n_pulses = static_cast<int>(freq/20);
    _cfg.half_period_us = static_cast<int>(1000000. / freq);
    _cfg.time_between_buzzes_us = 200000;
    _cfg.n_buzzes = 1;

    switch (buzz_type) {
    case NO_BUZZ:
        return;
    case STANDARD_BUZZ:
        break;
    case LONG_BUZZ:
        // Approx. 300 ms single tone.
        _cfg.n_pulses = static_cast<int>(freq * 0.3);
        break;
    case DOUBLE_BUZZ:
        _cfg.n_buzzes = 2;
        break;
    case TRIPLE_BUZZ:
        _cfg.n_pulses = 200;
        _cfg.time_between_buzzes_us = 50000;
        _cfg.n_buzzes = 3;
        break;
    case SHORT_BUZZ:
        //_cfg.n_pulses = 200;
        _cfg.n_pulses = static_cast<int>(freq/50);
        break;
    case SHORT_DOUBLE:
        _cfg.n_buzzes = 2;
        _cfg.n_pulses = 200;
        _cfg.time_between_buzzes_us = 50000;
        break;
    case ERROR_BUZZ:
        _cfg.n_pulses = 200;
        _cfg.time_between_buzzes_us = 75000;
        _cfg.n_buzzes = 5;
        break;
    }

    start();
}
