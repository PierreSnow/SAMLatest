#include "servo.h"
#include <bcm2835.h>
#include <iostream>

using namespace Servo;

// Generic class
void BaseServo::setPulseRange(int minPW_us, int maxPW_us)
{
    if (0. < minPW_us &&
        minPW_us < maxPW_us)
    {
        minPulseWidth_ = minPW_us;
        maxPulseWidth_ = maxPW_us;
    } else {
        throw std::runtime_error("SERVO - Invalid values for pulse width range");
    }
}

void BaseServo::setPositionRange(double minPos, double maxPos)
{
    if (minPos < maxPos &&
        maxPos - minPos <= 180.)
    {
        minPos_ = minPos;
        maxPos_ = maxPos;
    } else {
        throw std::runtime_error("SERVO - Invalid values for position range");
    }
}

int BaseServo::getPulseWidthfromPos(double pos)
{
    double boundedAng = std::max(minPos_, std::min(pos, maxPos_));
    double slope = (maxPulseWidth_ - minPulseWidth_) / (maxPos_ - minPos_);
    double pw = slope * (boundedAng - minPos_) + minPulseWidth_;

    return pw;
}

//
//
// GPIO-based class
ServoGpio::ServoGpio(int pin, double period_ms)
    : ThreadedLoop("servoGpio", period_ms / 1000.)
    , period_(period_ms)
    , outputPin_(pin, GPIO::DIR_OUTPUT, GPIO::PULL_NONE)
{
    outputPin_ = 0;
    _menu->set_code("servo");
    _menu->set_description("Servomoteur");
    _menu->add_item("pos", "Position",  [this](std::string) { setPosition('0'); });
    _menu->add_item("setPos", "Changer position",  [this](std::string) {getPulseWidthfromPos('40'); });
}

ServoGpio::~ServoGpio()
{
    stop_and_join();
}

bool ServoGpio::setup()
{
    b_isLoopActive_ = true;
    return true;
}

void ServoGpio::cleanup()
{
    b_isLoopActive_ = false;
    outputPin_ = 0;
}

void ServoGpio::loop(double dt, clock::time_point time)
{
    outputPin_ = 1;
    std::this_thread::sleep_for(std::chrono::microseconds(currentPulseWidth_));
    // After pulse, pin goes back to LOW state for the rest of the period
    // minus 20 us to account for overhead
    outputPin_ = 0;
    int lowStateWidth = static_cast<int>(period_ * 1000. - currentPulseWidth_ - 20.);
    std::this_thread::sleep_for(std::chrono::microseconds(lowStateWidth));
}

void ServoGpio::setPosition(double ang)
{
    currentPulseWidth_ = getPulseWidthfromPos(ang);
    if (!b_isLoopActive_) {
        start();
    }
}

void ServoGpio::setPulseRange(int minPW_us, int maxPW_us)
{
    if (maxPW_us < period_ * 1000.)
    {
        BaseServo::setPulseRange(minPW_us, maxPW_us);
    } else {
        throw std::runtime_error("SERVO - Invalid values for position range");
    }
}

//
//
// Class based on low-level PWM (NOT OPERATIONAL)
ServoPwm::ServoPwm()
{
    // Downscale PWM base clock from 19.2 MHz to 9.375 kHz
    bcm2835_pwm_set_clock(BCM2835_PWM_CLOCK_DIVIDER_2048);
    bcm2835_pwm_set_mode(0, 1, 1);  // Channel 0, Markspace 1
    bcm2835_pwm_set_range(0, c_pwmRange);
}

ServoPwm::~ServoPwm()
{
}

void ServoPwm::setPosition(double ang)
{
    double dutyCycle = getPulseWidthfromPos(ang) / c_clockFreq;
    // ISSUE: even with highest clock divider available, frequency is too
    // high for pulse width to range between 500 and 2500 microseconds,
    // as most servomotors expect
    bcm2835_pwm_set_data(0, static_cast<int>(dutyCycle * c_pwmRange));
}
