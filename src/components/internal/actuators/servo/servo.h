#ifndef SERVO_H
#define SERVO_H

#include "components/internal/gpio/gpio.h"
#include "utils/threaded_loop.h"

namespace Servo {

class BaseServo {
public:
    BaseServo() {};
    virtual ~BaseServo() {};
    virtual void setPulseRange(int minPW_us, int maxPW_us);
    void setPositionRange(double minPos, double maxPos);
    int getPulseWidthfromPos(double ang);

protected:
    // Default: standard parameters for position control servos
    double minPos_ = 0.;    // [°]
    double maxPos_ = 180.;  // [°]
    int minPulseWidth_ = 1000;  // [us]
    int maxPulseWidth_ = 2000;  // [us]

    int currentPulseWidth_;  // [us]
};

class ServoGpio : public ThreadedLoop, public BaseServo {
public:
    ServoGpio(int pin, double period_ms=20.);
    ~ServoGpio() override;
    void setPulseRange(int minPW_us, int maxPW_us) override;

    void setPosition(double ang);

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    bool b_isLoopActive_ = false;
    double period_;  // [ms]
    GPIO outputPin_;
};

class ServoPwm : BaseServo {
public:
    ServoPwm();
    ~ServoPwm();

    void setPosition(double ang);
private:
    static constexpr double c_clockFreq = 9375.;  // [Hz]
    static const int c_pwmRange = 1024;
};

}

#endif // SERVO_H
