#ifndef MOTORPLATFORM_H
#define MOTORPLATFORM_H

#include "actuator.h"

class MotorPlatform : public Actuator{
public:
    MotorPlatform();

    void calibrate();
    void set_velocity(float v);
    bool check_limits();
    int get_max_enc() const;
    int get_min_enc() const;
    int get_enc_value();

private:
    int max_enc_ = 25000;
    int min_enc_ = 0;
};

#endif // MOTORPLATFORM_H
