#ifndef MOTORPLATFORM_H
#define MOTORPLATFORM_H

#include "actuator.h"

class MotorPlatform : public Actuator{
public:
    MotorPlatform();

    void calibrate(int max_inc, int min_inc);
    void set_velocity(float v);
    bool check_limits(int pos);
    int get_max_enc() const;
    int get_min_enc() const;
    int get_enc_value();
    int get_speed_value();
    void set_velocity_param(float kp, float ki, float kd, unsigned int qpps);

private:
    int max_enc_ = 27000;
    int min_enc_ = 0;
};

#endif // MOTORPLATFORM_H
