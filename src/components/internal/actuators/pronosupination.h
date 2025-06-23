#ifndef PRONOSUPINATION_H
#define PRONOSUPINATION_H

#include "actuator.h"

// #include "sam/sam.h" // Wedelin

class PronoSupination : public Actuator {
public:
    PronoSupination();

    void set_velocity_safe(double deg_s);
    void calibrate();

private:
    void cleanup(); // Wendelin
    //std::shared_ptr<SAM::Components> robot_; // Wendelin
};

#endif // PRONOSUPINATION_H
