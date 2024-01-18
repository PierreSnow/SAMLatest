#ifndef HOSMERELBOW_H
#define HOSMERELBOW_H

#include "actuator.h"

class HosmerElbow : public Actuator {
public:
    HosmerElbow();

    void calibrate();
};
#endif // HOSMERELBOW_H
