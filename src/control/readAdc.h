#ifndef READADC_H
#define READADC_H

#include "sam/sam.h"
#include "utils/interfaces/mqtt_user.h"
#include "utils/threaded_loop.h"

class ReadADC : public ThreadedLoop, public MqttUser {
public:
    ReadADC(std::shared_ptr<SAM::Components> robot);
    ~ReadADC() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    void loopAdc();
    void loopMyoBand();

    clock::time_point _start_time;

private:
    std::shared_ptr<SAM::Components> robot_;
    uint16_t adcValues_[SAM::Sensors::c_nElectrodes];
};

#endif // READADC_H
