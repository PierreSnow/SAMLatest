#ifndef READEMG_H
#define READEMG_H

#include "sam/sam.h"
#include "utils/interfaces/mqtt_user.h"
#include "utils/threaded_loop.h"

class ReadEmg : public ThreadedLoop, public MqttUser {
public:
    ReadEmg(std::shared_ptr<SAM::Components> robot);
    ~ReadEmg() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    void loopAdc();
    void loopMyoBand();

    clock::time_point _start_time;

private:
    std::shared_ptr<SAM::Components> robot_;
    uint16_t adcValues_[SAM::Sensors::c_nElectrodes];
    std::vector<int32_t> myoValues_;
};

#endif // READEMG_H
