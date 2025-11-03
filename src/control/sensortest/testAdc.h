#ifndef TESTADC_H
#define TESTADC_H

#include "sam/sam.h"
#include "utils/interfaces/mqtt_user.h"
#include "utils/threaded_loop.h"

class TestAdc : public ThreadedLoop, public MqttUser {
public:
    TestAdc(std::shared_ptr<SAM::Components> robot);
    ~TestAdc() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    void loopAdc();
    void loopMyoBand();

private:
    std::shared_ptr<SAM::Components> robot_;
    uint16_t adcValues_[SAM::Sensors::c_nElectrodes];
    std::vector<int32_t> myoValues_;
};

#endif // TESTADC_H
