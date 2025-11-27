#ifndef SENDEMG_MQTT_H
#define SENDEMG_MQTT_H

#include "sam/sam.h"
#include "utils/interfaces/mqtt_user.h"
#include "utils/threaded_loop.h"

class SendEMG_mqtt : public ThreadedLoop, public MqttUser {
public:
    explicit SendEMG_mqtt(std::shared_ptr<SAM::Components> robot);
    ~SendEMG_mqtt() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

private:
    static constexpr double c_period = 40.;  // [ms]
    std::shared_ptr<SAM::Components> robot_;
    uint16_t emgValues_[SAM::Sensors::c_nElectrodes];
    clock::time_point startTime_;
};

#endif // SENDEMG_MQTT_H
