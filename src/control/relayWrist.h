#ifndef RELAYWRIST_H
#define RELAYWRIST_H

#include "sam/sam.h"
#include "control/cybathlon.h"
#include "utils/interfaces/mqtt_user.h"
#include "utils/threaded_loop.h"
#include <fstream>
#include <array>
#include <random>

class RelayWrist : public ThreadedLoop, public MqttUser {
public:
    explicit RelayWrist(std::shared_ptr<SAM::Components> robot);
    ~RelayWrist() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

private:
    static constexpr double c_period = 40.;  // [ms]

    std::shared_ptr<SAM::Components> robot_;
    SAM::Joints::State pronosupState_ = SAM::Joints::STOP,
                       flexorState_ = SAM::Joints::STOP;

    uint16_t adcValues_[2] = {0, 0};
};

#endif // RELAYWRIST_H
