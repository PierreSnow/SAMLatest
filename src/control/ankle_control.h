//
// Created by apolline on 2/4/25.
//

#ifndef ANKLE_CONTROL_H
#define ANKLE_CONTROL_H

#include "sam/sam.h"
#include "utils/threaded_loop.h"
#include "components/internal/actuators/KtechMG4010i36.h"
#include <iostream>
#include <termios.h>
#include <unistd.h>

class AnkleControl : public ThreadedLoop {
public:
    explicit AnkleControl(std::shared_ptr<SAM::Components> robot);
    ~AnkleControl() override;

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;
    char getKeyPress();

    std::shared_ptr<SAM::Components> robot_;
    clock::time_point startTime_;

    int16_t force_back_;
    int16_t force_front_;
    int16_t initFSR_back_;
    int16_t initFSR_front_;

    double angle_max_ = 30.0; // degree
    double angle_min_ = -30.0; // degree

    double error_angle_;
    double current_angle_;
    double objectif_angle_ = 0.0; // degree
    int16_t epsilon = 100;

    Eigen::Quaterniond qTibias_, qFoot_;
    float acc_tibias_[3];
    float acc_foot_[3];
};


#endif //ANKLE_CONTROL_H
