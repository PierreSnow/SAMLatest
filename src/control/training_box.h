#ifndef TRAININGBOX_H
#define TRAININGBOX_H

#include "sam/sam.h"
#include "utils/interfaces/mqtt_user.h"
#include "utils/threaded_loop.h"
#include <fstream>

class TrainingBox : public ThreadedLoop, public MqttUser {
public:
    TrainingBox(std::shared_ptr<SAM::Components> robot);
    ~TrainingBox() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

private:
    void readAllADC();

    std::shared_ptr<SAM::Components> _robot;
    static const uint16_t _n_electrodes = 6;
    int16_t _electrodes[_n_electrodes];
    int _th[_n_electrodes];

    static const uint16_t _order_filter = 3;
    double _filter_coef[_order_filter+1];
    
    clock::time_point _start_time;
    std::ofstream _file;

    bool _start = 1;
};

#endif // TRAININGBOX_H
