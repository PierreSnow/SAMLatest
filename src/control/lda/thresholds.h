#ifndef THRESHOLDS_H
#define THRESHOLDS_H

#include "sam/sam.h"
#include "meta_classif.h"
#include "utils/threaded_loop.h"
#include <fstream>

class Thresholds : public ThreadedLoop
{
public:
    Thresholds(std::shared_ptr<SAM::Components> robot);
    ~Thresholds() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

private:
    std::array<double, NUMCHANNELS> max;
    double window[NUMCHANNELS][WINSIZE];    // moving window
    int counter;

    std::string username;

    std::shared_ptr<SAM::Components> _robot;
    clock::time_point _start_time;
    std::ofstream _file;
};

#endif // THRESHOLDS_H