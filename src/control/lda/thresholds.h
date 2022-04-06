#ifndef THRESHOLDS_H
#define THRESHOLDS_H

#include "sam/sam.h"
#include "mav.h"
#include "utils/threaded_loop.h"
#include <fstream>

class Thresholds : public ThreadedLoop
{
public:
    Thresholds(std::shared_ptr<SAM::Components> robot, std::string username);
    ~Thresholds() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

private:
    std::array<double, NUMCHANNELS> max;
    double window[NUMCHANNELS][WINSIZE];    // moving window
    int counter;

    std::shared_ptr<SAM::Components> _robot;
    std::string _username;
    std::ofstream _file;
};

#endif // THRESHOLDS_H