#ifndef MAV_H
#define MAV_H

#include "sam/sam.h"
#include "utils/threaded_loop.h"
#include <fstream>

#define NUMCHANNELS 8
#define WINSIZE 256
#define WININC 64

class MAV : public ThreadedLoop
{
public:
    MAV(std::shared_ptr<SAM::Components> robot, std::string username);
    ~MAV() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

private:
    std::array<double, NUMCHANNELS> mean;
    std::array<double, NUMCHANNELS> max;
    std::array<double, NUMCHANNELS> min;
    std::array<double, NUMCHANNELS> realStd;
    int counter;

    std::shared_ptr<SAM::Components> _robot;
    std::string _username;
    std::ofstream _file;
};

#endif // MAV_H