#ifndef LEARN_H
#define LEARN_H

#include "sam/sam.h"
#include "mav.h"
#include "utils/threaded_loop.h"
#include <fstream>

class Learn : public ThreadedLoop
{
public:
    Learn(std::shared_ptr<SAM::Components> robot, std::string username);
    ~Learn() override;

    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

private:
    double window[NUMCHANNELS][WINSIZE];    // moving window

    std::shared_ptr<SAM::Components> _robot;
    std::string _username;
    std::ifstream _learningInfoFile;
    std::ofstream _learningRawFile;
    std::ofstream _learningFile;
};

#endif // LEARN_H