#ifndef IMPEDANCE_BOWDEN_H
#define IMPEDANCE_BOWDEN_H

#include "sam/sam.h"
#include "utils/threaded_loop.h"

class ImpedanceBowden : public ThreadedLoop {
public:
    explicit ImpedanceBowden(std::shared_ptr<SAM::Components> robot);
    ~ImpedanceBowden() override;

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;
    float _elbowangle;
    float _elbowangleprev;
    float _elbowvelocity;
    float _e1;
    float _e2;
    float _sign_e1;
    float _sign_e2;
    int adc0Value_; 
    float _thetad;
    std::ofstream outputFile_;  
    std::shared_ptr<SAM::Components> robot_;
};

#endif // TESTBNO_H

