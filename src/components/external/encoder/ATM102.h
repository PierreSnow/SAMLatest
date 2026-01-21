//
// Created by apolline on 11/13/25.
//

#ifndef SAM_ATM102_H
#define SAM_ATM102_H

#include <iostream>
#include "utils/threaded_loop.h"
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cstring>

class ATM102 : public ThreadedLoop {
public:
    ATM102();
    ~ATM102();
    long get_enc();
    double get_angle();
    int ppr_ = 5120.0; // pulses per revolution 5120
private:
    void init();
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    long enc_value_ = 0; // encoder value
    std::string rx_buffer_;

    int serial_fd;
};

#endif //SAM_ATM102_H