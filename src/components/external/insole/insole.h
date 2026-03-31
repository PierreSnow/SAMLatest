//
// Created by apolline on 1/9/25.
//

#ifndef INSOLE_H
#define INSOLE_H

#include "utils/threaded_loop.h"
#include <arpa/inet.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <termios.h>
#include <mutex>
#include <iostream>

#define BUFFER_SIZE 1024

class INSOLE : public ThreadedLoop {
public:
    INSOLE(std::string filename, const char* DEST_IP, int PORT, std::string side);
    ~INSOLE() override;
    bool get_cop_x(float &cx);
    bool get_cop_y(float &cy);
    bool get_tot_f(float &f);
    bool is_calib() const { return calib_; }
    bool is_H() const { return status_H_; }
    bool is_T() const { return status_T_; }
    void set_calib_status(bool status) { status_calib_ = status;}
    bool is_connected() const { return connected_; }

private:
    void init();
    void loop(double dt, clock::time_point time) override;
    static void parseMessage(const std::string& msg, float& copx, float& copy, float& tf, float p[16]);

    void compute_H_L();
    void update_state();

    clock::time_point startTime_;
    bool connected_ = true;

    int sockfd;
    struct sockaddr_in localAddr;
    char buffer[BUFFER_SIZE];
    sockaddr_in sender_address;
    socklen_t sender_address_len = sizeof(sender_address);
    float cop_x;
    float cop_y;
    float total_force;
    float pressures[16];
    std::string side_;
    int port_;
    const char* dest_ip_;
    bool status_H_ = false;
    bool status_T_ = false;
    bool status_calib_ = false;
    bool calib_ = false;
    float H_m_ = 0.0;
    float T_m_ = 0.0;
    float H_ = 0.0;
    float T_ = 0.0;
    int calib_count_ = 0;
    float area_H_ = 8.87157 + 7.97504 + 9.07763 + 8.96946 + 7.63859 + 8.31133;
    float area_T_ = 4.38093 + 8.53378 + 7.34975 + 6.77586 + 7.85591 + 7.77927 + 7.7471 + 10.7092896;

};


#endif // INSOLE_H
