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

private:
    void init();
    void loop(double dt, clock::time_point time) override;
    void parseMessage(const std::string& msg, float& copx, float& copy, float& tf);

    clock::time_point startTime_;

    int sockfd;
    struct sockaddr_in localAddr;
    char buffer[BUFFER_SIZE];
    sockaddr_in sender_address;
    socklen_t sender_address_len = sizeof(sender_address);
    float cop_x;
    float cop_y;
    float total_force;
    std::string side_;
    int port_;
    const char* dest_ip_;

};


#endif // INSOLE_H
