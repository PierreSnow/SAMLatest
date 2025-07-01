//
// Created by apolline on 6/20/25.
//

#ifndef REPLAY_DATA_H
#define REPLAY_DATA_H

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

class REPLAY_DATA : public ThreadedLoop {
public:
    REPLAY_DATA(std::string filename, const char* DEST_IP, int PORT);
    ~REPLAY_DATA();
    bool get_acc(float& a);
    void send(char* data);


private:
    void init();
    void loop(double dt, clock::time_point time);
    float replay_acc_;
    int sockfd;
    struct sockaddr_in localAddr;
    char buffer[BUFFER_SIZE];
    sockaddr_in sender_address;
    socklen_t sender_address_len = sizeof(sender_address);
    int port_;
    const char* dest_ip_;
    clock::time_point startTime_;
};


#endif //REPLAY_DATA_H
