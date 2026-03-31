//
// Created by apolline on 28/03/2026.
//

#ifndef SAM_TREADMILL_LISTENER_H
#define SAM_TREADMILL_LISTENER_H

#include "utils/threaded_loop.h"
#include <arpa/inet.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "utils/json/json.hpp"

#define BUFFER_SIZE 1024


class treadmill_listener : public  ThreadedLoop {
public:
    treadmill_listener(std::string filename, const char* DEST_IP, int PORT);
    ~treadmill_listener() override;

    nlohmann::json_abi_v3_11_3::json get_data_treadmill(){return data_treadmill_;};

private:
    void init();
    void loop(double dt, clock::time_point time) override;
    int sockfd;
    struct sockaddr_in localAddr;
    char buffer[BUFFER_SIZE];
    sockaddr_in sender_address;
    socklen_t sender_address_len = sizeof(sender_address);
    int port_;
    const char* dest_ip_;
    clock::time_point startTime_;
    nlohmann::json_abi_v3_11_3::json data_treadmill_;
};



#endif //SAM_TREADMILL_LISTENER_H
