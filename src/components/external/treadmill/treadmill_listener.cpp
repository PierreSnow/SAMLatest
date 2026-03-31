//
// Created by apolline on 28/03/2026.
//

#include "treadmill_listener.h"
#include <iostream>

treadmill_listener::treadmill_listener(std::string filename, const char *DEST_IP, int PORT)
    : ThreadedLoop(filename, 0.0100) // 100 Hz
{
    if((sockfd = socket(AF_INET, SOCK_DGRAM,0))<0){
        throw std::runtime_error("UDP server creation failed");
    }

    port_ = PORT;
    dest_ip_ = DEST_IP;

    data_treadmill_ = {{"Time", 0.0}, {"Time init", 0.0}, {"Velocity measured", 0.0}, {"Velocity consigne", 0.0}};

    std::cout << "Treadmill PC : " << PORT << std::endl;

    init();
    start();
}

treadmill_listener::~treadmill_listener() {
    try {shutdown(sockfd, 0);}
    catch (const std::exception& e) {}
    try {close(sockfd);}
    catch (const std::exception& e) {}
    stop_and_join();
}

void treadmill_listener::init() {
    startTime_ = clock::now();
    memset(&localAddr, 0, sizeof(localAddr));
    localAddr.sin_family = AF_INET;
    localAddr.sin_port = htons(port_);
    localAddr.sin_addr.s_addr = inet_addr(dest_ip_);
    std::cout << localAddr.sin_addr.s_addr << std::endl;
    if(bind(sockfd, (sockaddr*)&localAddr, sizeof(localAddr)) < 0){
        std::cerr << "Error binding local address" << std::endl;
        close(sockfd);
        throw std::runtime_error("Erreur liaison socket treadmill");
    }
}

void treadmill_listener::loop(double dt, clock::time_point time)
{
    ssize_t bytes_received = recvfrom(sockfd, buffer, sizeof(buffer) - 1, 0, (sockaddr*)&sender_address, &sender_address_len);
    if (bytes_received > 0) {
        buffer[bytes_received] = '\0';

        try { data_treadmill_ = nlohmann::json_abi_v3_11_3::json::parse(buffer);
        } catch (...) {
            std::cerr << "Error parsing JSON message \n";
        }
    } else {
        //std::cerr << "Error receiving data\n";
    }
}


