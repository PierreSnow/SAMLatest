//
// Created by apolline on 6/20/25.
//

#include "replay_data.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <fcntl.h>
#include <unistd.h>

REPLAY_DATA::REPLAY_DATA(std::string filename, const char* DEST_IP, int PORT)
    : ThreadedLoop(filename, 0.0125)  // Loop period of 0.0125s = 80Hz
{
    if((sockfd = socket(AF_INET, SOCK_DGRAM,0))<0){
        throw std::runtime_error("UDP server creation failed");
    }

    port_ = PORT;
    dest_ip_ = DEST_IP;

    //_menu->set_code("ngimu");
    //_menu->set_description("Example: read data from imu wireless");

    std::cout << PORT << std::endl;
    init();
    start();
}

REPLAY_DATA::~REPLAY_DATA()
{
    stop_and_join();
    close(sockfd);
}

void REPLAY_DATA::init()
{
    startTime_ = clock::now();
    memset(&localAddr, 0, sizeof(localAddr));
    localAddr.sin_family = AF_INET;
    localAddr.sin_port = htons(port_);
    localAddr.sin_addr.s_addr = inet_addr(dest_ip_);

    if(bind(sockfd, (sockaddr*)&localAddr, sizeof(localAddr)) < 0){
        close(sockfd);
        throw std::runtime_error("Erreur liaison socket");
    }
}

void REPLAY_DATA::loop(double dt, clock::time_point time)
{
    memset(buffer, 0, BUFFER_SIZE);

    int n = recvfrom(sockfd, buffer, BUFFER_SIZE - 1, 0,
                 (sockaddr*)&sender_address, &sender_address_len);
    if (n < 0) {
        std::cerr << "Error receiving data." << std::endl;
    }
	else {
    buffer[n] = '\0';  // Null-terminate the received data
    //std::cout << "Received: " << buffer << std::endl;
    replay_acc_ = std::stod(buffer);
	}
}

bool REPLAY_DATA::get_acc(float& a)
{
    std::lock_guard scoped_lock(_mutex);
    a = replay_acc_;
    return true;
}

void REPLAY_DATA::send(char* data) {
    sendto(sockfd, data, strlen(data), 0, (const struct sockaddr *)&localAddr, sizeof(localAddr));
}
