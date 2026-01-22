#include "insole.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <fcntl.h>
#include <unistd.h>

INSOLE::INSOLE(std::string filename, const char* DEST_IP, int PORT, std::string side)
    : ThreadedLoop(filename, 0.01)  // Loop period of 0.01s = 100Hz
{
    if((sockfd = socket(AF_INET, SOCK_DGRAM,0))<0){
        throw std::runtime_error("UDP server creation failed");
    }

    side_ = side;
    port_ = PORT;
    dest_ip_ = DEST_IP;

    std::cout << "INSOLE " << side << " : " << PORT << std::endl;

    init();
    start();
}

INSOLE::~INSOLE()
{
    try {shutdown(sockfd, 0);}
    catch (const std::exception& e) {}
    try {close(sockfd);}
    catch (const std::exception& e) {}
    stop_and_join();
}


void INSOLE::init()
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

bool INSOLE::get_cop_x(float &cx)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit
    //access data
    cx = cop_x;
    return true;
}

bool INSOLE::get_cop_y(float &cy)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit
    //access data
    cy = cop_y;
    return true;
}

bool INSOLE::get_tot_f(float &f)
{
    std::lock_guard scoped_lock(_mutex); //will be freed on function exit
    //access data
    f = total_force;
    return true;
}

void INSOLE::parseMessage(const std::string& msg, float& copx, float& copy, float& tf)
{
    std::stringstream ss(msg);
    char comma1, comma2;
    ss >> copx >> comma1 >> copy >> comma2 >> tf;
}

void INSOLE::loop(double dt, clock::time_point time)
{
    ssize_t bytes_received = recvfrom(sockfd, buffer, sizeof(buffer) - 1, 0, (sockaddr*)&sender_address, &sender_address_len);

    if (bytes_received > 0) {
        buffer[bytes_received] = '\0';

        try {
            parseMessage(buffer, cop_x, cop_y, total_force);
            //std::cout << "side " << side_ << " - CopX: " << cop_x << ", CopY: " << cop_y << ", TotalForce: " << total_force << "\n";
        } catch (const std::exception& e) {
            std::cerr << "Error parsing message: " << e.what() << "\n";
            return;
        }
    } else {
        //std::cerr << "Error receiving data\n";
    }
}

