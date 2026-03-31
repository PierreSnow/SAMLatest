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

    int flags = fcntl(sockfd, F_GETFL, 0);
    fcntl(sockfd, F_SETFL, flags | O_NONBLOCK);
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

void INSOLE::parseMessage(const std::string& msg, float& copx, float& copy, float& tf, float p[16])
{
    std::stringstream ss(msg);
    char comma1, comma2, comma3;
    ss >> copx >> comma1 >> copy >> comma2 >> tf >> comma3 >> p[0] >> comma1 >> p[1] >> comma2 >> p[2] >> comma3 >> p[3] >> comma1 >> p[4] >> comma2 >> p[5] >> comma3 >> p[6] >> comma1 >> p[7] >> comma2 >> p[8] >> comma3 >> p[9] >> comma1 >> p[10] >> comma2 >> p[11] >> comma3 >> p[12] >> comma1 >> p[13] >> comma2 >> p[14] >> comma3 >> p[15];
}

void INSOLE::update_state() {
    if (!calib_) {
        std::cout << "WARNING : Insole " << side_ << " not calibrated yet" << std::endl;
    }
    if (H_ < H_m_ - H_m_/4.0) {
        status_H_ = false;
    }
    else {
        status_H_ = true;
    }
    if (T_ < T_m_ - T_m_/4.0) {
        status_T_ = false;
    }
    else {
        status_T_ = true;
    }
}

void INSOLE::compute_H_L() {
    H_ = 4.0 * (pressures[0] + pressures[1] +pressures[2] +pressures[3] +pressures[4] +pressures[5]) * area_H_ * 0.01 / 9.81;
    T_ = 4.0 * (pressures[10] + pressures[11] +pressures[12] +pressures[13] +pressures[14] +pressures[15]) * area_T_ * 0.01 / 9.81;
}

void INSOLE::loop(double dt, clock::time_point time)
{
    ssize_t bytes_received = recvfrom(sockfd, buffer, sizeof(buffer) - 1, 0, (sockaddr*)&sender_address, &sender_address_len);

    if (bytes_received > 0) {
        connected_ = true;
        buffer[bytes_received] = '\0';
        //std::cout << "Received data from insole " << side_ << ": " << buffer << std::endl;

        try {
            parseMessage(buffer, cop_x, cop_y, total_force, pressures);
            //std::cout << "side " << side_ << " - CopX: " << cop_x << ", CopY: " << cop_y << ", TotalForce: " << total_force << ", Pressures: [" << pressures[0] << ", " << pressures[1] << ", " << pressures[2] << ", " << pressures[3] << ", " << pressures[4] << ", " << pressures[5] << ", " << pressures[6] << ", " << pressures[7] << ", " << pressures[8] << ", " << pressures[9] << ", " << pressures[10] << ", " << pressures[11] << ", " << pressures[12] << ", " << pressures[13] << ", " << pressures[14] << ", " << pressures[15] << "]\n" << std::endl;
            compute_H_L();
            if (calib_){update_state();}
            if (status_calib_) {
                //std::cout << "In progress calibration for insole " << side_ << " with H_ : " << H_ << " and T_ : "<< T_  << std::endl;
                H_m_ += H_;
                T_m_ += T_;
                calib_count_ += 1;
                if (calib_count_ > 500) {
                    //std::cout << "Calibration time " << calib_count_ << std::endl;
                    H_m_ /= float(calib_count_);
                    T_m_ /= float(calib_count_);
                    status_calib_=false;
                    calib_count_ = 0;
                    calib_ = true;
                    std::cout << "Insole " << side_ << " calibrated with H_m_ : " << H_m_ << " and T_m_ : "<< T_m_  << std::endl;
                }
            }
        } catch (const std::exception& e) {
            //std::cerr << "Error parsing message: " << e.what() << "\n";
            return;
        }
    } else if (bytes_received < 0) {
        connected_ = false;
    }
}

