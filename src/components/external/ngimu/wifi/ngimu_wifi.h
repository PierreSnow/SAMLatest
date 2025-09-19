//
// Created by apolline on 1/9/25.
//

#ifndef NGIMU_WIFI_H
#define NGIMU_WIFI_H

#include "utils/threaded_loop.h"
#include <arpa/inet.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <components/external/ngimu/wifi/osc/OscReceivedElements.h>
#include <termios.h>
#include <mutex>
#include <iostream>
#include <stdint.h>
#include <cmath>

#define BUFFER_SIZE 1024

class NGIMU_WIFI : public ThreadedLoop {
public:
    NGIMU_WIFI(std::string filename, const char* DEST_IP, int PORT, int level = NGIMU_LOGLEVEL_NONE);
    ~NGIMU_WIFI() override;
    bool get_quat(float* e);
    int set_loglevel(int i);
    bool get_acc(float* a);
    bool get_acc_l(float* a);
    bool get_gyro(float* g);
    bool get_mag(float* m);
    bool get_baro(float* b);
    bool get_euler(float* e);
    bool get_acc_filtred(float* a, float fc, float dt);
	bool get_acc_filtred2(float* a);
	void set_Q(float q);
	void set_R(float r);
    void getXYZanglesZeroed(float* angles);

    void tare();
    void getQuatZeroed(float* quat);
    void getEulerZYXZeroed(float* euler);

    enum NGIMU_LOGLEVEL {
        NGIMU_LOGLEVEL_NONE,
        NGIMU_LOGLEVEL_LOG,
        NGIMU_LOGLEVEL_DEBUG
    };

private:
    void init();
    void loop(double dt, clock::time_point time) override;
    void parseMessage(const osc::ReceivedMessage& message);


    clock::time_point startTime_;

    int sockfd;
    struct sockaddr_in localAddr;
    char buffer[BUFFER_SIZE];
    sockaddr_in sender_address;
    socklen_t sender_address_len = sizeof(sender_address);
    float imudata_quat[4]; // w, x, y, z
    float imudata_acc[3]; // x, y, z
    float imudata_acc_l[3]; // x, y, z
    float imudata_gyro[3]; // x, y, z
    float imudata_mag[3]; // x, y, z
    float imudata_baro; // pressure
    float imudata_euler[3]; // roll, pitch, yaw
    int loglevel;
    int port_;
    const char* dest_ip_;
    float a_f[3]= {0.0, 0.0, 0.0}; // filtered acceleration

    // Kalman filter parameters
    float Q = 0.1; // process noise covariance
    float R = 0.1; // measurement noise covariance
	float P = 1.0; // estimation error covariance

    bool   zero_set_ = false;
    float q0_inv_[4] = {1.0, 0.0, 0.0, 0.0};
    float euler_ref_[3] = {0.0, 0.0, 0.0}; // Add this for direct Euler tare
};


#endif //READNGIMU_H
