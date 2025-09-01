//
// Created by apolline on 1/9/25.
//

#ifndef NGIMU_WIFI_H
#define NGIMU_WIFI_H

#include "utils/threaded_loop.h"
#include "osc/OscReceivedElements.h"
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

class NgimuWifi : public ThreadedLoop {
public:
    NgimuWifi(std::string filename, const char* DEST_IP, int PORT, int level = NGIMU_LOGLEVEL_NONE);
    ~NgimuWifi() override;
    bool getQuat(float* e);
    void getQuat(double* q);
    bool getAcc(float* a);
    bool getAccL(float* a);
    bool getAccFiltered(float* a, float fc, float dt);
	bool getAccFiltered2(float* a);
    bool getGyro(float* g);
    bool getMag(float* m);
    bool getBaro(float* b);
    bool getEuler(float* e);
	void setQ(float q);
	void setR(float r);
    int setLogLevel(int i);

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

    int sockfd_;
    struct sockaddr_in localAddr;
    char buffer[BUFFER_SIZE];
    sockaddr_in senderAddress;
    socklen_t senderAddressLen = sizeof(senderAddress);
    int logLevel;
    int port_;
    const char* destIp_;

    float imuDataQuat[4]; // w, x, y, z
    float imuDataAcc[3]; // x, y, z
    float imuDataAccL[3]; // x, y, z
    float imuDataGyro[3]; // x, y, z
    float imuDataMag[3]; // x, y, z
    float imuDataBaro; // pressure
    float imuDataEuler[3]; // roll, pitch, yaw
    float accF[3]= {0.0, 0.0, 0.0}; // filtered acceleration

    // Kalman filter parameters
    float Q = 0.1; // process noise covariance
    float R = 0.1; // measurement noise covariance
	float P = 1.0; // estimation error covariance

};


#endif //READNGIMU_H
