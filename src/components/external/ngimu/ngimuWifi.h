#ifndef NGIMU_WIFI_H
#define NGIMU_WIFI_H

#include "utils/socket.h"
#include "utils/threaded_loop.h"
#include "osc/OscReceivedElements.h"

class NgimuWifi : public ThreadedLoop{
public:
    NgimuWifi(int port);
    ~NgimuWifi() override;
    bool isConnected() { return isConnected_; }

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

private:
    static const int c_period = 20;  // [ms]
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;

    void parseMessage(const osc::ReceivedMessage& message);

    Socket socket_;
    bool isConnected_;

    float imuDataQuat[4];  // w, x, y, z
    float imuDataAcc[3];   // x, y, z
    float imuDataAccL[3];  // x, y, z
    float imuDataGyro[3];  // x, y, z
    float imuDataMag[3];   // x, y, z
    float imuDataBaro;     // pressure
    float imuDataEuler[3]; // roll, pitch, yaw
    float accF[3]= {0.0, 0.0, 0.0}; // filtered acceleration

    // Kalman filter parameters
    float Q = 0.1; // process noise covariance
    float R = 0.1; // measurement noise covariance
    float P = 1.0; // estimation error covariance
};

#endif //READNGIMU_H
