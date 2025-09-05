//
// Created by apolline on 1/10/25.
//

#include "ngimuWifi.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <fcntl.h>
#include <unistd.h>

NgimuWifi::NgimuWifi(std::string filename, const char* DEST_IP, int PORT, int level)
    : ThreadedLoop(filename, 0.02)  // Loop period of 0.02s = 50Hz
{
    if((sockfd_ = socket(AF_INET, SOCK_DGRAM,0))<0){
        throw std::runtime_error("UDP server creation failed");
    }

    port_ = PORT;
    destIp_ = DEST_IP;

    setLogLevel(level);
    init();
    start();
}

NgimuWifi::~NgimuWifi()
{
    shutdown(sockfd_, 0);
    stop_and_join();
    close(sockfd_);
}

int NgimuWifi::setLogLevel(int i)
{
    logLevel = i;
    return 0;
}

void NgimuWifi::init()
{
    startTime_ = clock::now();
    memset(&localAddr, 0, sizeof(localAddr));
    localAddr.sin_family = AF_INET;
    localAddr.sin_port = htons(port_);
    localAddr.sin_addr.s_addr = inet_addr(destIp_);

    if(bind(sockfd_, (sockaddr*)&localAddr, sizeof(localAddr)) < 0){
        close(sockfd_);
        throw std::runtime_error("Error binding socket");
    }
}

bool NgimuWifi::getQuat(float* q)
{
    std::lock_guard scopedLock(_mutex); //will be freed on function exit
    //access data
    q[0] = imuDataQuat[0];
    q[1] = imuDataQuat[1];
    q[2] = imuDataQuat[2];
    q[3] = imuDataQuat[3];

    return true;
}

void NgimuWifi::getQuat(double* q)
{
    std::lock_guard scopedLock(_mutex);
    q[0] = static_cast<double>(imuDataQuat[0]);
    q[1] = static_cast<double>(imuDataQuat[1]);
    q[2] = static_cast<double>(imuDataQuat[2]);
    q[3] = static_cast<double>(imuDataQuat[3]);
}

bool NgimuWifi::getAcc(float* a)
{
    std::lock_guard scopedLock(_mutex); //will be freed on function exit

    //access data
    a[0] = imuDataAcc[0];
    a[1] = imuDataAcc[1];
    a[2] = imuDataAcc[2];

    return true;
}

bool NgimuWifi::getAccFiltered(float* a, float fc, float dt)
{
    std::lock_guard scopedLock(_mutex); //will be freed on function exit
    float alpha = dt / ((1/(2*3.1416*fc))+dt);
    accF[0] = alpha * imuDataAccL[0] + (1.0 - alpha) * accF[0];
    accF[1] = alpha * imuDataAccL[1] + (1.0 - alpha) * accF[1];
    accF[2] = alpha * imuDataAccL[2] + (1.0 - alpha) * accF[2];

    //access data
    a[0] = accF[0];
    a[1] = accF[1];
    a[2] = accF[2];

    return true;
}

bool NgimuWifi::getAccFiltered2(float* a)
{
    std::lock_guard scopedLock(_mutex); //will be freed on function exit

    float xPred = accF[0];
    float yPred = accF[1];
    float zPred = accF[2];

    float PPred = P + Q;
    float K = PPred / (PPred + R);
    P = (1 - K) * PPred;

    accF[0] = xPred + K * (imuDataAccL[0] - xPred);
    accF[1] = yPred + K * (imuDataAccL[1] - yPred);
    accF[2] = zPred + K * (imuDataAccL[2] - zPred);

    //access data
    a[0] = accF[0];
    a[1] = accF[1];
    a[2] = accF[2];

    return true;
}

void NgimuWifi::setR(float r)
{
    std::lock_guard scopedLock(_mutex); //will be freed on function exit
    R = r;
}

void NgimuWifi::setQ(float q)
{
    std::lock_guard scopedLock(_mutex); //will be freed on function exit
    Q = q;
}

bool NgimuWifi::getAccL(float* a)
{
    std::lock_guard scopedLock(_mutex); //will be freed on function exit

    //access data
    a[0] = imuDataAccL[0];
    a[1] = imuDataAccL[1];
    a[2] = imuDataAccL[2];

    return true;
}

bool NgimuWifi::getGyro(float* g)
{
    std::lock_guard scopedLock(_mutex); //will be freed on function exit

    //access data
    g[0] = imuDataGyro[0];
    g[1] = imuDataGyro[1];
    g[2] = imuDataGyro[2];

    return true;
}

bool NgimuWifi::getMag(float* m)
{
    std::lock_guard scopedLock(_mutex); //will be freed on function exit

    //access data
    m[0] = imuDataMag[0];
    m[1] = imuDataMag[1];
    m[2] = imuDataMag[2];

    return true;
}

bool NgimuWifi::getBaro(float* b)
{
    std::lock_guard scopedLock(_mutex); //will be freed on function exit

    //access data
    b[0] = imuDataBaro;

    return true;
}

bool NgimuWifi::getEuler(float* e)
{
    std::lock_guard scopedLock(_mutex); //will be freed on function exit

    //access data
    e[0] = imuDataEuler[0];
    e[1] = imuDataEuler[1];
    e[2] = imuDataEuler[2];

    return true;
}

void NgimuWifi::parseMessage(const osc::ReceivedMessage& message)
{
    try {
        if (std::strcmp(message.AddressPattern(), "/quaternion")==0) {
            osc::ReceivedMessageArgumentStream args = message.ArgumentStream();
            args >> imuDataQuat[0] >> imuDataQuat[1] >> imuDataQuat[2] >> imuDataQuat[3] >> osc::EndMessage;
        }
        else if (std::strcmp(message.AddressPattern(), "/sensors")==0) {
            osc::ReceivedMessageArgumentStream args = message.ArgumentStream();
            args >> imuDataGyro[0] >> imuDataGyro[1] >> imuDataGyro[2] >> imuDataAcc[0] >> imuDataAcc[1] >> imuDataAcc[2] >> imuDataMag[0] >> imuDataMag[1] >> imuDataMag[2] >> imuDataBaro >> osc::EndMessage;
        }
        else if (std::strcmp(message.AddressPattern(), "/linear")==0) {
            osc::ReceivedMessageArgumentStream args = message.ArgumentStream();
            args >> imuDataAccL[0] >> imuDataAccL[1] >> imuDataAccL[2] >> osc::EndMessage;
        }
        else if (std::strcmp(message.AddressPattern(), "/euler")==0) {
            osc::ReceivedMessageArgumentStream args = message.ArgumentStream();
            args >> imuDataEuler[0] >> imuDataEuler[1] >> imuDataEuler[2] >> osc::EndMessage;
        }
    } catch (const osc::Exception& e) {
        std::cerr << "Error processing OSC message: " << e.what() << "\n";
    }
}

void NgimuWifi::loop(double dt, clock::time_point time)
{
    ssize_t bytesReceived = recvfrom(sockfd_, buffer, sizeof(buffer) - 1, 0, (sockaddr*)&senderAddress, &senderAddressLen);

    if (bytesReceived > 0) {
        buffer[bytesReceived] = '\0';

        try {
            // Parse the OSC packet
            osc::ReceivedPacket packet(buffer, bytesReceived);
            if (packet.IsBundle()) {
                osc::ReceivedBundle bundle(packet);
                for (auto element = bundle.ElementsBegin(); element != bundle.ElementsEnd(); ++element) {
                    if (element->IsBundle()) {
                        osc::ReceivedBundle subBundle(*element);
                        for (auto sub_element = subBundle.ElementsBegin(); sub_element != subBundle.ElementsEnd(); ++sub_element) {
                            osc::ReceivedMessage message(*sub_element);
                            parseMessage(message);
                        }
                    } else {
                        parseMessage(osc::ReceivedMessage(*element));}
                    }
            } else {
                osc::ReceivedMessage message(packet);
                parseMessage(message);
            }
        } catch (const osc::Exception& e) {
            std::cerr << "Error parsing OSC message: " << e.what() << "\n";
        }
    } else {
        std::cerr << "Error receiving data\n";
    }
}

