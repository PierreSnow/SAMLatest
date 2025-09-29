#include "ngimuWifi.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <iostream>

NgimuWifi::NgimuWifi(int port)
    : ThreadedLoop("NgimuWifi", c_period / 1000.)
{
    // https://x-io.co.uk/ngimu/#downloads
    // Use NGIMU's software tools (Windows only) to configure device
    // * Which WiFi network to connect to
    // * Which measurements to send
    // * At which frequency
    // * On which port
    if (!socket_.bind("0.0.0.0", port)) {
        critical() << "NgimuWifi: Failed to bind socket";
    }
    start();
    // Unless another socket was previously bound to the same port, objet construction
    // should always succeed. However, as UDP sockets are agnostic to the other end's
    // state, it is not certain that the IMU is actually connected until at least one
    // valid message has been received.
}

NgimuWifi::~NgimuWifi()
{
    stop_and_join();
}

bool NgimuWifi::setup()
{
    return true;
}

void NgimuWifi::cleanup()
{
    socket_.close();
}

void NgimuWifi::loop(double dt, clock::time_point time)
{
    char cbuf[1024];
    ssize_t bufSize = socket_.receiveRaw(cbuf);
    if (bufSize > 0) {
        cbuf[bufSize] = '\0';  // Termination byte
        try {
            osc::ReceivedPacket packet(cbuf, bufSize);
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
                        parseMessage(osc::ReceivedMessage(*element));
                    }
                }
            } else {
                osc::ReceivedMessage message(packet);
                parseMessage(message);
            }
        } catch (const osc::Exception& e) {
            std::cerr << "Error parsing OSC message: " << e.what() << "\n";
        }
    }
}

bool NgimuWifi::getQuat(float* q)
{
    std::lock_guard scoped_lock(_mutex);
    q[0] = imuDataQuat[0];
    q[1] = imuDataQuat[1];
    q[2] = imuDataQuat[2];
    q[3] = imuDataQuat[3];

    return true;
}

void NgimuWifi::getQuat(double* q)
{
    std::lock_guard scoped_lock(_mutex);
    q[0] = static_cast<double>(imuDataQuat[0]);
    q[1] = static_cast<double>(imuDataQuat[1]);
    q[2] = static_cast<double>(imuDataQuat[2]);
    q[3] = static_cast<double>(imuDataQuat[3]);
}

bool NgimuWifi::getAcc(float* a)
{
    std::lock_guard scoped_lock(_mutex);
    a[0] = imuDataAcc[0];
    a[1] = imuDataAcc[1];
    a[2] = imuDataAcc[2];

    return true;
}

bool NgimuWifi::getAccFiltered(float* a, float fc, float dt)
{
    std::lock_guard scoped_lock(_mutex);
    float alpha = dt / ((1/(2*3.1416*fc))+dt);
    accF[0] = alpha * imuDataAccL[0] + (1.0 - alpha) * accF[0];
    accF[1] = alpha * imuDataAccL[1] + (1.0 - alpha) * accF[1];
    accF[2] = alpha * imuDataAccL[2] + (1.0 - alpha) * accF[2];

    a[0] = accF[0];
    a[1] = accF[1];
    a[2] = accF[2];

    return true;
}

bool NgimuWifi::getAccFiltered2(float* a)
{
    std::lock_guard scoped_lock(_mutex);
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
    R = r;
}

void NgimuWifi::setQ(float q)
{
    Q = q;
}

bool NgimuWifi::getAccL(float* a)
{
    std::lock_guard scoped_lock(_mutex);
    a[0] = imuDataAccL[0];
    a[1] = imuDataAccL[1];
    a[2] = imuDataAccL[2];

    return true;
}

bool NgimuWifi::getGyro(float* g)
{
    std::lock_guard scoped_lock(_mutex);
    g[0] = imuDataGyro[0];
    g[1] = imuDataGyro[1];
    g[2] = imuDataGyro[2];

    return true;
}

bool NgimuWifi::getMag(float* m)
{
    std::lock_guard scoped_lock(_mutex);
    m[0] = imuDataMag[0];
    m[1] = imuDataMag[1];
    m[2] = imuDataMag[2];

    return true;
}

bool NgimuWifi::getBaro(float* b)
{
    std::lock_guard scoped_lock(_mutex);
    b[0] = imuDataBaro;

    return true;
}

bool NgimuWifi::getEuler(float* e)
{
    std::lock_guard scoped_lock(_mutex);
    e[0] = imuDataEuler[0];
    e[1] = imuDataEuler[1];
    e[2] = imuDataEuler[2];

    return true;
}

void NgimuWifi::parseMessage(const osc::ReceivedMessage& message)
{
    try {
        if (std::strcmp(message.AddressPattern(), "/quaternion") == 0) {
            osc::ReceivedMessageArgumentStream args = message.ArgumentStream();
            args >> imuDataQuat[0] >> imuDataQuat[1] >> imuDataQuat[2] >> imuDataQuat[3] >> osc::EndMessage;
        }
        else if (std::strcmp(message.AddressPattern(), "/sensors") == 0) {
            osc::ReceivedMessageArgumentStream args = message.ArgumentStream();
            args >> imuDataGyro[0] >> imuDataGyro[1] >> imuDataGyro[2] >> imuDataAcc[0] >> imuDataAcc[1] >> imuDataAcc[2] >> imuDataMag[0] >> imuDataMag[1] >> imuDataMag[2] >> imuDataBaro >> osc::EndMessage;
        }
        else if (std::strcmp(message.AddressPattern(), "/linear") == 0) {
            osc::ReceivedMessageArgumentStream args = message.ArgumentStream();
            args >> imuDataAccL[0] >> imuDataAccL[1] >> imuDataAccL[2] >> osc::EndMessage;
        }
        else if (std::strcmp(message.AddressPattern(), "/euler") == 0) {
            osc::ReceivedMessageArgumentStream args = message.ArgumentStream();
            args >> imuDataEuler[0] >> imuDataEuler[1] >> imuDataEuler[2] >> osc::EndMessage;
        }
        // Receiving at least one valid message implies that device is connected
        if (!isConnected_) {
            isConnected_ = true;
        }
    } catch (const osc::Exception& e) {
        std::cerr << "Error processing OSC message: " << e.what() << "\n";
    }
}
