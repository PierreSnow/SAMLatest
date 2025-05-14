#ifndef LKTECHACTUATOR_H
#define LKTECHACTUATOR_H

#include "utils/canopen/message.h"
#include "utils/canopen/socket.h"
#include "utils/threaded_loop.h"
#include <string>
#include <map>

class LKTechActuator : public ThreadedLoop{
public:
    LKTechActuator(std::string name, std::string socketName, uint8_t motorId);
    virtual ~LKTechActuator();

    bool setup() override;
    void cleanup() override;
    void loop(double dt, clock::time_point time) override;

    virtual void calibrate() { b_isCalibrated_ = true; }

    int sendCommand(uint8_t frame[]);
    void sendCmdRaw(std::string cmd);

    void turnOn();
    void setEncoderZero();
    void updatePosition();
    void setVelocity(double vel);  // [°/s]
    void setCurrent(double curr);  // [mA]
    void release();
    void stopActuator();

    void setParamsEncoder(int resolution, double encoderRatio);
    void setMaxVelocity(double maxVel = 0.);
    void setLimits(double minAngle, double maxAngle) { minAngle_ = minAngle;
                                                       maxAngle_ = maxAngle; }
    bool isCalibrated() { return b_isCalibrated_; }
    double getPosition() { return pos_; }

private:
    static std::shared_ptr<CANopen::Socket> getSocket(std::string name);

    static constexpr double c_period = 100.;  // [ms]
    static inline std::map<std::string, std::shared_ptr<CANopen::Socket>>
        openSocketsMap = {};

    uint32_t cobId_;
    std::string sockName_;
    std::shared_ptr<CANopen::Socket> sock_;

    bool b_isCalibrated_ = false,
         b_isReleased_ = true;

    double minAngle_,
           maxAngle_,
           maxVel_;
    double incsPerDeg_,
           degsPerRev_;
    int encOffset_,
        halfResolution_;

    double pos_,
           dirVel_;
    int prevEncVal_;
    int revCounter_;
};

#endif // LKTECHACTUATOR_H
