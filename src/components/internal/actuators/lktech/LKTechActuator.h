#ifndef LKTECHACTUATOR_H
#define LKTECHACTUATOR_H

#include "utils/canopen/factory.h"
#include "utils/threaded_loop.h"



class LKTechActuator : public ThreadedLoop {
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
    void updatePosition();
    void setVelocity(double vel);  // [°/s]
    void setCurrent(double curr);  // [mA]
    void release();
    void stopActuator();

    void setBrake();
    void releaseBrake();
    bool readBrakeStatus();

    void setEncoderZero();
    void setEncoderOffset(int offset = 0, int revCount = 0);
    void setParamsEncoder(int resolution, double encoderRatio);
    void setMaxVelocity(double maxVel = 0.);
    void setLimits(double minAngle, double maxAngle) { minAngle_ = minAngle;
                                                       maxAngle_ = maxAngle; }
    bool isCalibrated() { return b_isCalibrated_; }
    double getPosition() { return pos_; }

protected:
    bool b_brakeInitStatus_ = false;  // Whether brake should be active when initializing

private:
    static constexpr double c_period = 100.;  // [ms]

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

    bool b_isBrakeOn_ = false;
};

#endif // LKTECHACTUATOR_H
