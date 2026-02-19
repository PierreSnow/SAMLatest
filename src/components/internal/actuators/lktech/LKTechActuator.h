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

    // struct VelocityResponse {
    //     double velocity;
    //     double position;
    // };

    virtual void calibrate() {}

    void sendCmdRaw(std::string cmd);
    int sendCommand(uint8_t frame[]);
    int getEncoderRaw();
    void updateCANPosVel();

    void turnOn();
    void updatePosition();
    void setVelocity(double vel);  // [°/s]
    void setVelocitySafe(double vel);  // [°/s] (with position limits)
    void setPosition(double targetPos);  // [°]
    void setPositionSafe(double targetPos);  // [°]

    void setCurrent(double curr);  // [mA]
    void release();
    void stopActuator();

    void setEncoderZero();
    void setCalibrated() { b_isCalibrated_ = true; }
    void setParamsEncoder(int resolution, double encoderRatio);
    void setMaxVelocity(double maxVel = 0.);
    void setLimits(double minAngle, double maxAngle) { minAngle_ = minAngle;
                                                       maxAngle_ = maxAngle; }
    void setGearRatio(double gear_ratio) {gear_ratio_=gear_ratio;}
    bool isCalibrated() { return b_isCalibrated_; }
    double getPosition() { return pos_; }
    double getVelocity() { return vel_; }
    double getCurrent() { return curr_mA_;}

protected:
    void calibrate(double velocity_deg_s, double final_pos, double velocity_threshold_deg_s, double curr_limit_mA);

private:

    static inline constexpr double c_period = 100.;  // [ms]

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

    double gear_ratio_=10.0; //default value for i10 motor

    double curr_mA_,
            pos_,
            vel_,
            dirVel_;
    int prevEncVal_;
    int revCounter_;

    bool safety_fault_ = false;
    double pos_sanity_margin_deg_ = 3.0;
    double pos_jump_factor_ = 1.2;
};

#endif // LKTECHACTUATOR_H
