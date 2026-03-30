#ifndef LKTECHACTUATOR_H
#define LKTECHACTUATOR_H

#include "utils/canopen/factory.h"
#include "utils/interfaces/menu_user.h"

class LKTechActuator : public MenuUser {
public:
    LKTechActuator(std::string socketName, uint8_t motorId);
    virtual ~LKTechActuator();

    virtual void calibrate(double vel, double finalPos, double velThresh, double currThresh);
    void setVelocity(double vel);  // [°/s]
    void setCurrent(double curr);  // [mA] ?
    void setVelSafe(double vel);   // [°/s]
    void setGoal(double goal, double vel);   // [°] as incremental angular position of motor shaft
    void moveToPos(double pos, double vel);  // [°], [°/s]
    void release();
    void stopActuator();
    void setZero();
    void updateSensorData();
    void resetRevCounter();
    void resetDevice();

    void sendCmdRaw(std::string cmd);
    int sendCommand(uint8_t frame[]);
    int unpackSensorData(uint8_t frame[]);
    int unpackMultiLoopAngle(uint8_t frame[]);

    void setParams(int resolution, bool invert, int gearRatio);
    void setLimits(double minPos, double maxPos, int encMinPos = 0);
    void setMaxVelocity(double maxVel);

    double getPosition() { updateSensorData(); return pos_; };
    double getMultiLoopAngle();
    bool isCalibrated() { return b_isCalibrated_; }

    double getPosFromEnc(int enc);
    void computeGoalLimits();

    double getPos() { return pos_; }
    double getVel() { return vel_; }
    double getCurr() { return curr_; }

private:
    uint32_t cobId_;
    std::string sockName_;
    std::shared_ptr<CANopen::Socket> sock_;

    bool b_isCalibrated_ = false;

    double minPos_ = 0.,
           maxPos_ = 360.,
           maxVel_ = 500.;

    int gearRatio_;
    double incsPerDeg_;

    int encSign_ = 1,
        encResolution_,
        encMinPos_ = 0;  // Encoder reading corresponding to min angular position

        // Angular control goals corresponding to min and max angular positions
    double goalMinPos_,  // Must be expressed as signed incremental (multi-loop)
           goalMaxPos_;  // angular position of motor shaft (before gearhead)

    double enc_,   // Raw encoder value
           pos_,   // Angular position [°]
           vel_,   // Angular velocity [°/s]
           curr_;  // Electrical current [mA] ?
};

#endif // LKTECHACTUATOR_H
