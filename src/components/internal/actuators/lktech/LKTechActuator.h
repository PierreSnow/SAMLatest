#ifndef LKTECHACTUATOR_H
#define LKTECHACTUATOR_H

#include "utils/canopen/message.h"
#include "utils/canopen/socket.h"
#include "utils/interfaces/menu_user.h"
#include "utils/threaded_loop.h"
#include <string>
#include <map>

class LKTechActuator : public ThreadedLoop{
public:
    LKTechActuator(std::string name, std::string socketName, uint8_t motorId);
    virtual ~LKTechActuator() {}

    bool setup() override;
    void cleanup() override;
    void loop(double dt, clock::time_point time) override;

    virtual void calibrate() { isCalibrated_ = true; }
    void setEncoderZero();
    void updatePosition();
    void setVelocity(double vel);  // [°/s]
    void setCurrent(int curr);     // [mA]
    void stopActuator();
    void release();
    void setParamsEncoder(double resolution, double gearRatio);
    void setLimits(double minAngle, double maxAngle) { minAngle_ = minAngle;
                                                       maxAngle_ = maxAngle; }
    bool isCalibrated() { return isCalibrated_; }
    bool getPosition() { return pos_; }

protected:
    void onExit();

private:
    static std::shared_ptr<CANopen::Socket> getSocket(std::string name);

    static constexpr double c_period = 100.;  // [ms]
    static inline std::map<std::string, std::shared_ptr<CANopen::Socket>>
        openSocketsMap = {};

    std::string name_;
    std::shared_ptr<CANopen::Socket> sock_;
    uint32_t cobId_;

    bool isCalibrated_ = false,
         isLoopActive_ = false;

    double minAngle_,
           maxAngle_;
    double incsPerDeg_,
           degsPerRev_;
    double encOffset_;

    double pos_;
    int revCounter_;
};

#endif // LKTECHACTUATOR_H
