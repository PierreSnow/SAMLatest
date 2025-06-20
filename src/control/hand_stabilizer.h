#ifndef HAND_STABILIZER_H
#define HAND_STABILIZER_H

#include "sam/sam.h"
#include "utils/threaded_loop.h"

/**
 * @brief Simple hand stabilization using BNO055 Euler angles
 * 
 * Uses basic P control:
 * - P_pronosup * (encoder_pronosup - bno_roll) -> pronosup forward/backward
 * - P_flex * (encoder_flex - bno_yaw) -> flex forward/backward
 */
class HandStabilizer : public ThreadedLoop {
public:
    explicit HandStabilizer(std::shared_ptr<SAM::Components> robot);
    ~HandStabilizer() override;

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;
    void zeroIMUangles();
    void zeroEncodersValues();
    
    std::shared_ptr<SAM::Components> _robot;
    
    // Control gains
    double _p_pronosup;
    double _p_flex;
    double bno_roll_ref;   // Roll angle
    double bno_pitch_ref;  // Pitch angle 
    double bno_yaw_ref;    // Yaw angle
    double encoder_pronosup_ref;  // Encoder position for pronosupination
    double encoder_flex_ref;       // Encoder position for flexion

    int _cnt;
};

#endif // HAND_STABILIZER_H
