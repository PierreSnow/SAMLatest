//
// Created by apolline on 7/11/25.
//

#ifndef PLATFORMACC_H
#define PLATFORMACC_H

#include "utils/threaded_loop.h"
#include <string.h>
#include <iostream>
#include <eigen3/Eigen/Dense>
#include <math.h>
#include "components/internal/actuators/motor_platform.h"
#include "utils/check_ptr.h"
#include "utils/log/log.h"
#include <fcntl.h>
#include <unistd.h>
#include <fstream>

class PLATFORMACC : public ThreadedLoop {
public:
    PLATFORMACC();
    ~PLATFORMACC();

	MotorPlatform motor_platform;
	std::shared_ptr<MenuBackend> menu() {
        return motor_platform.menu();  // forward explicitly to Base2
    }

    int start_ = 1;
    float v_c_ = 0.0; // velocity consigne in m/s
    float v_platform_; // velocity of the platform in m/s
    int mode_v_ = 6; // 1 = Constant velocity, 2 = Sinusoidal velocity, 3 = Ramp velocity, 4 = Sinusoidal velocity with dirac
    float inc_v_ = 0.04; // 0.04
    int loop_max_ = 20; // use for sinus velocity consigne
    float get_pos(){pos_x = enc_value_*coeff_mm_inc*0.001; return pos_x;}
    int get_enc_value_platform() {
        motor_platform.GetPositionIs(enc_value_);
        enc_value_ = enc_value_ - enc_value_init_;
        return enc_value_;
    }
    void set_freq_sinus(float f){freq_sinus_ = f;}
    std::string name_file_ = "velocity_stand.txt";

private:
    void init();
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;
    void compute_v_c(int mode_v);
    bool check_limits();

    // Control v PID platform
    int inc_ = 0; // use for ramp consigne

    // Parameter loop
    int loop_count_ = 0; // use for time
    double dt_ = 0.0125; // s (loop period)

    // Platform parameters for velocity control
    int v_motor_; // velocity of the motor in inc/s
    float v_c_motor_ = 0.0; // velocity consigne in deg/s
    float coeff_mm_inc = 73.0/25093; // coeff to convert inc to m
    float coeff_inc_degre = 4096.0/360.0; // coeff to convert deg to inc
    float pos_x = 0.0; // position of the platform in m
    float pos_max = 0.073; // m
    float pos_min = 0.0; // m

    // Sensors platform
    int enc_value_;
    int enc_value_init_=0;

    // v consigne
    float sign = 1.0; // for ramp consigne
    float eps_dirac_ = 1e-2;
    float freq_sinus_ = 0.2; // Hz
    float dirac_amplitude_ = 0.06; // m/s
    int i_ = 0;
    float t = 0.0; // for step consigne
    clock::time_point startTime_;

    // Motor
    int max_enc_ = 27000;
    int min_enc_ = 0;

    // File
    bool load_file_ = true;
    std::ifstream file_cmd_;

};

#endif //PLATFORM_H
