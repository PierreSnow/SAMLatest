//
// Created by apolline on 7/11/25.
//

#include "platformacc.h"

PLATFORMACC::PLATFORMACC() : ThreadedLoop("platform_acc", 0.0125)// Loop period of 80Hz
{

	init();
    start();
}

PLATFORMACC::~PLATFORMACC()
{
    motor_platform.set_velocity(0.0);
    motor_platform.forward(0);
    stop_and_join();
}

void PLATFORMACC::init()
{
    enc_value_old_ = motor_platform.get_enc_value();
    v_c_ = 0.0;
    v_c_motor_ = 0.0;
    err_v_old_ = 0.0;
    d_err_v_ = 0.0;
    err_v_ = 0.0;
    i_err_v_ = 0.0;
    loop_count_ = 0;
    sign = 1;
    i_ = 0;
	inc_ = 0;
}

void PLATFORMACC::cleanup()
{
    v_c_ = 0.0;
    v_c_motor_ = 0.0;
    err_v_old_ = 0.0;
    d_err_v_ = 0.0;
    err_v_ = 0.0;
    i_err_v_ = 0.0;
    loop_count_ = 0;
    sign = 1;
    i_ = 0;
	inc_ = 0;
    motor_platform.set_velocity(0.0);
    motor_platform.forward(0);
}

void PLATFORMACC::loop(double dt, clock::time_point time){
    if(start_==1){
    // Position:
    //std::cout << "before enc" << std::endl;
    // enc_value_ = motor_platform.get_enc_value();
    // if (!motor_platform.check_limits(enc_value_)){std::cout<< "cut"<<std::endl; stop();};
    //std::cout << "after enc get" << std::endl;
    pos_x = enc_value_ * coeff_mm_inc * 0.001; // position in m

    // Velocity:
    //std::cout << "before speed" << std::endl;
    //v_motor_ = (enc_value_ - enc_value_old_) / dt_; // velocity in inc/s
    v_motor_ = motor_platform.get_speed_value(); // velocity in inc/s from the motor
	//std::cout << "after speed" << std::endl;
    v_platform_ = v_motor_ * coeff_mm_inc * 0.001; // velocity in m/s
    enc_value_old_ = enc_value_; // save the old encoder value

    // Control PID
    // Consigne :
    compute_v_c(mode_v_);
    // Error :
    // err_v_ = v_c_ - v_platform_; // feedback from encoder in m/s
    // d_err_v_ = (err_v_ - err_v_old_) / float(dt_);
    // i_err_v_ += err_v_ * float(dt_); // not use for the moment
    // delta_v_ = kp_p_ * err_v_ + ki_p_ * i_err_v_+ kd_p_ * d_err_v_;
    // err_v_old_ = err_v_;
    v_c_motor_ = v_c_ / (coeff_mm_inc * 0.001 * coeff_inc_degre); // velocity consigne in deg/s

    //std::cout << "v_c_: " << v_c_ << " v_platform_: " << v_platform_ << " err_v_: " << err_v_ << " v_c_motor_: " << v_c_motor_ << std::endl;
    // CMD motor
	//std::cout << "before" << std::endl;
    motor_platform.set_velocity(v_c_motor_);
	//std::cout << "after" << std::endl;
    loop_count_++;}
    else if (start_==0){
        v_c_ = 0.0;
        v_c_motor_ = 0.0;
        err_v_old_ = 0.0;
        d_err_v_ = 0.0;
        err_v_ = 0.0;
        i_err_v_ = 0.0;
        loop_count_ = 0;
        i_ = 0;
        sign = 1;
        motor_platform.set_velocity(0.0);
        motor_platform.forward(0);
        start_ = 2;
}
}

void PLATFORMACC::set_enc_value_platform_old(int e){
    enc_value_old_ = e;
}

void PLATFORMACC::compute_v_c(int mode_v){
    switch (mode_v) {
        case 1: {
            // Constant velocity
            v_c_ = inc_v_;
            break; }
        case 2: {
            // Sinusoidal velocity
            v_c_ =  inc_v_ * sin(2 * M_PI * freq_sinus_ * loop_count_ * dt_);
            break; }
        case 3: {
            // Ramp velocity
            if (loop_count_ >= loop_max_ && inc_ < 5 * 80) {
                v_c_ = 0;
				inc_ += 1;
				if (inc_ == 5*80) {inc_ = 0; loop_count_ = 0; sign = sign * -1;}}
			else{
            //v_c_ += inc_v_ * sign;
			v_c_ = inc_v_ * sign;}
            break; }
        case 4: {
            // Sinusoidal velocity with dirac
            v_c_ = inc_v_ * sin(2.0 * M_PI * freq_sinus_ * loop_count_ * dt_);
            float T = 1.0 / 0.6;
            float half_T = T / 2.0;
            float t_mod = std::fmod(loop_count_ * dt_, T);
            double x = std::fmod(0.1, T);
            if (std::fabs(t_mod - x) < eps_dirac_) {
                v_c_ += dirac_amplitude_;
            } else if (std::fabs(t_mod - x - half_T) < eps_dirac_) {
                v_c_ -= dirac_amplitude_;
            }
            break; }
        case 5: {
            // Multiple case
            if ((fmod(loop_count_*dt_,20) == 0) && (loop_count_!=0)){i_++; if (i_>=4){i_=0;}}
            switch (i_) {
                case 0: {
                    // low sinusoid
                    freq_sinus_ = 0.2;
                    v_c_ = inc_v_ * sin(2.0 * M_PI * freq_sinus_ * loop_count_ * dt_);
                    break;
                }
                case 1: {
                    // high sinusoid
                    freq_sinus_ = 0.4;
                    v_c_ = inc_v_ * sin(2.0 * M_PI * freq_sinus_ * loop_count_ * dt_);
                    break;
                }
                case 2: {
                    // low sinusoid + low perturbations
                    freq_sinus_ = 0.7;
                    //dirac_amplitude_ = 0.06;
                    v_c_ = inc_v_ * sin(2.0 * M_PI * freq_sinus_ * loop_count_ * dt_);
                    //float T = 1.0 / 0.6;
                    //float half_T = T / 2.0;
                    //float t_mod = std::fmod(loop_count_ * dt_, T);
                    //double x = std::fmod(0.1, T);
                    //if (std::fabs(t_mod - x) < eps_dirac_) {
                    //    v_c_ += dirac_amplitude_;
                    //} else if (std::fabs(t_mod - x - half_T) < eps_dirac_) {
                    //    v_c_ -= dirac_amplitude_;
                    //}
                    break;
                }
                case 3: {
                    // low sinusoid + high perturbations
                    freq_sinus_ = 0.2;
                    dirac_amplitude_ = 0.1;
                    v_c_ = inc_v_ * sin(2.0 * M_PI * freq_sinus_ * loop_count_ * dt_);
                    float T = 1.0 / 0.6;
                    float half_T = T / 2.0;
                    float t_mod = std::fmod(loop_count_ * dt_, T);
                    double x = std::fmod(0.1, T);
                    if (std::fabs(t_mod - x) < eps_dirac_) {
                        v_c_ += dirac_amplitude_;
                    } else if (std::fabs(t_mod - x - half_T) < eps_dirac_) {
                        v_c_ -= dirac_amplitude_;
                    }
                    break;
                }
            }
        break;}
        default: {
            // Sinusoidal velocity with dirac
            v_c_ = inc_v_ * sin(2.0 * M_PI * freq_sinus_ * loop_count_ * dt_);
            float T = 1.0 / 0.6;
            float half_T = T / 2.0;
            float x = std::fmod(0.1, T);
            float t_mod = std::fmod(loop_count_ * dt_, T);
            if (std::fabs(t_mod - x) < eps_dirac_) {
                v_c_ += dirac_amplitude_;
            } if (std::fabs(t_mod - x - half_T) < eps_dirac_) {
                v_c_ -= dirac_amplitude_;
            }
            break; }
    }
}