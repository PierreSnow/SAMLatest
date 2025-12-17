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
    if (load_file_) {
        if (file_cmd_.is_open()) {
            file_cmd_.close();
        }
    }
    motor_platform.HaltVelocityMovement();
    motor_platform.SetDisableState();
    motor_platform.ClearFault();
    stop_and_join();
}

void PLATFORMACC::init()
{
    motor_platform.GetPositionIs(enc_value_);
    enc_value_ = enc_value_ - enc_value_init_;
    v_c_ = 0.0;
    v_c_motor_ = 0.0;
    loop_count_ = 0;
    sign = 1;
    i_ = 0;
	inc_ = 0;
    if (load_file_) {
        file_cmd_ = std::ifstream(name_file_);
        if (!file_cmd_.is_open()) {
            std::cerr << "Error opening " + name_file_ << std::endl;
        }
    }
}

void PLATFORMACC::cleanup()
{
    if (load_file_) {
        if (file_cmd_.is_open()) {
            file_cmd_.close();
        }
    }
    v_c_ = 0.0;
    v_c_motor_ = 0.0;
    loop_count_ = 0;
    sign = 1;
    i_ = 0;
	inc_ = 0;
    motor_platform.HaltVelocityMovement();
}

bool PLATFORMACC::check_limits(){
    if (pos_x >= pos_max){
        std::cout << "Limit max reached" << std::endl;
        return false;
    }
    else if (pos_x < pos_min){
        std::cout << "Limit min reached" << std::endl;
        return false;
    }
    else {
        return true;
    }
}

void PLATFORMACC::loop(double dt, clock::time_point time){
    // State 0 : Init encoder
    // State 1 : Wait
    // State 2 : Stop
    // State 3 : Start first
    // State 4 : Running
    if(start_==3 or start_==4) {
        if (start_==3) {
            motor_platform.ActivateProfileVelocityMode();
            motor_platform.SetEnableState();
            start_ = 4;
            startTime_ = clock::now();
            if (load_file_) {
                file_cmd_ = std::ifstream(name_file_);
                if (!file_cmd_.is_open()) {
                    std::cerr << "Error opening " + name_file_ << std::endl;
                }
            }
        }
    clock::duration duration = clock::now() - startTime_;
    t = static_cast<float>(std::chrono::duration_cast<std::chrono::milliseconds>(duration).count()) * 0.001; // time in s
    // Position:
    motor_platform.GetPositionIs(enc_value_);
    enc_value_ = enc_value_ - enc_value_init_;
    pos_x = enc_value_ * coeff_mm_inc * 0.001; // position in m
    if (!check_limits()){
        std::cout << "Limit of platform reached" << std::endl;
        start_ = 2;
        }

    // Velocity:
    motor_platform.GetVelocityIsAveraged(v_motor_);
    v_platform_ = v_motor_ * 6 * coeff_inc_degre * coeff_mm_inc * 0.001; // velocity rpm to m/s

    // Consigne :
    compute_v_c(mode_v_);
    v_c_motor_ = (v_c_ / (coeff_mm_inc * 0.001 * coeff_inc_degre))/6; // velocity consigne in m/s ito rpm

    //std::cout << "start : " << start_ << " pos : " << pos_x << " m, v_platform : " << v_platform_ << " m/s, v_c : " << v_c_ << " m/s, v_c_motor : " << int(v_c_motor_) << " rpm" << std::endl;

    // CMD motor
    motor_platform.MoveWithVelocity(int(v_c_motor_));
    loop_count_++;
    }
    else if (start_==2){
        motor_platform.HaltVelocityMovement();
        motor_platform.SetDisableState();
        if (load_file_) {
            if (file_cmd_.is_open()) {
                file_cmd_.close();
            }
        }
        v_c_ = 0.0;
        v_c_motor_ = 0.0;
        loop_count_ = 0;
        i_ = 0;
        sign = 1;
        start_ = 1;
}
    else if (start_==0){
        motor_platform.GetPositionIs(enc_value_init_);
        enc_value_ = 0;
        start_ = 1;
        std::cout << "Init encoder maxon value" << std::endl;
    }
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
                    // low freq sinusoid
                    t = 0.0;
                    freq_sinus_ = 0.2;
                    v_c_ = inc_v_ * sin(2.0 * M_PI * freq_sinus_ * loop_count_ * dt_);
                    break;
                }
                case 1: {
                    // high freq sinusoid
                    freq_sinus_ = 0.4;
                    v_c_ = inc_v_ * sin(2.0 * M_PI * freq_sinus_ * loop_count_ * dt_);
                    break;
                }
                case 2: {
                    // very high freq sinusoid (nex) // low sinusoid + low perturbations (old)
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
                    // step
                    float t1 = 0.3;
                    float t2 = 0.5;
                    float t3 = 0.8;
                    float t4 = 2.0;
                    //std::cout << "t: " << t << std::endl;
                    float inc_sup = 0.08;
                    if (t < t1) {v_c_ = t * inc_sup / t1;}
                    else if (t1 <= t && t < t2) {v_c_ = inc_sup;}
                    else if (t2 <= t && t < t3){v_c_ = (t - t3) * (inc_sup) / (t2 - t3);}
                    else if (t3 <= t && t < t4){v_c_ = 0.0;}
                    else if ((t4) <= t && t < (t4 + t1)) {v_c_ = (t - t4) * (-inc_sup) / t1;}
                    else if ((t4 + t1) <= t && t < (t4 + t2)){v_c_ = -inc_sup;}
                    else if ((t4 + t2) <= t && t < (t4 + t3)){v_c_ = (t - t4 - t3) * (-inc_sup) / (t2 - t3);}
                    else if ((t4 + t3) <= t && t < (t4 + t4)) {v_c_ = 0.0;}
                    else if (t >= (t4 + t4)) {t = 0.0;}
                    else {v_c_ = 0.0;}
                    t = t + dt_;
                    break;
                }
            }
        break;}
        case 6: {
            // Read cmd from file and send v_c_=0 when file ended
            if (file_cmd_.is_open() && !file_cmd_.eof()) {
                file_cmd_ >> v_c_;
            } else {
                v_c_ = 0.0;
                start_ = 2;
            }
            break;
        }
        case 7: {
            if (t <= 4 / freq_sinus_) {
                inc_v_ = 0.05 * freq_sinus_ * M_PI;
                v_c_ = inc_v_ * sin(2 * M_PI * freq_sinus_ * t);
            }
            else {
                v_c_ = 0.0;
                start_ = 2;
            }
            break;
        }
        case 8: {
            v_c_ = 0.0;
            start_ = 2;
            break;
        }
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