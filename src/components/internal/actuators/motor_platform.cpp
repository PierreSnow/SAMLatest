#include "motor_platform.h"
#include <iostream>
MotorPlatform::MotorPlatform()
    : Actuator("motor_platform")
{

	init("/dev/ttyACM0", B460800, 0x85, RoboClaw::M1);
    _menu->set_description("Motor Platform" + read_firmware_version());
	_menu->set_code("motor_platform");

    // set_params_limits(0., 360.);
    set_params_technical(11, 100); // incs per degree and deg/s^2 -> 1024*4/360 = 11.38 incs per degree
    set_params_velocity(0.07f, 0.009f, 0.0f, 496312);
    set_params_position(5.0f, 0., 0.01f, 0., 0., 0, 2827);
}

void MotorPlatform::set_velocity_param(float kp, float ki, float kd, unsigned int qpps)
{
    set_params_velocity(kp, ki, kd, qpps);
}

void MotorPlatform::calibrate(int max_inc, int min_inc)
{
    // Actuator::calibrate(50., 360., 0.5, false);
    set_encoder_position(0);
    max_enc_ = max_inc;
    min_enc_ = min_inc;
    Actuator::move_to(0, 100, true);
    std::cout << "calibration complete" << std::endl;
}

bool MotorPlatform::check_limits(int pos){
    if (pos > max_enc_ || pos < min_enc_){
        std::cout << "Encoder position out of range" << std::endl;
        return false;
    }
    return true;
}

void MotorPlatform::set_velocity(float v){
    Actuator::set_velocity(v);
}

int MotorPlatform::get_max_enc()const{return max_enc_;}
int MotorPlatform::get_min_enc() const{return min_enc_;}
int MotorPlatform::get_enc_value(){return read_encoder_position();}
int MotorPlatform::get_speed_value(){return read_encoder_speed();}