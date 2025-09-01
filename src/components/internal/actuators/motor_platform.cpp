#include "motor_platform.h"
#include <iostream>
MotorPlatform::MotorPlatform()
    : Actuator("Motor Platform")
{
	init("/dev/ttyAMA0", B230400, 0x85, RoboClaw::M1);

    _menu->set_description("Motor Platform" + read_firmware_version());
    _menu->set_code("platformacc");

    // set_params_limits(0., 360.);
    set_params_technical(11, 100); // incs per degree and deg/s^2 -> 1024*4/360 = 11.38 incs per degree
    set_params_velocity(0.1f, 0.01f, 0.001f, 487000);
    set_params_position(5.0f, 0., 0.01f, 0., 0., 0, 2827);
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

bool MotorPlatform::check_limits(){
    if (read_encoder_position() > max_enc_ || read_encoder_position() < min_enc_){
        //Actuator::set_velocity(0.0);
        //Actuator::forward(0);
        std::cout << "Encoder position out of range" << std::endl;
        return false;
    }
    else{return true;};
}

void MotorPlatform::set_velocity(float v){
    Actuator::set_velocity(v);
}

int MotorPlatform::get_max_enc()const{return max_enc_;}
int MotorPlatform::get_min_enc() const{return min_enc_;}
int MotorPlatform::get_enc_value(){return read_encoder_position();}