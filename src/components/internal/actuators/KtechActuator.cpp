#include "KtechActuator.h"
#include "utils/log/log.h"
#include <iostream>
#include <cmath>


KtechActuator::KtechActuator(std::string name)
    : RoboClaw::RoboClaw()
    , MenuUser("", "", [this]() { on_exit(); })
    , _name(name)
    , _connected(false)
    , _calibrated(false)
    , _incs_per_deg(0)
    , _acc(0)
{
    //_menu->add_item("f", "Forward (0-127)", [this](std::string args) { if (args.length() == 0) args = "20"; forward(static_cast<uint8_t>(std::stoi(args))); });
    //_menu->add_item("b", "Backward (0-127)", [this](std::string args) { if (args.length() == 0) args = "20"; backward(static_cast<uint8_t>(std::stoi(args))); });
    //_menu->add_item("c", "Read current", [this](std::string) { info() << "Current: " << read_current() << "A"; });
    //_menu->add_item("fw", "Print firmware version", [this](std::string) { info() << read_firmware_version(); });
    //_menu->add_item("es", "Read encoder speed", [this](std::string) { std::cout << "Speed: " << read_encoder_speed() << " steps/s" << std::endl; });
    //_menu->add_item("s", "Stop", [this](std::string) { forward(0); });
    //_menu->add_item("calib", "Calibrate", [this](std::string) { calibrate(); });
    //_menu->add_item("e", "Read encoder", [this](std::string) { std::cout << "Position: " << read_encoder_position() << " steps" << std::endl; });
    //_menu->add_item("a", "Read angle", [this](std::string) { std::cout << "Angle: " << pos() << "°" << std::endl; });
    //_menu->add_item("g", "Go to", [this](std::string args) { if (args.length() > 0) move_to(std::stod(args), 10); });

    //_menu->add_item("v", "Set velocity (deg/s)", [this](std::string args) { if (args.length() == 0) args = "0"; set_velocity_safe(std::stod(args)); });
    _menu->add_item("v", "Set velocity (deg/s)", [this](std::string args) { if (args.length() == 0) args = "0"; set_velocity(std::stod(args)); });

    //_menu->add_item("z", "Set encoder zero", [this](std::string) { set_encoder_position(0); });
}



//double KtechActuator::pos()
//{
    //return static_cast<double>(read_encoder_position()) / _incs_per_deg;
//}

//double KtechActuator::pos()
//{
    //return static_cast<double>(read_encoder_position()) / _incs_per_deg;
//}


void KtechActuator::set_velocity(double deg_s) //deg_s是啥
{

    // 加入速度从角度转成二进制的代码
    uint32_t motor_id = 1;
    uint32_t cob_id = 0x140 + motor_id;

    // 发送速度指令
    CANopen::Message Velocity_Message(cob_id, velocity_data, sizeof(velocity_data));         
    canSocket.send(Velocity_Message); 

    //RoboClaw::RoboClaw::set_velocity(static_cast<int32_t>(std::round(deg_s * _incs_per_deg)));

}