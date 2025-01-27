#include "KtechActuator.h"
#include "utils/log/log.h"
#include <iostream>
#include <cmath> 

KtechActuator::KtechActuator(std::string name) 
    : MenuUser("", "", [this]() { on_exit(); })
    , _name(name)
    , _connected(true)
    , _calibrated(false)
    , _incs_per_deg(0)
    , _acc(0)
    , _canSocket("can0") // 初始化 CAN socket
    , _motor_id(1)  // 初始化 motor_id
    , _cob_id(0x141) // 计算 cob_id
    , _reduc(0)
    , tenthRev(0)
    , prevDeg(0)
    , currentDeg(0)
    , _offset(0)
{
    //uint8_t can_command_encoder[8] = {0x9C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; // 转-45度,速度是60 
    //uint8_t can_command_velocity[8] = {0xA2, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; // 转-45度,速度是60

    if (system("ip link set can0 down") != 0) 
        std::cerr << "Failed to set CAN interface down." << std::endl;

    if (system("ip link set can0 up type can bitrate 1000000") != 0) 
        std::cerr << "Failed to set CAN interface bitrate and bring it up." << std::endl;

    //CANopen::Socket _canSocket("can0");

    if (_canSocket.bind() != 0) {
        std::cerr << "Failed to bind the CAN socket" << std::endl;
        _connected = false; 
    }

    _menu->set_description("KtecActuator"); // 主菜单中加入按钮
    _menu->set_code("ktech");

    //_menu->add_item("f", "Forward (0-127)", [this](std::string args) { if (args.length() == 0) args = "20"; forward(static_cast<uint8_t>(std::stoi(args))); });
    //_menu->add_item("b", "Backward (0-127)", [this](std::string args) { if (args.length() == 0) args = "20"; backward(static_cast<uint8_t>(std::stoi(args))); });
    //_menu->add_item("c", "Read current", [this](std::string) { info() << "Current: " << read_current() << "A"; });
    //_menu->add_item("fw", "Print firmware version", [this](std::string) { info() << read_firmware_version(); });
    //_menu->add_item("es", "Read encoder speed", [this](std::string) { std::cout << "Speed: " << read_encoder_speed() << " steps/s" << std::endl; });
    //_menu->add_item("s", "Stop", [this](std::string) { forward(0); });
    //_menu->add_item("calib", "Calibrate", [this](std::string) { calibrate(); });
    //_menu->add_item("e", "Read encoder", [this](std::string) { std::cout << "Position: " << read_encoder_position() << " steps" << std::endl; });
    _menu->add_item("a", "Read angle", [this](std::string) { std::cout << "Angle: " << pos() << "°" << std::endl; });
    //_menu->add_item("g", "Go to", [this](std::string args) { if (args.length() > 0) move_to(std::stod(args), 10); });
    _menu->add_item("i", "Init encoder", [this](std::string) { init_encoder(); });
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


void KtechActuator::set_params_technical(unsigned int incs_per_deg, unsigned int reduc)
{
    _incs_per_deg = incs_per_deg;
    _reduc = reduc; 
}


void KtechActuator::set_velocity(double deg_s) //deg_s是啥
{
    uint8_t can_command_velocity[8] = {0xA2, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    CANopen::Message Encoder_message(_cob_id, can_command_velocity, sizeof(can_command_velocity));  

    //double velocity_value = 45000*sin(2*M_PI*0.25*time);  
    double velocity_value = 1000*deg_s;  
    int32_t velocity_valueV2 = abs(static_cast<int32_t>(round(velocity_value)));  // 四舍五入为整数
    uint8_t high_byte = (velocity_valueV2 >> 8) & 0xFF;  // 获取高字节
    uint8_t low_byte = velocity_valueV2 & 0xFF;          // 获取低字节
    if (velocity_value>=0)
    {
        can_command_velocity[4] = low_byte;
        can_command_velocity[5] = high_byte;  
        can_command_velocity[6] = 0x00;
        can_command_velocity[7] = 0x00;             
    }
    if (velocity_value<0)
    {
        can_command_velocity[4] = 0xFF-low_byte;
        can_command_velocity[5] = 0xFF-high_byte;            
        can_command_velocity[6] = 0xFF;
        can_command_velocity[7] = 0xFF;   
    }               

    // 发送速度控制指令
    CANopen::Message VelocityControl_Message(_cob_id, can_command_velocity, sizeof(can_command_velocity));         
    _canSocket.send(VelocityControl_Message);


}

double KtechActuator::pos()
{

        uint8_t can_command_encoder[8] = {0x9C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        CANopen::Message Encoder_message(_cob_id, can_command_encoder, sizeof(can_command_encoder));               
        _canSocket.send(Encoder_message); 
        //if (system("cansend can0 141#9C 00 00 00 00 00 00 00") != 0) 
            //std::cerr << "Failed to set CAN interface bitrate and bring it up." << std::endl;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));    
        int32_t combined_value = _canSocket.read(Encoder_message);
        //int32_t combined_value = 1;
        // read the current motor position 
        uint8_t low_byte_c = (combined_value >> 16) & 0xFF;     
        uint8_t high_byte_c = (combined_value >> 24) & 0xFF;  
        int32_t angle_data = (high_byte_c << 8) | low_byte_c;      
        float angle_dataV2 = static_cast<float>(angle_data)*360/(65536*10); 
        //float angle_dataV2 = static_cast<float>(angle_data)/(_incs_per_deg*_reduc); 

        currentDeg = tenthRev*36.0 + angle_dataV2 - _offset;
        if (currentDeg-prevDeg<-20)
        {
            tenthRev++;
            currentDeg = tenthRev*36.0 + angle_dataV2 - _offset;
        }
        if (currentDeg-prevDeg>20)
        {
            tenthRev--;
            currentDeg = tenthRev*36.0 + angle_dataV2 - _offset;
        }
        prevDeg = currentDeg;

        return static_cast<double>(currentDeg);
}


void KtechActuator::init_encoder()
{

        //uint8_t set_zero_command[8] = {0x19, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        //CANopen::Message Init_encoder_message(_cob_id, set_zero_command, sizeof(set_zero_command));               
        //_canSocket.send(Init_encoder_message);  
        prevDeg = 0;
        currentDeg = 0;
        tenthRev = 0;
        //std::this_thread::sleep_for(std::chrono::milliseconds(100));

        //get the _offset
        uint8_t can_command_encoder[8] = {0x9C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        CANopen::Message Encoder_message(_cob_id, can_command_encoder, sizeof(can_command_encoder));               
        _canSocket.send(Encoder_message); 

        int32_t combined_value = _canSocket.read(Encoder_message);
        uint8_t low_byte_c = (combined_value >> 16) & 0xFF;     
        uint8_t high_byte_c = (combined_value >> 24) & 0xFF;  
        int32_t angle_data = (high_byte_c << 8) | low_byte_c;      
        float _offset = static_cast<float>(angle_data)*360/(65536*10); 
 

}



void KtechActuator::on_exit()
{   
    uint8_t can_command_stop[8] = {0x81, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    CANopen::Message stop_message(_cob_id, can_command_stop, sizeof(can_command_stop));               
    _canSocket.send(stop_message); 
    std::cerr << "STOP" << std::endl;
    
}



