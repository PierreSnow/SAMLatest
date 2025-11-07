#include "KtechActuator.h"
#include "utils/log/log.h"
#include <iostream>
#include <cmath> 

bool KtechActuator::_initialized = false;      // 默认未初始化
CANopen::Socket KtechActuator::_canSocket("can0");  // CAN socket 共享

KtechActuator::KtechActuator(std::string name) 
    : MenuUser("", "", [this]() { on_exit(); })
    , _name(name)
    , _connected(true)
    , _calibrated(false)
    , _incs_per_deg(0)
    , _acc(0)
    , _motor_id(1)  // 初始化 motor_id
    , _cob_id(0x141) // 计算 cob_id
    , _tenthRev(0)
    , _prevDeg(0)
    , _currentDeg(0)
    , _offset(0)
    , _full_resolution_degree(0)
    , _reduction_ratio(0)


{
    //uint8_t can_command_encoder[8] = {0x9C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; // 转-45度,速度是60 
    //uint8_t can_command_velocity[8] = {0xA2, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}; // 转-45度,速度是60

    //if (system("ip link set can0 down") != 0) 
        //std::cerr << "Failed to set CAN interface down." << std::endl;

    //if (system("ip link set can0 up type can bitrate 1000000") != 0) 
        //std::cerr << "Failed to set CAN interface bitrate and bring it up." << std::endl;

    //CANopen::Socket _canSocket("can0");

    //if (_canSocket.bind() != 0) {
        //std::cerr << "Failed to bind the CAN socket" << std::endl;
        //_connected = false; 
    //}
        if (!_initialized) {  // 仅第一个实例执行 CAN 初始化
            //if (system("ip link set can0 down") != 0) {
            //    std::cerr << "Failed to set CAN interface down." << std::endl;
            //}
////
            //if (system("ip link set can0 up type can bitrate 500000") != 0) {
            //    std::cerr << "Failed to set CAN interface bitrate and bring it up." << std::endl;
            //}

            // 绑定 CAN socket
            if (_canSocket.bind() != 0) {
                std::cerr << "Failed to bind the CAN socket" << std::endl;
                _connected = false;
            } else {
                _connected = true;
                _initialized = true;  // 标记初始化完成
            }
        } else {
            _connected = true;  // 复用已初始化的 CAN socket
        }
    _menu->set_description(name); // 主菜单中加入按钮
    _menu->set_code(name);
    //_menu->set_code(name);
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

    _menu->add_item("s", "Stop motor", [this](std::string) { stop_motor(); });

    _menu->add_item("c", "Set current (ma)", [this](std::string args) { if (args.length() == 0) args = "0"; set_current(std::stod(args)); });
    //_menu->add_item("z", "Set encoder zero", [this](std::string) { set_encoder_position(0); });
    _menu->add_item("l", "Read angle loop", [this](std::string) {
        while (true) {
            std::cout << "Angle: " << pos() << "°" << std::endl;
            //set_velocity(5);
            std::this_thread::sleep_for(std::chrono::milliseconds(10)); 
        }
    });
}



//double KtechActuator::pos()
//{
    //return static_cast<double>(read_encoder_position()) / _incs_per_deg;
//}

//double KtechActuator::pos()
//{
    //return static_cast<double>(read_encoder_position()) / _incs_per_deg;
//}


void KtechActuator::set_params_technical(unsigned int incs_per_deg, float full_resolution_degree, int reduction_ratio)
{
    _incs_per_deg = incs_per_deg;
    _full_resolution_degree = full_resolution_degree;
    _reduction_ratio = reduction_ratio;
}


double KtechActuator::set_velocity(double deg_s) //deg_s是啥
{
    uint8_t can_command[8] = {0xA2, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    //CANopen::Message Encoder_message(_cob_id, can_command, sizeof(can_command));  

    //double velocity_value = 45000*sin(2*M_PI*0.25*time);  
    double velocity_value = 100*deg_s;
    int32_t velocity_valueV2 = abs(static_cast<int32_t>(round(velocity_value)));  // 四舍五入为整数

    uint8_t high_byte2 = (velocity_valueV2 >> 16) & 0xFF;  // 获取高字节
    uint8_t high_byte = (velocity_valueV2 >> 8) & 0xFF;  // 获取高字节
    uint8_t low_byte = velocity_valueV2 & 0xFF;          // 获取低字节

    if (velocity_value>=0)
    {
        can_command[4] = low_byte;
        can_command[5] = high_byte;
        can_command[6] = high_byte2;
        can_command[7] = 0x00;
    }
    if (velocity_value<0)
    {
        can_command[4] = 0xFF-low_byte;
        can_command[5] = 0xFF-high_byte;
        can_command[6] = 0xFF-high_byte2;
        can_command[7] = 0xFF;
    }

    // 发送速度控制指令
    CANopen::Message can_message(_cob_id, can_command, sizeof(can_command));
    _canSocket.send(can_message);


    // int32_t inverse_encoder_value = _canSocket.read(can_message);
    // uint8_t low_byte_c = (inverse_encoder_value >> 16) & 0xFF;
    // uint8_t high_byte_c = (inverse_encoder_value >> 24) & 0xFF;
    // int32_t encoder_value = (high_byte_c << 8) | low_byte_c;
    // float degree_value = static_cast<float>(encoder_value-_offset)/_incs_per_deg;
    // _currentDeg = _tenthRev*_full_resolution_degree + degree_value;
    // if (_currentDeg-_prevDeg<-_full_resolution_degree/2)
    // {
    //     _tenthRev++;
    //     _currentDeg = _tenthRev*_full_resolution_degree + degree_value;
    // }
    // if (_currentDeg-_prevDeg>_full_resolution_degree/2)
    // {
    //     _tenthRev--;
    //     _currentDeg = _tenthRev*_full_resolution_degree + degree_value;
    // }
    // _prevDeg = _currentDeg;
    // //std::cout << _currentDeg << std::endl;
    //
    // return static_cast<double>(_currentDeg);

    int32_t mixed_value = _canSocket.read(can_message);
    uint8_t high_byte_c = (mixed_value >> 8) & 0xFF;
    uint8_t low_byte_c = mixed_value & 0xFF;
    int32_t act_velocity = (high_byte_c << 8) | low_byte_c;
    if (act_velocity>30000)
    {
        act_velocity = act_velocity-65535;
    }
    else
    {
        act_velocity = act_velocity;
    }
    act_velocity = act_velocity/_reduction_ratio;

    return static_cast<double>(act_velocity);

}

double KtechActuator::pos()
{
        uint8_t can_command[8] = {0x9C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        CANopen::Message can_message(_cob_id, can_command, sizeof(can_command));
        _canSocket.send(can_message);     
        int32_t inverse_encoder_value = _canSocket.read(can_message);
        uint8_t low_byte_c = (inverse_encoder_value >> 16) & 0xFF;     
        uint8_t high_byte_c = (inverse_encoder_value >> 24) & 0xFF;  
        int32_t encoder_value = (high_byte_c << 8) | low_byte_c;      
        float degree_value = static_cast<float>(encoder_value-_offset)/_incs_per_deg; 
        _currentDeg = _tenthRev*_full_resolution_degree + degree_value;
        if (_currentDeg-_prevDeg<-_full_resolution_degree/2)
        {
            _tenthRev++;
            _currentDeg = _tenthRev*_full_resolution_degree + degree_value;
        }
        if (_currentDeg-_prevDeg>_full_resolution_degree/2)
        {
            _tenthRev--;
            _currentDeg = _tenthRev*_full_resolution_degree + degree_value;
        }
        _prevDeg = _currentDeg;


        return static_cast<double>(_currentDeg);
}

double KtechActuator::pos_osl()
{
    uint8_t can_command[8] = {0x9C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    CANopen::Message can_message(_cob_id, can_command, sizeof(can_command));
    _canSocket.send(can_message);
    int32_t inverse_encoder_value = _canSocket.read(can_message);
    uint8_t low_byte_c = (inverse_encoder_value >> 16) & 0xFF;
    uint8_t high_byte_c = (inverse_encoder_value >> 24) & 0xFF;
    int32_t encoder_value = ((high_byte_c << 8) | low_byte_c) - _offset;
    // versio osl
    int32_t delta = encoder_value - _prevenc;
    if (delta>32768)
    {
        delta -= 65536;
    }
    if (delta<-32768)
    {
        delta += 65536;
    }
    _enc = _enc + delta;
    _prevenc = encoder_value;
    _currentDeg = (static_cast<float>(_enc) / _incs_per_deg) / reduction_ratio_osl_;

    // version old
    float degree_value = static_cast<float>(encoder_value)/_incs_per_deg;
    _currentDeg_2 = _tenthRev*_full_resolution_degree + degree_value;
    if (_currentDeg_2-_prevDeg_2<-_full_resolution_degree/2)
    {
        _tenthRev++;
        _currentDeg_2 = _tenthRev*_full_resolution_degree + degree_value;
    }
    if (_currentDeg_2-_prevDeg>_full_resolution_degree/2)
    {
        _tenthRev--;
        _currentDeg_2 = _tenthRev*_full_resolution_degree + degree_value;
    }
    _prevDeg_2 = _currentDeg_2;
    std::cout << "enc real = " << encoder_value << " enc : " << _enc << " deg : " << _currentDeg << " deg_yaodong = " << _currentDeg_2 << std::endl;

    return static_cast<double>(_currentDeg);
}


double KtechActuator::get_current()
{
        uint8_t can_command[8] = {0x9C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        CANopen::Message can_message(_cob_id, can_command, sizeof(can_command));               
        _canSocket.send(can_message);     
        int32_t torque_value = _canSocket.read(can_message);
        uint8_t low_byte_c = (torque_value >> 0) & 0xFF;     
        uint8_t high_byte_c = (torque_value >> 8) & 0xFF;  
        int32_t act_current = (high_byte_c << 8) | low_byte_c;      
        if (act_current>60000)
        {
            act_current = act_current-65536;
        }

        
        return static_cast<double>(act_current);
}


double KtechActuator::get_velocity()
{
        uint8_t can_command[8] = {0x9C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        CANopen::Message can_message(_cob_id, can_command, sizeof(can_command));               
        _canSocket.send(can_message);     
        int32_t mixed_value = _canSocket.read(can_message);
        uint8_t high_byte = (mixed_value >> 8) & 0xFF;  
        uint8_t low_byte = mixed_value & 0xFF;    
        int32_t act_velocity = (high_byte << 8) | low_byte;
        if (act_velocity>30000)
        {
            act_velocity = act_velocity-65535;
        }
        else
        {
            act_velocity = act_velocity;
        }
        act_velocity = act_velocity/_reduction_ratio;
        
        return static_cast<double>(act_velocity);
}


void KtechActuator::init_encoder()
{
        _prevDeg = 0;
        _currentDeg = 0;
        _tenthRev = 0;
        //get the _offset          
        uint8_t can_command[8] = {0x9C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        CANopen::Message can_message(_cob_id, can_command, sizeof(can_command));               
        _canSocket.send(can_message);    
        int32_t inverse_encoder_value = _canSocket.read(can_message);
        uint8_t low_byte_c = (inverse_encoder_value >> 16) & 0xFF;     
        uint8_t high_byte_c = (inverse_encoder_value >> 24) & 0xFF; 
        //set the _offset        
        _offset = (high_byte_c << 8) | low_byte_c;
        std::cout << _offset << std::endl;
}


void KtechActuator::stop_motor()
{   
    uint8_t can_command[8] = {0x81, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    CANopen::Message can_message(_cob_id, can_command, sizeof(can_command));               
    _canSocket.send(can_message); 
    
}


double KtechActuator::set_current(int32_t ma)
{   

    uint8_t can_command[8] = {0xA1, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    int32_t ma_abs = abs(static_cast<int32_t>(round(ma)));

    uint8_t high_byte = (ma_abs >> 8) & 0xFF;  
    uint8_t low_byte = ma_abs & 0xFF;          

    if (ma>=0)
    {
        can_command[4] = low_byte;
        can_command[5] = high_byte;             
    }
    if (ma<0)
    {
        can_command[4] = 0xFF-low_byte;
        can_command[5] = 0xFF-high_byte;             
    }               

    // send the velocity control command to the motor
    CANopen::Message can_message(_cob_id, can_command, sizeof(can_command));         
    _canSocket.send(can_message);


    int32_t inverse_encoder_value = _canSocket.read(can_message);
    uint8_t low_byte_c = (inverse_encoder_value >> 16) & 0xFF;
    uint8_t high_byte_c = (inverse_encoder_value >> 24) & 0xFF;
    int32_t encoder_value = (high_byte_c << 8) | low_byte_c;
    float degree_value = static_cast<float>(encoder_value-_offset)/_incs_per_deg;
    _currentDeg = _tenthRev*_full_resolution_degree + degree_value;
    if (_currentDeg-_prevDeg<-_full_resolution_degree/2)
    {
        _tenthRev++;
        _currentDeg = _tenthRev*_full_resolution_degree + degree_value;
    }
    if (_currentDeg-_prevDeg>_full_resolution_degree/2)
    {
        _tenthRev--;
        _currentDeg = _tenthRev*_full_resolution_degree + degree_value;
    }
    _prevDeg = _currentDeg;
    //std::cout << _currentDeg << std::endl;

    return static_cast<double>(_currentDeg);

    // int32_t act_current = _canSocket.read(can_message);
//
    // if (act_current>60000)
    // {
    //     act_current = act_current-65536;
    // }
    //

    //uint8_t low_byte_c = (inverse_encoder_value >> 16) & 0xFF;     
    //uint8_t high_byte_c = (inverse_encoder_value >> 24) & 0xFF;  
    //int32_t encoder_value = (high_byte_c << 8) | low_byte_c;      
    //float degree_value = static_cast<float>(encoder_value-_offset)/_incs_per_deg; 
    //_currentDeg = _tenthRev*_full_resolution_degree + degree_value;
    //if (_currentDeg-_prevDeg<-_full_resolution_degree/2)
    //{
       // _tenthRev++;
        //_currentDeg = _tenthRev*_full_resolution_degree + degree_value;
    //}
    //if (_currentDeg-_prevDeg>_full_resolution_degree/2)
    //{
       // _tenthRev--;
        //_currentDeg = _tenthRev*_full_resolution_degree + degree_value;
    //}
    //_prevDeg = _currentDeg;

    // return static_cast<double>(act_current);

}

void KtechActuator::on_exit()
{   
    uint8_t can_command[8] = {0x81, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    CANopen::Message can_message(_cob_id, can_command, sizeof(can_command));               
    _canSocket.send(can_message); 
    std::cerr << "STOP" << std::endl;
    
}



