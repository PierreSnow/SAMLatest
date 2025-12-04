#ifndef KTECHACTUATOR_H
#define KTECHACTUATOR_H

#include "utils/canopen/message.h"
#include "utils/canopen/socket.h"
#include "utils/interfaces/menu_user.h"
#include <string>
#include "roboclaw/roboclaw.h"

class KtechActuator : public MenuUser{
public:
    KtechActuator(std::string name); //构造函数
    virtual ~KtechActuator() {}   // 问一下seb这个的作用

    //virtual void calibrate() {}
    void pos();
    //using RC::RoboClaw::move_to;
    //virtual void move_to(double deg, double speed, bool block = false);
    double set_velocity(double deg_s);    //这个先做设置速度
    void init_encoder();    //这个先做设置速度
    void set_params_technical(unsigned int incs_per_deg, float full_resolution_degree, int reduction_ratio); 
    void stop_motor();
    double set_current(int32_t ma);    //这个先做设置速度A
    double set_current2(int32_t ma);
	double get_current();
    double get_velocity();
    //virtual void set_velocity_safe(double deg_s);
    //virtual bool is_calibrated() { return _calibrated; }
    //virtual void set_calibrated(bool cal) {_calibrated=cal;}
    //virtual uint32_t r_incs_per_deg() { return _incs_per_deg; }

    //double get_max_angle();
    //double get_min_angle();
    //uint32_t get_acc();

    //添加的线程
    void start_threads();  // 启动多线程
    void stop_threads();   // 停止多线程
    void position_loop();
    struct {
        double angle;
        double velocity;
        double current;
    } state_;
protected:
    virtual void on_exit();

    //void calibrate(double velocity_deg_s, double final_pos, double velocity_threshold_deg_s, bool use_velocity_control = true);
    //void set_params_limits(double lower_limit_deg, double upper_limit_deg);
    //void set_params_technical(unsigned int incs_per_deg, unsigned int deg_s2);
    //void set_params_velocity(float kp, float ki, float kd, unsigned int qpps);
    //void set_params_position(float kp, float ki, float kd, uint32_t i_max, uint32_t deadzone, int32_t lower_limit, int32_t upper_limit);

private:
    std::string _name;
    static CANopen::Socket _canSocket; // 将 CAN socket 移到类中
    bool _connected;
    bool _calibrated;

    uint32_t _incs_per_deg;
    uint32_t _reduc;
    uint32_t _acc;

    double _min_angle;
    double _max_angle;

    uint32_t _motor_id;         // 电机 ID
    uint32_t _cob_id;           // CANopen COB-ID    
    uint8_t can_command_encoder[8]; // 存储读取编码器命令
    //uint8_t can_command_velocity[8]; // 存储读取编码器命令
    float _currentDeg;
    float _currentDeg_2;
    float _prevDeg;
    float _prevDeg_2;
    int32_t _prevenc = 0;
    int32_t _enc = 0;
    float _tenthRev; 
    float _offset;
    float _full_resolution_degree;
    
    static bool _initialized;           // 标记是否已初始化
    int _reduction_ratio;

    //添加的线程
    std::atomic<bool> _running; // 控制线程运行状态
    std::thread _pos_thread;
    std::thread _vel_thread;
    std::mutex _can_mutex;  // 互斥锁，防止 CAN 访问冲突

    double _target_velocity; // 存储目标速度
    void pos_loop();
    void velocity_loop();

    float reduction_ratio_osl_ = (83/11) * (50/18); // reduction ratio of the osl

};

#endif // ACTUATOR_H
