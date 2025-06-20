//
// Created by apolline on 2/4/25.
//

#ifndef ANKLE_CONTROL_H
#define ANKLE_CONTROL_H

#include "sam/sam.h"
#include "utils/threaded_loop.h"
#include "components/internal/actuators/KtechMG4010i36.h"
#include <iostream>
#include <termios.h>
#include <unistd.h>
#include "utils/json/json.hpp"
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <string>

class AnkleControl : public ThreadedLoop {
public:
    explicit AnkleControl(std::shared_ptr<SAM::Components> robot);
    ~AnkleControl() override;
    int Mode_ = 0;
    double k_ = 0.025; // Nm/degree (proportional gain form Culver 2018) 5
    double b_ = 0.001; // Nm.s/degree (derivative gain from Culver 2018) 0.5
    double km_ = 1.0; // Permet d'incorporer la masse du pied au fur et à mesure
    double ka_ = 1.0; // Permet d'incorporer l'accélération du pied au fur et à mesure
private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;
    char getKeyPress();
    void control_speed_and_fsr();
    void angle_foot_calibration();
    void motor_calibration();
    void start_send_data();
    void control_impedance_mass();
    void set_consigne_angle(double consigne_angle);
    void set_acc_platform();
    void set_acceleration_consigne(float acc);

    int sockfd_data_;
    bool send_mode_ = true;
    char buffer_[1024];
    std::string json_data_;
    struct sockaddr_in serverAddr_;
    std::shared_ptr<SAM::Components> robot_;
    clock::time_point startTime_;

    int16_t force_back_;
    int16_t force_front_;
    int16_t initFSR_back_;
    int16_t initFSR_front_;

    double angle_max_ = 30.0; // degree
    double angle_min_ = -30.0; // degree
	float theta_slope_ = 0.0; // degree

    double error_angle_; // degree
    double current_angle_; // degree
    double objectif_angle_; // degree
    double consigne_angle_= 5.0; // degree
    double old_angle_; // degree
    int16_t epsilon_ = 100;
    double dt_ = 0.02; // s (loop period)

    double error_torque_; // Nm
    double current_torque_; // Nm
    double objectif_torque_; // Nm
    double mass_torque_; // Nm
    double impedance_torque_; // Nm
    double acceleration_torque_; // Nm
    double current_current_; // mA
    double objectif_current_; // mA
    double error_current_; // mA

    double speed_angle_; // degree/s


    Eigen::Quaterniond qTibias_, qFoot_, qTibias_init_, qFoot_init_;
    float acc_tibias_[3];
    float acc_foot_[3];
    float acc_tibias_init_[3];
    float acc_foot_init_[3];
    float theta_foot_init_ = 0.0;

    double l_ = 0.265; // m
    double m_ = 1.0; // kg
    double g_ = 9.81; // m/s^2
	double reduction_ratio_ = 1.0/36.0; // reduction ratio of the motor
    double kc_ = 10.4/1.01; // N.m/A (Ktech MG4010i36 cf YAO DONG)

    int pente_control_mode_ = 0;
    double acceleration_avant_ = 0.0; // m/s^2

    float err_acc_ = 0.0;
    float d_err_acc_ = 0.0;
    float i_err_acc_ = 0.0;
    float delta_acc_ = 0.0;
    float err_acc_old_ = 0.0;
    float kp_p_ = 900.0;
    float ki_p_ = 0.0;
    float kd_p_ = 20;
    float v_c_ = 0.0;
    int loop_count_ = 0;
    int loop_max_;
    float acc_c_;
    float acc_imu_[3];
    float acc_imu_platform_;
    int enc_value_;
    float initIMU_platform_;
    float fc_p_ = 2; // Hz
    bool send_acc_c_ = false; // active the reciver to load data from pc
};


#endif //ANKLE_CONTROL_H
