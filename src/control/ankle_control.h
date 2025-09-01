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
#include <eigen3/Eigen/Dense>
#include "components/external/platformacc/platformacc.h"

class AnkleControl : public ThreadedLoop {
public:
    explicit AnkleControl(std::shared_ptr<SAM::Components> robot);
    ~AnkleControl() override;
    int Mode_ = 5; // Select control mode
    double k_ = 0.06; // Nm/degree (proportional gain form Culver 2018) 5 for impedance ankle 0.025
    double b_ = 0.002; // Nm.s/degree (derivative gain from Culver 2018) 0.5 impedance ankle
    double km_ = 0.9; // Active mass compensation
    double ka_ = 0.5; // Active acceleration compensation
	int mode_control_ = 0; // 0 : for active ankle; 1: for passive ankle

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;
    char getKeyPress();
    void control_speed_and_fsr();
    void angle_foot_calibration();
    void control_impedance_mass();
	void control_fsr();
    void set_consigne_angle(double consigne_angle);
	void set_v_c(float v);

	// UDP server for plotjuggler
    int sockfd_data_;
    bool send_mode_ = true;
    char buffer_[1024];
    std::string json_data_;
    struct sockaddr_in serverAddr_;

	// Robot parameters
    std::shared_ptr<SAM::Components> robot_;
    clock::time_point startTime_;
	std::unique_ptr<PLATFORMACC> platform_acc;

	// FSR sensors
    int16_t force_back_;
    int16_t force_front_;
    int16_t initFSR_back_;
    int16_t initFSR_front_;
	int16_t epsilon_ = 100; // for FSR detection
	int loop_count_ = 0;
	double k_pos_ = 60.0;
	double b_pos_ = 1.5;
	double i_pos_ = 5.0;

	// Control ankle angle parameters
    double angle_max_ = 30.0; // degree
    double angle_min_ = -30.0; // degree
	double objectif_angle_; // degree
	double error_angle_; // degree
	double current_angle_; // degree
	double consigne_angle_= 0.0; // degree
	double old_angle_ = 0.0; // degree
	float speed_angle_=0.0; // degree/s
	float sign[4] = {1.0, -1.0, -1.0, 1.0};
	int i = 0;
	double error_angle_int_ = 0.0;
	bool first_ = true; // for the first loop

	// Slope compensation
	int theta_slope_ = 0.0; // degree
	int pente_control_mode_ = 0;

    // Control torque
    double error_torque_; // Nm
    double current_torque_; // Nm
    double objectif_torque_; // Nm
    double mass_torque_; // Nm
    double impedance_torque_; // Nm
    double current_current_; // mA
    double objectif_current_; // mA
    double error_current_; // mA

    // Ktech motor parameters
	double kc_ = 10.4/1.01; // N.m/A (Ktech MG4010i36 cf YAO DONG)
	double reduction_ratio_ = 1.0/36.0; // reduction ratio of the motor

	// Acceleration sensors for ankle (foot and tibias)
    Eigen::Quaterniond qTibias_, qFoot_, qTibias_init_, qFoot_init_;
    float eulerFoot[3];
    float acc_tibias_[3];
    float acc_foot_[3];
    float acc_tibias_init_[3];
    float acc_foot_init_[3];
    float theta_foot_init_ = 0.0;
	float acc_tibias[3];
	float initAcc_tibias_[3]; // m/s^2
	float initAcc_imu_platform_; // m/s^2

	// Ankle parameters
    double l_ = 0.265; // m
    double m_ = 0.980; // kg
    double g_ = 9.81; // m/s^2

    // Acceleration compensation
    double acceleration_avant_ = 0.0; // m/s^2
	double acceleration_torque_; // Nm
    float acc_imu_platform_;
    float acc_platform[3];
	float fc_p_ = 7; // Hz

	// Parameter loop
	double dt_ = 0.0125; // s (loop period)
};


#endif //ANKLE_CONTROL_H
