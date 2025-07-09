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

class AnkleControl : public ThreadedLoop {
public:
    explicit AnkleControl(std::shared_ptr<SAM::Components> robot);
    ~AnkleControl() override;
    int Mode_ = 6; // Select control mode
    double k_ = 0.07; // Nm/degree (proportional gain form Culver 2018) 5 for impedance ankle 0.025
    double b_ = 0.002; // Nm.s/degree (derivative gain from Culver 2018) 0.5 impedance ankle
    double km_ = 0.9; // Active mass compensation
    double ka_ = 0.5; // Active acceleration compensation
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
    void set_v_platform();
	void set_v_c(float v);
	void compute_v_c(int mode_v);

	// Not used anymore
	void set_acc_platform2();
	void set_acceleration_consigne(float acc);
	void kalman_init(Eigen::Vector3f &x, Eigen::Matrix3f &P, Eigen::Matrix3f &Q, Eigen::Matrix2f &R);
	void kalman_predict(float u, double dt, float mass, float b, Eigen::Vector3f &x, Eigen::Matrix3f &P, Eigen::Matrix3f &Q);
	void kalman_update(float pos_meas, float acc_meas, Eigen::Vector3f &x, Eigen::Matrix3f &P, const Eigen::Matrix2f &R);


	// UDP server for plotjuggler
    int sockfd_data_;
    bool send_mode_ = true;
    char buffer_[1024];
    std::string json_data_;
    struct sockaddr_in serverAddr_;

	// Robot parameters
    std::shared_ptr<SAM::Components> robot_;
    clock::time_point startTime_;

	// FSR sensors
    int16_t force_back_;
    int16_t force_front_;
    int16_t initFSR_back_;
    int16_t initFSR_front_;
	int16_t epsilon_ = 100; // for FSR detection

	// Control ankle angle parameters
    double angle_max_ = 30.0; // degree
    double angle_min_ = -30.0; // degree
	double objectif_angle_; // degree
	double error_angle_; // degree
	double current_angle_; // degree
	double consigne_angle_= 0.0; // degree
	double old_angle_; // degree
	double speed_angle_; // degree/s

	// Slope compensation
	float theta_slope_ = 0.0; // degree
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
    float acc_tibias_[3];
    float acc_foot_[3];
    float acc_tibias_init_[3];
    float acc_foot_init_[3];
    float theta_foot_init_ = 0.0;

	// Ankle parameters
    double l_ = 0.265; // m
    double m_ = 1.0; // kg
    double g_ = 9.81; // m/s^2

    // Acceleration compensation
    double acceleration_avant_ = 0.0; // m/s^2
	double acceleration_torque_; // Nm

	// Control acc old platform
    float err_acc_ = 0.0;
    float d_err_acc_ = 0.0;
    float i_err_acc_ = 0.0;
    float delta_acc_ = 0.0;
    float err_acc_old_ = 0.0;
	float acc_c_;
	float acc_ampl_ = 1; // m/s^2
	bool send_acc_c_ = false; // active the reciver to load data from pc
	float mass_p = 0.8; // mass of the platform in kg
	float pos_x; // position of the platform in m
	float b_p_ = 0.05; // Nm.s/degree friction coefficient

	// Control v PID platform
	float err_v_ = 0.0;
    float d_err_v_ = 0.0;
    float i_err_v_ = 0.0;
    float delta_v_ = 0.0;
    float err_v_old_ = 0.0;
    float kp_p_ = 0.06;
    float ki_p_ = 0.005;
    float kd_p_ = 0.007;

	// Parameter loop
    int loop_count_ = 0; // use for time
    int loop_max_ = 20; // use for sinus velocity consigne
	bool first_time = true; // first time in the loop
	double dt_ = 0.02; // s (loop period)

	// Sensors platform
    float acc_imu_[3];
    float acc_imu_platform_;
    int enc_value_;
	int enc_value_old_;
    float initIMU_platform_;
    float fc_p_ = 7; // Hz

	// Platform parameters for velocity control
	float v_motor_; // velocity of the motor in inc/s
	float v_platform_; // velocity of the platform in m/s
	float v_c_motor_ = 0.0; // velocity consigne in deg/s
	float coeff_mm_inc = 11.78/4096.0; // coeff to convert inc to m
	float coeff_inc_degre = 4096.0/360.0; // coeff to convert deg to inc


	// Kalman filter parameters old
	Eigen::Vector3f x_;        // state: [pos, vel, acc] of platform [m, m/s, m/s^2]
    Eigen::Matrix3f P_;        // covariance
    Eigen::Matrix3f Q_;        // process noise
    Eigen::Matrix2f R_;        // measurement noise

	// v consigne
	float v_c_ = 0.0; // velocity consigne in m/s
	float sign = 1.0; // for ramp consigne
	float eps_dirac_ = 1e-2;
	float inc_v_ = 0.04; // 0.07
	float freq_sinus_ = 0.4; // Hz
	float dirac_amplitude_ = 0.06; // m/s
	int mode_v_ = 4; // 1 = Constant velocity, 2 = Sinusoidal velocity, 3 = Ramp velocity, 4 = Sinusoidal velocity with dirac


};


#endif //ANKLE_CONTROL_H
