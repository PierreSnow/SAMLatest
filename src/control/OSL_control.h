//
// Created by apolline on 2/4/25.
//

#ifndef OSL_CONTROL_H
#define OSL_CONTROL_H

#include "sam/sam.h"
#include "utils/threaded_loop.h"
#include "components/internal/actuators/KtechMG8016Ei6.h"
#include <iostream>
#include <termios.h>
#include <unistd.h>
#include "utils/json/json.hpp"
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <string>
#include <eigen3/Eigen/Dense>

class OSLControl : public ThreadedLoop {
public:
    explicit OSLControl(std::shared_ptr<SAM::Components> robot);
    ~OSLControl() override;
    int Mode_ = 1; // Select control mode
	float freq_;
	float cmd_angle_ = 5.0; // degree
	float cmd_current_ = 20.0; // mA
	int consigne_position_mode_ = 1;
	int consigne_current_mode_ = 1;
	float kp_position_ = 1400.0;
	float kp_current_ = 0.1;

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;
    char getKeyPress();
    void calibration();
	bool check_limits();
    void control_current();
	void control_position();

	float reduc_motor_to_osl(float m);
	float reduc_osl_to_motor(float o);
	float reduc_motor_to_osl_v(float m, float mv);
	float reduc_osl_to_motor_v(float o, float ov);

	void set_position_consigne(float t);
	void set_current_consigne(float t);

	// UDP server for plotjuggler
    int sockfd_data_;
    bool send_mode_ = true;
    char buffer_[1024];
    std::string json_data_;
    struct sockaddr_in serverAddr_;

	// Robot parameters
    std::shared_ptr<SAM::Components> robot_;
    clock::time_point startTime_;

	// Calibration
	bool is_calib_ = false;

    // Ktech motor parameters
	double kc_ = 10.4/1.01; // N.m/A (Ktech MG4010i36 cf YAO DONG)
	double reduction_ratio_motor_ = 1.0/6.0; // reduction ratio of the motor
	float velocity_max_motor_ = 320.0*6.0/reduction_ratio_motor_; // degree/s
	float current_ = 0.0; // mA

	// Angle limits
	double angle_max_ = 15.0; // degree
	double angle_min_ = -15.0; // degree
	double angle_init_ = 0.0; // degree
	double angle_; // degree

	// Parameter loop
	double dt_ = 0.0125; // s (loop period)


	// Control variables
	float angle_consigne_;
	float velocity_consigne_;
	float current_consigne_;
	float angle_consigne_motor_;
	float velocity_consigne_motor_;
	float error_angle_;
	float error_current_;
	float epsilon_position_ = 0.05; // degree
	float epsilon_current_ = 1.0; // mA
	float current_cmd_motor_;
	double motor_velocity_;

	// Reduction osl to motor
	float a_o_ = -4.4080943e-09;
	float b_o_ = 1.2745988e-05;
	float c_o_ = 0.008985043109;

	// Reduction motor to osl
	float a_m_ = 0.053622169;
	float b_m_ = -2.684721417;
	float c_m_ = 85.39040191;


};


#endif //OSL_CONTROL_H
