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
	double objectif_current_; // mA

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;
    char getKeyPress();
    void calibration();
	bool check_limits();
    void control_current();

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
	double reduction_ratio_osl_ = (83/11) * (50/18); // reduction ratio of the osl

	// Angle limits
	double angle_max_ = 30.0; // degree
	double angle_min_ = -30.0; // degree
	double angle_init_ = 0.0; // degree
	double angle_; // degree

	// Parameter loop
	double dt_ = 0.0125; // s (loop period)


};


#endif //OSL_CONTROL_H
