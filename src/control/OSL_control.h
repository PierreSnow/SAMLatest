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
#include "control/tool_osl/OSL.h"

class OSLControl : public ThreadedLoop {
friend class OSL::MODEL;
friend class OSL::FSM;
public:
    explicit OSLControl(std::shared_ptr<SAM::Components> robot);
    ~OSLControl() override;
    int Mode_ = 3; // Select control mode
	float freq_;
	float cmd_angle_ = 0.0; // degree
	float cmd_current_ = 20.0; // mA
	int consigne_position_mode_ = 1;
	int consigne_current_mode_ = 1;
	float kp_position_ = 2000.0;
	bool mode_insole_ = true;
	// Impedance
	float k_ = 0.2; // Nm/degree/kg
	float d_ = 0.003; // Nm/s/degree/kg
	float mass_ = 80.0; // kg
	// Integral
	float i_ = 0.5; // Nm.s/degree/kg
    // Impedance adaptive
    double beta_ = 0.0000045;
	double gamma_ = 0.0007;
	bool mode_d_ = 0; // 1: k adaptive, 0: k and d adaptive
	double a_ = 0.1;
	double mu_ = 0.01;
	bool mode_ff_ = false;
	bool mode_ref_ = false;
	double delta_ = 0.01;
	double delta2_ = 0.01;
	bool start_ = false;

	struct button {
		int old_state=1;
		int state;
		bool changed = false;
	};
	button btn_osl_;
	bool btn_mode_ = true;

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;
    void calibration();
	void control_current();
	void control_position();
	void control_impedance_init();
	void control_impedance();
	void control_impedance_adaptive_init();
	void control_impedance_adaptive();

	// UDP server for plotjuggler
    int sockfd_data_;
    bool send_mode_ = true;
    char buffer_[20000];
    std::string json_data_;
    struct sockaddr_in serverAddr_;

	// Robot parameters
    std::shared_ptr<SAM::Components> robot_;
    clock::time_point startTime_;

	// Calibration
	bool is_calib_ = false;
	bool first_btn_warn_ = false;

    // Ktech motor parameters
	float velocity_max_motor_ = 690*6.0; // degree/s
	float current_ = 0.0; // mA
	float temp_ = 0.0; // °C
	float temp_max_ = 100.0; // °C

	// Angle limits
	double angle_max_ = 15.0; // degree
	double angle_min_ = 0.0; // degree
	double angle_init_ = 0.0; // degree
	double angle_; // degree
	double angle_ref_ = 15.0/2.0; // degree
	double angle_old_ = 0.0; // degree

	// Speed angle
	double speed_angle_=0.0; // degree/s

	// Insole sensor
	float cop_x_ = 0.0; // mm
	float cop_y_ = 0.0; // mm
	float total_force_ = 0.0; // N
	float F_threshold_ = 10.0 * 9.81; // N
	float F_threshold_walking_ = mass_ * 9.81 * 0.75; // N

	// Jerk CoP variables
	float cop_x_f_ = 0.0; // %
	float cop_x_f_old_ = 0.0; // %
	float cop_x_v_ = 0.0; // %/s
	float cop_x_v_f_ = 0.0; // %/s
	float cop_x_v_f_old_ = 0.0; // %/s
	float cop_x_a_ = 0.0; // %/s²
    float cop_x_a_f_ = 0.0; // %/s²
	float cop_x_a_f_old_ = 0.0; // %/s²
	float cop_x_j_ = 0.0; // %/s³
	float cop_x_j_f_ = 0.0; // %/s³
	float alpha_cop_ = 0.0125 / (0.0125 + (1/(2*M_PI*5))); // cutoff frequency of 5Hz
	float alpha_vcop_ = 0.0125 / (0.0125 + (1/(2*M_PI*10))); // cutoff frequency of 10Hz
	float alpha_acop_ = 0.0125 / (0.0125 + (1/(2*M_PI*15))); // cutoff frequency of 15Hz
	float alpha_jcop_ = alpha_acop_; // cutoff frequency of 15Hz

	// Parameter loop
	float dt_ = 0.0125; // s (loop period)
	bool first_ = true; // for the first loop

	// Control variables
	// Angle
	float angle_consigne_;
	float angle_consigne_motor_;
	double error_angle_;
	float epsilon_position_ = 0.05; // degree
	// Velocity
	float velocity_consigne_;
	float velocity_consigne_motor_;
	double motor_velocity_;
	// Current
	float current_consigne_;
	float error_current_;
	float epsilon_current_ = 1.0; // mA
	float current_cmd_motor_;
	// Impedance
	float impedance_torque_;
	// Integral
	float integral_torque_ = 0.0; // Nm.s
	float total_torque_;
    // Impedance adaptive
	float k_min_ = 0.05; // Nm/degree/kg
	float k_max_ = 0.07; // Nm/degree/kg
    float d_min_ = 0.0015 ; // Nm.s/degree/kg
    float d_max_ = 0.02 ; // Nm.s/degree/kg
    float k_old_ = 0.05; // Nm/degree/kg
    float angle_imp_ref_ = 0.0; // degree
	float objectif_angle_ = 0.0; // degree
    float torque_consigne_; // Nm
	float feedforward_torque_ = 0.0; // Nm
	float feedforward_torque_old_ = 0.0; // Nm
	//FSM
	OSL::FSM::State currentState;

	OSL::MODEL::ButterworthLowpass speed_angle_filter_;
	OSL::MODEL::ButterworthLowpass cop_filter_;
	OSL::MODEL::ButterworthLowpass vcop_filter_;
	OSL::MODEL::ButterworthLowpass acop_filter_;
	OSL::MODEL::ButterworthLowpass jcop_filter_;

	// External sensor
	float imu_tibia_acc_[3];
	float imu_treadmill_acc_[3];
	nlohmann::json_abi_v3_11_3::json treadmill_data_;
	nlohmann::json_abi_v3_11_3::json optitrack_;



};


#endif //OSL_CONTROL_H
