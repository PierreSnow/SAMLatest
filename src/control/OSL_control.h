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
    int Mode_ = 4; // Select control mode
	float freq_;
	float cmd_angle_ = 0.0; // degree
	float cmd_current_ = 20.0; // mA
	int consigne_position_mode_ = 2;
	int consigne_current_mode_ = 1;
	float kp_position_ = 400.0;
	// Impedance
	float k_ = 0.05; // Nm/degree/kg
	float d_ = 0.003; // Nm.s/degree/kg
	float mass_ = 10.0; // kg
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

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;
    char getKeyPress();
    void calibration();
	bool check_limits() const;
    void control_current();
	void control_position();
	void control_impedance();
	void control_impedance_adaptive();
	float compute_cmd_current(float torque, double angle);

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

	// Reduction variables
	float a_th2 = 3.49652092; // rad
	float b_th2 = 1.5770328549554056; // rad
	float a_th3 = 0.87954299; // rad
	float b_th3 = -0.1256014; // rad
	float c_th3 = 0.5099047275144183; // rad
	float r2 = 14.0;  // crank mm
	float r4 = 49.0;  // rocker mm
	float reduc = (59.0*59.0)/(17.0*17.0);
	float a_cmd = 1122.00708536323; // cmd/Nm

	struct ButterworthLowpass {
		double b0{0.0}, b1{0.0}, b2{0.0};
		double a1{0.0}, a2{0.0};
		double x1{0.0}, x2{0.0};
		double y1{0.0}, y2{0.0};

		void init(double cutoff_freq, double sample_freq) {
			const double Q = 1.0 / std::sqrt(2.0); // Butterworth
			double omega = 2.0 * M_PI * cutoff_freq / sample_freq;
			double sinw = std::sin(omega);
			double cosw = std::cos(omega);
			double alpha = sinw / (2.0 * Q);

			double a0 = 1.0 + alpha;

			b0 = (1.0 - cosw) / 2.0 / a0;
			b1 = (1.0 - cosw) / a0;
			b2 = (1.0 - cosw) / 2.0 / a0;
			a1 = -2.0 * cosw / a0;
			a2 = (1.0 - alpha) / a0;

			reset();
		}

		inline double process(double x) {
			double y = b0 * x + b1 * x1 + b2 * x2
					   - a1 * y1 - a2 * y2;

			x2 = x1; x1 = x;
			y2 = y1; y1 = y;

			return y;
		}

		void reset() {
			x1 = x2 = y1 = y2 = 0.0;
		}
	};
	ButterworthLowpass speed_angle_filter_;
	ButterworthLowpass cop_filter_;
	ButterworthLowpass vcop_filter_;
	ButterworthLowpass acop_filter_;
	ButterworthLowpass jcop_filter_;



};


#endif //OSL_CONTROL_H
