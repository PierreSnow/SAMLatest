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
    double k_ = 0.1; // Nm/degree (proportional gain form Culver 2018) 5 for impedance ankle 0.025
    double d_ = k_ * 10e-1; // Nm.s/degree (derivative gain from Culver 2018) 0.5 impedance ankle
    double km_ = 0.0; // Active mass compensation
    double ka_ = 0.0; // Active acceleration compensation
	int mode_control_ = 0; // 0 : for active ankle; 1: for passive ankle
	int mode_d_ = 0;
	double beta_ = 0.00001;
	double gamma_ = 0.0095;
	double a_ = 0.1;
	double mu_ = 0.01;
	double kf_ = 1.0;
	bool mode_ref_ = false;
	double delta_ = 0.01;
	double delta2_ = 0.01;

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;
    char getKeyPress();
    void control_impedance_mass();
    void control_impedance_variable();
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

	int loop_count_ = 0;
	float t_;

	// Control ankle angle parameters
    double angle_max_ = 30.0; // degree
    double angle_min_ = -30.0; // degree
	double objectif_angle_; // degree
	double ref_angle_ = 0.0; // degree
	double error_angle_; // degree
	double current_angle_; // degree
	double consigne_angle_= 0.0; // degree
	double old_angle_ = 0.0; // degree
	float speed_angle_=0.0; // degree/s
	float speed_real_=0.0; // degree/s
	double error_angle_int_ = 0.0;
	bool first_ = true; // for the first loop
	bool first_platform_ = true; // for the first loop platform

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
	double feedforward_torque_ = 0.0; // Nm
	double oldfeedforward_torque_ = 0.0; // Nm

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

    // Impedance variable
    double k_min_ = 0.1; // Nm/degree
    double k_max_ = 0.5; // Nm/degree
	double k_old_ = 0.1; // Nm/degree
	double d_min_ = 0.001 ; // Nm.s/degree
	double d_max_ = 0.02 ; // Nm.s/degree
    double mass_b_ = 0.0; // g
    double mass_f_ = 0.0; // g
	double mass_b_old_ = 0.0; // g
	double mass_f_old_ = 0.0; // g
	double mass_b_init_ = 0.0;
    double mass_f_init_ = -100.0;
	double mass_b_f_ = 0.0; // g
    double mass_f_f_ = 0.0; // g
    double d_b_ = 8.0; // cm
    double d_f_ = 7.0; // cm
    double cop_=0.0; // cm
    double vcop_=0.0; // cm/s
    double cop_old_=0.0; // cm
    double filtered_vcop_=0.0; // cm/s
    double old_filtered_vcop_=0.0; // cm/s
	double acop_=0.0; // cm/s^2
    double filtered_acop_=0.0; // cm/s^2
	double old_filtered_acop_=0.0; // cm/s^2
	double jerk_cop_=0.0; // cm/s^3
	double filtered_jerk_cop_=0.0; // cm/s^3
	double old_filtered_jerk_cop_=0.0; // cm/s^3

	// Low pass filter parameters alpha
    double alpha_cop_ = 0.0125 / (0.0125 + (1/(2*M_PI*5))); // cutoff frequency of 5Hz
	double alpha_vcop_ = 0.0125 / (0.0125 + (1/(2*M_PI*10))); // cutoff frequency of 10Hz
	double alpha_acop_ = 0.0125 / (0.0125 + (1/(2*M_PI*15))); // cutoff frequency of 15Hz
	double alpha_jerk_ = alpha_acop_; // cutoff frequency of 15Hz
	double alpha_k_ = 0.2;
	double alpha_ref_angle_ = 0.01;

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
	ButterworthLowpass vangle_filter_;
};


#endif //ANKLE_CONTROL_H
