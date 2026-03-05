//
// Created by apolline on 2/4/25.
//

#ifndef MOTEUR_TESTS_H
#define MOTEUR_TESTS_H

#include "sam/sam.h"
#include "utils/threaded_loop.h"
#include "components/internal/actuators/KtechMG4010i36.h"
#include "components/internal/actuators/KtechMG8016Ei6.h"
#include <iostream>
#include <unistd.h>
#include <string>
#include <vector>

class MoteurTests : public ThreadedLoop {
public:
    explicit MoteurTests(std::shared_ptr<SAM::Components> robot);
    ~MoteurTests() override;
    int Mode_ = 1; // Select control mode

private:
    bool setup() override;
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;
    void compute_bode();

	// Robot parameters
    std::shared_ptr<SAM::Components> robot_;
    clock::time_point startTime_;
	clock::time_point initTime_;

	// loop
	int loop_count_ = 0;
	int loop_max_ = 2 * 80; // 2s for 80Hz
	double dt_ = 0.0125; // s (loop period)
	bool go_= false;

	// General parameters
	std::vector<double> freqs_ = {1, 2, 5, 7, 10, 15, 20, 25, 30, 35, 40, 45,  50, 55, 60,65, 70,75, 80}; // Hz
	double f_=0.0;
	double amp_ = 10.0;
	int i_ = 0;
	std::vector<double> u_;
	std::vector<double> y_;
	std::vector<double> v_;
	std::vector<double> a_;
 	std::vector<double> t_;
	struct BodePoint {
		double frequency;
		double gain_dB;
		double phase_deg;
	};
	BodePoint bode_point_;
	std::vector<BodePoint> bode_data_;

	// Control for loop frequency f
	double v_c_= 0.0; // degree/s
	int red_ = 0;
	int enc_value_ = 0;
};


#endif //MOTEUR_TESTS_H
