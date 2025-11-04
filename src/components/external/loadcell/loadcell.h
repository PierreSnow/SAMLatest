//
// Created by apolline on 9/30/25.
//

#ifndef LOADCELL_H

#include "utils/threaded_loop.h"
#include <string.h>
#include <iostream>
#include "utils/serial_port.h"
#include <vector>
#include <sstream>
#include <math.h>

class LOADCELL : public ThreadedLoop {
public:
    LOADCELL(std::string filename);
    ~LOADCELL() override;
    double get_front() { return m_f_; }
    double get_back() { return m_b_; }
	int get_front_tare() { return val_f_tare; }
    int get_back_tare() { return val_b_tare; }

private:
    void init();
    void loop(double dt, clock::time_point time) override;
    void cleanup() override;
	void filter(double new_value, double &old_value, double alpha, int a);

    std::shared_ptr<SerialPort> _sp;

    double m_f_ = 0.0; // front in g
    double m_b_ = 0.0; // back in g

	int val_f_tare = 0; // front tare in g
    int val_b_tare = 0; // back tare in g

	double val_f_ = 0.0; // front raw value
	double val_b_ = 0.0; // back raw value

    double a_f_ = 26.5; // front int to g
    double a_b_ = 22.8; // back int to g

    bool first_ = true;
	bool succ = true;

	int cnt = 0;

	double fc_ = 2.0; // Hz
	double dt_ = 0.0125; // s
    double alpha_ = 1 - exp(-2.0 * M_PI * fc_ * dt_); // low pass filter coefficient

    std::vector<std::string> split(const std::string& str, char delimiter);

};


#endif //LOADCELL_H