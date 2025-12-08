//
// Created by apolline on 9/30/25.
//

#include "loadcell.h"

LOADCELL::LOADCELL(std::string filename) : ThreadedLoop(filename, 0.0125)// Loop period of 80Hz
{
	_sp = std::make_shared<SerialPort>("/dev/ttyUSB0", B230400);
    init();
    start();
}

LOADCELL::~LOADCELL()
{
    stop_and_join();
	try {
		_sp -> close();
	}
	catch (const std::exception& e) {
		std::cerr << "LOADCELL: Error closing serial port: " << e.what() << std::endl;
	}

}

void LOADCELL::init()
{
    try {
        _sp->open();
    }
    catch (const std::exception& e) {
        throw std::runtime_error("LOADCELL: Unable to open serial port: " + std::string(e.what()));
    }
    //std::cout << "Loadcell serial port opened" << std::endl;
}

void LOADCELL::cleanup()
{
    _sp->close();
}

std::vector<std::string> LOADCELL::split(const std::string& str, char delimiter) {
    std::vector<std::string> tokens;
    std::stringstream ss(str);
    std::string item;
    while (std::getline(ss, item, delimiter)) {
        tokens.push_back(item);
    }
    return tokens;
}

void LOADCELL::filter(double new_value, double &old_value, double alpha, int a) {
	old_value += alpha * (new_value - old_value);
}

void LOADCELL::loop(double dt, clock::time_point time){
    std::string s;
    std::vector<std::byte> buf = _sp->read_all();
    for (auto b : buf) {
		if (static_cast<char>(b) == 'e') {
			cnt = 0;
			//std::cout << "LOADCELL: Read data: " << s << " size : " << s.size() << std::endl;
			break;
		}
		if (cnt == 1) {
			s += static_cast<char>(b);
		}
		if (static_cast<char>(b) == 's') {
			cnt = 1;
		}

    }
    if (s.size() > 5) {
        std::vector<std::string> values = split(s, '/');
        if (values.size() == 2) {
            try {
				if (first_) {
					// wait for 1s
					std::this_thread::sleep_for(std::chrono::seconds(1));
                    val_f_tare = abs(std::stoi(values[1])); // convert to
					val_b_tare = abs(std::stoi(values[0])); // convert to
					val_f_ = (std::stoi(values[1]) - 0*val_f_tare); // convert to g
                	val_b_ = (std::stoi(values[0]) - 0*val_b_tare); // convert to g
					first_ = false;
                }
				val_f_tare = std::stoi(values[1]); // convert to
				val_b_tare = std::stoi(values[0]); // convert to
				filter((std::stoi(values[1]) - 0*val_f_tare), val_f_, alpha_, 1); //* a_f_; // convert to g
                filter((std::stoi(values[0]) - 0*val_b_tare), val_b_, alpha_, 0); //* a_b_; // convert to g
				m_f_ = val_f_ * a_f_; // convert to gramme
                m_b_ = val_b_ * a_b_; // convert to gramme
            }
            catch (const std::exception& e) {
				std::cout << "LOADCELL: Read data: " << s << "size : " << s.size() << std::endl;
				std::cout << std::endl;
				std::cout << "val front: " << values[1] << " val back: " << values[0] << std::endl;
                // std::cerr << "LOADCELL: Error parsing load cell values: " << e.what() << std::endl;
            }
        }
    }
}



