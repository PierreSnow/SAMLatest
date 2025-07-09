//
// Created by apolline on 2/4/25.
//

#include "ankle_control.h"
#include "utils/check_ptr.h"

AnkleControl::AnkleControl(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Ankle control", 0.02)  // Loop period of 0.02s = 50Hz
    , robot_(robot)
{
    if (!check_ptr(robot_->sensors.adc3) ){
        throw std::runtime_error("FSR are missing components");
    }

    // Create the UDP socket server
    if((sockfd_data_ = socket(AF_INET, SOCK_DGRAM,0))<0){
      throw std::runtime_error("UDP server creation failed");
    }

    // Configure server address
    memset(&serverAddr_, 0, sizeof(serverAddr_));
    serverAddr_.sin_family = AF_INET;
    serverAddr_.sin_port = htons(8080);
    inet_pton(AF_INET, "10.0.0.21", &serverAddr_.sin_addr);

    // initialisation filtre
    float val[3];
    robot_->sensors.platform_ngimu->get_acc_filtred(val, fc_p_, dt_);

    _menu->set_code("AnkleControl");
    _menu->set_description("Control for the ankle");
    _menu->add_item("s", "Stop motor", [this](std::string) { robot_->joints.motor_platform_maxon->forward(0); robot_->joints.elbow_flexion_KtechMG4010i36->stop_motor(); });
    _menu->add_item("calib_motor", "Calibrate the motor", [this](std::string) {
        this->motor_calibration();
      });
    _menu->add_item("calib_foot", "Calibrate the angle foot", [this](std::string) {
            this->angle_foot_calibration();
      });
    _menu->add_item("k", "Set the proportional gain", [this](std::string arg) {
        k_ = std::stod(arg);
        std::cout << "Proportional gain k_ set to : " << k_ << std::endl;
      });
    _menu->add_item("b", "Set the derivative gain", [this](std::string arg) {
        b_ = std::stod(arg);
        std::cout << "Derivative gain b_ set to : " << b_ << std::endl;
      });
    _menu->add_item("km", "Set the weigth of gravity compensation", [this](std::string arg) {
      km_ = std::stod(arg);
      std::cout << "Gain km_ set to : " << km_ << std::endl;
    });
    _menu->add_item("ka", "Set the weigth of acceleration compensation", [this](std::string arg) {
        ka_ = std::stod(arg);
        std::cout << "Gain ka_ set to : " << ka_ << std::endl;
      });
    _menu->add_item("mode", "Select the control mode : 1 = speed and FSR, 2 = impedance and mass, 3 = impedance and mass with pente integration, 4 = impedance, mass and acceleration with pente integration, 5 = set acceleration platform", [this](std::string arg) {
      Mode_ = std::stoi(arg);
      std::cout << "Mode selected : " << Mode_ << std::endl;
    });
    _menu->add_item("consigne", "Set the consigne angle", [this](std::string arg) {
      consigne_angle_ = std::stod(arg);
      std::cout << "Consigne angle set to : " << consigne_angle_ << std::endl;
    });
	_menu->add_item(robot_->joints.motor_platform_maxon->menu());
    _menu->add_item("kp_p", "Set the proportional gain", [this](std::string arg) {
        kp_p_ = std::stod(arg);
        std::cout << "Gain kp_p set to : " << kp_p_ << std::endl;
      });
    _menu->add_item("ki_p", "Set the integral gain", [this](std::string arg) {
        ki_p_ = std::stod(arg);
        std::cout << "Gain ki_p set to : " << ki_p_ << std::endl;
      });
    _menu->add_item("kd_p", "Set the derivative gain", [this](std::string arg) {
            kd_p_ = std::stod(arg);
            std::cout << "Gain kd_p set to : " << kd_p_ << std::endl;
          });
    _menu->add_item("acc_c", "Set acceleration goal", [this](std::string arg) {
        this->set_acceleration_consigne(std::stod(arg));});
    _menu->add_item("e", "Read encoder", [this](std::string) { std::cout << "Position: " << robot_->joints.motor_platform_maxon->read_encoder_position() << " steps" << std::endl; enc_value_old_ = robot_->joints.motor_platform_maxon->get_enc_value();});
    _menu->add_item("z", "Set encoder zero", [this](std::string) { robot_->joints.motor_platform_maxon->set_encoder_position(0); enc_value_old_ = robot_->joints.motor_platform_maxon->get_enc_value();});
    _menu->add_item("send", "Send acceleration goal from pc", [this](std::string) { send_acc_c_ = true; });
	_menu->add_item("vc", "Set velocity consigne", [this](std::string arg) {
        this->set_v_c(std::stod(arg));});
	_menu->add_item("mv", "Set mode for velocity consigne : 1 = Constant velocity, 2 = Sinusoidal velocity, 3 = Ramp velocity, 4 = Sinusoidal velocity with dirac ", [this](std::string arg) {
        mode_v_ = std::stod(arg); std::cout << "Mode velocity set to : " << mode_v_ << std::endl;});
_menu->add_item("fc", "Cut frequancy of filter", [this](std::string arg) {
            fc_p_ = std::stod(arg);
            std::cout << "fc set to : " << fc_p_ << std::endl;
          });
_menu->add_item("lm", "Loopmax set", [this](std::string arg) {
            loop_max_ = std::stod(arg);
            std::cout << "loop_max_ set to : " << loop_max_ << std::endl;
          });
_menu->add_item("d", "Set dirac amplitude", [this](std::string arg) {
            dirac_amplitude_ = std::stod(arg);
            std::cout << "dirac_amplitude_ set to : " << dirac_amplitude_ << std::endl;
          });
}

AnkleControl::~AnkleControl()
{
    robot_->joints.elbow_flexion_KtechMG4010i36->stop_motor();
    close(sockfd_data_);
    stop_and_join();
}

char AnkleControl::getKeyPress() {
  struct termios oldt, newt;
  char ch;
  tcgetattr(STDIN_FILENO, &oldt); // Get current terminal attributes
  newt = oldt;
  newt.c_lflag &= ~(ICANON | ECHO); // Disable line buffering and echo
  tcsetattr(STDIN_FILENO, TCSANOW, &newt);
  ch = getchar(); // Get key press
  tcsetattr(STDIN_FILENO, TCSANOW, &oldt); // Restore terminal settings
  return ch;
}

void AnkleControl::angle_foot_calibration(){
std::cout << "Calibration angle foot: press s to set initial angle." << std::endl;
while (true){
    char ch = getKeyPress();
    if (ch == 's'){
      float eulerFoot[3];
  if (robot_->sensors.foot_ngimu) {
    robot_->sensors.foot_ngimu->get_euler(eulerFoot);
    theta_foot_init_= eulerFoot[1];}
      std::cout << "Calibration angle foot done." << std::endl;
      break;
    }
  }
}

void AnkleControl::motor_calibration(){

  std::cout << "Calibration part: put max angle positive and press s" << std::endl;
  while (true){
    char ch = getKeyPress();
    if (ch == 's'){
      angle_max_ = robot_->joints.elbow_flexion_KtechMG4010i36->pos();
      std::cout << "max angle = " << angle_max_ << std::endl;
      break;
    }
  }
  std::cout << "Calibration part: put min angle negative and press s" << std::endl;
  while (true){
    char ch = getKeyPress();
    if (ch == 's'){
      angle_min_ = robot_->joints.elbow_flexion_KtechMG4010i36->pos();
      std::cout << "min angle = " << angle_min_ << std::endl;
      break;
    }
  }
  std::cout << "Calibration part: put ankle in initial position and press s" << std::endl;
  while (true){
    char ch = getKeyPress();
    if (ch == 's'){
      current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(0.0);
      std::cout << "initial angle = " << current_angle_ << std::endl;
      break;
    }
  }
  std::cout << "Calibration finish" << std::endl;
}

void AnkleControl::set_consigne_angle(double consigne_angle){
  consigne_angle_ = consigne_angle;
  std::cout << "Consigne angle set to : " << consigne_angle_ << std::endl;
}

void AnkleControl::set_acceleration_consigne(float acc){
        acc_ampl_ = acc;
        std::cout << "Acceleration goal set to +/- : " << acc_ampl_ << " m/s^2" << std::endl;
        loop_count_ = 0;
        //loop_max_ = floor(sqrt(0.1/acc_c_)*(1/dt_));
        loop_max_ = 25;
        if (loop_max_ < 1) {
        std::cout << "Acceleration goal to high : " << loop_max_ << " loop max" << std::endl;
        std::cout << "Choose another one" << std::endl;}
}

void AnkleControl::set_v_c(float v){
    inc_v_ = v;
    std::cout << "Set velocity consigne to inc : " << inc_v_ << " m/s" << std::endl;
}

bool AnkleControl::setup()
{
    startTime_ = clock::now();
    initFSR_back_ = robot_->sensors.adc3->readADC_SingleEnded(0);
    initFSR_front_ = robot_->sensors.adc3->readADC_SingleEnded(2);
    robot_->sensors.platform_ngimu->get_acc_filtred(acc_imu_, fc_p_, dt_);
	//robot_->sensors.platform_ngimu->get_acc_l(acc_imu_);
	acc_imu_platform_ = acc_imu_[0] * 9.81;
	enc_value_old_ = robot_->joints.motor_platform_maxon->get_enc_value();

return true;
}

void AnkleControl::cleanup()
{
  std::cout << "Clean" << std::endl;
  v_c_ = 0.0;
  v_c_motor_ = 0.0;
  err_v_old_ = 0.0;
  d_err_v_ = 0.0;
  err_v_ = 0.0;
  i_err_v_ = 0.0;
  loop_count_ = 0;
  first_time = true;
  sign = 1;
  robot_->joints.motor_platform_maxon->set_velocity(0.0);
  robot_->joints.motor_platform_maxon->forward(0);
  robot_->joints.elbow_flexion_KtechMG4010i36->stop_motor();
  current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->pos(); // read the current angle
  // stop_and_join();
}

void AnkleControl::loop(double dt, clock::time_point time) {
    switch (Mode_) {
      case 1:
        control_speed_and_fsr();
        break;
      case 2:
        ka_ = 0.0;
        control_impedance_mass();
        break;
      case 3:
        pente_control_mode_ = 1;
        ka_ = 0.0;
        control_impedance_mass();
		break;
      case 4:
        pente_control_mode_ = 1;
        control_impedance_mass();
        break;
      case 5:
        set_v_platform();
        break;
	  case 6:
		pente_control_mode_ = 1;
        control_impedance_mass();
        break;
      default:
        set_v_platform();
        break;
    }
}

void AnkleControl::control_speed_and_fsr() {
    // Read FSR values
  force_back_ = robot_->sensors.adc3->readADC_SingleEnded(0) - initFSR_back_;
  force_front_ = robot_->sensors.adc3->readADC_SingleEnded(2) - initFSR_front_;
  if (force_back_<0){force_back_=0;}
  if (force_front_<0){force_front_=0;}
  //current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->pos();
  // std::cout << "Force back: " << force_back_ << " Force front: " << force_front_ << std::endl;
  // std::cout << "Current angle: " << current_angle_ << std::endl;

  // Compute the angle objectif
  // If we are on the heel
  if (abs(force_back_) > abs(force_front_) + epsilon_){
    objectif_angle_ = objectif_angle_ + 1.0;
    if(objectif_angle_ > angle_max_){
      objectif_angle_ = angle_max_;}
  }
  else if (abs(force_front_) > abs(force_back_) + epsilon_){
    objectif_angle_ = objectif_angle_ - 1.0;
    if(objectif_angle_ < angle_min_){
      objectif_angle_ = angle_min_;}
  }
  else{
    objectif_angle_ = 0.0;
  }
  // std::cout << "Objectif angle = " << objectif_angle_ << std::endl;

  // Set the velocity to reach the objectif angle
  error_angle_ = objectif_angle_ - current_angle_;
  // std::cout << "Error angle: " << error_angle_ << std::endl;
  if (error_angle_ > 1){
    current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(10.0);
  }
  else if (error_angle_ < -1){
    current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(-10.0);
  }
  else{
    current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(0.0);
  }

  // Read NGIMU
  // Tibias
  // std::cout << "read NGIMU : " << std::endl;
  float acc_tibias[3];
  float qTibias[4];
  if (robot_->sensors.tibias_ngimu) {
    robot_->sensors.tibias_ngimu->get_acc_l(acc_tibias);
    acc_tibias_[0] = acc_tibias[0];
    acc_tibias_[1] = acc_tibias[1];
    acc_tibias_[2] = acc_tibias[2];
    robot_->sensors.tibias_ngimu->get_quat(qTibias);
    qTibias_.w() = qTibias[0];
    qTibias_.x() = qTibias[1];
    qTibias_.y() = qTibias[2];
    qTibias_.z() = qTibias[3];
    //std::cout << "Tibias acceleration :  x :" << acc_tibias[0] << " y :" << acc_tibias[1] << " z :" << acc_tibias[2] << std::endl;
    //std::cout << "Tibias quaternion : w :" << qTibias[0] << " x :" << qTibias[1] << " y :" << qTibias[2] << " z :" << qTibias[3] << std::endl;
  }
  // Foot
  float acc_foot[3];
  float qFoot[4];
  if (robot_->sensors.foot_ngimu) {
    robot_->sensors.foot_ngimu->get_acc_l(acc_foot);
    acc_foot_[0] = acc_foot[0];
    acc_foot_[1] = acc_foot[1];
    acc_foot_[2] = acc_foot[2];
    robot_->sensors.foot_ngimu->get_quat(qFoot);
    qFoot_.w() = qFoot[0];
    qFoot_.x() = qFoot[1];
    qFoot_.y() = qFoot[2];
    qFoot_.z() = qFoot[3];
    //std::cout << "Foot acceleration :  x :" << acc_foot[0] << " y :" << acc_foot[1] << " z :" << acc_foot[2] << std::endl;
    //std::cout << "Foot quaternion : w :" << qFoot[0] << " x :" << qFoot[1] << " y :" << qFoot[2] << " z :" << qFoot[3] << std::endl;
  }
  if (send_mode_) {
    // std::cout << "Send data to " << (struct sockaddr*)&serverAddr_ << std::endl;
    nlohmann::json_abi_v3_11_3::json data;
    data["fsr_back"] = force_back_;
    data["fsr_front"] = force_front_;
    data["obj_angle"] = objectif_angle_;
    data["curr_angle"] = current_angle_;
    data["err_angle"] = error_angle_;

    // quaternion tibias
    data["acc_tibias_x"] = acc_tibias_[0];
    data["acc_tibias_y"] = acc_tibias_[1];
    data["acc_tibias_z"] = acc_tibias_[2];
    data["q_tibias_w"] = qTibias_.w();
    data["q_tibias_x"] = qTibias_.x();
    data["q_tibias_y"] = qTibias_.y();
    data["q_tibias_z"] = qTibias_.z();

    // quaternion foot
    data["acc_foot_x"] = acc_foot_[0];
    data["acc_foot_y"] = acc_foot_[1];
    data["acc_foot_z"] = acc_foot_[2];
    data["q_foot_w"] = qFoot_.w();
    data["q_foot_x"] = qFoot_.x();
    data["q_foot_y"] = qFoot_.y();
    data["q_foot_z"] = qFoot_.z();

    // std::cout << "Data to send : " << data.dump().c_str() << std::endl;
    // std::cout << "len data : " << json_data_.size() << std::endl;

    // Convert JSON to string
    json_data_ = data.dump();

    // Send JSON data
    sendto(sockfd_data_, json_data_.c_str(), json_data_.size(), 0, (const struct sockaddr *)&serverAddr_, sizeof(serverAddr_));
    // std::cout << "Data sent : " << err << std::endl;
  }
}

void AnkleControl::control_impedance_mass() {

   // Control velocity of platform
    if (Mode_ == 6) {
        set_v_platform();}

  // Observations and error
  old_angle_ = current_angle_;
  robot_->joints.elbow_flexion_KtechMG4010i36->pos();
  current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->pos(); // read the current angle
  force_back_ = robot_->sensors.adc3->readADC_SingleEnded(0) - initFSR_back_;
  force_front_ = robot_->sensors.adc3->readADC_SingleEnded(2) - initFSR_front_;

  // Find slope of the ground
  float eulerFoot[3];
  if (robot_->sensors.foot_ngimu) {
    robot_->sensors.foot_ngimu->get_euler(eulerFoot);
    theta_slope_ = eulerFoot[1] - theta_foot_init_; // angle of the slope in degree
	}

  // Get acceleration of the tibias
  float acc_tibias[3];
  if (robot_->sensors.tibias_ngimu) {
    robot_->sensors.tibias_ngimu->get_acc_filtred(acc_tibias, fc_p_, dt_);
    acc_tibias_[0] = acc_tibias[0] * 9.81 ; // x axis (m/s^2)
    acc_tibias_[1] = acc_tibias[1] * 9.81 ; // y axis (m/s^2)
    acc_tibias_[2] = acc_tibias[2] * 9.81 ; // z axis (m/s^2)
	acceleration_avant_ = acc_tibias_[0] * sin((current_angle_ + pente_control_mode_ * theta_slope_) * M_PI/180) + acc_tibias_[2] * cos((current_angle_ + pente_control_mode_ * theta_slope_) * M_PI/180); // acceleration in the direction of the tibias (m/s^2)
  }

  // Compute speed
  speed_angle_ = (current_angle_ - old_angle_)/ dt_;

  // Compute objectif angle with slope
  objectif_angle_ = consigne_angle_ - pente_control_mode_ * theta_slope_;
  error_angle_ = objectif_angle_ - current_angle_;

  // Compute torque
  mass_torque_ = -l_ * m_ * g_ * sin((current_angle_ + pente_control_mode_ * theta_slope_) * M_PI/180); // for babyfoot prototype only
  impedance_torque_ = k_ * error_angle_ + b_ * speed_angle_; // impedance control
  acceleration_torque_ = m_ * acceleration_avant_ * l_ * cos((current_angle_ + pente_control_mode_ * theta_slope_) * M_PI/180); // torque due to acceleration
  objectif_torque_ = km_ * mass_torque_ + impedance_torque_ + ka_ * acceleration_torque_; // torque in Nm

  // Compute current
  objectif_current_ =  1000 * objectif_torque_ / kc_; // current in mA, cst from datasheet of Ktech MG4010i36
  // Max torque is 18N.m so max current is 18N.m * 1000 / 9 = 2000mA
  if (objectif_current_ > 2000){
    objectif_current_ = 2000;
  }
    if (objectif_current_ < -2000){
        objectif_current_ = -2000;
    }
  robot_->joints.elbow_flexion_KtechMG4010i36->set_current(static_cast<int>(objectif_current_)); // set current in mA

  if (send_mode_) {
     // std::cout << "Send data to " << (struct sockaddr*)&serverAddr_ << std::endl;
     nlohmann::json_abi_v3_11_3::json data;
     data["fsr_back"] = force_back_;
     data["fsr_front"] = force_front_;
     data["mass_torque"] = mass_torque_;
     data["impedance_torque"] = impedance_torque_;
     data["obj_torque"] = objectif_torque_;
     data["obj_current"] = objectif_current_;
     data["obj_angle"] = objectif_angle_;
     data["curr_angle"] = current_angle_;
     data["err_angle"] = error_angle_;
     data["speed_angle"] = speed_angle_;
     data["k_"] = k_;
     data["b_"] = b_;
     data["slope"] = theta_slope_;
     data["acc_tibias_z"] = acc_tibias_[2];
     data["acceleration_torque"] = acceleration_torque_;
	 data["acc_imu_platform"] = acc_imu_platform_;
     data["v_consigne"] = v_c_;
	 data["v_platform"] = v_platform_;

    // std::cout << "Data to send : " << data.dump().c_str() << std::endl;
    // std::cout << "len data : " << json_data_.size() << std::endl;

     // Convert JSON to string
     json_data_ = data.dump();

     // Send JSON data
     sendto(sockfd_data_, json_data_.c_str(), json_data_.size(), 0, (const struct sockaddr *)&serverAddr_, sizeof(serverAddr_));
     // std::cout << "Data sent : " << err << std::endl;
  }
}

void AnkleControl::kalman_init(Eigen::Vector3f &x, Eigen::Matrix3f &P, Eigen::Matrix3f &Q, Eigen::Matrix2f &R) {
        x.setZero();
        P = Eigen::Matrix3f::Identity() * 1e-3;

        Q = Eigen::Matrix3f::Zero();
        Q(0,0) = 1e-5;
        Q(1,1) = 1e-3;
        Q(2,2) = 5e-2;

        R = Eigen::Matrix2f::Identity();
        R(0,0) = 1e-3; // position noise
        R(1,1) = 4e-1; // IMU acceleration noise
    }

void AnkleControl::kalman_predict(float u, double dt, float mass, float b, Eigen::Vector3f &x, Eigen::Matrix3f &P, Eigen::Matrix3f &Q) {
        // State transition
        Eigen::Matrix3f A;
        A << 1, dt, 0.5f*dt*dt,
             0, 1, dt,
             0, -b/mass, 1;

        Eigen::Vector3f Bu(0, 0, u);

        x = A * x + Bu;

        P = A * P * A.transpose() + Q;
    }

void AnkleControl::kalman_update(float pos_meas, float acc_meas, Eigen::Vector3f &x, Eigen::Matrix3f &P, const Eigen::Matrix2f &R) {
        Eigen::Vector2f y;
        y << pos_meas, acc_meas;

        Eigen::Matrix<float, 2, 3> C;
        C << 1, 0, 0,
             0, 0, 1;

        Eigen::Vector2f y_hat = C * x;
        Eigen::Vector2f y_err = y - y_hat;

        Eigen::Matrix2f S = C * P * C.transpose() + R;
        Eigen::Matrix<float, 3, 2> K = P * C.transpose() * S.inverse();

        x = x + K * y_err;
        P = (Eigen::Matrix3f::Identity() - K * C) * P;
    }


void AnkleControl::set_v_platform() {
	// if (first_time){
	// 	char message = 'Go';
    //     robot_->sensors.acc_pc->send(&message);
    //     first_time = false;}

	// Get sensors value position and acceleration of the platform
	// Acceleration:
	robot_->sensors.platform_ngimu->get_acc_filtred(acc_imu_, fc_p_, dt_);
	acc_imu_platform_ = acc_imu_[0] * 9.81; // m/s^2

	// Position:
	enc_value_ = robot_->joints.motor_platform_maxon->get_enc_value();
	pos_x = enc_value_ * coeff_mm_inc * 0.001; // position in m

	// Velocity:
	v_motor_ = (enc_value_ - enc_value_old_) / dt_; // velocity in inc/s
	v_platform_ = v_motor_ * coeff_mm_inc * 0.001; // velocity in m/s
	enc_value_old_ = enc_value_; // save the old encoder value

    // Control PID
	// Consigne :
    //if (loop_count_ >= loop_max_) {
	//	v_c_ = 0;
	//	sign = sign * -1;
	//	loop_count_ = 0;}
	//v_c_ += inc_v_ * sign; // velocity consigne in m/s
	//v_c_ = inc_v_ * sin(2 * M_PI * 0.6 * loop_count_ * dt_); // velocity consigne in m/s
	compute_v_c(mode_v_);
    // Error :
    err_v_ = v_c_ - v_platform_; // feedback from encoder in m/s
    d_err_v_ = (err_v_ - err_v_old_) / float(dt_);
    i_err_v_ += err_v_ * float(dt_); // not use for the moment
    delta_v_ = kp_p_ * err_v_ + ki_p_ * i_err_v_+ kd_p_ * d_err_v_;
    err_v_old_ = err_v_;
    v_c_motor_ = (v_c_ + delta_v_) / (coeff_mm_inc * 0.001 * coeff_inc_degre); // velocity consigne in deg/s

	// CMD motor
    if (!robot_->joints.motor_platform_maxon->check_limits()){stop();};
    robot_->joints.motor_platform_maxon->set_velocity(v_c_motor_);
    if (!robot_->joints.motor_platform_maxon->check_limits()){stop();};

    loop_count_++;

	//v_c_ += sign*inc_v_;
    //robot_->joints.motor_platform_maxon->set_velocity(v_c_);

    if (send_mode_ && Mode_ == 5) {
     // std::cout << "Send data to " << (struct sockaddr*)&serverAddr_ << std::endl;
     nlohmann::json_abi_v3_11_3::json data;
     data["acc_imu_platform"] = acc_imu_platform_;
     data["v_consigne"] = v_c_;
	 data["v_motor"] = v_motor_;
	 data["v_platform"] = v_platform_;
     data["v_erreur"] = err_v_;
     data["v_delta"] = delta_v_;
     data["kp_p"] = kp_p_;
     data["ki_p"] = ki_p_;
     data["kd_p"] = kd_p_;
     data["v_c_motor"] = v_c_motor_;
     data["encodeur_value"] = enc_value_;
     data["loop_max"] = loop_max_;
     data["loop_count"] = loop_count_;
	 data["deriv_err_acc"] = d_err_v_;
	 data["integr_err_acc"] = i_err_v_;
	 data["pos_platform"] = pos_x;


    // std::cout << "Data to send : " << data.dump().c_str() << std::endl;
    // std::cout << "len data : " << json_data_.size() << std::endl;

     // Convert JSON to string
     json_data_ = data.dump();

     // Send JSON data
     sendto(sockfd_data_, json_data_.c_str(), json_data_.size(), 0, (const struct sockaddr *)&serverAddr_, sizeof(serverAddr_));
     // std::cout << "Data sent : " << err << std::endl;
  }
}

void AnkleControl::compute_v_c(int mode_v){
switch (mode_v) {
      case 1: {
		// Constant velocity
        v_c_ = inc_v_;
		break; }
      case 2: {
		// Sinusoidal velocity
        v_c_ =  inc_v_ * sin(2 * M_PI * freq_sinus_ * loop_count_ * dt_);
		break; }
      case 3: {
		// Ramp velocity
        if (loop_count_ >= loop_max_) {
	        v_c_ = 0;
	        sign = sign * -1;
	        loop_count_ = 0;}
	    v_c_ += inc_v_ * sign;
	  	break; }
	  case 4: {
		// Sinusoidal velocity with dirac
        v_c_ = inc_v_ * sin(2.0 * M_PI * freq_sinus_ * loop_count_ * dt_);
        float T = 1.0 / 0.6;
        float half_T = T / 2.0;
        float t_mod = std::fmod(loop_count_ * dt_, T);
	    double x = std::fmod(0.1, T);
        if (std::fabs(t_mod - x) < eps_dirac_) {
            v_c_ += dirac_amplitude_;
        } else if (std::fabs(t_mod - x - half_T) < eps_dirac_) {
            v_c_ -= dirac_amplitude_;
        }
	    break; }
      default: {
        // Sinusoidal velocity with dirac
        v_c_ = inc_v_ * sin(2.0 * M_PI * freq_sinus_ * loop_count_ * dt_);
        float T = 1.0 / 0.6;
        float half_T = T / 2.0;
        float x = std::fmod(0.1, T);
        float t_mod = std::fmod(loop_count_ * dt_, T);
        if (std::fabs(t_mod - x) < eps_dirac_) {
            v_c_ += dirac_amplitude_;
        } if (std::fabs(t_mod - x - half_T) < eps_dirac_) {
            v_c_ -= dirac_amplitude_;
        }
	    break; }
    }
}

void AnkleControl::set_acc_platform2() {
	// Get sensors value position and acceleration of the platform
	// Acceleration:
	robot_->sensors.platform_ngimu->get_acc_filtred(acc_imu_, fc_p_, dt_);
	// robot_->sensors.platform_ngimu->get_acc_l(acc_imu_);
	acc_imu_platform_ = acc_imu_[0] * 9.81; // m/s^2

	// Position:
	enc_value_ = robot_->joints.motor_platform_maxon->get_enc_value();
	pos_x = enc_value_ * coeff_mm_inc * 0.001; // position in m

    // Estimation
	kalman_predict(delta_acc_, dt_, mass_p, b_p_, x_, P_, Q_);
	kalman_update(pos_x, acc_imu_platform_, x_, P_, R_);

    // Control
	// Consigne :
	acc_c_ = acc_ampl_ * cos(2 * M_PI * 1.5 * loop_count_ * dt_); // acceleration consigne in m/s^2
    if (send_acc_c_) {robot_->sensors.acc_pc->get_acc(acc_c_);}
	// Erreur :
    err_acc_ = acc_c_ - x_(2);
    d_err_acc_ = (err_acc_ - err_acc_old_) / float(dt_);
    i_err_acc_ += err_acc_ * float(dt_);
	// Compute PID
    delta_acc_ = kp_p_ * err_acc_ + ki_p_ * i_err_acc_ + kd_p_ * d_err_acc_;
    err_acc_old_ = err_acc_;
	v_c_ += delta_acc_ * dt_ / (coeff_mm_inc * 0.001 * coeff_inc_degre); // m/s platform to deg/s motor

	// CMD motor
    if (!robot_->joints.motor_platform_maxon->check_limits()){stop();};
    robot_->joints.motor_platform_maxon->set_velocity(v_c_);
    if (!robot_->joints.motor_platform_maxon->check_limits()){stop();};

    loop_count_++;

    if (send_mode_) {
     // std::cout << "Send data to " << (struct sockaddr*)&serverAddr_ << std::endl;
     nlohmann::json_abi_v3_11_3::json data;
     data["acc_imu_platform"] = acc_imu_platform_;
     data["acc_consigne"] = acc_c_;
     data["acc_erreur"] = err_acc_;
     data["acc_delta"] = delta_acc_;
     data["kp_p"] = kp_p_;
     data["ki_p"] = ki_p_;
     data["kd_p"] = kd_p_;
     data["v_consigne"] = v_c_;
     data["encodeur_value"] = enc_value_;
     data["loop_count"] = loop_count_;
	 data["deriv_err_acc"] = d_err_acc_;
	 data["integr_err_acc"] = i_err_acc_;
	 data["kalman_x_1"] = x_(0);
	 data["kalman_x_2"] = x_(1);
	 data["kalman_x_3"] = x_(2);
	 data["position_platform"] = pos_x;

    // std::cout << "Data to send : " << data.dump().c_str() << std::endl;
    // std::cout << "len data : " << json_data_.size() << std::endl;

     // Convert JSON to string
     json_data_ = data.dump();

     // Send JSON data
     sendto(sockfd_data_, json_data_.c_str(), json_data_.size(), 0, (const struct sockaddr *)&serverAddr_, sizeof(serverAddr_));
     // std::cout << "Data sent : " << err << std::endl;
  }
}
