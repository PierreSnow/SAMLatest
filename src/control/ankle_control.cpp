//
// Created by apolline on 2/4/25.
//

#include "ankle_control.h"
#include "utils/check_ptr.h"

AnkleControl::AnkleControl(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Ankle control", 0.0125)  // Loop period of 0.0125s = 80Hz
    , robot_(robot)
{
    // Check FSR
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

    // Menu
    _menu->set_code("AnkleControl");
    _menu->set_description("Control for the ankle");
    //_menu->add_item("s", "Stop motor", [this](std::string) { robot_->joints.platform_acc->motor_platform.forward(0); robot_->joints.elbow_flexion_KtechMG4010i36->stop_motor(); });
_menu->add_item("calib_foot", "Calibrate the angle foot", [this](std::string) {
            this->angle_foot_calibration();
      });
    _menu->add_item("k", "Set the proportional gain", [this](std::string arg) {
        k_ = std::stod(arg);
        b_ = k_ * 0.1;
        std::cout << "Proportional gain k_ set to : " << k_ << std::endl;
      });
_menu->add_item("l", "Set loop", [this](std::string arg) {
        //robot_->joints.platform_acc->loop_max_ = std::stoi(arg);
        //std::cout << "loop set to : " << robot_->joints.platform_acc->loop_max_  << std::endl;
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
    _menu->add_item("kpos", "Set kpos", [this](std::string arg) {
      k_pos_ = std::stod(arg);
      std::cout << "Gain kpos_ set to : " << k_pos_ << std::endl;
    });
    _menu->add_item("bpos", "Set bpos", [this](std::string arg) {
      b_pos_ = std::stod(arg);
      std::cout << "Gain bpos_ set to : " << b_pos_ << std::endl;
    });
    _menu->add_item("ipos", "Set ipos", [this](std::string arg) {
      i_pos_ = std::stod(arg);
      std::cout << "Gain ipos_ set to : " << i_pos_ << std::endl;
    });
    _menu->add_item("mode", "Select the control mode : 1 = speed and FSR, 2 = impedance and mass, 3 = impedance and mass with pente integration, 4 = impedance, mass and acceleration with pente integration, 5 = set acceleration platform", [this](std::string arg) {
      Mode_ = std::stoi(arg);
      std::cout << "Mode selected : " << Mode_ << std::endl;
    });
_menu->add_item("t", "tare loadcell", [this](std::string) {
      mass_b_init_ = robot_->sensors.loadcell->get_back();
      mass_f_init_ = robot_->sensors.loadcell->get_front();
      std::cout << "mass loadcell tare : " << mass_b_init_ << " " << mass_f_init_ << std::endl;
    });
    _menu->add_item("type", "Select the type of the ankle : 0 = active, 1 = passive", [this](std::string arg) {
      mode_control_ = std::stoi(arg);
      std::cout << "Mode p/a selected : " << mode_control_ << std::endl;
    });
    _menu->add_item("consigne", "Set the consigne angle", [this](std::string arg) {
      consigne_angle_ = std::stod(arg);
      std::cout << "Consigne angle set to : " << consigne_angle_ << std::endl;
    });
  //  _menu->add_item("e", "Read encoder", [this](std::string) { std::cout << "Position: " << robot_->joints.platform_acc->motor_platform.read_encoder_position() << " steps" << std::endl; robot_->joints.platform_acc->set_enc_value_platform_old(robot_->joints.platform_acc->motor_platform.get_enc_value());});
// _menu->add_item("z", "Set encoder zero", [this](std::string) { robot_->joints.platform_acc->motor_platform.set_encoder_position(0); robot_->joints.platform_acc->set_enc_value_platform_old(robot_->joints.platform_acc->motor_platform.get_enc_value());});
_menu->add_item("vc", "Set velocity consigne", [this](std::string arg) {
        this->set_v_c(std::stod(arg));});
//_menu->add_item("mv", "Set mode for velocity consigne : 1 = Constant velocity, 2 = Sinusoidal velocity, 3 = Ramp velocity, 4 = Sinusoidal velocity with dirac ", [this](std::string arg) {
       // robot_->joints.platform_acc->mode_v_ = std::stoi(arg); std::cout << "Mode velocity set to : " << robot_->joints.platform_acc->mode_v_ << std::endl;});
  _menu->add_item("setpv", "Set velocity param P ", [this](std::string arg) {
          p_v_ = std::stod(arg);
          std::cout << "Set velocity param P to : " << p_v_ << std::endl;
});
  _menu->add_item("setiv", "Set velocity param I ", [this](std::string arg) {
          i_v_ = std::stod(arg);
          std::cout << "Set velocity param I to : " << i_v_ << std::endl;
});
  _menu->add_item("setdv", "Set velocity param D ", [this](std::string arg) {
          d_v_ = std::stod(arg);
          std::cout << "Set velocity param D to : " << d_v_ << std::endl;
});
  _menu->add_item("setqv", "Set velocity param Q ", [this](std::string arg) {
          q_v_ = std::stod(arg);
          std::cout << "Set velocity param Q to : " << q_v_ << std::endl;
});
  _menu->add_item("setv", "Set velocity param", [this](std::string) {
    //robot_->joints.platform_acc->motor_platform.set_velocity_param(p_v_, i_v_, d_v_, q_v_);
          std::cout << "Set velocity param ok " << std::endl;
});
}

AnkleControl::~AnkleControl()
{
    //robot_->joints.elbow_flexion_KtechMG4010i36->stop_motor();
	shutdown(sockfd_data_, 0);
    stop_and_join();
	close(sockfd_data_);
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

void AnkleControl::set_consigne_angle(double consigne_angle){
  consigne_angle_ = consigne_angle;
  std::cout << "Consigne angle set to : " << consigne_angle_ << std::endl;
}

void AnkleControl::set_v_c(float v){
    //robot_->joints.platform_acc->inc_v_ = v;
    //std::cout << "Set velocity consigne to inc : " << robot_->joints.platform_acc->inc_v_ << " m/s" << std::endl;
}

bool AnkleControl::setup()
{
    startTime_ = clock::now();
    // FSR
    // initFSR_back_ = robot_->sensors.adc3->readADC_SingleEnded(0);
    // initFSR_front_ = robot_->sensors.adc3->readADC_SingleEnded(2);
    // Ankle angle
	  robot_->sensors.foot_ngimu->get_euler(eulerFoot);
	  theta_foot_init_ = eulerFoot[1];
    // Ankle Acceleration
    robot_->sensors.tibias_ngimu->get_acc_filtred(acc_tibias, fc_p_, dt_);
    initAcc_tibias_[0] = acc_tibias[0] * 9.81; // Convert to m/s^2
    initAcc_tibias_[1] = acc_tibias[1] * 9.81; // Convert to m/s^2
    initAcc_tibias_[2] = acc_tibias[2] * 9.81; // Convert to m/s^2
    // Platform acceleration
    robot_->sensors.platform_ngimu->get_acc_filtred(acc_platform, fc_p_, dt_);
    initAcc_imu_platform_ = acc_platform[0] * 9.81 ;
    mass_b_ = robot_->sensors.loadcell->get_back();
    mass_f_ = robot_->sensors.loadcell->get_front();
	mass_b_f_ = mass_b_;
	mass_f_f_ = mass_f_;
    cop_old_ = (d_f_ * mass_f_f_ - d_b_ * mass_b_f_) / (mass_f_f_ + mass_b_f_);
	//current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->pos();

return true;
}

void AnkleControl::cleanup()
{
  std::cout << "Clean" << std::endl;
 // robot_->joints.platform_acc->start_ = 0;
  loop_count_ = 0;
  //robot_->joints.elbow_flexion_KtechMG4010i36->stop_motor();
  //current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->pos(); // read the current angle
  first_ = true; // reset the first loop flag
  // stop_and_join();
}

void AnkleControl::loop(double dt, clock::time_point time) {
    switch (Mode_) {
      case 1:
        // old control with FSR
        control_speed_and_fsr();
        break;
      case 2:
        // control impedance without acceleration and slope integration
        ka_ = 0.0;
        control_impedance_mass();
        break;
      case 3:
        // control impedance without acceleration
        pente_control_mode_ = 1;
        ka_ = 0.0;
        control_impedance_mass();
		break;
      case 4:
        pente_control_mode_ = 1;
        control_impedance_mass();
        break;
	  case 5:
	    pente_control_mode_ = 1;
       // robot_->joints.platform_acc->start_ = 1;
        control_impedance_mass();
        break;
      case 6:
        control_fsr();
      case 7:
        //pente_control_mode_ = 1;
        //robot_->joints.platform_acc->start_ = 1;
        control_impedance_variable();
        break;
      default:
        pente_control_mode_ = 1;
        control_impedance_mass();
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
    //current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(10.0);
  }
  else if (error_angle_ < -1){
    //current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(-10.0);
  }
  else{
   // current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(0.0);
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
  // Observations and error
  //current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->pos();

  mass_b_f_ = robot_->sensors.loadcell->get_back() - mass_b_init_;
  mass_f_f_ = robot_->sensors.loadcell->get_front() - mass_f_init_;
  mass_b_ = robot_->sensors.loadcell->get_back_tare();
    mass_f_ = robot_->sensors.loadcell->get_front_tare();

  // Find slope of the ground
  if (robot_->sensors.foot_ngimu) {
    robot_->sensors.foot_ngimu->get_euler(eulerFoot);
    theta_slope_ = int(eulerFoot[1] - theta_foot_init_); // angle of the slope in degree
	}

  // Get acceleration of the tibias
  if (robot_->sensors.tibias_ngimu) {
    robot_->sensors.tibias_ngimu->get_acc_filtred(acc_tibias, fc_p_, dt_);
    acc_tibias_[0] = acc_tibias[0] * 9.81 - initAcc_tibias_[0]; // x axis (m/s^2)
    acc_tibias_[1] = acc_tibias[1] * 9.81 - initAcc_tibias_[1]; // y axis (m/s^2)
    acc_tibias_[2] = acc_tibias[2] * 9.81 - initAcc_tibias_[2]; // z axis (m/s^2)
	acceleration_avant_ = acc_tibias_[0] * sin((current_angle_ + pente_control_mode_ * theta_slope_) * M_PI/180) + acc_tibias_[2] * cos((current_angle_ + pente_control_mode_ * theta_slope_) * M_PI/180); // acceleration in the direction of the tibias (m/s^2)
  }

  // Get acceleration of the platform
  robot_->sensors.platform_ngimu->get_acc_filtred(acc_platform, fc_p_, dt_);
  acc_imu_platform_ = acc_platform[0] * 9.81 - initAcc_imu_platform_;

  // Compute speed
  if (abs((current_angle_ - old_angle_)/ dt_ - speed_angle_) < 100){ // to avoid spike
    speed_angle_ = (current_angle_ - old_angle_)/ dt_;}

  // Compute objectif angle with slope
  objectif_angle_ = consigne_angle_ - pente_control_mode_ * theta_slope_;
  error_angle_ = objectif_angle_ - current_angle_;

  if (mode_control_ == 0) {
    // Compute torque
    mass_torque_ = -l_ * m_ * g_ * sin((current_angle_ + pente_control_mode_ * theta_slope_) * M_PI/180); // for babyfoot prototype only
    impedance_torque_ = k_ * error_angle_ - b_ * speed_angle_; // impedance control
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
	old_angle_ = current_angle_;
    //current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->set_current(static_cast<int>(objectif_current_)); // set current in mA
    }
    else {
		if (first_ == true) {
  //    robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(0.0);
	  first_ = false;}
		old_angle_ = current_angle_;
	//	current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->pos();
    }

  if (send_mode_) {
     // std::cout << "Send data to " << (struct sockaddr*)&serverAddr_ << std::endl;
     nlohmann::json_abi_v3_11_3::json data;
     // data["fsr_back"] = force_back_;
     // data["fsr_front"] = force_front_;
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
     data["acc_tibias_z"] = acceleration_avant_;
     data["acceleration_torque"] = acceleration_torque_;
	 data["acc_imu_platform"] = acc_imu_platform_;
//    data["v_consigne"] = robot_->joints.platform_acc->v_c_;
//	 data["v_platform"] = robot_->joints.platform_acc->v_platform_;
     data["acc_imu_tibias_x"] = acc_tibias_[0];
     data["acc_imu_tibias_y"] = acc_tibias_[1];
     data["acc_imu_tibias_z"] = acc_tibias_[2];
     //data["trigger"] = robot_->joints.platform_acc->start_;
	 data["mass_back"] = mass_b_;
	 data["mass_front"] = mass_f_;
	 data["mass_back_f"] = mass_b_f_;
     data["mass_front_f"] = mass_f_f_;

    // std::cout << "Data to send : " << data.dump().c_str() << std::endl;
    // std::cout << "len data : " << json_data_.size() << std::endl;

     // Convert JSON to string
     json_data_ = data.dump();

     // Send JSON data
     sendto(sockfd_data_, json_data_.c_str(), json_data_.size(), 0, (const struct sockaddr *)&serverAddr_, sizeof(serverAddr_));
     // std::cout << "Data sent : " << err << std::endl;
  }
}

void AnkleControl::control_fsr() {
  // Read FSR values
  force_back_ = robot_->sensors.adc3->readADC_SingleEnded(0) - initFSR_back_;
  force_front_ = robot_->sensors.adc3->readADC_SingleEnded(2) - initFSR_front_;
  // float alpha = dt_ / ((1/(2*M_PI*1))+dt_);

  // Angle ankle
  //current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->pos();

  // Consigne velocity
  // if (loop_count_>=100){i++; loop_count_=0; if (i>3){i=0;}}
  // speed_angle_ = sign[i]*20.0;
  // current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(speed_angle_);


  // Consigne Angle
  objectif_angle_ = 10 * sin(2 * M_PI * 0.2 * loop_count_ * dt_); // sinusoidal consigne angle
  error_angle_ = objectif_angle_ - current_angle_;
  error_angle_int_ += error_angle_;
  speed_angle_ = error_angle_ * k_pos_ + b_pos_ * (current_angle_ - old_angle_) / dt_ + i_pos_ * error_angle_ * dt_; // speed angle control
  //current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(speed_angle_);
  old_angle_ = current_angle_;

  loop_count_++;
  if (send_mode_) {
    // std::cout << "Send data to " << (struct sockaddr*)&serverAddr_ << std::endl;
    nlohmann::json_abi_v3_11_3::json data;
    data["fsr_back"] = force_back_;
    data["fsr_front"] = force_front_;
    data["curr_angle"] = current_angle_;
    data["speed_angle"] = speed_angle_;
    data["loop_count"] = loop_count_;
    data["objectif_angle"] = objectif_angle_;

    // std::cout << "Data to send : " << data.dump().c_str() << std::endl;
    // std::cout << "len data : " << json_data_.size() << std::endl;

    // Convert JSON to string
    json_data_ = data.dump();

    // Send JSON data
    sendto(sockfd_data_, json_data_.c_str(), json_data_.size(), 0, (const struct sockaddr *)&serverAddr_, sizeof(serverAddr_));
    // std::cout << "Data sent : " << err << std::endl;
  }
}


void AnkleControl::control_impedance_variable() {
  // Observations and error
 // save old
  //old_angle_ = current_angle_;
  cop_old_ = cop_;
  old_acc_filtered_vcop_ = acc_filtered_vcop_;
  old_filtered_vcop_ = filtered_vcop_;

  //robot_->joints.elbow_flexion_KtechMG4010i36->pos();
  // current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->pos(); // read the current angle
  mass_b_f_ = robot_->sensors.loadcell->get_back() - mass_b_init_;
  mass_f_f_ = robot_->sensors.loadcell->get_front() - mass_f_init_;


  // Compute CoP -> vcop -> lower pass -> accop -> remap and find k
  // CoP + VCoP
  cop_ = (d_f_ * mass_f_f_ - d_b_ * mass_b_f_) / (mass_f_f_ + mass_b_f_);
  vcop_ = (cop_ - cop_old_) / dt_;
  if (first_filter_) {old_filtered_vcop_ = vcop_;}
  filtered_vcop_ = old_filtered_vcop_ + alpha_mass_ * (vcop_ - old_filtered_vcop_);
  // ACoP
  acop_ = (filtered_vcop_ - old_filtered_vcop_) / dt_;
  if (first_filter_) {old_acc_filtered_vcop_ = acop_; first_filter_ = false;}
  acc_filtered_vcop_ = old_acc_filtered_vcop_ + alpha_mass_ * (acop_ - old_acc_filtered_vcop_);

  moy_ = (moy_ + 1.5*abs(acc_filtered_vcop_)/1000)/2;
  std::cout << "moy = " << moy_ << std::endl;
  k_ = 0.05 + moy_;
  if (k_< k_min_) {k_=k_min_;}
  if (k_> k_max_) {k_=k_max_;}
  b_ = k_ * 0.1;


  // Find slope of the ground
  if (robot_->sensors.foot_ngimu) {
    robot_->sensors.foot_ngimu->get_euler(eulerFoot);
    theta_slope_ = int(eulerFoot[1] - theta_foot_init_); // angle of the slope in degree
	}

  // Get acceleration of the tibias
  if (robot_->sensors.tibias_ngimu) {
    robot_->sensors.tibias_ngimu->get_acc_filtred(acc_tibias, fc_p_, dt_);
    acc_tibias_[0] = acc_tibias[0] * 9.81 - initAcc_tibias_[0]; // x axis (m/s^2)
    acc_tibias_[1] = acc_tibias[1] * 9.81 - initAcc_tibias_[1]; // y axis (m/s^2)
    acc_tibias_[2] = acc_tibias[2] * 9.81 - initAcc_tibias_[2]; // z axis (m/s^2)
	acceleration_avant_ = acc_tibias_[0] * sin((current_angle_ + pente_control_mode_ * theta_slope_) * M_PI/180) + acc_tibias_[2] * cos((current_angle_ + pente_control_mode_ * theta_slope_) * M_PI/180); // acceleration in the direction of the tibias (m/s^2)
  }

  // Get acceleration of the platform
  robot_->sensors.platform_ngimu->get_acc_filtred(acc_platform, fc_p_, dt_);
  acc_imu_platform_ = acc_platform[0] * 9.81 - initAcc_imu_platform_;

  // Compute speed
  if (abs((current_angle_ - old_angle_)/ dt_ - speed_angle_) < 100){ // to avoid spike
    speed_angle_ = (current_angle_ - old_angle_)/ dt_;}

  // Compute objectif angle with slope
  objectif_angle_ = consigne_angle_ - pente_control_mode_ * theta_slope_;
  error_angle_ = objectif_angle_ - current_angle_;

  if (mode_control_ == 0) {
    // Compute torque
    //mass_torque_ = -l_ * m_ * g_ * sin((current_angle_ + pente_control_mode_ * theta_slope_) * M_PI/180); // for babyfoot prototype only
    impedance_torque_ = k_ * error_angle_ - b_ * speed_angle_; // impedance control
    //acceleration_torque_ = m_ * acceleration_avant_ * l_ * cos((current_angle_ + pente_control_mode_ * theta_slope_) * M_PI/180); // torque due to acceleration
    objectif_torque_ = impedance_torque_; // torque in Nm

    // Compute current
    objectif_current_ =  1000 * objectif_torque_ / kc_; // current in mA, cst from datasheet of Ktech MG4010i36
    // Max torque is 18N.m so max current is 18N.m * 1000 / 9 = 2000mA
    if (objectif_current_ > 2000){
      objectif_current_ = 2000;
    }
    if (objectif_current_ < -2000){
      objectif_current_ = -2000;
    }
	old_angle_ = current_angle_;
  //  current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->set_current(static_cast<int>(objectif_current_)); // set current in mA
    }
    else {
		if (first_ == true) {
  //    robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(0.0);
	  first_ = false;}
	          old_angle_ = current_angle_;
//	  current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->pos();
    }

  if (send_mode_) {
     // std::cout << "Send data to " << (struct sockaddr*)&serverAddr_ << std::endl;
     nlohmann::json_abi_v3_11_3::json data;
     // data["fsr_back"] = force_back_;
     // data["fsr_front"] = force_front_;
     data["mass_front"] = mass_f_;
     data["mass_back"] = mass_b_;
	 data["mass_front_f"] = mass_f_f_;
	 data["mass_back_f"] = mass_b_f_;
     data["cop"] = cop_;
     data["vcop"] = vcop_;
     data["filtered_vcop"] = filtered_vcop_;
	 data["acc_vcop"] = acop_;
     data["acc_filtered_vcop"] = acc_filtered_vcop_;
     data["impedance_torque"] = impedance_torque_;
     data["obj_torque"] = objectif_torque_;
     data["obj_current"] = objectif_current_;
     data["obj_angle"] = objectif_angle_;
     data["curr_angle"] = current_angle_;
     data["err_angle"] = error_angle_;
     data["speed_angle"] = speed_angle_;
     data["k_"] = k_;
     data["b_"] = b_;
     data["acc_tibias_z"] = acceleration_avant_;
	 data["acc_imu_platform"] = acc_imu_platform_;
//     data["v_consigne"] = robot_->joints.platform_acc->v_c_;
//	 data["v_platform"] = robot_->joints.platform_acc->v_platform_;
//     data["trigger"] = robot_->joints.platform_acc->start_;


    // std::cout << "Data to send : " << data.dump().c_str() << std::endl;
    // std::cout << "len data : " << json_data_.size() << std::endl;

     // Convert JSON to string
     json_data_ = data.dump();

     // Send JSON data
     sendto(sockfd_data_, json_data_.c_str(), json_data_.size(), 0, (const struct sockaddr *)&serverAddr_, sizeof(serverAddr_));
     // std::cout << "Data sent : " << err << std::endl;
  }
}

