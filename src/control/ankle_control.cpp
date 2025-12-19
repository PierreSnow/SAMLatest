//
// Created by apolline on 2/4/25.
//

#include "ankle_control.h"
#include "utils/check_ptr.h"
#include "ui/visual/led.h"

AnkleControl::AnkleControl(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("Ankle control", 0.0125)  // Loop period of 0.0125s = 80Hz
    , robot_(robot)
{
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
    _menu->set_code("ankle");
    _menu->set_description("Control for the baby ankle");
    _menu->add_item("s", "Stop motor", [this](std::string) {
      robot_->joints.platform_acc->start_ = 2;
      robot_->joints.elbow_flexion_KtechMG4010i36->stop_motor();
    });
    _menu->add_item("i", "Init encoder kteck", [this](std::string) {
            robot_->joints.elbow_flexion_KtechMG4010i36->init_encoder();
            std::cout << "Encoder initialized" << std::endl;
      });
    _menu->add_item("a", "Read ankle angle", [this](std::string) {
            robot_->joints.elbow_flexion_KtechMG4010i36->set_current2(0.0);
            double p = robot_->joints.elbow_flexion_KtechMG4010i36->state_.angle;
            std::cout << "Angle ankle : " << p << " °" << std::endl;
      });

    _menu->add_item("k", "Set the proportional gain", [this](std::string arg) {
        k_ = std::stod(arg);
        std::cout << "Proportional gain k_ set to : " << k_ << std::endl;
      });
    _menu->add_item("b", "Set the derivative gain", [this](std::string arg) {
        d_ = std::stod(arg);
        std::cout << "Derivative gain b_ set to : " << d_ << std::endl;
      });
    _menu->add_item("km", "Set the weigth of gravity compensation", [this](std::string arg) {
      km_ = std::stod(arg);
      std::cout << "Gain km_ set to : " << km_ << std::endl;
    });
    _menu->add_item("ka", "Set the weigth of acceleration compensation", [this](std::string arg) {
        ka_ = std::stod(arg);
        std::cout << "Gain ka_ set to : " << ka_ << std::endl;
      });
    _menu->add_item("mode", "Select the control mode : 1 = impedance and mass, 2 = impedance and mass with pente integration, 3 = impedance, mass and acceleration with pente integration, 4 = set acceleration platform", [this](std::string arg) {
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
    _menu->add_item("e", "Read encoder platform", [this](std::string) {
      std::cout << "encoder: " << robot_->joints.platform_acc->get_enc_value_platform() << " steps" << std::endl;
    });
    _menu->add_item("p", "Read position platform", [this](std::string) {
      std::cout << "position: " << robot_->joints.platform_acc->get_pos() << " m" << std::endl;
    });
    _menu->add_item("z", "Set encoder platform zero", [this](std::string) {
      robot_->joints.platform_acc->start_=0;
    });
    _menu->add_item("go_p", "Start platform only", [this](std::string) {
      robot_->joints.platform_acc->start_=3;
    });
    _menu->add_item("vc", "Set velocity consigne", [this](std::string arg) {
      this->set_v_c(std::stod(arg));
    });
    _menu->add_item("mv", "Set mode for velocity consigne : 1 = Constant velocity, 2 = Sinusoidal velocity, 3 = Ramp velocity, 4 = Sinusoidal velocity with dirac ", [this](std::string arg) {
      robot_->joints.platform_acc->mode_v_ = std::stoi(arg);
      std::cout << "Mode velocity set to : " << robot_->joints.platform_acc->mode_v_ << std::endl;
    });
  _menu->add_item("l", "Set leds ", [this](std::string) {
    robot_->user_feedback.leds->setLedColor(0, Led::purple);
    robot_->user_feedback.leds->setLedColor(1, Led::cyan);
    robot_->user_feedback.leds->sendAllBytes();
   });
  _menu->add_item("home", "Go to init postion", [this](std::string) {
    robot_->joints.elbow_flexion_KtechMG4010i36->set_current2(0.0);
    current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->state_.angle;
    error_angle_ = 0.0 - current_angle_;
    std::cout << "Current angle : " << current_angle_ << " °, error : " << error_angle_ << " °" << std::endl;
    while (abs(error_angle_)>0.01) {
      std::cout << "Current angle : " << current_angle_ << " °, error : " << error_angle_ << " °" << std::endl;
      robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(error_angle_ * 12.0); // send velocity command
      current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->state_.angle;
      error_angle_ = 0.0 - current_angle_;
    }
    robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(0.0);
    current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->state_.angle;
    std::cout << "Go to init position done : "<< current_angle_ << " °" << std::endl;
    });
  _menu->add_item("mb", "Set mode b to 1 for b=0 during var ", [this](std::string arg) {
    mode_d_ = std::stoi(arg);
   });
  _menu->add_item("beta", "Set beta ", [this](std::string arg) {
  beta_ = std::stod(arg);
 });
  _menu->add_item("gamma", "Set gamma ", [this](std::string arg) {
gamma_ = std::stod(arg);
});
  _menu->add_item("nf", "Set new name file for velocity platform ", [this](std::string arg) {
  robot_->joints.platform_acc->name_file_ = arg;
  std::cout << "New name file : " << robot_->joints.platform_acc->name_file_ << std::endl;
});
  _menu->add_item("kf", "Set feedforward mode ", [this](std::string arg) {
kf_ = std::stod(arg);
});
  _menu->add_item("alpha", "Set alpha ", [this](std::string arg) {
a_ = std::stod(arg);
    std::cout << "Alpha set to : " << a_ << std::endl;
});
  _menu->add_item("mu", "Set mu ", [this](std::string arg) {
mu_ = std::stod(arg);
    std::cout << "Mu set to : " << mu_ << std::endl;
});
  _menu->add_item("ref", "Set mode ref ", [this](std::string arg) {
mode_ref_ = std::stoi(arg);
  std::cout << "Mode ref set to : " << mode_ref_ << std::endl;
});
  //_menu->add_item("fp", "Set frequence of sinus for velocty platform", [this](std::string arg) {
  //  robot_->joints.platform_acc->set_freq_sinus(std::stof(arg));
  //  std::cout << "Frequency platform set to : " << arg << " Hz" << std::endl;
  //  });
}

AnkleControl::~AnkleControl()
{
  robot_->joints.elbow_flexion_KtechMG4010i36->stop_motor();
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

void AnkleControl::set_consigne_angle(double consigne_angle){
  consigne_angle_ = consigne_angle;
  std::cout << "Consigne angle set to : " << consigne_angle_ << std::endl;
}

void AnkleControl::set_v_c(float v){
    robot_->joints.platform_acc->inc_v_ = v;
    std::cout << "Set velocity consigne to inc : " << robot_->joints.platform_acc->inc_v_ << " m/s" << std::endl;
}

bool AnkleControl::setup()
{
    startTime_ = clock::now();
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
    robot_->joints.elbow_flexion_KtechMG4010i36->set_current2(0.0);
	  current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->state_.angle;
    ref_angle_ = consigne_angle_;
    speed_angle_ = 0.0;
    vangle_filter_.init(5, 1/dt_); // cutoff frequency of 15Hz


return true;
}

void AnkleControl::cleanup()
{
  robot_->joints.platform_acc->start_ = 2;
  loop_count_ = 0;
  robot_->joints.elbow_flexion_KtechMG4010i36->set_current2(0.0);
  //current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->state_.angle;
  //speed_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->state_.velocity;
  //robot_->joints.elbow_flexion_KtechMG4010i36->stop_motor();
  first_ = true; // reset the first loop flag
  first_platform_ = true; // reset the first loop flag for platform
  old_angle_ = current_angle_;
  robot_->user_feedback.leds->setLedColor(0, Led::purple);
  robot_->user_feedback.leds->setLedColor(1, Led::cyan);
  robot_->user_feedback.leds->sendAllBytes();
  k_ = k_min_;
  d_ = d_min_;
  cop_=0.0;
  vcop_=0.0;
  filtered_vcop_=0.0;
  cop_old_=0.0;
  acop_=0.0;
  filtered_acop_=0.0;
  old_filtered_acop_=0.0;
  jerk_cop_=0.0;
  filtered_jerk_cop_=0.0;
  old_filtered_jerk_cop_=0.0;
  consigne_angle_ = 0.0;
  ref_angle_ = consigne_angle_;
  speed_angle_ = 0.0;
  feedforward_torque_ = 0.0;
  std::cout << "Clean" << std::endl;
}

void AnkleControl::loop(double dt, clock::time_point time) {
    switch (Mode_) {
      case 1:
        // control impedance without acceleration and slope integration
        ka_ = 0.0;
        control_impedance_mass();
        break;
      case 2:
        // control impedance without acceleration
        pente_control_mode_ = 1;
        ka_ = 0.0;
        control_impedance_mass();
		break;
      case 3:
        pente_control_mode_ = 1;
        control_impedance_mass();
        break;
	  case 4:
	      pente_control_mode_ = 1;
        if (first_platform_) {
          robot_->joints.elbow_flexion_KtechMG4010i36->set_current2(0.0);
          std::cout << "Angle : " << robot_->joints.elbow_flexion_KtechMG4010i36->state_.angle << " Speed : " << robot_->joints.elbow_flexion_KtechMG4010i36->state_.velocity<< std::endl;
          robot_->joints.platform_acc->start_ = 3;
          first_platform_ = false;
        }
        control_impedance_mass();
        break;
      case 5:
        pente_control_mode_ = 1;
        if (first_platform_) {
          robot_->joints.elbow_flexion_KtechMG4010i36->set_current2(0.0);
          std::cout << "Angle : " << robot_->joints.elbow_flexion_KtechMG4010i36->state_.angle << " Speed : " << robot_->joints.elbow_flexion_KtechMG4010i36->state_.velocity<< std::endl;
          robot_->joints.platform_acc->start_ = 3;
          mass_b_f_ = robot_->sensors.loadcell->get_back() - mass_b_init_;
          mass_f_f_ = robot_->sensors.loadcell->get_front() - mass_f_init_;
          cop_ = (d_f_ * mass_f_f_ - d_b_ * mass_b_f_) / (mass_f_f_ + mass_b_f_);
          cop_old_ = cop_;
          first_platform_ = false;
        }
        control_impedance_variable();
        break;
      default:
        pente_control_mode_ = 1;
        control_impedance_mass();
        break;
    }
}

void AnkleControl::control_impedance_mass() {
  // Observations and error
  current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->state_.angle;
  if (abs(current_angle_) > 30.0) {
    std::cout << " Control failed  : " << current_angle_ << std::endl;
    stop();
  }
  clock::duration duration = clock::now() - startTime_;
  float t = static_cast<float>(std::chrono::duration_cast<std::chrono::milliseconds>(duration).count()) * 0.001; // time in s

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
  //robot_->sensors.platform_ngimu->get_acc_filtred(acc_platform, fc_p_, dt_);
  //acc_imu_platform_ = acc_platform[0] * 9.81 - initAcc_imu_platform_;
  robot_->sensors.platform_ngimu->get_acc_l(acc_platform);
  acc_imu_platform_ = acc_platform[0];

  // Compute speed
  double real_v = robot_->joints.elbow_flexion_KtechMG4010i36->state_.velocity;
  if (abs(robot_->joints.elbow_flexion_KtechMG4010i36->state_.velocity - speed_angle_) < 100){ // to avoid spike
    // speed_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->state_.velocity;
    speed_angle_ = vangle_filter_.process(robot_->joints.elbow_flexion_KtechMG4010i36->state_.velocity);}
  else {
    speed_angle_ = vangle_filter_.process(robot_->joints.elbow_flexion_KtechMG4010i36->state_.velocity);;
    std::cout << " Big gap speed " << std::endl;
  }

  // Compute objectif angle with slope
  objectif_angle_ = consigne_angle_ - pente_control_mode_ * theta_slope_;
  error_angle_ = objectif_angle_ - current_angle_;

  if (mode_control_ == 0) {
    // Compute torque
    mass_torque_ = -l_ * m_ * g_ * sin((current_angle_ + pente_control_mode_ * theta_slope_) * M_PI/180); // for babyfoot prototype only
    impedance_torque_ = k_ * error_angle_ - d_ * speed_angle_; // impedance control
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
    robot_->joints.elbow_flexion_KtechMG4010i36->set_current2(static_cast<int>(objectif_current_)); // set current in mA
    }
    else {
		if (first_ == true) {
      robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(0.0);
	  first_ = false;}
		old_angle_ = current_angle_;
      robot_->joints.elbow_flexion_KtechMG4010i36->pos();
		current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->state_.angle;
      speed_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->state_.velocity;
    }

  if (send_mode_) {
     // std::cout << "Send data to " << (struct sockaddr*)&serverAddr_ << std::endl;
     nlohmann::json_abi_v3_11_3::json data;
     data["mass_torque"] = mass_torque_;
     data["impedance_torque"] = impedance_torque_;
     data["obj_torque"] = objectif_torque_;
     data["obj_current"] = objectif_current_;
     data["obj_angle"] = objectif_angle_;
     data["curr_angle"] = current_angle_;
     data["err_angle"] = error_angle_;
     data["speed_angle"] = speed_angle_;
     data["real_v"] = real_v;
     data["k_"] = k_;
     data["d_"] = d_;
     data["slope"] = theta_slope_;
     data["acc_tibias_z"] = acceleration_avant_;
     data["acceleration_torque"] = acceleration_torque_;
	   data["acc_imu_platform"] = acc_imu_platform_;
     data["v_consigne"] = robot_->joints.platform_acc->v_c_;
	   data["v_platform"] = robot_->joints.platform_acc->v_platform_;
     data["acc_imu_tibias_x"] = acc_tibias_[0];
     data["acc_imu_tibias_y"] = acc_tibias_[1];
     data["acc_imu_tibias_z"] = acc_tibias_[2];
     data["trigger"] = robot_->joints.platform_acc->start_;
	   data["mass_back"] = mass_b_;
	   data["mass_front"] = mass_f_;
	   data["mass_back_f"] = mass_b_f_;
     data["mass_front_f"] = mass_f_f_;
      data["time"] = t;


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
  // Observations
  clock::duration duration = clock::now() - startTime_;
  float t = static_cast<float>(std::chrono::duration_cast<std::chrono::milliseconds>(duration).count()) * 0.001; // time in s
  current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->state_.angle; // read the current angle
  if (abs(current_angle_) > 30.0) {
    std::cout << " Control failed  : " << current_angle_ << std::endl;
    stop();
  }
  mass_b_f_ = robot_->sensors.loadcell->get_back() - mass_b_init_;
  mass_f_f_ = robot_->sensors.loadcell->get_front() - mass_f_init_;
  if (abs(robot_->joints.elbow_flexion_KtechMG4010i36->state_.velocity - speed_angle_) < 100){ // to avoid spike
    speed_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->state_.velocity;}
  else {
    speed_angle_ = 0.6 * speed_angle_ + 0.4 * robot_->joints.elbow_flexion_KtechMG4010i36->state_.velocity;
    std::cout << " Big gap speed " << std::endl;
  }

  // Compute CoP
  cop_ = (d_f_ * mass_f_f_ - d_b_ * mass_b_f_) / (mass_f_f_ + mass_b_f_);

  // Filtre low pass on cop
  cop_ = alpha_cop_ * cop_ + (1 - alpha_cop_) * cop_old_;

  // Compute CoP velocity
  vcop_ = (cop_ - cop_old_) / dt_;

  // Filtre low pass on vcop
  filtered_vcop_ = alpha_vcop_ * vcop_ + (1 - alpha_vcop_) * old_filtered_vcop_;

  // Compute CoP acceleration
  acop_ = (filtered_vcop_ - old_filtered_vcop_) / dt_;

  // Filtre low pass on acop
  filtered_acop_ = alpha_acop_ * acop_ + (1 - alpha_acop_) * old_filtered_acop_;

  // Compute jerk + abs + sqrt
  jerk_cop_ = abs((filtered_acop_ - old_filtered_acop_) / dt_);

  // Filtre low pass on jerk
  filtered_jerk_cop_ = alpha_jerk_ * jerk_cop_ + (1 - alpha_jerk_) * old_filtered_jerk_cop_;

  // Compute k and b depending on the cop position
  k_ = beta_ * filtered_jerk_cop_ - gamma_ + k_old_;

  // Saturation
  if (k_ > k_max_){
    k_ = k_max_;
  }
  if (k_ < k_min_){
    k_ = k_min_;
  }

  // Remap k between b_min and b_max
  d_ = d_min_ + (k_ - k_min_) * (d_max_ - d_min_) / (k_max_ - k_min_);
  if (mode_d_ == 1) {d_ = 0.0;}

  // Set leds color
  robot_->user_feedback.leds->colormapGreenRed(k_, k_min_, k_max_, 0);
  robot_->user_feedback.leds->colormapGreenRed(d_, d_min_, d_max_, 1);
  robot_->user_feedback.leds->sendAllBytes();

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

  // Compute error angle
  error_angle_ = objectif_angle_ - current_angle_;

  // Update angle ref
  ref_angle_ += - delta_ * error_angle_ + delta2_ * (consigne_angle_ - ref_angle_);
  if (mode_ref_ == true) {
    objectif_angle_ = ref_angle_ - pente_control_mode_ * theta_slope_ ;
  }
  else {objectif_angle_ = consigne_angle_ - pente_control_mode_ * theta_slope_;}

  if (mode_control_ == 0) {
    // Compute torque
    impedance_torque_ = k_ * error_angle_ - d_ * speed_angle_; // impedance control
    feedforward_torque_ += a_ * error_angle_ - (1 - mu_) * oldfeedforward_torque_; // feedforward control
    objectif_torque_ = impedance_torque_ + kf_ * feedforward_torque_; // torque in Nm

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
  robot_->joints.elbow_flexion_KtechMG4010i36->set_current2(static_cast<int>(objectif_current_)); // set current in mA
    }
    else {
		if (first_ == true) {
      robot_->joints.elbow_flexion_KtechMG4010i36->set_velocity(0.0);
	  first_ = false;}
	          old_angle_ = current_angle_;
      robot_->joints.elbow_flexion_KtechMG4010i36->pos();
      current_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->state_.angle;
      speed_angle_ = robot_->joints.elbow_flexion_KtechMG4010i36->state_.velocity;
    }

  // Save value
  cop_old_ = cop_;
  old_filtered_vcop_ = filtered_vcop_;
  old_filtered_acop_ = filtered_acop_;
  k_old_ = k_;
  oldfeedforward_torque_ = feedforward_torque_;
  old_filtered_jerk_cop_ = filtered_jerk_cop_;


  if (send_mode_) {
     // std::cout << "Send data to " << (struct sockaddr*)&serverAddr_ << std::endl;
     nlohmann::json_abi_v3_11_3::json data;
     data["mass_front"] = mass_f_;
     data["mass_back"] = mass_b_;
     data["mass_front_f"] = mass_f_f_;
     data["mass_back_f"] = mass_b_f_;
     data["cop"] = cop_;
     data["vcop"] = vcop_;
     data["filtered_vcop"] = filtered_vcop_;
	   data["acc_vcop"] = acop_;
     data["filtered_acop_"] = filtered_acop_;
     data["jerk_cop"] = jerk_cop_;
     data["impedance_torque"] = impedance_torque_;
     data["feedforward_torque"] = feedforward_torque_;
     data["obj_torque"] = objectif_torque_;
     data["obj_current"] = objectif_current_;
     data["obj_angle"] = objectif_angle_;
     data["ref_angle"] = ref_angle_;
     data["curr_angle"] = current_angle_;
     data["err_angle"] = error_angle_;
     data["speed_angle"] = speed_angle_;
     data["k_"] = k_;
     data["d_"] = d_;
     data["acc_tibias_z"] = acceleration_avant_;
	   data["acc_imu_platform"] = acc_imu_platform_;
     data["v_consigne"] = robot_->joints.platform_acc->v_c_;
	   data["v_platform"] = robot_->joints.platform_acc->v_platform_;
     data["trigger"] = robot_->joints.platform_acc->start_;
     data["time"] = t;

     // Convert JSON to string
     json_data_ = data.dump();

     // Send JSON data
     sendto(sockfd_data_, json_data_.c_str(), json_data_.size(), 0, (const struct sockaddr *)&serverAddr_, sizeof(serverAddr_));
  }
}

