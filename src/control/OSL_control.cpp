//
// Created by apolline on 2/4/25.
//

#include "OSL_control.h"
#include "utils/check_ptr.h"

OSLControl::OSLControl(std::shared_ptr<SAM::Components> robot)
    : ThreadedLoop("OSL control", 0.0125)  // Loop period of 0.0125s = 80Hz
    , robot_(robot) {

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
  _menu->set_code("osl");
  _menu->set_description("Control for the ankle OSL");
  _menu->add_item("s", "Stop motor", [this](std::string) {
    robot_->joints.elbow_flexion_KtechMF6010->stop_motor();
  });
  _menu->add_item("calib", "Calibrate OSL", [this](std::string) {
          this->calibration();
    });
  _menu->add_item("c", "Set the objectif current", [this](std::string arg) {
      cmd_current_ = std::stof(arg);
      std::cout << "Objectif current set to : " << cmd_current_ << std::endl;
    });
  _menu->add_item("e", "Set init angle", [this](std::string) {
      angle_init_ = robot_->sensors.encoder_atm->get_angle();
      std::cout << "Init angle set " << std::endl;
    });
  _menu->add_item("r", "Set ref angle (Set init need to be set before)", [this](std::string) {
    angle_ref_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
    std::cout << "Ref angle set to : " << angle_ref_ << std::endl;
  });
  _menu->add_item("a", "Read angle", [this](std::string) {
    angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
    std::cout << "Angle: " << angle_ << "°" << std::endl;
  });
  _menu->add_item("mass", "Set mass subject", [this](std::string arg) {
  mass_ = std::stof(arg);
  std::cout << "Mass set to : " << mass_ << " kg" << std::endl;
});
  _menu->add_item("ct", "Set calib True", [this](std::string) {
  is_calib_ = true;
  std::cout << "Warning : is_calib = true without real calibration" << std::endl;
});

  _menu->add_item("f", "Set frequence for angle consigne", [this](std::string arg) {
    freq_ = std::stof(arg);
    std::cout << "Frequency set to : " << freq_ << " Hz" << std::endl;
  });
  _menu->add_item("t", "Set torque", [this](std::string arg) {
    float t = std::stof(arg);
	angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
	float c = compute_cmd_current(t, angle_);
	robot_->joints.elbow_flexion_KtechMF6010->set_current_safe(c);
    std::cout << "Cmd for torque set to : " << c << " for angle : " << angle_ << " °" << std::endl;
  });
  _menu->add_item("k_p", "Set gain for control position", [this](std::string arg) {
    kp_position_ = std::stof(arg);
    std::cout << "kp_position_ set to : " << kp_position_ << std::endl;
  });
  _menu->add_item("k", "Set gain k for control impedance", [this](std::string arg) {
  k_ = std::stof(arg);
  std::cout << "k_ set to : " << k_ << std::endl;
  });
  _menu->add_item("d", "Set gain d for control impedance", [this](std::string arg) {
  d_ = std::stof(arg);
  std::cout << "d_ set to : " << d_ << std::endl;
  });
_menu->add_item("ff", "Set feedforward mode -> 1: active 0: remove", [this](std::string arg) {
mode_ff_ = std::stoi(arg);
});
  _menu->add_item("alpha", "Set alpha for ff mode", [this](std::string arg) {
a_ = std::stod(arg);
    std::cout << "Alpha set to : " << a_ << std::endl;
});
  _menu->add_item("mu", "Set mu for ff mode", [this](std::string arg) {
mu_ = std::stod(arg);
    std::cout << "Mu set to : " << mu_ << std::endl;
});
  _menu->add_item("ref", "Set mode ref angle change -> 1: active 0: remove: ", [this](std::string arg) {
	mode_ref_ = std::stoi(arg);
  std::cout << "Mode ref set to : " << mode_ref_ << std::endl;
});
 _menu->add_item("beta", "Set beta for k law", [this](std::string arg) {
  beta_ = std::stod(arg);
  std::cout << "Beta set to : " << beta_ << std::endl;
 });
  _menu->add_item("gamma", "Set gamma for k law", [this](std::string arg) {
gamma_ = std::stod(arg);
std::cout << "Gamma set to : " << gamma_ << std::endl;
});
 _menu->add_item("delta", "Set delta for angle ref imp change", [this](std::string arg) {
  delta_ = std::stod(arg);
std::cout << "Delta set to : " << delta_ << std::endl;
 });
  _menu->add_item("delta2", "Set delta2 for angle ref imp change", [this](std::string arg) {
delta2_ = std::stod(arg);
std::cout << "Delta2 set to : " << delta2_ << std::endl;
});
  _menu->add_item("print", "Print all gain", [this](std::string) {
    std::cout << "kp_position_ : " << kp_position_ << std::endl;
    std::cout << "k_ : " << k_ << std::endl;
    std::cout << "d_ : " << d_ << std::endl;
	std::cout << "mass_ : " << mass_ << std::endl;
    std::cout << "mode control : " << Mode_ << std::endl;
    std::cout << "mode d : " << mode_d_ << std::endl;
    std::cout << "beta : " << beta_ << std::endl;
    std::cout << "gamma : " << gamma_ << std::endl;
    std::cout << "feedforward mode : " << mode_ff_ << std::endl;
    std::cout << "alpha ff : " << a_ << std::endl;
    std::cout << "mu ff : " << mu_ << std::endl;
    std::cout << "mode ref angle change : " << mode_ref_ << std::endl;
    std::cout << "delta : " << delta_ << std::endl;
    std::cout << "delta2 : " << delta2_ << std::endl;
  });
  _menu->add_item("m", "Set mode control : 1:Current 2:Position 3:Impedance", [this](std::string arg) {
    Mode_ = std::stoi(arg);
    std::cout << "Mode control set to : " << Mode_ << std::endl;
  });
  _menu->add_item("current", "Set current", [this](std::string arg) {
    robot_->joints.elbow_flexion_KtechMF6010->set_current_safe(std::stof(arg));
    std::cout << "Current cmd set to : " << std::stof(arg) << std::endl;
  });
  _menu->add_item("mp", "Set mode position control : 1:Cst 2:Sinus ", [this](std::string arg) {
    consigne_position_mode_ = std::stoi(arg);
    std::cout << "Mode control posiion set to : " << consigne_position_mode_ << std::endl;
  });
  _menu->add_item("mc", "Set mode current control : 1:Cst 2:Sinus ", [this](std::string arg) {
  consigne_current_mode_ = std::stoi(arg);
  std::cout << "Mode control current set to : " << consigne_current_mode_ << std::endl;
  });
  _menu->add_item("q", "Set the objectif angle", [this](std::string arg) {
    cmd_angle_ = std::stof(arg);
    std::cout << "Objectif angle set to : " << cmd_angle_ << std::endl;
  });
  _menu->add_item("temp", "Read temperature motor", [this](std::string) {
   temp_ = robot_->joints.elbow_flexion_KtechMF6010->set_current_safe(0.0);
   std::cout << "Temperature motor : " << temp_ << " °C" << std::endl;
  });
  _menu->add_item("home", "Go to init postion", [this](std::string) {
    angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
    error_angle_ = angle_ref_ - angle_;
    while (abs(error_angle_)>epsilon_position_) {
      velocity_consigne_motor_ = kp_position_ * error_angle_;
      motor_velocity_ = robot_->joints.elbow_flexion_KtechMF6010->set_velocity(velocity_consigne_motor_); // send velocity command
      angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
      error_angle_ = angle_ref_ - angle_;
    }
    robot_->joints.elbow_flexion_KtechMF6010->set_velocity(0.0);
    //robot_->joints.elbow_flexion_KtechMF6010->set_current_safe(0.0);
    std::cout << "Go to init position done." << std::endl;
    });
  robot_->user_feedback.leds->setLedColor(0, Led::blue);
  robot_->user_feedback.leds->setLedColor(1, Led::yellow);
  robot_->user_feedback.leds->setLedColor(2, Led::orange);
  robot_->user_feedback.leds->setLedColor(3, Led::cyan);
  robot_->user_feedback.leds->sendAllBytes();
}

OSLControl::~OSLControl()
{
  robot_->joints.elbow_flexion_KtechMF6010->stop_motor();
	shutdown(sockfd_data_, 0);
  stop_and_join();
	close(sockfd_data_);
}

char OSLControl::getKeyPress() {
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

void OSLControl::calibration(){
std::cout << "Calibration angle foot: press s to set encoder to zero." << std::endl;
while (true){
    char ch = getKeyPress();
    if (ch == 's'){
      angle_init_ = robot_->sensors.encoder_atm->get_angle();
      angle_min_ = 0.0; // OSL between 0 and 15 degree
      break;
    }
  }
std::cout << "Calibration angle foot: press s to set max angle." << std::endl;
while (true) {
  char ch = getKeyPress();
  if (ch == 's') {
    angle_max_ = robot_->sensors.encoder_atm->get_angle() - angle_init_; // degree
    std::cout << "Max angle set to : " << angle_max_ << std::endl;
    break;
  }
}
  std::cout << "Calibration angle ref zero: press s to set ref angle to zero." << std::endl;
while (true) {
  char ch = getKeyPress();
  if (ch == 's') {
    angle_ref_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
    std::cout << "Ref angle set to : " << angle_ref_ << std::endl;
    break;
  }
}
  if ((angle_max_ - angle_min_ < 10.0) or (angle_max_ - angle_min_ > 15.0)) {
    std::cout << "Calibration error: angle max and min not good." << std::endl;
    is_calib_ = false;
  }
  else {
    std::cout << "Calibration good : press s when you are ready to go to ref angle." << std::endl;
    while (true) {
      char ch = getKeyPress();
      if (ch == 's') {
        break;
      }
    }
    angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
    error_angle_ = angle_ref_ - angle_;
    while (abs(error_angle_)>epsilon_position_) {
      velocity_consigne_motor_ = kp_position_ * error_angle_;
      motor_velocity_ = robot_->joints.elbow_flexion_KtechMF6010->set_velocity(velocity_consigne_motor_); // send velocity command
      angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
      error_angle_ = angle_ref_ - angle_;
    }
    robot_->joints.elbow_flexion_KtechMF6010->set_velocity(0.0);
    //robot_->joints.elbow_flexion_KtechMF6010->set_current_safe(0.0);
    angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
    robot_->user_feedback.leds->setLedColor(0, Led::purple);
    robot_->user_feedback.leds->setLedColor(1, Led::purple);
    robot_->user_feedback.leds->setLedColor(2, Led::purple);
    robot_->user_feedback.leds->sendAllBytes();
    std::cout << "Calibration angle foot done : Ref -> " << angle_ref_ << "° | Angle -> " << angle_ << "°" << std::endl;
    is_calib_ = true;
  }
}

bool OSLControl::check_limits() const {
  if (angle_ > angle_max_ - 0.1 || angle_ < angle_min_ + 0.1)
  {
    return false;
  }
  else
  {
    return true;
  }
}


bool OSLControl::setup()
{
  startTime_ = clock::now();
	angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
  speed_angle_filter_.init(5, 1/dt_); // cutoff frequency of 15Hz
  cop_filter_.init(5, 1/dt_); // cutoff frequency of 5Hz
  vcop_filter_.init(5, 1/dt_); // cutoff frequency of 10Hz
  acop_filter_.init(5, 1/dt_); // cutoff frequency of 15Hz
  jcop_filter_.init(5, 1/dt_); // cutoff frequency of 15Hz
return true;
}

void OSLControl::cleanup()
{
  current_ = 0.0;
  current_cmd_motor_ = 0.0;
  speed_angle_filter_.reset();
  cop_filter_.reset();
  vcop_filter_.reset();
  acop_filter_.reset();
  jcop_filter_.reset();
  robot_->joints.elbow_flexion_KtechMF6010->set_velocity(0.0);
  //temp_ = robot_->joints.elbow_flexion_KtechMF6010->set_current_safe(0.0);
  if (temp_ >= temp_max_) {
    robot_->user_feedback.leds->setLedColor(3, Led::red);
    std::cout << "Warning : temperature close to max temperature : "<< temp_ << "°C" << std::endl;
  } else {
    robot_->user_feedback.leds->setLedColor(3, Led::green);
  }
  //robot_->joints.elbow_flexion_KtechMF6010->stop_motor();
  cop_x_v_ = 0.0;
  cop_x_v_f_ = 0.0;
  cop_x_v_f_old_ = 0.0;
  cop_x_a_ = 0.0;
  cop_x_a_f_ = 0.0;
  cop_x_a_f_old_ = 0.0;
  cop_x_j_ = 0.0;
  cop_x_j_f_ = 0.0;
  k_old_ = k_min_;
  k_ = k_min_;
  d_ = d_min_;
  speed_angle_ = 0.0;
  feedforward_torque_ = 0.0;
  impedance_torque_ = 0.0;
  first_ = true; // reset the first loop flag
  robot_->user_feedback.leds->setLedColor(1, Led::purple);
  robot_->user_feedback.leds->setLedColor(2, Led::purple);
  robot_->user_feedback.leds->setLedColor(0, Led::purple);
  robot_->user_feedback.leds->sendAllBytes();
  std::cout << "Clean" << std::endl;
}

void OSLControl::loop(double dt, clock::time_point time) {
  if (is_calib_ == false) {
    std::cout << "Do calibration before starting the control loop." << std::endl;
    stop();
  }
    switch (Mode_) {
      case 1:
        // control current for bandwith
        control_current();
        break;
      case 2:
        // control velocity for bandwith
        control_position();
        break;
      case 3:
        // control impedance
        if (first_) {
          angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
          angle_old_ = angle_;
          first_ = false;
        }
        control_impedance();
        break;
      case 4:
        // control impedance adaptive
        if (first_) {
            angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
            angle_old_ = angle_;
		    k_ = 0.05;
		    d_ = 0.003;
		    angle_consigne_ = cmd_angle_ + angle_ref_; // remap consigne
            angle_imp_ref_ = angle_consigne_;
            objectif_angle_ = angle_consigne_;
		    angle_old_ = angle_;
		    robot_->sensors.insole_right->get_cop_x(cop_x_);
			  cop_x_f_old_ = cop_x_;
			  cop_x_f_ = cop_x_;
          first_ = false;
        }
        control_impedance_adaptive();
        break;
      default:
        control_current();
        break;
    }
}

void OSLControl::control_current() {
  // Goal
  clock::duration duration = clock::now() - startTime_;
  float t = static_cast<float>(std::chrono::duration_cast<std::chrono::milliseconds>(duration).count()) * 0.001; // time in s
  set_current_consigne(t);

  // Observations and error -> Closed loop in motor
  angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
  error_current_ = current_consigne_ - current_;
  current_cmd_motor_ = current_consigne_;
  current_ = robot_->joints.elbow_flexion_KtechMF6010->set_current_safe(current_cmd_motor_); // send current command with current and angle check

  if (send_mode_) {
     nlohmann::json_abi_v3_11_3::json data;
     data["obj_current"] = current_consigne_;
     data["error_current"] = error_current_;
     data["motor_current"] = current_;
     data["curr_angle"] = angle_;
     data["time"] = t;

     // Convert JSON to string
     json_data_ = data.dump();

     // Send JSON data
     sendto(sockfd_data_, json_data_.c_str(), json_data_.size(), 0, (const struct sockaddr *)&serverAddr_, sizeof(serverAddr_));
  }
}

void OSLControl::control_position() {
  // Goal
  clock::duration duration = clock::now() - startTime_;
  float t = static_cast<float>(std::chrono::duration_cast<std::chrono::milliseconds>(duration).count()) * 0.001; // time in s
  set_position_consigne(t);
  // Observations and error
  angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
  error_angle_ = angle_consigne_ - angle_;

  if (!check_limits()) {
    std::cout << "Angle limit exceeded! Current stop." << std::endl;
    velocity_consigne_motor_ = 0.0;
  }
  else {
    // Compute velocity command
    if (abs(error_angle_) <= epsilon_position_) {
      velocity_consigne_motor_ = 0.0;
    }
    else {
      velocity_consigne_motor_ = kp_position_ * error_angle_;
    }
    // Saturation
    if (velocity_consigne_motor_ > velocity_max_motor_) {
      velocity_consigne_motor_ = velocity_max_motor_;
    }
    else if (velocity_consigne_motor_ < -velocity_max_motor_) {
      velocity_consigne_motor_ = -velocity_max_motor_;
    }
  }
  // Send command
  motor_velocity_ = robot_->joints.elbow_flexion_KtechMF6010->set_velocity(velocity_consigne_motor_); // send velocity command
  if (send_mode_) {
    nlohmann::json_abi_v3_11_3::json data;
    data["obj_angle_ankle"] = angle_consigne_;
    data["angle_ankle"] = angle_;
    data["error_angle_ankle"] = error_angle_;
    data["obj_velocity_motor"] = velocity_consigne_motor_;
    data["time"] = t;
    data["motor_velocity"] = motor_velocity_;

    // Convert JSON to string
    json_data_ = data.dump();

    // Send JSON data
    try {
      sendto(sockfd_data_, json_data_.c_str(), json_data_.size(), 0, (const struct sockaddr *)&serverAddr_, sizeof(serverAddr_));
    }
    catch (...) {
      std::cerr << "Error sending UDP data" << std::endl;
    }
  }
}

void OSLControl::control_impedance() {
  // Goal
  clock::duration duration = clock::now() - startTime_;
  float t = static_cast<float>(std::chrono::duration_cast<std::chrono::milliseconds>(duration).count()) * 0.001; // time in s
  angle_consigne_ = cmd_angle_ + angle_ref_; // remap consigne

  // Observations and error
  angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
  error_angle_ = angle_consigne_ - angle_;

  // Compute speed angle
  speed_angle_ = (angle_ - angle_old_) / dt_; // degree/s
  speed_angle_ = speed_angle_filter_.process(speed_angle_); // filter speed
  angle_old_ = angle_;

  // Compute current command
  impedance_torque_ = (k_ * error_angle_ - d_ * speed_angle_) * mass_; // N.m
  current_cmd_motor_ = compute_cmd_current(impedance_torque_, angle_); // cmd lktech
  robot_->user_feedback.leds->colormapGreenRed(torque_consigne_, 0.0, 50.0, 2);

  // Check temperature
  temp_ = robot_->joints.elbow_flexion_KtechMF6010->set_current_safe(current_cmd_motor_);
  if (temp_ >= temp_max_) {
    robot_->user_feedback.leds->setLedColor(3, Led::red);
    std::cout << "Warning : temperature close to max temperature : "<< temp_ << "°C" << std::endl;
  } else {
    robot_->user_feedback.leds->setLedColor(3, Led::green);
  }
  robot_->user_feedback.leds->sendAllBytes();
  // Log data
  if (send_mode_) {
    nlohmann::json_abi_v3_11_3::json data;
    data["obj_angle_ankle"] = angle_consigne_;
    data["angle_ankle"] = angle_;
    data["angle_ref_ankle"] = angle_ref_;
    data["error_angle_ankle"] = error_angle_;
    data["speed_angle_ankle"] = speed_angle_;
    data["impedance_torque"] = impedance_torque_;
    data["Cmd_motor"] = current_cmd_motor_;
    data["time"] = t;
    data["temperature"] = temp_;
    data["k"] = k_;
    data["d"] = d_;

    // Convert JSON to string
    json_data_ = data.dump();

    // Send JSON data
    try {
      sendto(sockfd_data_, json_data_.c_str(), json_data_.size(), 0, (const struct sockaddr *)&serverAddr_, sizeof(serverAddr_));
    }
    catch (...) {
      std::cerr << "Error sending UDP data" << std::endl;
    }
  }
}

void OSLControl::control_impedance_adaptive() {
  // Goal
  clock::duration duration = clock::now() - startTime_;
  float t = static_cast<float>(std::chrono::duration_cast<std::chrono::milliseconds>(duration).count()) * 0.001; // time in s

  // Observations and error angle
  angle_ = robot_->sensors.encoder_atm->get_angle() - angle_init_;
  error_angle_ = objectif_angle_ - angle_;

  // Update angle reference
  angle_imp_ref_ += - delta_ * error_angle_ + delta2_ * (angle_consigne_ - angle_imp_ref_);
  if (mode_ref_ == true) {
    objectif_angle_ = angle_imp_ref_;
  }
  else {objectif_angle_ = angle_consigne_;}

  // Compute speed angle
  speed_angle_ = (angle_ - angle_old_) / dt_; // degree/s
  speed_angle_ = speed_angle_filter_.process(speed_angle_); // filter speed

  // Compute CoP jerk
  // Get CoP
  robot_->sensors.insole_right->get_cop_x(cop_x_);
  cop_x_f_ = cop_filter_.process(cop_x_); // filter CoP
  // Compute velocity CoP
  cop_x_v_ = (cop_x_f_ - cop_x_f_old_) / dt_;
  cop_x_v_f_ = vcop_filter_.process(cop_x_v_); // filter velocity CoP
  // Compute acceleration CoP
  cop_x_a_ = (cop_x_v_f_ - cop_x_v_f_old_) / dt_;
  cop_x_a_f_ = acop_filter_.process(cop_x_a_); // filter acceleration CoP
  // Compute jerk CoP
  cop_x_j_ = abs(cop_x_a_f_ - cop_x_a_f_old_) / dt_;
  cop_x_j_f_ = alpha_jcop_ * cop_x_j_ + (1 - alpha_jcop_) * cop_x_j_f_; // filter jerk CoP

  // Compute k and b depending on the cop position
  k_ = beta_ * cop_x_j_f_ - gamma_ + k_old_;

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

  // Compute current command
  // Impedance
  impedance_torque_ = (k_ * error_angle_ - d_ * speed_angle_) * mass_; // N.m
  // Feedforward
  if (mode_ff_==true){
  feedforward_torque_ += a_ * error_angle_ - (1 - mu_) * feedforward_torque_old_; // N.m
  } else {feedforward_torque_ = 0.0;}
  torque_consigne_ = impedance_torque_ + feedforward_torque_;
  current_cmd_motor_ = compute_cmd_current(torque_consigne_, angle_); // cmd lktech

   // Set leds color
  robot_->user_feedback.leds->colormapGreenRed(abs(torque_consigne_), 0.0, 6.0, 2);
  robot_->user_feedback.leds->colormapGreenRed(k_, k_min_, k_max_, 1);
  robot_->user_feedback.leds->colormapGreenRed(d_, d_min_, d_max_, 0);

  // Save old values
  cop_x_f_old_ = cop_x_f_;
  cop_x_v_f_old_ = cop_x_v_f_;
  cop_x_a_f_old_ = cop_x_a_f_;
  k_old_ = k_;
  angle_old_ = angle_;
  feedforward_torque_old_ = feedforward_torque_;

  // Send command
  temp_ = robot_->joints.elbow_flexion_KtechMF6010->set_current_safe(current_cmd_motor_);
  if (temp_ >= temp_max_) {
    robot_->user_feedback.leds->setLedColor(3, Led::red);
    std::cout << "Warning : temperature close to max temperature : "<< temp_ << "°C" << std::endl;
  } else {
    robot_->user_feedback.leds->setLedColor(3, Led::green);
  }
  robot_->user_feedback.leds->sendAllBytes();
  // Log data
  if (send_mode_) {
    nlohmann::json_abi_v3_11_3::json data;
    data["angle_consigne"] = angle_consigne_;
    data["angle_ankle"] = angle_;
    data["angle_ref_ankle"] = angle_ref_;
    data["angle_ref_impedance"] = angle_imp_ref_;
    data["error_angle_ankle"] = error_angle_;
    data["speed_angle_ankle"] = speed_angle_;
    data["cop_x"] = cop_x_;
	data["cop_x_f"] = cop_x_f_;
    data["vcop_x"] = cop_x_v_;
    data["vcop_x_f"] = cop_x_v_f_;
    data["acop_x"] = cop_x_a_;
    data["acop_x_f"] = cop_x_a_f_;
    data["jcop_x"] = cop_x_j_;
    data["jcop_x_f"] = cop_x_j_f_;
    data["impedance_torque"] = impedance_torque_;
	data["feedforward_torque"] = feedforward_torque_;
    data["torque_consigne"] = torque_consigne_;
    data["Cmd_motor"] = current_cmd_motor_;
    data["time"] = t;
    data["temperature"] = temp_;
    data["k"] = k_;
    data["d"] = d_;

    // Convert JSON to string
    json_data_ = data.dump();

    // Send JSON data
    try {
      sendto(sockfd_data_, json_data_.c_str(), json_data_.size(), 0, (const struct sockaddr *)&serverAddr_, sizeof(serverAddr_));
    }
    catch (...) {
      std::cerr << "Error sending UDP data" << std::endl;
    }
  }

}

void OSLControl::set_position_consigne(float t) {
  switch (consigne_position_mode_) {
    case 1:
      // Echelon de 1s
      if (t <= 1.0) {
        angle_consigne_ = cmd_angle_;
      }
      else {
        std::cout << "Position consigne stop" << std::endl;
        stop();
      }
      break;
    case 2:
      // sinus during 4 T
      if (t <= 4 / freq_) {
        angle_consigne_ = cmd_angle_ * sin(2 * M_PI * freq_ * t);
      }
      else {
        std::cout << "Position consigne stop" << std::endl;
        stop();
      }
      break;
    default:
      // Echelon de 1s
      if (t <= 1.0) {
        angle_consigne_ = cmd_angle_;
      }
      else {
        std::cout << "Position consigne stop" << std::endl;
        stop();
      }
      break;
  }
}

  void OSLControl::set_current_consigne(float t) {
  switch (consigne_current_mode_) {
    case 1:
      // Echelon de 15s
      if (t <= 1.0) {
        current_consigne_ = cmd_current_;
      }
      else {
        std::cout << "Current consigne stop" << std::endl;
        stop();
      }
      break;
    case 2:
      // sinus during 4 T
      if (t <= 4 / freq_) {
        current_consigne_ = cmd_current_ * sin(2 * M_PI * freq_ * t);
      }
      else {
        std::cout << "Current consigne stop" << std::endl;
        stop();
      }
      break;
    default:
      // Echelon de 1s
      if (t <= 1.0) {
        current_consigne_ = cmd_current_;
      }
      else {
        std::cout << "Current consigne stop" << std::endl;
        stop();
      }
      break;
  }
}

float OSLControl::compute_cmd_current(float torque, double angle) {
    float angle_rad = (13.0 - angle) * (M_PI / 180.0); // Convert angle to radians + remap
    // Find theta 2 : cf .py of the model
    float theta2 = a_th2 * angle_rad + b_th2;
    // Find theta 3 : cf .py of the model
    float theta3 = a_th3 * angle_rad * angle_rad + b_th3 * angle_rad + c_th3;
    // find theta4 : cf .py of the model (rempap)
    float theta4 = -1.10343966375003 * angle * (M_PI / 180.0) + 2.00408565866921;
    // Find torque motor : cf .py of the model
    float torque_motor = (torque/reduc) * (r2*sin(theta3 - theta2))/(r4*sin(theta3 - theta4)); // N.m
    // Compute final cmd : cf .csv of experimental data
	return torque_motor * a_cmd;
}