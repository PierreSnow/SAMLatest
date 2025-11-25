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
    robot_->joints.elbow_flexion_KtechMG8016Ei6->stop_motor();
  });
  _menu->add_item("calib", "Calibrate OSL", [this](std::string) {
          this->calibration();
    });
  _menu->add_item("c", "Set the objectif current", [this](std::string arg) {
      cmd_current_ = std::stod(arg);
      std::cout << "Objectif current set to : " << cmd_current_ << std::endl;
    });
  _menu->add_item("a", "Read angle", [this](std::string) {
    angle_ = static_cast<float>(robot_->sensors.encoder_atm->get_enc()) * (360.0 / robot_->sensors.encoder_atm->ppr_) - angle_init_;
    std::cout << "Angle: " << angle_ << "°" << std::endl;
  });
  _menu->add_item("debug", "Debug OSL", [this](std::string) {
    while (true){
      angle_ = static_cast<float>(robot_->sensors.encoder_atm->get_enc()) * (360.0 / robot_->sensors.encoder_atm->ppr_) - angle_init_;
      std::cout << "Angle: " << angle_ << "°" << std::endl;
      char ch = getKeyPress();
    if (ch == 's'){
      break;
    }
  }
    });
  _menu->add_item("f", "Set frequence for angle consigne", [this](std::string arg) {
    freq_ = std::stof(arg);
    std::cout << "Frequency set to : " << freq_ << " Hz" << std::endl;
  });
  _menu->add_item("k_p", "Set gain for control position", [this](std::string arg) {
    kp_position_ = std::stof(arg);
    std::cout << "kp_position_ set to : " << kp_position_ << std::endl;
  });
  _menu->add_item("k_c", "Set gain for control current", [this](std::string arg) {
  kp_current_ = std::stof(arg);
  std::cout << "kp_current_ set to : " << kp_current_ << std::endl;
  });
  _menu->add_item("m", "Set mode control : 1:Current 2:Position ", [this](std::string arg) {
    Mode_ = std::stoi(arg);
    std::cout << "Mode control set to : " << Mode_ << std::endl;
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
    cmd_angle_ = std::stod(arg);
    std::cout << "Objectif angle set to : " << cmd_angle_ << std::endl;
  });
  _menu->add_item("home", "Go to init postion", [this](std::string) {
    angle_ = static_cast<float>(robot_->sensors.encoder_atm->get_enc()) * (360.0 / robot_->sensors.encoder_atm->ppr_) - angle_init_;
    error_angle_ = 0.0 - angle_;
    while (abs(error_angle_)>epsilon_position_) {
      velocity_consigne_motor_ = - kp_position_ * error_angle_;
      motor_velocity_ = robot_->joints.elbow_flexion_KtechMG8016Ei6->set_velocity(velocity_consigne_motor_); // send velocity command
      angle_ = static_cast<float>(robot_->sensors.encoder_atm->get_enc()) * (360.0 / robot_->sensors.encoder_atm->ppr_) - angle_init_;
      error_angle_ = 0.0 - angle_;
    }
    robot_->joints.elbow_flexion_KtechMG8016Ei6->set_velocity(0.0);
    robot_->joints.elbow_flexion_KtechMG8016Ei6->set_current_safe(0.0);
    std::cout << "Go to init position done." << std::endl;
    });

}

OSLControl::~OSLControl()
{
  robot_->joints.elbow_flexion_KtechMG8016Ei6->stop_motor();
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
std::cout << "Calibration angle foot: press s to set initial angle." << std::endl;
while (true){
    char ch = getKeyPress();
    if (ch == 's'){
      angle_init_ = static_cast<float>(robot_->sensors.encoder_atm->get_enc()) * (360.0 / robot_->sensors.encoder_atm->ppr_);
      break;
    }
  }
std::cout << "Calibration angle foot: press s to set max angle." << std::endl;
while (true) {
  char ch = getKeyPress();
  if (ch == 's') {
    angle_max_ = static_cast<float>(robot_->sensors.encoder_atm->get_enc()) * (360.0 / robot_->sensors.encoder_atm->ppr_) - angle_init_; // degree
    std::cout << "Max angle set to : " << angle_max_ << std::endl;
    break;
  }
}
  std::cout << "Calibration angle min: press s to set min angle." << std::endl;
while (true) {
  char ch = getKeyPress();
  if (ch == 's') {
    angle_min_ = static_cast<float>(robot_->sensors.encoder_atm->get_enc()) * (360.0 / robot_->sensors.encoder_atm->ppr_) - angle_init_;
    std::cout << "Min angle set to : " << angle_min_ << std::endl;
    break;
  }
}
  if (angle_max_ - angle_min_ < 20.0) {
    std::cout << "Calibration error: angle max and min too close." << std::endl;
    is_calib_ = false;
  }
  else {
    angle_ = static_cast<float>(robot_->sensors.encoder_atm->get_enc()) * (360.0 / robot_->sensors.encoder_atm->ppr_) - angle_init_;
    error_angle_ = 0.0 - angle_;
    while (abs(error_angle_)>epsilon_position_) {
      velocity_consigne_motor_ = - kp_position_ * error_angle_;
      motor_velocity_ = robot_->joints.elbow_flexion_KtechMG8016Ei6->set_velocity(velocity_consigne_motor_); // send velocity command
      angle_ = static_cast<float>(robot_->sensors.encoder_atm->get_enc()) * (360.0 / robot_->sensors.encoder_atm->ppr_) - angle_init_;
      error_angle_ = 0.0 - angle_;
    }
    robot_->joints.elbow_flexion_KtechMG8016Ei6->set_velocity(0.0);
    robot_->joints.elbow_flexion_KtechMG8016Ei6->set_current_safe(0.0);
    std::cout << "Calibration angle foot done." << std::endl;
    is_calib_ = true;
  }
}

bool OSLControl::check_limits() {
  if (angle_ > angle_max_ - 1 || angle_ < angle_min_ + 1)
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
	  angle_ = static_cast<float>(robot_->sensors.encoder_atm->get_enc()) * (360.0 / robot_->sensors.encoder_atm->ppr_) - angle_init_;
return true;
}

void OSLControl::cleanup()
{
  current_ = 0.0;
  robot_->joints.elbow_flexion_KtechMG8016Ei6->set_velocity(0.0);
  robot_->joints.elbow_flexion_KtechMG8016Ei6->set_current_safe(0.0);
  robot_->joints.elbow_flexion_KtechMG8016Ei6->stop_motor();
  std::cout << "Clean" << std::endl;
}

void OSLControl::loop(double dt, clock::time_point time) {
  if (is_calib_ == false) {
    std::cout << "Do calibration before starting the control loop." << std::endl;
    stop();
  }
    switch (Mode_) {
      case 1:
        // control basic impedance
        control_current();
        break;
    case 2:
        // control velocity for bandwith
        control_position();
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

  // Observations and error
  angle_ = static_cast<float>(robot_->sensors.encoder_atm->get_enc()) * (360.0 / robot_->sensors.encoder_atm->ppr_) - angle_init_;
  error_current_ = current_consigne_ - current_;

  if (!check_limits()) {
    std::cout << "Angle limit exceeded! Current stop." << std::endl;
    current_cmd_ = 0.0;
  }
  else {
    // Compute current command
    if (abs(error_current_) <= epsilon_current_) {
      current_cmd_ = 0.0;
    }
    else if (error_current_ > 0) {
      current_cmd_ += kp_current_ * error_current_;
    }
    else {
      current_cmd_ += kp_current_ * error_current_;
    }
    // Saturation already done in set_current_safe
  }
  current_ = robot_->joints.elbow_flexion_KtechMG8016Ei6->set_current_safe(current_cmd_); // send current command with current and angle check

  if (send_mode_) {
     nlohmann::json_abi_v3_11_3::json data;
     data["obj_current"] = current_consigne_;
     data["cmd_current"] = current_cmd_;
     data["error_current"] = error_current_;
     data["motor_current"] = current_;
     data["curr_angle"] = angle_;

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
  angle_ = static_cast<float>(robot_->sensors.encoder_atm->get_enc()) * (360.0 / robot_->sensors.encoder_atm->ppr_) - angle_init_;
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
      velocity_consigne_motor_ = - kp_position_ * error_angle_;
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
  motor_velocity_ = robot_->joints.elbow_flexion_KtechMG8016Ei6->set_velocity(velocity_consigne_motor_); // send velocity command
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

float OSLControl::reduc_motor_to_osl(float m) {
  return a_o_ * pow(-m, 3) + b_o_ * pow(-m, 2) + c_o_ * (-m);
}

float OSLControl::reduc_osl_to_motor(float o) {
  return -(a_m_ * pow(o, 3) + b_m_ * pow(o, 2) + c_m_ * o);
}

float OSLControl::reduc_motor_to_osl_v(float m, float mv) {
  return (a_o_ * 3 * pow(-m, 2) + b_o_ * 2 * (-m) + c_o_) * (-mv);
}

float OSLControl::reduc_osl_to_motor_v(float o, float ov) {
  return -(a_m_ * 3 * pow(o, 2) + b_m_ * 2 * o + c_m_) * ov;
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